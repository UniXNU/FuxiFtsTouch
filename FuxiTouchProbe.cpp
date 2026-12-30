// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel driver for the Xiaomi 13 (fuxi, SM8550) ST FingerTip FTM5 SPI touch controller.
// 16 KiB CPU page safe: all MMIO mappings and DMA buffers are PAGE_SIZE (>= 16 KiB) aligned.
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOLib.h>
#include <sys/errno.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <string.h>
#include <libkern/libkern.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "GeniSpi.h"
#include "FtsProtocol.h"
#include "FtsTouchCore.h"
#include "FuxiTouchBoard.h"
#include "QcomRpmh.h"
#include "SmmuBypass.h"
#include "FuxiTapToWakeCore.h"
}
#include "AppsSmmuLock.h"

extern "C" void fuxi_hid_send_wake_pulse(void);
extern "C" void fuxi_cpufreq_wake(void);
extern "C" void fuxi_gpu_dcvs_wake(void);

// NativeHidInput reads 12 slots and normalizes x from 0..30480 and y from 0..20320 to 0..32767.
constexpr unsigned kPublishSlots = 12;
constexpr int kHidXMax = 30480, kHidYMax = 20320;

extern "C" {
char native_touch_rows[4][120];
volatile uint32_t native_touch_loop_step;
volatile uint32_t native_touch_stage_req, native_touch_stage_done, native_touch_step, native_touch_frames,
    native_touch_valid, native_touch_contacts, native_touch_hid_reports;
volatile int native_touch_error;
volatile int native_touch_last_x = -1, native_touch_last_y = -1;
// Latest finger set for the HID digitizer source; sequence is odd while written.
volatile uint32_t native_touch_seq;
volatile uint32_t native_touch_count;
volatile int native_touch_xs[kPublishSlots], native_touch_ys[kPublishSlots], native_touch_ids[kPublishSlots];
// [0] 0 not armed, 1 armed, 2 attach failed, [1] interrupts, [2] spurious, [3] attach status
volatile uint32_t native_touch_irq_stats[4];
extern volatile uint32_t native_touch_hid_multi[3];
extern volatile uint32_t native_touch_edge_install[3];
extern volatile uint32_t native_touch_edge_stats[4];
extern IOReturn armcpu_spi_share(uint32_t intid, void (*handler)(void *), void *context);
extern int fuxi_icc_enable_client(const char *client, int enable) __attribute__((weak_import));
extern bool sm8550_gcc_update32(volatile uint32_t *reg, uint32_t clear, uint32_t set) __attribute__((weak_import));
}

namespace {
constexpr uint64_t kMmioPageSize = (PAGE_SIZE > 0x4000ULL) ? static_cast<uint64_t>(PAGE_SIZE) : 0x4000ULL;
constexpr uint64_t kMmioPageMask = kMmioPageSize - 1ULL;

struct Region { OSSharedPtr<IOMemoryMap> keep; uintptr_t va = 0; };

bool mapRegion(uint64_t phys, uint64_t length, Region &region) {
    if (region.va) return true;
    const uint64_t alignedPhys = phys & ~kMmioPageMask;
    const uint64_t pageOff = phys & kMmioPageMask;
    const uint64_t alignedLen = (pageOff + length + kMmioPageMask) & ~kMmioPageMask;
    IODeviceMemory *memory = IODeviceMemory::withRange(alignedPhys, alignedLen);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress() + pageOff) : 0;
    return region.va != 0;
}
uint32_t rd32(uintptr_t base, uint32_t reg) { return *reinterpret_cast<volatile uint32_t *>(base + reg); }
void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

constexpr size_t kDmaBytes = 64 * 1024;
static_assert((kDmaBytes & (0x4000u - 1u)) == 0, "DMA buffer must be 16 KiB aligned");

void cacheRange(void *p, size_t len, int op) {   // 0 clean, 1 clean+invalidate, 2 invalidate
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    size_t line = 4u << ((ctr >> 16) & 15);
    uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1), end = reinterpret_cast<uintptr_t>(p) + len;
    for (; a < end; a += line) {
        if (op == 0) __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
        else if (op == 1) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
        else __asm__ volatile("dc ivac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}
void dmaClean(void *, void *p, size_t len) { cacheRange(p, len, 0); }
void dmaCleanInval(void *, void *p, size_t len) { cacheRange(p, len, 1); }
void dmaInval(void *, void *p, size_t len) { cacheRange(p, len, 2); }
uint32_t smmuRd(void *ctx, unsigned o) { return rd32(reinterpret_cast<uintptr_t>(ctx), o); }
void smmuWr(void *ctx, unsigned o, uint32_t v) { wr32(reinterpret_cast<uintptr_t>(ctx), o, v); }

// The GCC vote registers are shared by every QUP, PCIe and GPU user, so each change holds the platform's GCC lock.
void gccVoteOn(uintptr_t base, uint32_t reg, uint32_t bits) {
    if (&sm8550_gcc_update32) {
        (void)sm8550_gcc_update32(reinterpret_cast<volatile uint32_t *>(base + reg), 0, bits);
        return;
    }
    wr32(base, reg, rd32(base, reg) | bits);
}

uint32_t ioRd(void *ctx, uint32_t reg) { return rd32(reinterpret_cast<uintptr_t>(ctx), reg); }
void ioWr(void *ctx, uint32_t reg, uint32_t value) { wr32(reinterpret_cast<uintptr_t>(ctx), reg, value); }
void ioDelayUs(void *, unsigned us) {
    if (us > 50) { IODelay(us); return; }
    uint64_t frequency = 0, start = 0, now = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(start));
    const uint64_t ticks = (frequency ? frequency : 19200000) * us / 1000000 + 1;
    do { __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(now)); } while (now - start < ticks);
}

fuxi_ttw_state_t gTtw;

constexpr uint32_t kPullDown = 1, kPullUp = 3, kOutputEnable = 1u << 9, kOutHigh = 1u << 1;
constexpr uint32_t pinCfg(unsigned func, unsigned ma, uint32_t pull) { return pull | (func & 15u) << 2 | ((ma / 2 - 1) & 7u) << 6; }

constexpr uint64_t kCmdDbBase = 0x81c60000ULL, kCmdDbSize = 0x20000;
constexpr uint64_t kAppsRscDrv2 = 0x17a20000ULL;
constexpr uint32_t kTcsOffset = 0xd00;
/* SM8550 apps_rsc DRV 2 tcs-config = <2 3>,<0 2>,<1 2>: active TCSs are 0..2 (TCS 3 is a sleep TCS). */
constexpr unsigned kActiveTcs = 2;

struct Session {
    Region gccLow, gccS4, gccHalt, gccVote, tlmmIrq, tlmmReset, tlmmSpi, wrapper, se, smmu, rsc;
    QcomRscLayout rscLayout;
    IOBufferMemoryDescriptor *dmaMem;
    uint64_t dmaPhys;
    int smmuSlot, smmuBank, smmuErr;
    struct geni_spi spi;
    uint8_t *tx, *rx, *events;
    struct fts_bus bus;
    struct fts_chip chip;
    struct fts_touch_core core;
    struct fts_map map;
    uint32_t vals[32];
    uint32_t vddAddr, avddAddr;
    int rpmhRc, rpmhWait;
    unsigned tcs;
    int lastRc, idRc, resetRc, senseRc;
    uint32_t lastLen, xIrq, xGeni;
    uint64_t levelHz[FTB_DFS_LEVELS];
    unsigned level, div;
    uint64_t actualHz;
    uint32_t reads, drained, idleWakes, rearms, loggedEvents, keepalives;
    uint32_t bringUps, powerCycles, resumes, readErrors, emptyReads, smmuRemaps;
    bool powerOwned, irqArmed;
    int crcStatus, infoRc, errorStep, errorCode;
    uint64_t lastPublishAbs, keepaliveIntervalAbs;
    uint8_t ditherPhase;
    bool busIdle;            // the bandwidth votes of the SPI are off
    bool busKeep;            // a vote failed: they stay as they are
    uint64_t lastXferAbs;
};

// spi-msm-geni.c: spi_geni_runtime_suspend takes the votes back SPI_AUTO_SUSPEND_DELAY after the last transfer, spi_geni_runtime_resume
// casts them before the next.
constexpr unsigned kBusSuspendMs = 250;
void busVotes(Session &s, bool on) {
    if (s.busIdle != on || s.busKeep || !&fuxi_icc_enable_client) return;
    static const char *const kClients[] = {"spi4-core", "spi4-cfg", "spi4-mem"};
    // A transfer the resource manager does not answer takes 200 ms: never again in front of a touch.
    for (const char *client : kClients) {
        const int error = fuxi_icc_enable_client(client, on ? 1 : 0);
        if (!error || error == -ENOENT || error == -ENODEV) continue;
        s.busKeep = true;
        printf("[fuxi-touch] %s: error %d, the SPI's votes stay as they are\n", client, error);
        break;
    }
    s.busIdle = !on;
}
void busSuspendIfIdle(Session &s) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - s.lastXferAbs, &ns);
    if (ns >= kBusSuspendMs * 1000000ull) busVotes(s, false);
}

int busXfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len) {
    Session *s = static_cast<Session *>(ctx);
    busVotes(*s, true);
    s->lastXferAbs = mach_absolute_time();
    int rc = geni_spi_transfer(&s->spi, tx, rx, len, 0);
    if (rc && !s->lastRc) {
        s->lastRc = rc;
        s->lastLen = static_cast<uint32_t>(len);
        s->xIrq = s->spi.snap_irq;
        s->xGeni = s->spi.snap_status;
    }
    return rc;
}
void busDelay(void *, unsigned ms) { IOSleep(ms); }
void busReset(void *ctx, int level) {
    Session *s = static_cast<Session *>(ctx);
    wr32(s->tlmmReset.va, 4, level ? kOutHigh : 0);
}

void fail(unsigned step, int code) {
    if (!native_touch_error) { native_touch_step = step; native_touch_error = code ? code : -1; }
}

// Read-only state in the registry: IOService plane, node FuxiFtsTouch. The numbers are updated in place, so a reader sees
// current values even while the touch thread is blocked. README.md explains how to read them.
enum StatusKey : unsigned {
    kStStage, kStStep, kStError, kStErrorStep, kStLoopStep, kStLineHigh, kStIrqArmed, kStIrqs, kStOtherIrqs, kStReads, kStEvents,
    kStEmptyReads, kStReadErrors, kStXferRetries, kStEnters, kStContacts, kStHidReports, kStDisplayOff, kStSuppressed, kStBringUps,
    kStPowerCycles, kStResumes, kStRearms, kStChipErrors, kStLastChipError, kStSmmuGroup, kStSmmuRemaps, kStRpmhWait, kStCount
};
const char *const kStatusNames[] = {
    "InitStage", "InitStep", "LastError", "LastErrorStep", "LoopStep", "InterruptLineHigh", "InterruptArmed", "Interrupts",
    "OtherLineInterrupts", "FifoReads", "FifoEvents", "EmptyReads", "ReadErrors", "TransferRetries", "TouchDowns", "Contacts",
    "HidReports", "DisplayOff", "SuppressedReports", "BringUps", "PowerCycles", "DisplayOnResets", "ChipRecoveries", "ChipErrors",
    "LastChipError", "SmmuGroup", "SmmuGroupLost", "RpmhWait",
};
static_assert(sizeof kStatusNames / sizeof kStatusNames[0] == kStCount, "one name per number");
IOService *gStatus;
OSNumber *gStatusNumbers[kStCount];

void statusNumber(StatusKey key, int64_t value) {
    if (OSNumber *n = __atomic_load_n(&gStatusNumbers[key], __ATOMIC_ACQUIRE)) n->setValue(static_cast<unsigned long long>(value));
}
void statusText(const char *key, const char *text) {
    if (gStatus) gStatus->setProperty(key, text);
}
void statusStart() {
    IOService *platform = IOService::getPlatform();
    IOService *node = platform ? new IOService : nullptr;
    if (!node || !node->init()) { OSSafeReleaseNULL(node); return; }
    node->setName("FuxiFtsTouch");
    for (unsigned i = 0; i < kStCount; ++i) {
        OSNumber *n = OSNumber::withNumber(0ULL, 64);
        if (n && node->setProperty(kStatusNames[i], n)) __atomic_store_n(&gStatusNumbers[i], n, __ATOMIC_RELEASE);
        else OSSafeReleaseNULL(n);
    }
    if (!node->attach(platform)) { node->release(); return; }   // the numbers keep their own references
    gStatus = node;
    statusText("State", "starting");
}

void rows(const Session &s) {
    const uint32_t *v = s.vals;
    snprintf(native_touch_rows[0], sizeof native_touch_rows[0],
        "FTS s%u/%u st%u e%d vote%08x h%08x %08x %08x %08x %08x gp%08x",
        native_touch_stage_done, native_touch_stage_req, native_touch_step, native_touch_error,
        v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    snprintf(native_touch_rows[1], sizeof native_touch_rows[1],
        "FTS p%08x %08x %08x %08x rst%08x irq%08x hw%08x L%u/%u %uHz",
        v[9], v[10], v[11], v[12], v[13], v[14], v[17], s.level, s.div, (unsigned)s.actualHz);
    snprintf(native_touch_rows[2], sizeof native_touch_rows[2],
        "FTS pwr vdd%05x avdd%05x tcs%u rc%d w%d id%02x%02x rc%d rst%d/%u sp4%d ev%02x%02x%02x sense%d",
        s.vddAddr, s.avddAddr, s.tcs, s.rpmhRc, s.rpmhWait, s.chip.id[0], s.chip.id[1], s.idRc, s.resetRc,
        s.chip.reset_attempts, s.chip.spi4_fallback, s.chip.last_event[0], s.chip.last_event[1], s.chip.last_event[2], s.senseRc);
    snprintf(native_touch_rows[3], sizeof native_touch_rows[3],
        "FTS rd%u ev%u in%u mv%u up%u er%u/%02x rdy%u rearm%u c%u %d,%d hid%u irq%u/%u xf%d",
        s.reads, s.drained, s.core.enters, s.core.motions, s.core.leaves, s.core.errors, s.core.last_error[0],
        s.core.readies, s.rearms, native_touch_contacts, native_touch_last_x, native_touch_last_y, native_touch_hid_reports,
        native_touch_irq_stats[1], native_touch_irq_stats[2], s.lastRc);
}
void statusSync(const Session &s) {
    statusNumber(kStStage, native_touch_stage_done);
    statusNumber(kStStep, native_touch_step);
    statusNumber(kStLineHigh, rd32(s.tlmmIrq.va, 4) & 1u);
    statusNumber(kStIrqArmed, native_touch_irq_stats[0]);
    statusNumber(kStReads, s.reads);
    statusNumber(kStEvents, s.drained);
    statusNumber(kStEmptyReads, s.emptyReads);
    statusNumber(kStReadErrors, s.readErrors);
    statusNumber(kStXferRetries, s.chip.xfer_retries);
    statusNumber(kStEnters, s.core.enters);
    statusNumber(kStContacts, native_touch_contacts);
    statusNumber(kStHidReports, native_touch_hid_reports);
    statusNumber(kStSuppressed, gTtw.suppressed_reports);
    statusNumber(kStBringUps, s.bringUps);
    statusNumber(kStPowerCycles, s.powerCycles);
    statusNumber(kStResumes, s.resumes);
    statusNumber(kStRearms, s.rearms);
    statusNumber(kStChipErrors, s.core.errors);
    statusNumber(kStLastChipError, s.core.last_error[0]);
    statusNumber(kStSmmuGroup, s.smmuSlot);
    statusNumber(kStSmmuRemaps, s.smmuRemaps);
    statusNumber(kStRpmhWait, s.rpmhWait);
}
void mark(const Session &s, unsigned step) {
    native_touch_step = step;
    rows(s);
    if (s.tlmmIrq.va) statusSync(s);
}
void loopStep(unsigned step) {
    native_touch_loop_step = step;
    statusNumber(kStLoopStep, step);
}

// Chip identity after a try, and for a failed one what the shared blocks hold before the next try sets them up again.
void statusTry(Session &s, bool ok) {
    char text[200];
    snprintf(text, sizeof text, "id %02x%02x fw %04x svn %04x cfg %04x project %04x crc %d info %d", s.chip.id[0], s.chip.id[1],
             s.chip.fw_version, s.chip.svn_revision, s.chip.config_version, s.chip.config_project, s.crcStatus, s.infoRc);
    statusText("Chip", text);
    if (!ok) {
        s.errorStep = static_cast<int>(native_touch_step);
        s.errorCode = native_touch_error;
        statusNumber(kStError, s.errorCode);
        statusNumber(kStErrorStep, s.errorStep);
        uint32_t smr = 0, s2cr = 0, fault = 0;
        if (s.smmu.va && s.smmuSlot >= 0 && s.smmuSlot < 128) {
            smr = rd32(s.smmu.va, 0x800u + 4u * static_cast<uint32_t>(s.smmuSlot));
            s2cr = rd32(s.smmu.va, 0xc00u + 4u * static_cast<uint32_t>(s.smmuSlot));
            fault = rd32(s.smmu.va, 0x48u);
        }
        snprintf(text, sizeof text, "step %d error %d vote %08x s4 %08x group %d smr %08x s2cr %08x gfsr %08x spi %d len %u irq %08x geni %08x event %02x%02x%02x",
                 s.errorStep, s.errorCode, rd32(s.gccVote.va, FTB_GCC_VOTE_ENABLE & 0xfffu), rd32(s.gccS4.va, FTB_HALT_S4 & 0xfffu),
                 s.smmuSlot, smr, s2cr, fault, s.lastRc, s.lastLen, s.xIrq, s.xGeni,
                 s.chip.last_event[0], s.chip.last_event[1], s.chip.last_event[2]);
        statusText("LastFailure", text);
        printf("[fuxi-touch] failure: %s\n", text);
    }
    statusSync(s);
}

static void (*gTouchSink)(void *);
static void *gTouchSinkContext;
static IOSimpleLock *gTtwLock = nullptr;

static uint64_t ttwNowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
static IOSimpleLock *ttwEnsureLock() {
    IOSimpleLock *lk = __atomic_load_n(&gTtwLock, __ATOMIC_ACQUIRE);
    if (lk) return lk;
    IOSimpleLock *fresh = IOSimpleLockAlloc();
    if (!fresh) return nullptr;
    IOSimpleLock *expected = nullptr;
    if (__atomic_compare_exchange_n(&gTtwLock, &expected, fresh, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return fresh;
    }
    IOSimpleLockFree(fresh);
    return expected;
}
struct TtwLockState {
    IOSimpleLock *lock;
    IOInterruptState irq;
};
static TtwLockState ttwLock() {
    IOSimpleLock *lk = ttwEnsureLock();
    if (!lk) return { nullptr, static_cast<IOInterruptState>(0) };
    return { lk, IOSimpleLockLockDisableInterrupt(lk) };
}
static void ttwUnlock(TtwLockState st) {
    if (st.lock) IOSimpleLockUnlockEnableInterrupt(st.lock, st.irq);
}

void publish(Session &s, unsigned count, const fts_point *p, bool dither = false) {
    native_touch_seq = native_touch_seq + 1;
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_count = count;
    for (unsigned i = 0; i < count && i < kPublishSlots; ++i) {
        int x, y;
        fts_map_point(&s.map, p[i].x, p[i].y, &x, &y);
        if (x >= kHidXMax) x = kHidXMax - 1;
        if (dither) x = (x + 1 < kHidXMax) ? (x + 1) : (x - 1);
        native_touch_xs[i] = x;
        native_touch_ys[i] = y;
        native_touch_ids[i] = p[i].id + 1;
    }
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_seq = native_touch_seq + 1;
    s.lastPublishAbs = mach_absolute_time();
    if (void (*sink)(void *) = __atomic_load_n(&gTouchSink, __ATOMIC_ACQUIRE)) sink(gTouchSinkContext);
}

// release_all_touches: a reset or a lost chip must not leave a finger down.
void releaseAll(Session &s) {
    fts_touch_release_all(&s.core);
    if (!native_touch_contacts) return;
    native_touch_contacts = 0;
    publish(s, 0, nullptr);
}

void maybeKeepalive(Session &s) {
    if (__atomic_load_n(&gTtw.asleep, __ATOMIC_ACQUIRE)) return;
    if (!native_touch_contacts || !s.keepaliveIntervalAbs) return;
    if (mach_absolute_time() - s.lastPublishAbs < s.keepaliveIntervalAbs) return;
    fts_point pts[FTS_SLOTS];
    const unsigned n = fts_touch_contacts(&s.core, pts, FTS_SLOTS);
    if (!n) return;
    s.ditherPhase ^= 1u;
    ++s.keepalives;
    publish(s, n, pts, s.ditherPhase != 0);
}

bool snapshot(Session &s) {
    mark(s, 1);
    if (!mapRegion(FTB_GCC_BASE + 0x0000, 0x1000, s.gccLow) || !mapRegion(FTB_GCC_BASE + 0x18000, 0x1000, s.gccS4) ||
        !mapRegion(FTB_GCC_BASE + 0x23000, 0x1000, s.gccHalt) || !mapRegion(FTB_GCC_BASE + 0x52000, 0x1000, s.gccVote) ||
        !mapRegion(ftb_tlmm_ctl(FTB_GPIO_IRQ), 0x1000, s.tlmmIrq) || !mapRegion(ftb_tlmm_ctl(FTB_GPIO_RESET), 0x1000, s.tlmmReset) ||
        !mapRegion(ftb_tlmm_ctl(FTB_GPIO_SPI_MISO), 4u * FTB_GPIO_STRIDE, s.tlmmSpi)) {
        fail(1, -12);
        return false;
    }
    uint32_t *v = s.vals;
    v[0] = rd32(s.gccVote.va, FTB_GCC_VOTE_ENABLE & 0xfffu);
    v[1] = rd32(s.gccHalt.va, FTB_HALT_M_AHB & 0xfffu);
    v[2] = rd32(s.gccHalt.va, FTB_HALT_S_AHB & 0xfffu);
    v[3] = rd32(s.gccHalt.va, FTB_HALT_CORE & 0xfffu);
    v[4] = rd32(s.gccHalt.va, FTB_HALT_CORE_2X & 0xfffu);
    v[5] = rd32(s.gccS4.va, FTB_HALT_S4 & 0xfffu);
    v[6] = rd32(s.gccLow.va, FTB_GCC_GPLL0_MODE);
    for (unsigned l = 0; l < FTB_DFS_LEVELS; ++l) {
        uint32_t cfg = rd32(s.gccS4.va, (FTB_S4_RCG + FTB_RCG_PERF_CFG(l)) & 0xfffu);
        uint32_t m = rd32(s.gccS4.va, (FTB_S4_RCG + FTB_RCG_PERF_M(l)) & 0xfffu);
        uint32_t n = rd32(s.gccS4.va, (FTB_S4_RCG + FTB_RCG_PERF_N(l)) & 0xfffu);
        s.levelHz[l] = ftb_dfs_level_hz(cfg, m, n);
    }
    for (unsigned i = 0; i < 4; ++i) v[9 + i] = rd32(s.tlmmSpi.va, i * FTB_GPIO_STRIDE);
    v[13] = rd32(s.tlmmReset.va, 0) | rd32(s.tlmmReset.va, 4) << 16;
    v[14] = rd32(s.tlmmIrq.va, 0) | rd32(s.tlmmIrq.va, 4) << 16;
    s.vddAddr = s.avddAddr = 0;
    Region dbw;
    if (mapRegion(kCmdDbBase, kCmdDbSize, dbw)) {
        uint8_t *db = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
        if (db) {
            for (size_t i = 0; i < kCmdDbSize; i += 4) {
                const uint32_t w = rd32(dbw.va, static_cast<uint32_t>(i));
                memcpy(db + i, &w, 4);
            }
            QcomRpmhResource res;
            if (!qcom_cmd_db_find(db, kCmdDbSize, FTB_VDD_RPMH_RESOURCE, &res)) s.vddAddr = res.address;
            if (!qcom_cmd_db_find(db, kCmdDbSize, FTB_AVDD_RPMH_RESOURCE, &res)) s.avddAddr = res.address;
            IOFree(db, kCmdDbSize);
        }
    }
    return true;
}

int rpmhSend(Session &s, const QcomRscLayout &layout, const uint32_t *addresses, const uint32_t *values, unsigned count) {
    AppsSmmuLock tcsOwner;
    if (!tcsOwner.ready()) return -16;
    /* Shared TCS 2 must never leave RSC_DRV_IRQ_ENABLE bit 2 set (SPI 5 only services TCS 1). */
    const uint32_t irqEn = rd32(s.rsc.va, kTcsOffset);
    if (irqEn & (1u << s.tcs)) wr32(s.rsc.va, kTcsOffset, irqEn & ~(1u << s.tcs));
    QcomRpmhWrite writes[24];
    const uint32_t base = layout.tcs_stride * s.tcs;
    unsigned i = 0;
    for (; i < 1000 && rd32(s.rsc.va, kTcsOffset + base + layout.status) == 0; ++i) IODelay(10);
    if (i == 1000) return -16;
    const unsigned n = qcom_rpmh_active_request(&layout, s.tcs, addresses, values, count, writes, 24);
    if (!n) return -22;
    for (unsigned k = 0; k < n; ++k) wr32(s.rsc.va, kTcsOffset + writes[k].offset, writes[k].value);
    const uint32_t cmdStatusOff = layout.cmd_data + 4u;
    for (i = 0; i < 1000; ++i) {
        if (rd32(s.rsc.va, kTcsOffset + layout.irq_status) & (1u << s.tcs)) break;
        if (rd32(s.rsc.va, kTcsOffset + base + layout.status) & 1u) {
            bool allDone = count > 0;
            for (unsigned c = 0; c < count; ++c) {
                if (!(rd32(s.rsc.va, kTcsOffset + base + layout.cmd_stride * c + cmdStatusOff) & (1u << 16))) {
                    allDone = false;
                    break;
                }
            }
            if (allDone) break;
        }
        IODelay(10);
    }
    if (i == 1000) s.rpmhWait = -1;
    else if (s.rpmhWait >= 0 && s.rpmhWait < static_cast<int>(i)) s.rpmhWait = static_cast<int>(i);
    const unsigned m = qcom_rpmh_finish(&layout, s.tcs, writes, 24);
    for (unsigned k = 0; k < m; ++k) wr32(s.rsc.va, kTcsOffset + writes[k].offset, writes[k].value);
    return 0;
}

// One regulator vote: on sends the rail's voltage, mode and enable commands, off clears its enable
// (RPMH_REGULATOR_REG_ENABLE, qcom rpmh-regulator).
int railVote(Session &s, uint32_t rail, bool on) {
    const uint32_t base = rail == FTB_VDD_RPMH_ADDR ? (s.vddAddr ? s.vddAddr : FTB_VDD_RPMH_ADDR)
                                                    : (s.avddAddr ? s.avddAddr : FTB_AVDD_RPMH_ADDR);
    uint32_t addresses[4], values[4];
    unsigned n = 0;
    if (!on) {
        addresses[0] = base + FTB_VRM_REG_ENABLE;
        values[0] = 0;
        n = 1;
    } else {
        for (const ftb_rpmh_cmd &cmd : ftb_power_on_cmds) {
            if ((cmd.addr & ~0xffu) != rail || n == 4) continue;
            addresses[n] = base + (cmd.addr & 0xffu);
            values[n++] = cmd.data;
        }
    }
    return rpmhSend(s, s.rscLayout, addresses, values, n);
}

bool mapRsc(Session &s) {
    if (!mapRegion(kAppsRscDrv2, 0x10000, s.rsc)) { fail(20, -12); return false; }
    s.rscLayout = qcom_rsc_layout(rd32(s.rsc.va, 0));
    return true;
}

// fts_enable_reg and the wait before the GPIO setup in fts_probe.
bool powerOn(Session &s) {
    mark(s, 20);
    if (!mapRsc(s)) return false;
    s.rpmhRc = railVote(s, FTB_VDD_RPMH_ADDR, true);
    if (!s.rpmhRc) s.rpmhRc = railVote(s, FTB_AVDD_RPMH_ADDR, true);
    if (s.rpmhRc) { fail(21, s.rpmhRc); return false; }
    IOSleep(FTB_POWER_SETTLE_MS);
    return true;
}

// fts_chip_powercycle. On fuxi the touch controller is the only consumer of L12B and L6M that is present
// (fuxi dtbo fixups: goodix-berlin@5d and the secondary panel are the others).
bool powerCycle(Session &s) {
    mark(s, 22);
    ++s.powerCycles;
    if (!mapRsc(s)) return false;
    int off = railVote(s, FTB_VDD_RPMH_ADDR, false);
    off |= railVote(s, FTB_AVDD_RPMH_ADDR, false);
    busReset(&s, 0);
    s.rpmhRc = railVote(s, FTB_VDD_RPMH_ADDR, true);
    IOSleep(FTB_CYCLE_VDD_ON_MS);
    const int avdd = railVote(s, FTB_AVDD_RPMH_ADDR, true);
    if (!s.rpmhRc) s.rpmhRc = avdd;
    IOSleep(FTB_CYCLE_AVDD_ON_MS);
    busReset(&s, 1);
    if (off) printf("[fuxi-touch] power cycle: rail off vote failed %d\n", off);
    if (s.rpmhRc) { fail(21, s.rpmhRc); return false; }
    return true;
}

bool enable(Session &s) {
    mark(s, 2);
    gccVoteOn(s.gccVote.va, FTB_GCC_GPLL0_ENABLE & 0xfffu, 1u);
    for (unsigned i = 0; i < 10000 && !(rd32(s.gccLow.va, FTB_GCC_GPLL0_MODE) & (1u << 31)); ++i) IODelay(10);
    s.vals[6] = rd32(s.gccLow.va, FTB_GCC_GPLL0_MODE);
    gccVoteOn(s.gccVote.va, FTB_GCC_VOTE_ENABLE & 0xfffu, FTB_VOTE_ALL);
    auto running = [](uint32_t cbcr) { return !(cbcr & FTB_CBCR_CLK_OFF) || (cbcr & 2u); };
    bool ok = false;
    for (unsigned i = 0; i < 2000 && !ok; ++i) {
        ok = running(rd32(s.gccHalt.va, FTB_HALT_M_AHB & 0xfffu)) && running(rd32(s.gccHalt.va, FTB_HALT_S_AHB & 0xfffu)) &&
             !(rd32(s.gccHalt.va, FTB_HALT_CORE & 0xfffu) & FTB_CBCR_CLK_OFF) &&
             !(rd32(s.gccHalt.va, FTB_HALT_CORE_2X & 0xfffu) & FTB_CBCR_CLK_OFF) &&
             !(rd32(s.gccS4.va, FTB_HALT_S4 & 0xfffu) & FTB_CBCR_CLK_OFF);
        if (!ok) IODelay(10);
    }
    s.vals[0] = rd32(s.gccVote.va, FTB_GCC_VOTE_ENABLE & 0xfffu);
    s.vals[1] = rd32(s.gccHalt.va, FTB_HALT_M_AHB & 0xfffu);
    s.vals[2] = rd32(s.gccHalt.va, FTB_HALT_S_AHB & 0xfffu);
    s.vals[3] = rd32(s.gccHalt.va, FTB_HALT_CORE & 0xfffu);
    s.vals[4] = rd32(s.gccHalt.va, FTB_HALT_CORE_2X & 0xfffu);
    s.vals[5] = rd32(s.gccS4.va, FTB_HALT_S4 & 0xfffu);
    if (!ok) { fail(2, -110); return false; }
    for (unsigned i = 0; i < 3; ++i) wr32(s.tlmmSpi.va, i * FTB_GPIO_STRIDE, pinCfg(FTB_FUNC_QUP1_SE4, 6, kPullDown));
    wr32(s.tlmmSpi.va, 3 * FTB_GPIO_STRIDE, pinCfg(FTB_FUNC_QUP1_SE4, 6, kPullUp));
    wr32(s.tlmmReset.va, 4, kOutHigh);
    wr32(s.tlmmReset.va, 0, pinCfg(0, 8, kPullUp) | kOutputEnable);
    wr32(s.tlmmIrq.va, 0, pinCfg(0, 8, kPullUp));
    for (unsigned i = 0; i < 4; ++i) s.vals[9 + i] = rd32(s.tlmmSpi.va, i * FTB_GPIO_STRIDE);
    s.vals[13] = rd32(s.tlmmReset.va, 0) | rd32(s.tlmmReset.va, 4) << 16;
    s.vals[14] = rd32(s.tlmmIrq.va, 0) | rd32(s.tlmmIrq.va, 4) << 16;
    mark(s, 3);
    if (!mapRegion(FTB_QUP_WRAPPER_BASE, FTB_QUP_WRAPPER_SIZE, s.wrapper) || !mapRegion(FTB_SE_BASE, FTB_SE_SIZE, s.se)) {
        fail(3, -12);
        return false;
    }
    s.spi.se = (struct geni_io){ reinterpret_cast<void *>(s.se.va), ioRd, ioWr, ioDelayUs };
    s.spi.wrapper = (struct geni_io){ reinterpret_cast<void *>(s.wrapper.va), ioRd, ioWr, ioDelayUs };
    int r = geni_spi_read_info(&s.spi);
    s.vals[17] = s.spi.info.qup_hw_version;
    if (r) { fail(3, r); return false; }
    return true;
}

bool prepareDma(Session &s) {
    mark(s, 41);
    const uint64_t dmaMask = 0xfffffffff0ULL & ~kMmioPageMask;
    if (!s.dmaMem) s.dmaMem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        2 * kDmaBytes, dmaMask);
    if (!s.dmaMem || (!s.dmaPhys && s.dmaMem->prepare() != kIOReturnSuccess)) { fail(41, -12); return false; }
    addr64_t seg_len = 0;
    s.dmaPhys = s.dmaMem->getPhysicalSegment(0, &seg_len);
    uint8_t *virt = static_cast<uint8_t *>(s.dmaMem->getBytesNoCopy());
    if (!virt || !s.dmaPhys || (s.dmaPhys & kMmioPageMask) != 0 || seg_len < 2 * kDmaBytes) { fail(42, -14); return false; }
    memset(virt, 0, 2 * kDmaBytes);
    cacheRange(virt, 2 * kDmaBytes, 1);
    if (!mapRegion(FTB_APPS_SMMU_BASE, FTB_APPS_SMMU_SIZE, s.smmu)) { fail(43, -12); return false; }
    // The stream-match groups are shared by every DMA master: picking a free one and filling it is one critical section.
    AppsSmmuLock smmuOwner;
    if (!smmuOwner.ready()) { s.smmuErr = 3; fail(43, -16); return false; }
    struct smmu_io io = { reinterpret_cast<void *>(s.smmu.va), smmuRd, smmuWr };
    struct smmu_plan plan = smmu_plan_bypass(&io, FTB_QUP_SMMU_SID, s.dmaPhys, 2 * kDmaBytes);
    s.smmuSlot = static_cast<int>(plan.slot);
    s.smmuBank = static_cast<int>(plan.bank);
    if (plan.error) { s.smmuErr = 1; fail(43, -101); return false; }
    if (smmu_configure_bypass(&io, &plan, FTB_QUP_SMMU_SID)) { s.smmuErr = 2; fail(44, -102); return false; }
    // After the first time the stream must still be mapped; a new group means that something else took the old one.
    if (s.spi.use_dma && !plan.reuse) {
        ++s.smmuRemaps;
        printf("[fuxi-touch] SMMU stream 0x%x had lost its group, now group %u\n", FTB_QUP_SMMU_SID, plan.slot);
    }
    s.smmuErr = 0;
    s.spi.use_dma = 1;
    s.spi.dma.ctx = nullptr;
    s.spi.dma.clean = dmaClean;
    s.spi.dma.clean_inval = dmaCleanInval;
    s.spi.dma.inval = dmaInval;
    s.spi.dma.tx_virt = virt;
    s.spi.dma.rx_virt = virt + kDmaBytes;
    s.spi.dma.tx_phys = s.dmaPhys;
    s.spi.dma.rx_phys = s.dmaPhys + kDmaBytes;
    s.spi.dma.size = kDmaBytes;
    return true;
}

bool openBus(Session &s, unsigned hz) {
    mark(s, 4);
    s.spi.poll_limit = FTB_SPI_TIMEOUT_POLLS;
    s.spi.poll_only = 2;
    if (s.spi.info.fifo_disabled && !prepareDma(s)) return false;
    int r = geni_spi_init(&s.spi);
    if (r) { fail(4, r); return false; }
    struct ftb_clock_choice choice = {};
    if (ftb_choose_clock(s.levelHz, FTB_DFS_LEVELS, s.spi.oversampling, hz, &choice)) { fail(5, -22); return false; }
    s.level = choice.level;
    s.div = choice.div;
    s.actualHz = choice.actual_hz;
    r = geni_spi_set_clock(&s.spi, hz, static_cast<unsigned>(choice.sclk_hz), choice.level);
    if (r) { fail(5, r); return false; }
    r = geni_spi_setup(&s.spi, FTB_SPI_MODE, 0);
    if (r) { fail(5, r); return false; }
    return true;
}
}  // namespace

extern "C" void native_touch_set_sink(void (*sink)(void *), void *context) {
    gTouchSinkContext = context;
    __atomic_store_n(&gTouchSink, sink, __ATOMIC_RELEASE);
}

static volatile uint32_t gTouchIrqEvents;
static uint32_t gDisplayOn;   // set when the display comes on after being off, taken by the touch thread
static volatile uint32_t *gTouchPin;
static void touchIrq(void *) {
    if (!(gTouchPin[0xc / 4] & 1)) {
        native_touch_irq_stats[2] = native_touch_irq_stats[2] + 1;
        statusNumber(kStOtherIrqs, native_touch_irq_stats[2]);
        return;
    }
    gTouchPin[0xc / 4] = 0;
    native_touch_irq_stats[1] = native_touch_irq_stats[1] + 1;
    statusNumber(kStIrqs, native_touch_irq_stats[1]);
    __atomic_fetch_add(&gTouchIrqEvents, 1, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gTouchIrqEvents);
}
static bool armTouchIrq(Session &s) {
    gTouchPin = reinterpret_cast<volatile uint32_t *>(s.tlmmIrq.va);
    uint32_t cfg = gTouchPin[0x8 / 4];
    cfg &= ~((7u << 5) | (3u << 2) | (1u << 1) | 1u);
    cfg |= (3u << 5) | (2u << 2) | (1u << 1) | (1u << 4);
    gTouchPin[0x8 / 4] = cfg;
    gTouchPin[0xc / 4] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    const IOReturn rc = armcpu_spi_share(32 + FTB_TLMM_SUMMARY_GIC_SPI, touchIrq, nullptr);
    native_touch_irq_stats[3] = static_cast<uint32_t>(rc);
    if (rc) { native_touch_irq_stats[0] = 2; return false; }
    gTouchPin[0x8 / 4] = cfg | 1u;
    native_touch_irq_stats[0] = 1;
    return true;
}
static bool lineLow(const Session &s) { return (rd32(s.tlmmIrq.va, 4) & 1) == 0; }

static void report(const Session &s) {
    rows(s);
    printf("[fuxi-touch] stage %u/%u | %s | %s | %s | %s\n",
           native_touch_stage_done, native_touch_stage_req,
           native_touch_rows[0], native_touch_rows[1], native_touch_rows[2], native_touch_rows[3]);
}

static int recoverChip(Session &s, int level);

// False: the queue could not be read or the chip did not come back from a recovery.
static bool drain(Session &s) {
    for (unsigned round = 0; round < 8; ++round) {
        unsigned count = 0;
        loopStep(2);
        if (fts_read_events(&s.chip, s.events, &count)) { ++s.readErrors; fail(11, FTS_ERR_BUS); return false; }
        ++s.reads;
        if (!count) { ++s.emptyReads; return true; }
        s.drained += count;
        native_touch_valid = native_touch_valid + 1;
        loopStep(3);
        const uint32_t prevContacts = native_touch_contacts;
        if (fts_touch_apply_events(&s.core, s.events, count)) {
            fts_point pts[FTS_SLOTS];
            const unsigned n = fts_touch_contacts(&s.core, pts, FTS_SLOTS);
            native_touch_contacts = n;
            if (n) { native_touch_last_x = pts[0].x; native_touch_last_y = pts[0].y; }
            native_touch_frames = native_touch_frames + 1;
            s.ditherPhase = 0;
            // Tap-to-Wake operates in native fuxi FTM5 coordinates [0, 10800) x [0, 24000).
            int ttwX = 0, ttwY = 0;
            if (n) {
                ttwX = pts[0].x;
                ttwY = pts[0].y;
                if (ttwX < 0) ttwX = 0;
                if (ttwX >= FUXI_TTW_X_MAX) ttwX = FUXI_TTW_X_MAX - 1;
                if (ttwY < 0) ttwY = 0;
                if (ttwY >= FUXI_TTW_Y_MAX) ttwY = FUXI_TTW_Y_MAX - 1;
            }
            const TtwLockState ttwState = ttwLock();
            const fuxi_ttw_action_t ttwAct = fuxi_ttw_on_touch_xy(&gTtw, prevContacts, n, ttwX, ttwY, ttwNowNs());
            const uint32_t wakeCount = gTtw.wake_pulses;
            ttwUnlock(ttwState);
            if (ttwAct == FUXI_TTW_PASS_THROUGH) {
                publish(s, n, pts, false);
            } else if (ttwAct == FUXI_TTW_WAKE) {
                printf("[fuxi-touch] tap-to-wake #%u at raw=(%d,%d)\n",
                       wakeCount, native_touch_last_x, native_touch_last_y);
                fuxi_cpufreq_wake();
                fuxi_gpu_dcvs_wake();
                fuxi_hid_send_wake_pulse();
            }
            if ((n != prevContacts) && (s.loggedEvents < 16 || (n >= 2 && s.loggedEvents < 32))) {
                ++s.loggedEvents;
                printf("[fuxi-touch] contact n=%u id0=%d raw=(%d,%d) px=(%d,%d) hid=%u ka=%u irq=%u multi=%u/%u/%u edge=%u/%u/%u\n",
                       n, n ? (pts[0].id + 1) : 0, native_touch_last_x, native_touch_last_y,
                       ftb_to_pixel_x(native_touch_last_x), ftb_to_pixel_y(native_touch_last_y),
                       native_touch_hid_reports, s.keepalives, native_touch_irq_stats[1],
                       native_touch_hid_multi[0], native_touch_hid_multi[1], native_touch_hid_multi[2],
                       native_touch_edge_install[0], native_touch_edge_stats[1], native_touch_edge_stats[2]);
            }
        }
        if (const int level = s.core.reset_needed) {
            ++s.rearms;
            s.core.reset_needed = FTS_RECOVER_NONE;
            if (recoverChip(s, level)) return false;
        }
        if (!lineLow(s)) return true;
    }
    return true;
}

// The handlers of ready, watchdog and ESD events (fts.c fts_controller_ready_event_handler, fts_error_event_handler).
static int recoverChip(Session &s, int level) {
    printf("[fuxi-touch] chip event: recovery %d, last error %02x\n", level, s.core.last_error[0]);
    releaseAll(s);
    if (level >= FTS_RECOVER_POWER && s.powerOwned && !powerCycle(s)) return -1;
    if (level >= FTS_RECOVER_RESET && (s.resetRc = fts_reset(&s.chip))) { fail(7, s.resetRc); return s.resetRc; }
    if ((s.senseRc = fts_resume_sensing(&s.chip))) fail(9, s.senseRc);
    return s.senseRc;
}

// fts_resume_work: reset, lift every contact, scan mode, 12 ms.
static bool resumeChip(Session &s) {
    ++s.resumes;
    mark(s, 12);
    s.resetRc = fts_reset(&s.chip);
    releaseAll(s);
    s.core.reset_needed = FTS_RECOVER_NONE;
    if (s.resetRc) { fail(7, s.resetRc); return false; }
    if ((s.senseRc = fts_resume_sensing(&s.chip))) { fail(9, s.senseRc); return false; }
    IOSleep(FTS_RESUME_SETTLE_MS);
    mark(s, 10);
    return true;
}

static bool chipUp(Session &s) {
    mark(s, 7);
    s.crcStatus = -1;
    s.resetRc = fts_reset(&s.chip);
    s.infoRc = s.resetRc ? 99 : fts_read_sys_info(&s.chip);
    s.idRc = fts_read_chip_id(&s.chip);
    rows(s);
    if (s.resetRc) {
        uint8_t crc = 0;
        if (!s.idRc && !fts_read_crc(&s.chip, &crc)) s.crcStatus = crc;
        fail(7, s.resetRc);
        return false;
    }
    if (s.idRc) { fail(8, s.idRc); return false; }
    native_touch_stage_done = 3;
    if (native_touch_stage_req < 4) return true;
    mark(s, 9);
    s.senseRc = fts_start_sensing(&s.chip);
    if (s.senseRc) { fail(9, s.senseRc); return false; }
    native_touch_stage_done = 4;
    mark(s, 10);
    return true;
}

// The whole path from the rails to sensing. A failed try is followed by a power cycle and another try, RETRY_INIT_BOOT times
// (fts_chip_initialization). Clock votes, pins, the SMMU group and the engine are set up again on every try.
static bool bringUp(Session &s, unsigned hz, bool cycleFirst) {
    ++s.bringUps;
    releaseAll(s);
    s.core.reset_needed = FTS_RECOVER_NONE;
    for (unsigned attempt = 0; attempt <= FTS_INIT_RETRIES; ++attempt) {
        native_touch_error = 0;
        native_touch_stage_done = 1;
        s.lastRc = 0;
        statusText("State", attempt || cycleFirst ? "retrying" : "starting");
        bool ok = !s.powerOwned || (attempt || cycleFirst ? powerCycle(s) : powerOn(s));
        ok = ok && enable(s);
        if (ok) native_touch_stage_done = 2;
        if (native_touch_stage_req >= 3) ok = ok && openBus(s, hz) && chipUp(s);
        report(s);
        statusTry(s, ok);
        if (ok) { statusText("State", "ready"); return true; }
    }
    statusText("State", "down");
    return false;
}

static void touchThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-touch");
    Session *s = static_cast<Session *>(IOMallocType(Session));
    if (!s) { fail(0, -12); return; }
    bzero(static_cast<void *>(s), sizeof *s);
    s->idRc = s->resetRc = s->senseRc = s->infoRc = 99;
    s->crcStatus = -1;
    unsigned stage = native_touch_stage_req, hz = FTB_SPI_HZ, power = 1, tcs = 2, mapFlags = 0, ttwEnabled = 1;
    PE_parse_boot_argn("tap-to-wake", &ttwEnabled, sizeof ttwEnabled);
    const TtwLockState ttwState = ttwLock();
    fuxi_ttw_init(&gTtw, ttwEnabled != 0 ? 1u : 0u);
    ttwUnlock(ttwState);
    PE_parse_boot_argn("fuxi-touch-hz", &hz, sizeof hz);
    if (hz < 100000 || hz > FTB_SPI_HZ) hz = FTB_SPI_HZ;
    PE_parse_boot_argn("fuxi-touch-power", &power, sizeof power);
    s->powerOwned = power != 0;
    PE_parse_boot_argn("fuxi-touch-tcs", &tcs, sizeof tcs);
    s->tcs = tcs < kActiveTcs ? tcs : 2;
    PE_parse_boot_argn("fuxi-touch-map", &mapFlags, sizeof mapFlags);
    s->map = (struct fts_map){ FTB_X_MAX, FTB_Y_MAX, kHidXMax, kHidYMax, mapFlags & 7u };
    fts_touch_init(&s->core, 1, FTB_X_MAX, FTB_Y_MAX);
    s->tx = static_cast<uint8_t *>(IOMalloc(FTS_XFER_MAX));
    s->rx = static_cast<uint8_t *>(IOMalloc(FTS_XFER_MAX));
    s->events = static_cast<uint8_t *>(IOMalloc(FTS_FIFO_DEPTH * FTS_EVENT_SIZE));
    if (!s->tx || !s->rx || !s->events) { fail(6, -12); report(*s); return; }
    s->bus = (struct fts_bus){ s, busXfer, busDelay, busReset };
    s->chip.bus = &s->bus;
    s->chip.tx = s->tx;
    s->chip.rx = s->rx;
    statusStart();
    if (!snapshot(*s)) { report(*s); statusText("State", "down"); return; }
    native_touch_stage_done = 1;
    if (stage < 2) { report(*s); return; }
    bool up = bringUp(*s, hz, false);
    if (stage < 4) return;
    unsigned pollOnly = 0;
    PE_parse_boot_argn("fuxi-touch-poll", &pollOnly, sizeof pollOnly);
    const bool irqArmed = s->irqArmed = !pollOnly && armTouchIrq(*s);
    printf("[fuxi-touch] %s: irqArmed=%u dma=%d fifo_dis=%d smmu=%d/%d fw=%04x cfg=%04x\n", up ? "ready" : "down",
           irqArmed ? 1u : 0u, s->spi.use_dma, s->spi.info.fifo_disabled, s->smmuSlot, s->smmuBank,
           s->chip.fw_version, s->chip.config_version);
    nanoseconds_to_absolutetime(15000000ull, &s->keepaliveIntervalAbs);
    uint32_t seen = gTouchIrqEvents;
    unsigned tick = 0;
    for (;;) {
        loopStep(1);
        if (__atomic_exchange_n(&gDisplayOn, 0u, __ATOMIC_ACQ_REL)) {
            const bool resumed = up && resumeChip(*s);
            if (up && !resumed) statusTry(*s, false);
            up = resumed || bringUp(*s, hz, true);
            continue;
        }
        if (!up) {
            // Every try failed: the next one comes with the next display-on.
            assert_wait((event_t)&gTouchIrqEvents, THREAD_UNINT);
            if (__atomic_load_n(&gDisplayOn, __ATOMIC_ACQUIRE)) clear_wait(current_thread(), THREAD_AWAKENED);
            else thread_block(THREAD_CONTINUE_NULL);
            continue;
        }
        if (irqArmed) {
            const uint32_t waitMs = native_touch_contacts ? 16u : s->busIdle ? 500u : kBusSuspendMs;
            assert_wait_timeout((event_t)&gTouchIrqEvents, THREAD_UNINT, waitMs, kMillisecondScale);
            if (gTouchIrqEvents != seen || lineLow(*s) || __atomic_load_n(&gDisplayOn, __ATOMIC_ACQUIRE))
                clear_wait(current_thread(), THREAD_AWAKENED);
            else if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) ++s->idleWakes;
            seen = gTouchIrqEvents;
            if (!lineLow(*s)) {
                maybeKeepalive(*s);
                busSuspendIfIdle(*s);
                if ((++tick & 63) == 0) { rows(*s); statusSync(*s); }
                continue;
            }
        } else {
            IOSleep(pollOnly ? 8 : 10);
        }
        if (!drain(*s)) {
            report(*s);
            statusTry(*s, false);
            up = bringUp(*s, hz, true);
            continue;
        }
        maybeKeepalive(*s);
        statusSync(*s);
        if ((++tick & 15) == 0) rows(*s);
    }
}

extern "C" void fuxi_touch_display_power(bool on) {
    const TtwLockState ttwState = ttwLock();
    const bool wasOff = gTtw.asleep != 0u;
    fuxi_ttw_on_display_power(&gTtw, on ? 1u : 0u, ttwNowNs(), native_touch_contacts);
    statusNumber(kStDisplayOff, gTtw.asleep);
    ttwUnlock(ttwState);
    if (on && wasOff) {
        __atomic_store_n(&gDisplayOn, 1u, __ATOMIC_RELEASE);
        thread_wakeup((event_t)&gTouchIrqEvents);
    }
}

extern "C" int fuxi_touch_sleep_should_wake(void) {
    volatile uint32_t *pin = gTouchPin;
    if (!pin) return 0;
    if ((pin[0xc / 4] & 1u) != 0u || (pin[0x4 / 4] & 1u) == 0u) return 1;
    return 0;
}

extern "C" void native_touch_probe(void) {
    unsigned stage = 4;
    (void)PE_parse_boot_argn("fuxi-touch", &stage, sizeof stage);
    if (stage < 1 || native_touch_stage_req) return;
    if (stage > 4) stage = 4;
    (void)ttwEnsureLock();
    native_touch_stage_req = stage;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else native_touch_error = -12;
}
