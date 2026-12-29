# FuxiFtsTouch

Pure-kernel ST FingerTip FTM5 SPI touch driver for Xiaomi 13 (`fuxi`, SM8550 QUP1 SE4 `0x00a90000`, 12 MHz SPI, IRQ GPIO 25 / GIC SPI 208, RST GPIO 24, `L6M` 3.2V / `L12B` 1.8V).
Includes the FTM5 protocol core, contact tracker, 16 KiB page-safe MMIO/DMA probe, and native `10800x24000` Tap-to-Wake state machine.
Run host unit tests with `clang -Wall -Wextra -Werror -fsanitize=address,undefined`.

## Status

`ioreg FuxiFtsTouch` in the phone's debug shell prints the driver's read-only state.

| Property | Meaning |
| --- | --- |
| `State` | `starting`, `retrying`, `ready`, `down` (every try failed; the next one comes when the display turns on) |
| `InitStage` | 1 registers read, 2 rails and clocks, 3 chip reset and identified, 4 sensing |
| `InitStep` | 1 snapshot, 20 and 21 rails, 22 power cycle, 2 clocks, 3 engine, 4 and 5 SPI setup, 41 to 44 DMA and SMMU, 7 reset, 8 chip id, 9 scan mode, 10 running, 11 FIFO read, 12 display-on reset |
| `LastError`, `LastErrorStep`, `LastFailure` | the most recent failure: code, step and the clock, SMMU and SPI registers before the next try; codes: -5 bus, -19 no chip, -110 timeout |
| `Chip` | chip id, firmware and configuration versions; `crc` 0 good, 1 to 3 firmware image damaged, -1 not read |
| `Interrupts`, `FifoReads`, `FifoEvents`, `TouchDowns`, `HidReports` | a touch raises them in this order; the first one that stays still is where it is lost |
| `LoopStep` | 1 waiting, 2 reading the FIFO, 3 delivering to HID |
| `DisplayOff`, `SuppressedReports` | 1: touches only wake the display; reports held back for that reason |
| `BringUps`, `PowerCycles`, `ReadErrors`, `TransferRetries`, `ChipRecoveries`, `SmmuGroupLost` | recoveries; 1 bring-up and 0 for the rest is a clean boot |
