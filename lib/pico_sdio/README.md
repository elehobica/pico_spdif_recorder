# pico_sdio (PoC)

SD card driver in 4-bit SD bus mode with PIO and DMA, for RP2040 / RP2350.
Proof of concept to replace SPI access of microSD. The recorder firmware uses it through `lib/pico_fatfs_customized/diskio_dispatch.c`.

- one card, 4-bit bus only, High Speed (up to 50 MHz SD clock) if the card supports it, otherwise Default Speed (up to 25 MHz). The clock divider is the smallest multiple of 0.5 not exceeding the max clock: Default Speed 2.5 = 25 MHz at 125 MHz, 3 = 25 MHz at 150 MHz; High Speed 1.5 = 41.7 MHz at 125 MHz, 1.5 = 50 MHz at 150 MHz. With x.5 the period of SD clock is constant and only the duty is uneven (about 40:60, 1.5: 1 and 2 sys clocks, i.e. 8 / 16 ns at 125 MHz)
- High Speed: `sdio_init()` switches the card by CMD6 (mode 1, function group 1 = 1) at the init clock if CCC of CSD has class 10 (switch) and `SDIO_HIGH_SPEED` is 1 (default), and checks the function selected in the status data (64 bytes on DAT). It stays at Default Speed if not supported or failed. `sdio_set_high_speed_enabled()` changes it at run time, `sdio_is_high_speed()` returns the result. `sdio_disk_initialize()` initializes again at Default Speed if no rx timing passes the calibration at High Speed. The calibration checks only reads and commands, not writes
- SDSC (Ver 1.x / 2.0) and SDHC / SDXC
- multiple block read and write; async write so that the CPU can do other work during transfer
- CRC check of command responses, read data (CRC16 of each DAT line) and write CRC status

## Pins

| SD pin | Default GPIO | Macro |
|---|---|---|
| CLK | GP2 | `SDIO_CLK_PIN` |
| CMD | GP3 | `SDIO_CMD_PIN` |
| DAT0 - DAT3 | GP8 - GP11 (consecutive) | `SDIO_DAT0_PIN` |

`SDIO_PIO` (default `pio1`) selects the PIO block. The driver claims 3 state machines and 30 instruction slots of it, and 5 DMA channels by `dma_claim_unused_channel()`. Channels that another library uses without claiming them all the time must be excluded by `SDIO_DMA_CH_EXCLUDE_MASK` (bit n: channel n): e.g. pico_spdif_rx claims its fixed channels only while running and panics if one of them was claimed by this driver in between (the recorder sets 0x0c for channels 2 and 3).

### Wiring for both SPI and SDIO firmware

CLK and CMD are shared with SPI SCK (GP2) and MOSI (GP3). DAT0 and DAT3 are also wired to SPI MISO (GP4) and CS (GP5) through series resistors of 220 to 330 Ohm, placed near the branch point. They limit the current if both GPIOs drive opposite levels by a firmware bug, and isolate the capacitance of the branch GPIOs from the SDIO lines.

- CMD and DAT0-3 need pull-ups (10 - 100 kOhm by the SD specification). The driver enables the internal pull-ups of RP2040 / RP2350 (about 50 - 80 kOhm), which worked at 25 MHz on a hand-wired board; external ones are optional. The pins are assigned to PIO at every `sdio_init()`, so the application may use them for SPI in between. DAT3 must be high at CMD0, otherwise the card enters SPI mode. The driver disconnects the internal pull-up of the card on DAT3 (ACMD42)
- SDIO firmware must keep GP4 / GP5 disconnected (`GPIO_FUNC_NULL`, no pulls), as the test program does at boot
- Once the card has been accessed in SPI mode (e.g. by the SPI firmware), it stays in SPI mode until power off and doesn't respond in SD bus mode (`sdio_init` fails with TIMEOUT). Turn the power off and on (including the card) after switching from SPI firmware to SDIO firmware; reset or BOOTSEL alone doesn't power cycle the card

## API

See `sdio_card.h`. Data buffers must be 4-byte aligned.

```c
sdio_init();                                   // identify card, 4-bit bus, raise clock
sdio_read_blocks(buf, lba, count);             // blocking
sdio_write_blocks(buf, lba, count);            // blocking
sdio_write_blocks_start(buf, lba, count);      // async, count <= SDIO_MAX_BLOCKS (64)
while (sdio_write_blocks_poll() == SDIO_BUSY) { /* other work */ }
```

FatFs disk I/O layer: `sdio_diskio.c` (CMake target `pico_sdio_diskio`, drive 0 only) implements `sdio_disk_initialize()`, `sdio_disk_read()`, `sdio_disk_write()` (blocking), `sdio_disk_status()` and `sdio_disk_ioctl()` on this driver, so that the application can dispatch `disk_*()` to them (the recorder switches between SPI and SDIO by `lib/pico_fatfs_customized/diskio_dispatch.c`). Define `SDIO_DISKIO_AS_DEFAULT` to define `disk_*()` calling them directly (as the test program does). The application provides FatFs sources and include paths (`ff.h`, `diskio.h`, `ffconf.h`). `sdio_disk_initialize()` initializes the card and calibrates rx timing (see below), or keeps the current clock and rx timing if the card is already initialized and calibrated; if the calibration fails, it returns `STA_NOINIT` (the recorder then falls back to SPI). `sdio_disk_read()` / `sdio_disk_write()` retry a failed command `SDIO_DISKIO_RETRY` (2) times. Buffers not aligned to 4 bytes (FatFs passes the user buffer directly for whole sectors, e.g. at a file position of 6 bytes per frame of 24-bit stereo) are copied through a staging buffer of `SDIO_DISKIO_STAGE_BLOCKS` (8) blocks, written / read by multiple block commands of up to 8 blocks. The staging buffer is also the work area of the rx timing calibration at initialization, so its size limits the blocks per read of the calibration. The recorder sets it to 1 block to save RAM (4 KB by default), as it never passes unaligned buffers.

`sdio_write_blocks_start()` calculates CRC16 of all blocks on the CPU (in RAM, see Design), sends CMD24 / CMD25 and starts DMA. Transfer, CRC status and busy wait between blocks run on PIO + DMA without the CPU. `sdio_write_blocks_poll()` sends CMD12 after multiple blocks and returns `SDIO_OK` when the card is no longer busy.

## Design

- `sdio_clk` toggles CLK and IRQ flag 7 every PIO cycle, so one SD clock is 2 PIO cycles. `sdio_cmd_dat` (CMD and DAT state machines) syncs to the flag by `wait 0 irq 7` and then runs 2 instruction loops per bit, in lockstep with the clock. All state machines use the same clock divider
- `sdio_cmd_dat` is driven by 16-bit tokens: `jmp <state>`, or `jmp inline` followed by any instruction (`out exec`). Loop counters are loaded by inline `out x, 16` / `out y, 16`
- Commands are written to the CMD state machine by DMA. The token stream must not run dry in the middle of a command: a stalled `out` stretches a bit while the clock keeps running, and the card ignores the command by CRC error. With the CPU writing the FIFO (interrupts disabled), about 1 in 30000 commands failed with COM_CRC_ERROR on hardware, probably by stalls of flash (XIP) access
- Write: TX DMA follows a chain of control blocks for each block (tokens + start bit, 512 bytes data, CRC16, tokens after block). The DAT state machine sends the block and the end bit, releases the lines and receives the CRC status token on DAT0 without a gap, then waits 16 clocks and waits for the end of busy (DAT0 high). RX DMA collects CRC status of each block and an end marker after the last busy
- Read: TX DMA repeats a 2-word token for each block, RX DMA follows a chain of control blocks (data, CRC). CRC16 is checked on the CPU after the transfer
- CRC16 of the 4 DAT lines is calculated at once as CRC64 of the whole bit stream by x^64 + x^48 + x^20 + 1 (the line polynomial with x replaced by x^4), whose remainder is the 4 CRC16 already interleaved in bus order. The sparse polynomial needs only a few shifts and XORs per 32-bit word without tables. The first version with table lookups for each line took about 100 us per block on RP2040 (CPU time before each write, `start (CPU blocked)` of the test) and about 16 us with CRC64 (`start (CPU blocked)` of 64 blocks: 5.9 ms -> 1.0 ms)
- Sampling phase of CMD / DAT input can be adjusted at run time by `sdio_set_rx_timing(delay, bypass)`. `delay` patches the delay field of `wait 0 irq 7` before the receive loops (0 or 1, one step is half an SD clock; 2 or more would shift sampling by a whole bit), `bypass` bypasses the input synchronizers (2 sys clocks of delay). During init (400 kHz) delay 0 is used, after that `SDIO_RX_DELAY_DEFAULT` (1). Rough estimate for div 3 at 125 MHz (tick 24 ns): data is sampled about 8 ns after the falling edge with (delay 0, sync), 32 ns with (1, sync), 24 ns with (0, bypass); card output delay is up to 14 ns at Default Speed. On hardware (Samsung 256 GB), at div 3 (20.8 MHz) all settings but (1, bypass) worked, and at div 2.5 (25 MHz) all settings worked and (1, bypass) failed once in 20. Index `delay * 2 + bypass` (0-3) is in order of sampling time. `sdio_calibrate_rx_timing(work, blocks)` selects the setting at the current clock (the margin may differ by board and card): it reads LBA 0 and the first partition found in the MBR (boot sector and following blocks, for more varied data than the partition table) 4 times by multiple block read of up to `blocks` with each setting, a setting passes if all reads have no error (CRC of data, CRC of responses, timeout), and the center of the longest run of passing settings is selected (of two centers, the one nearer to the default). Error counters are not changed by it. If no setting passes, it returns `SDIO_ERR_CRC` and keeps `SDIO_RX_DELAY_DEFAULT` / `SDIO_RX_BYPASS_DEFAULT`. `sdio_get_rx_calib_pass()` returns the passed settings as bits. `sdio_init()` does not calibrate (it has no buffer); `sdio_disk_initialize()` calls it with its staging buffer, the test program calls it by `i`, `c` and `a`. Limitations: only 4 steps; the test data is whatever the card has in those blocks (an area of all 0 or all 1 has few transitions)

## Test program (`test/`)

Build with `./build_docker.sh sdio_test` in the repository root (outputs `build_sdio_test/pico_sdio_test.uf2` for Pico, `build2_sdio_test/pico_sdio_test.uf2` for Pico 2). Connect by USB serial and type commands (`h` for help):

| Key | Function |
|---|---|
| `i` | init card, show CID / CSD, clock |
| `H` | toggle High Speed at next `i` (default on) |
| `d` | dump end of LBA 0 (partition table) |
| `s` | scan rx timing (delay 0-1, bypass off / on) by reading 8 blocks + CMD13, 20 times each |
| `a` | calibrate rx timing (`sdio_calibrate_rx_timing()`, also done by `i` and `c`) |
| `0`-`1`, `b` | set rx delay, toggle input sync bypass |
| `c` | next clock divider (1.5, 2, 2.5, 3, 4, 6, 10; 1.5 and 2 exceed 25 MHz at 125 MHz and are for High Speed only) |
| `k` | next chunk size (blocks per command: 1 / 8 / 16 / 32 / 64; 1 uses CMD24 as FatFs does for 512 bytes access) |
| `m` | next write size (16 / 64 / 256 / 1024 MB) |
| `r` | read benchmark (16 MB from LBA 0, non-destructive) |
| `w` | write benchmark and verify, **destroys data** in the middle of the card (asks `y`) |
| `f` | FatFs benchmark, same procedure and output as pico_fatfs (see below); needs an exFAT / FAT formatted card |
| `e` | error counters and card status (CMD13) |
| `p` | levels, functions and pulls of GP2-5, GP8-11 (also before init) |

The write benchmark uses two buffers and prepares the next data while the current write is running. It shows time of `sdio_write_blocks_start()` (CPU blocked, mostly CRC calculation), latency of each command until the card is not busy, its histogram and the LBA of the worst latency. On a write error, it shows the last command, the words received from the DAT state machine (CRC status tokens, see `sdio_get_write_error_info()`) and the card status.

The FatFs benchmark (`test/fatfs_bench.cpp`) follows the benchmark of [pico_fatfs](https://github.com/elehobica/pico_fatfs) (`tests/common/benchmark.cpp`) for comparison with SPI: FatFs and `ffconf.h` of the pico_fatfs submodule, file `bench.dat` of 5 MB pre-allocated by `f_expand()`, written and read by 512 bytes (single block commands), 2 passes each, speed in KB/s (1 KB = 1000 bytes) including `f_sync()`, and max / min / avg latency of each `f_write()` / `f_read()` (the first one excluded from max / min). It can save the log as `benchmark_pico_SDIO.log` (`benchmark_pico2_SDIO.log` for Pico 2). Differences: USB serial instead of UART, `disk_write()` returns after the end of busy (SPI version waits for busy at the next command), and no LED. Run it before `w`, which overwrites the middle of the card and may break the file system.

Host test of the CRC functions (in `lib/pico_sdio/test`, `-I..` points to `lib/pico_sdio`): `gcc -O2 -Wall -I.. crc_host_test.c -o crc_host_test && ./crc_host_test`. It compares CRC16 of random data with a bit serial reference.

## Status and open points

- Built for Pico and Pico 2. Tested on Pico (sys clock 125 MHz, SD clock 20.8 MHz, rx delay 1 without bypass) with Samsung PRO Plus 256 GB (exFAT), all with no error:

  | Test | Result | SPI (pico_fatfs, Pico, 31.25 MHz) |
  |---|---|---|
  | `r` read 16 MB by 64 blocks | 7037 KB/s | - |
  | `w` write 64 MB by 64 blocks | 5684 KB/s, latency max 40 ms | - |
  | `w` write 1024 MB by 64 blocks (3 times after power on) | 6153 KB/s, latency avg 5.2 ms, max 40.2 ms (10 of 32768 commands in 20 - 50 ms) | - |
  | `f` FatFs write by 512 bytes | 395 KB/s, latency min 1244 us | 405 KB/s, min 1227 us |
  | `f` FatFs read by 512 bytes | 2902 KB/s, latency min 167 us | 1617 KB/s, min 289 us |

  Write by 512 bytes is limited by programming time of the card (about 1.2 ms for each single block write) in both interfaces
- Rx timing calibration tested on Pico with the card above: at 25 MHz rx timing 0 - 2 passed (once 0 - 3), at 10.4 MHz and lower only 0 - 1 passed (cause unknown)
- Tested in the recorder firmware on Pico with the card above (no external pull-ups): recording at 24 bits 96 KHz and 192 KHz with splits without error (SD card writing bandwidth avg about 3.6 MB/s, worst 1480 KB/s at 96 KHz; avg about 4.6 MB/s, worst 2364 KB/s at 192 KHz; with High Speed at 41.7 MHz, rx timing 0 - 2 passed, avg about 5.1 MB/s, worst 2413 KB/s at 192 KHz), and the interface selection of `PICO_FATFS_IF_AUTO`: SDIO on the board for both, mount error without card, fall back to SPI with the card left in SPI mode by the previous firmware and with DAT1 disconnected (SDIO fails), SPI without detection of the wiring (GP8 and GP11 disconnected) and SDIO without GP4 / GP5 wiring
- Not tested yet: Pico 2, Pico W, other cards, High Speed mode with the test program (`r` / `w` / `f`)
- No retry in the driver (`sdio_diskio.c` retries). On error of read / write (including an error of the read / write command response), DMA is aborted, the DAT state machine is reset, the card state is checked by CMD13, CMD12 is sent if the card is in data / rcv state (or the state is unknown) and the end of busy is waited. Without CMD12 the card would stay in data state and ignore following read / write commands. CMD13 also clears the error bits of card status reported for the failed command (e.g. COM_CRC_ERROR, ILLEGAL_COMMAND); otherwise the next command would fail with them. The test program shows the details by `sdio_get_recover_info()`. `sdio_init()` (CMD0) also recovers the card from any state
- Not done yet: async write in the recorder firmware, coexistence with cyw43 (Pico W) in the same PIO

## References

- SD Physical Layer Simplified Specification (SD Association)
- RP2040 / RP2350 datasheets
- pico-extras `src/rp2_common/pico_sd_card` and `test/sd_test` (BSD-3-Clause, Raspberry Pi), commit 52fd7a7

## License

BSD-2-Clause. `sdio.pio` and the structure of `sdio_card.c` are based on pico_sd_card of pico-extras (Copyright (c) 2020 Raspberry Pi (Trading) Ltd., BSD-3-Clause).
