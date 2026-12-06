/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// SD card driver in 4-bit SD bus mode by PIO + DMA (PoC)
//  - one card, 4-bit bus only, High Speed (up to 50 MHz) if the card supports it, otherwise Default Speed (up to 25 MHz)
//  - SDSC (v1 / v2) and SDHC / SDXC
//  - data buffers must be 4-byte aligned
//  - not reentrant: call from one core at a time

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SDIO_PIO
#define SDIO_PIO pio1
#endif

#ifndef SDIO_CLK_PIN
#define SDIO_CLK_PIN 2
#endif

#ifndef SDIO_CMD_PIN
#define SDIO_CMD_PIN 3
#endif

// DAT0 to DAT3 use 4 consecutive pins from SDIO_DAT0_PIN
#ifndef SDIO_DAT0_PIN
#define SDIO_DAT0_PIN 8
#endif

// DMA channels not to be claimed (bit n: channel n), for channels another library uses without
// claiming them all the time (e.g. pico_spdif_rx claims its fixed channels only while running)
#ifndef SDIO_DMA_CH_EXCLUDE_MASK
#define SDIO_DMA_CH_EXCLUDE_MASK 0u
#endif

// maximum number of blocks in one read command / one async write
#ifndef SDIO_MAX_BLOCKS
#define SDIO_MAX_BLOCKS 64
#endif

#define SDIO_BLOCK_SIZE 512

typedef enum {
    SDIO_BUSY = 1,              // async write in progress (sdio_write_blocks_poll)
    SDIO_OK = 0,
    SDIO_ERR_TIMEOUT = -1,      // no response, or transfer / busy not finished in time
    SDIO_ERR_CRC = -2,          // CRC error of response or read data
    SDIO_ERR_RESPONSE = -3,     // unexpected response or error bits in card status
    SDIO_ERR_WRITE = -4,        // write CRC status is not "accepted"
    SDIO_ERR_PARAM = -5,
    SDIO_ERR_STATE = -6,        // not initialized, or async write in progress
    SDIO_ERR_UNSUPPORTED = -7   // card not supported
} sdio_result_t;

typedef struct {
    bool     high_capacity;     // SDHC / SDXC (block addressing)
    bool     v2;                // responded to CMD8
    uint32_t sector_count;
    uint16_t rca;
    uint32_t ocr;
    uint32_t cid[4];            // cid[0]: bits 127:96
    uint32_t csd[4];            // csd[0]: bits 127:96
} sdio_card_info_t;

typedef struct {
    uint32_t cmd_timeout;
    uint32_t cmd_crc_error;
    uint32_t read_crc_error;
    uint32_t write_crc_status_error;
    uint32_t data_timeout;
} sdio_error_count_t;

// claim PIO / DMA resources (once), identify the card, select 4-bit bus, switch to High Speed (if enabled
// and supported) and raise the clock
int sdio_init(void);
// enable / disable switching to High Speed at the next sdio_init() (enabled by default with SDIO_HIGH_SPEED 1)
void sdio_set_high_speed_enabled(bool enable);
// true if the card was switched to High Speed at the last sdio_init()
bool sdio_is_high_speed(void);
const sdio_card_info_t* sdio_get_card_info(void);
const char* sdio_result_str(int result);

// SD clock = sys clock / (2 * (div_int + div_frac / 256))
int sdio_set_clock_divider(uint16_t div_int, uint8_t div_frac);
uint32_t sdio_get_clock_hz(void);
// sampling phase of CMD / DAT input:
//   delay: extra PIO cycle (half SD clock) after sync to clock (0 or 1), bypass: bypass input synchronizers
void sdio_set_rx_timing(unsigned delay, bool bypass);
void sdio_get_rx_timing(unsigned* delay, bool* bypass);

// number of rx timing settings: index = delay * 2 + bypass, in order of sampling time
#define SDIO_RX_TIMING_NUM 4
// calibrate rx timing at the current clock (call after sdio_init() or a clock change):
//   reads LBA 0 and the first partition (found in the MBR) several times with each setting,
//   passes if all reads have no error (CRC of data and responses), and selects the center of
//   the passing settings. work: buffer aligned to 4 bytes of work_blocks * 512 bytes (8 or more
//   recommended, up to SDIO_MAX_BLOCKS used). Returns SDIO_ERR_CRC if no setting passed (default
//   setting kept). Takes roughly 20 ms at 25 MHz if all pass (estimate), longer with failures
int sdio_calibrate_rx_timing(void* work, uint32_t work_blocks);
// settings passed in the last calibration (bit i: index i), 0 if not calibrated since sdio_init()
uint8_t sdio_get_rx_calib_pass(void);

// read blocks (blocking), count is not limited
int sdio_read_blocks(void* buf, uint32_t lba, uint32_t count);

// write blocks (blocking), count is not limited
int sdio_write_blocks(const void* buf, uint32_t lba, uint32_t count);

// async write: count <= SDIO_MAX_BLOCKS, buf must be kept until finished
//   sdio_write_blocks_start() calculates CRC, sends CMD24 / CMD25 and starts DMA
//   sdio_write_blocks_poll() returns SDIO_BUSY while in progress, then the result
//   (CMD12 is sent from poll for multiple blocks)
int sdio_write_blocks_start(const void* buf, uint32_t lba, uint32_t count);
int sdio_write_blocks_poll(void);

// card status by CMD13 (R1)
int sdio_get_card_status(uint32_t* status);

const sdio_error_count_t* sdio_get_error_count(void);

// index of the last command sent (to find which step of sdio_init() failed)
uint8_t sdio_get_last_cmd(void);

// debug of the last write error detected in data phase: words received from the DAT state machine
// (CRC status token of each block in bits 31:28, "0101" = accepted, then end marker) and blocks of the write
const uint32_t* sdio_get_write_error_info(uint32_t* received, uint32_t* count);

// debug of the last recovery after a read / write error
typedef struct {
    uint32_t count;         // number of recoveries
    uint8_t failed_cmd;     // last command before the recovery
    uint32_t failed_r1;     // its response (bits 39:8), all 1 if not received
    int status_result;      // result of CMD13 in the recovery
    uint32_t status;        // card status by the CMD13, all 1 if not received
    bool cmd12_sent;        // CMD12 sent because the card was in data / rcv state or the state was unknown
} sdio_recover_info_t;
const sdio_recover_info_t* sdio_get_recover_info(void);

#ifdef __cplusplus
}
#endif
