/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#pragma once

// selection of the card interface used by FatFs disk I/O (disk_*() functions): SPI (pico_fatfs) or
// 4-bit SD bus (pico_sdio, pins SDIO_CLK_PIN, SDIO_CMD_PIN, SDIO_DAT0_PIN + 0..3)

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PICO_FATFS_IF_SPI = 0,  // SPI (default)
    PICO_FATFS_IF_SDIO,     // SDIO, disk_initialize() fails if the card doesn't work by SDIO (e.g. not wired)
    PICO_FATFS_IF_AUTO      // board for both SPI and SDIO (SDIO wiring detected): SDIO, SPI if SDIO fails
                            // other boards (SPI-only or SDIO-only): SPI, SDIO if SPI fails
} pico_fatfs_if_t;

// call before f_mount() (after pico_fatfs_set_config(), whose pins are also used for the detection)
void pico_fatfs_set_interface(pico_fatfs_if_t mode);
pico_fatfs_if_t pico_fatfs_get_interface_mode(void);
// interface used by the last disk_initialize(): PICO_FATFS_IF_SPI or PICO_FATFS_IF_SDIO
pico_fatfs_if_t pico_fatfs_get_interface(void);
// SDIO wiring detection (done once at the first disk_initialize() in PICO_FATFS_IF_AUTO):
//   true if the SPI MISO pin is connected to SDIO DAT0 and the SPI CS pin to SDIO DAT3 on the board,
//   as on a board wired for both SPI and SDIO (false on an SPI-only or SDIO-only board). Checked by driving the SPI pin high and low and reading
//   the SDIO pin with the opposite pull, so it works without card and without external pull-ups
bool pico_fatfs_is_sdio_wiring_detected(void);

#ifdef __cplusplus
}
#endif
