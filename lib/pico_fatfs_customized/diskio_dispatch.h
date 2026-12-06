/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#pragma once

// selection of the card interface used by FatFs disk I/O (disk_*() functions)

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DISKIO_IF_SPI = 0,  // pico_fatfs (tf_card.c), default
    DISKIO_IF_SDIO      // pico_sdio (4-bit SD bus)
} diskio_if_t;

// call before f_mount(); don't change it while the volume is mounted
void diskio_set_if(diskio_if_t dif);
diskio_if_t diskio_get_if(void);

#ifdef __cplusplus
}
#endif
