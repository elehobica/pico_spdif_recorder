/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// SPI disk I/O of pico_fatfs (tf_card.c, submodule) with its disk_*() functions renamed to
// spi_disk_*(), so that diskio_dispatch.c can switch between SPI and SDIO at run time

#define disk_initialize spi_disk_initialize
#define disk_status     spi_disk_status
#define disk_read       spi_disk_read
#define disk_write      spi_disk_write
#define disk_ioctl      spi_disk_ioctl

#include "pico_fatfs/tf_card.c"

// SPI configuration given by pico_fatfs_set_config() (pins for SDIO wiring detection)
const pico_fatfs_spi_config_t* spi_disk_get_config(void)
{
    return &_config;
}
