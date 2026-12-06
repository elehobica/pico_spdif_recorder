/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// FatFs disk I/O dispatched to SPI (tf_card_spi.c) or SDIO (pico_sdio)

#include "ff.h"
#include "diskio.h"
#include "diskio_dispatch.h"
#include "sdio_diskio.h"

DSTATUS spi_disk_initialize(BYTE drv);
DSTATUS spi_disk_status(BYTE drv);
DRESULT spi_disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count);
DRESULT spi_disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count);
DRESULT spi_disk_ioctl(BYTE drv, BYTE cmd, void* buff);

static diskio_if_t _if = DISKIO_IF_SPI;

void diskio_set_if(diskio_if_t dif)
{
    _if = dif;
}

diskio_if_t diskio_get_if(void)
{
    return _if;
}

DSTATUS disk_initialize(BYTE drv)
{
    return (_if == DISKIO_IF_SDIO) ? sdio_disk_initialize(drv) : spi_disk_initialize(drv);
}

DSTATUS disk_status(BYTE drv)
{
    return (_if == DISKIO_IF_SDIO) ? sdio_disk_status(drv) : spi_disk_status(drv);
}

DRESULT disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count)
{
    return (_if == DISKIO_IF_SDIO) ? sdio_disk_read(drv, buff, sector, count) : spi_disk_read(drv, buff, sector, count);
}

#if FF_FS_READONLY == 0
DRESULT disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count)
{
    return (_if == DISKIO_IF_SDIO) ? sdio_disk_write(drv, buff, sector, count) : spi_disk_write(drv, buff, sector, count);
}
#endif

DRESULT disk_ioctl(BYTE drv, BYTE cmd, void* buff)
{
    return (_if == DISKIO_IF_SDIO) ? sdio_disk_ioctl(drv, cmd, buff) : spi_disk_ioctl(drv, cmd, buff);
}
