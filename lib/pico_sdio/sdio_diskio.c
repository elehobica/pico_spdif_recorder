/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// FatFs disk I/O layer (drive 0) on pico_sdio
// FatFs headers (ff.h, diskio.h, ffconf.h) are provided by the application

#include <stdint.h>
#include <string.h>

#include "ff.h"
#include "diskio.h"

#include "sdio_card.h"

static DSTATUS _stat = STA_NOINIT;
static uint32_t _bounce[SDIO_BLOCK_SIZE / 4];  // for buffers not aligned to 4 bytes

DSTATUS disk_initialize(BYTE drv)
{
    if (drv) return STA_NOINIT;
    // keep the current clock / rx timing if the card is already initialized
    uint32_t status;
    if (sdio_get_card_status(&status) == SDIO_OK || sdio_init() == SDIO_OK) {
        _stat &= ~STA_NOINIT;
    } else {
        _stat = STA_NOINIT;
    }
    return _stat;
}

DSTATUS disk_status(BYTE drv)
{
    if (drv) return STA_NOINIT;
    return _stat;
}

DRESULT disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count)
{
    if (drv || count == 0) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    if (((uintptr_t)buff & 3u) == 0) {
        return sdio_read_blocks(buff, (uint32_t)sector, count) == SDIO_OK ? RES_OK : RES_ERROR;
    }
    for (UINT i = 0; i < count; i++) {
        if (sdio_read_blocks(_bounce, (uint32_t)sector + i, 1) != SDIO_OK) return RES_ERROR;
        memcpy(buff + i * SDIO_BLOCK_SIZE, _bounce, SDIO_BLOCK_SIZE);
    }
    return RES_OK;
}

#if FF_FS_READONLY == 0
// blocking: returns after the card has finished programming (not busy)
DRESULT disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count)
{
    if (drv || count == 0) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    if (((uintptr_t)buff & 3u) == 0) {
        return sdio_write_blocks(buff, (uint32_t)sector, count) == SDIO_OK ? RES_OK : RES_ERROR;
    }
    for (UINT i = 0; i < count; i++) {
        memcpy(_bounce, buff + i * SDIO_BLOCK_SIZE, SDIO_BLOCK_SIZE);
        if (sdio_write_blocks(_bounce, (uint32_t)sector + i, 1) != SDIO_OK) return RES_ERROR;
    }
    return RES_OK;
}
#endif

DRESULT disk_ioctl(BYTE drv, BYTE cmd, void* buff)
{
    if (drv) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    switch (cmd) {
        case CTRL_SYNC:
            return RES_OK;  // writes are blocking
        case GET_SECTOR_COUNT:
            *(LBA_t*)buff = (LBA_t)sdio_get_card_info()->sector_count;
            return RES_OK;
        case GET_SECTOR_SIZE:
            *(WORD*)buff = SDIO_BLOCK_SIZE;
            return RES_OK;
        case GET_BLOCK_SIZE:
            *(DWORD*)buff = 1;  // unknown
            return RES_OK;
        default:
            return RES_PARERR;
    }
}
