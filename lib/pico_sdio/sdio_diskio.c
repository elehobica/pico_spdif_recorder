/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// FatFs disk I/O layer (drive 0) on pico_sdio
// FatFs headers (ff.h, diskio.h, ffconf.h) are provided by the application.
// The functions are named sdio_disk_*() so that the application can dispatch to them with other
// interfaces. Define SDIO_DISKIO_AS_DEFAULT to also define disk_*() calling them.

#include <stdint.h>
#include <string.h>

#include "ff.h"
#include "diskio.h"
#include "sdio_diskio.h"

#include "sdio_card.h"

#ifndef SDIO_DISKIO_STAGE_BLOCKS
#define SDIO_DISKIO_STAGE_BLOCKS 8  // blocks of the staging buffer for buffers not aligned to 4 bytes
#endif
#ifndef SDIO_DISKIO_RETRY
#define SDIO_DISKIO_RETRY 2  // retries of a read / write command on error (e.g. CRC error)
#endif

static DSTATUS _stat = STA_NOINIT;
// FatFs passes the user buffer directly for whole sectors, which is not aligned to 4 bytes if the
// buffer address and the file position differ in alignment (e.g. 6 bytes per frame of 24-bit stereo).
// DMA needs aligned buffers, so such data is copied through this buffer by multiple block commands
static uint32_t _stage[SDIO_DISKIO_STAGE_BLOCKS * SDIO_BLOCK_SIZE / 4];

static bool _init_and_calibrate(void)
{
    return sdio_init() == SDIO_OK && sdio_calibrate_rx_timing(_stage, SDIO_DISKIO_STAGE_BLOCKS) == SDIO_OK;
}

// initialize and calibrate rx timing (the staging buffer is used as work area)
// if no rx timing passes at High Speed, initialize again at Default Speed
static bool _init_card(void)
{
    if (_init_and_calibrate()) return true;
    if (!sdio_is_high_speed()) return false;
    sdio_set_high_speed_enabled(false);
    const bool ok = _init_and_calibrate();
    sdio_set_high_speed_enabled(true);
    return ok;
}

DSTATUS sdio_disk_initialize(BYTE drv)
{
    if (drv) return STA_NOINIT;
    // keep the current clock / rx timing if the card is already initialized and calibrated
    uint32_t status;
    if ((sdio_get_rx_calib_pass() != 0 && sdio_get_card_status(&status) == SDIO_OK) || _init_card()) {
        _stat &= ~STA_NOINIT;
    } else {
        _stat = STA_NOINIT;
    }
    return _stat;
}

static int _read(void* buf, uint32_t sector, uint32_t count)
{
    int rc;
    int retry = SDIO_DISKIO_RETRY;
    while ((rc = sdio_read_blocks(buf, sector, count)) != SDIO_OK && rc != SDIO_ERR_STATE && rc != SDIO_ERR_PARAM && retry-- > 0) {}
    return rc;
}

#if FF_FS_READONLY == 0
static int _write(const void* buf, uint32_t sector, uint32_t count)
{
    int rc;
    int retry = SDIO_DISKIO_RETRY;
    while ((rc = sdio_write_blocks(buf, sector, count)) != SDIO_OK && rc != SDIO_ERR_STATE && rc != SDIO_ERR_PARAM && retry-- > 0) {}
    return rc;
}
#endif

DSTATUS sdio_disk_status(BYTE drv)
{
    if (drv) return STA_NOINIT;
    return _stat;
}

DRESULT sdio_disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count)
{
    if (drv || count == 0) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    if (((uintptr_t)buff & 3u) == 0) {
        return _read(buff, (uint32_t)sector, count) == SDIO_OK ? RES_OK : RES_ERROR;
    }
    while (count > 0) {
        const UINT n = (count < SDIO_DISKIO_STAGE_BLOCKS) ? count : SDIO_DISKIO_STAGE_BLOCKS;
        if (_read(_stage, (uint32_t)sector, n) != SDIO_OK) return RES_ERROR;
        memcpy(buff, _stage, n * SDIO_BLOCK_SIZE);
        buff += n * SDIO_BLOCK_SIZE;
        sector += n;
        count -= n;
    }
    return RES_OK;
}

#if FF_FS_READONLY == 0
// blocking: returns after the card has finished programming (not busy)
DRESULT sdio_disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count)
{
    if (drv || count == 0) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    if (((uintptr_t)buff & 3u) == 0) {
        return _write(buff, (uint32_t)sector, count) == SDIO_OK ? RES_OK : RES_ERROR;
    }
    while (count > 0) {
        const UINT n = (count < SDIO_DISKIO_STAGE_BLOCKS) ? count : SDIO_DISKIO_STAGE_BLOCKS;
        memcpy(_stage, buff, n * SDIO_BLOCK_SIZE);
        if (_write(_stage, (uint32_t)sector, n) != SDIO_OK) return RES_ERROR;
        buff += n * SDIO_BLOCK_SIZE;
        sector += n;
        count -= n;
    }
    return RES_OK;
}
#endif

DRESULT sdio_disk_ioctl(BYTE drv, BYTE cmd, void* buff)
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

#if defined(SDIO_DISKIO_AS_DEFAULT)
DSTATUS disk_initialize(BYTE drv) { return sdio_disk_initialize(drv); }
DSTATUS disk_status(BYTE drv) { return sdio_disk_status(drv); }
DRESULT disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count) { return sdio_disk_read(drv, buff, sector, count); }
#if FF_FS_READONLY == 0
DRESULT disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count) { return sdio_disk_write(drv, buff, sector, count); }
#endif
DRESULT disk_ioctl(BYTE drv, BYTE cmd, void* buff) { return sdio_disk_ioctl(drv, cmd, buff); }
#endif
