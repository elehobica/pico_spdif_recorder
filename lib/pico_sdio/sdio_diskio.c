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

#include "pico/mutex.h"

#include "sdio_card.h"

#ifndef SDIO_DISKIO_STAGE_BLOCKS
#define SDIO_DISKIO_STAGE_BLOCKS 8  // blocks of the staging buffer for buffers not aligned to 4 bytes
#endif
#ifndef SDIO_DISKIO_RETRY
#define SDIO_DISKIO_RETRY 2  // retries of a read / write command on error (e.g. CRC error)
#endif

static DSTATUS _stat = STA_NOINIT;
// driver access from FatFs (under its lock) and from sdio_disk_wait_buffer() (outside of it, other core)
auto_init_mutex(_mtx);
// async write
static uintptr_t _async_buf = 0;
static uint32_t _async_size = 0;
static bool _pending = false;
static const void* _pend_buf;
static uint32_t _pend_sector;
static uint32_t _pend_count;
static bool _pend_error = false;  // the last async write failed (returned by the next function)

static void _wait_pending(void);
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
    mutex_enter_blocking(&_mtx);
    _wait_pending();
    _pend_error = false;
    // keep the current clock / rx timing if the card is already initialized and calibrated
    uint32_t status;
    if ((sdio_get_rx_calib_pass() != 0 && sdio_get_card_status(&status) == SDIO_OK) || _init_card()) {
        _stat &= ~STA_NOINIT;
    } else {
        _stat = STA_NOINIT;
    }
    mutex_exit(&_mtx);
    return _stat;
}

#if FF_FS_READONLY == 0
static int _write(const void* buf, uint32_t sector, uint32_t count);
#endif

// wait for the pending async write (called with the mutex locked), retry by blocking write on error
static void _wait_pending(void)
{
    if (!_pending) return;
    int rc;
    while ((rc = sdio_write_blocks_poll()) == SDIO_BUSY) {
        tight_loop_contents();
    }
    _pending = false;
#if FF_FS_READONLY == 0
    if (rc != SDIO_OK && _write(_pend_buf, _pend_sector, _pend_count) != SDIO_OK) {
        _pend_error = true;
    }
#endif
}

// result of the last async write for the function called now
static bool _take_pend_error(void)
{
    const bool e = _pend_error;
    _pend_error = false;
    return e;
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

static DRESULT _disk_read(BYTE* buff, LBA_t sector, UINT count)
{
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

DRESULT sdio_disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count)
{
    if (drv || count == 0) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    mutex_enter_blocking(&_mtx);
    _wait_pending();
    DRESULT res = _disk_read(buff, sector, count);
    if (_take_pend_error()) res = RES_ERROR;
    mutex_exit(&_mtx);
    return res;
}

#if FF_FS_READONLY == 0
static bool _in_async_buf(const BYTE* buff, UINT count)
{
    const uintptr_t p = (uintptr_t)buff;
    return _async_size != 0 && (p & 3u) == 0 && p >= _async_buf && p + (uintptr_t)count * SDIO_BLOCK_SIZE <= _async_buf + _async_size;
}

static DRESULT _disk_write(const BYTE* buff, LBA_t sector, UINT count)
{
    if (_in_async_buf(buff, count)) {
        // blocking for the leading parts, async for the last part
        while (count > SDIO_MAX_BLOCKS) {
            if (_write(buff, (uint32_t)sector, SDIO_MAX_BLOCKS) != SDIO_OK) return RES_ERROR;
            buff += SDIO_MAX_BLOCKS * SDIO_BLOCK_SIZE;
            sector += SDIO_MAX_BLOCKS;
            count -= SDIO_MAX_BLOCKS;
        }
        if (sdio_write_blocks_start(buff, (uint32_t)sector, count) == SDIO_OK) {
            _pending = true;
            _pend_buf = buff;
            _pend_sector = (uint32_t)sector;
            _pend_count = count;
            return RES_OK;
        }
        // failed to start: blocking write with retries
    }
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

// blocking except a write from the async buffer (see sdio_disk_set_async_buffer())
DRESULT sdio_disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count)
{
    if (drv || count == 0) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    mutex_enter_blocking(&_mtx);
    _wait_pending();
    const bool pend_error = _take_pend_error();
    DRESULT res = _disk_write(buff, sector, count);
    if (pend_error) res = RES_ERROR;
    mutex_exit(&_mtx);
    return res;
}
#endif

void sdio_disk_set_async_buffer(const void* buf, uint32_t size)
{
    mutex_enter_blocking(&_mtx);
    _wait_pending();
    _async_buf = (uintptr_t)buf;
    _async_size = size;
    mutex_exit(&_mtx);
}

bool sdio_disk_wait_buffer(const void* buf, uint32_t size)
{
    mutex_enter_blocking(&_mtx);
    if (_pending) {
        const uintptr_t p = (uintptr_t)_pend_buf;
        const uintptr_t q = (uintptr_t)buf;
        if (p < q + size && q < p + (uintptr_t)_pend_count * SDIO_BLOCK_SIZE) _wait_pending();
    }
    const bool ok = !_take_pend_error();
    mutex_exit(&_mtx);
    return ok;
}

DRESULT sdio_disk_ioctl(BYTE drv, BYTE cmd, void* buff)
{
    if (drv) return RES_PARERR;
    if (_stat & STA_NOINIT) return RES_NOTRDY;
    switch (cmd) {
        case CTRL_SYNC: {
            mutex_enter_blocking(&_mtx);
            _wait_pending();
            const bool pend_error = _take_pend_error();
            mutex_exit(&_mtx);
            return pend_error ? RES_ERROR : RES_OK;
        }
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
