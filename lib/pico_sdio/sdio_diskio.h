/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#pragma once

#include <stdbool.h>
#include <stdint.h>

// FatFs disk I/O functions on pico_sdio (include after ff.h and diskio.h)

#ifdef __cplusplus
extern "C" {
#endif

DSTATUS sdio_disk_initialize(BYTE drv);
DSTATUS sdio_disk_status(BYTE drv);
DRESULT sdio_disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count);
DRESULT sdio_disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count);
DRESULT sdio_disk_ioctl(BYTE drv, BYTE cmd, void* buff);

// async write (experimental): a write of whole sectors from the registered buffer returns after starting
// the transfer of its last part (up to SDIO_MAX_BLOCKS), other disk functions wait for it first.
// The application must not change the data of the buffer before the write is finished:
// call sdio_disk_wait_buffer() before changing a part of it.
// An error of the async write is retried by blocking write, then returned by the next function
void sdio_disk_set_async_buffer(const void* buf, uint32_t size);
// wait for the async write if it reads from [buf, buf + size), false if it failed
bool sdio_disk_wait_buffer(const void* buf, uint32_t size);

#ifdef __cplusplus
}
#endif
