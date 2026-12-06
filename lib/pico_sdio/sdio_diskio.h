/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#pragma once

// FatFs disk I/O functions on pico_sdio (include after ff.h and diskio.h)

#ifdef __cplusplus
extern "C" {
#endif

DSTATUS sdio_disk_initialize(BYTE drv);
DSTATUS sdio_disk_status(BYTE drv);
DRESULT sdio_disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count);
DRESULT sdio_disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count);
DRESULT sdio_disk_ioctl(BYTE drv, BYTE cmd, void* buff);

#ifdef __cplusplus
}
#endif
