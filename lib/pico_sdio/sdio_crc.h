/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// CRC helpers for SD bus mode (no pico-sdk dependency, testable on host)
//  - CRC7 (x^7 + x^3 + 1) for command / response
//  - CRC16 (x^16 + x^12 + x^5 + 1, initial 0) for data, calculated for each DAT line
//    independently in 4-bit bus mode

#pragma once

#include <stdint.h>

#ifndef SDIO_CRC_RAM_FUNC
#define SDIO_CRC_RAM_FUNC(func) func
#endif

#ifdef __cplusplus
extern "C" {
#endif

static uint16_t _sdio_crc16_tbl[256];
// _sdio_spread[b]: 2 bits of byte b for each DAT line k at bit (8k+1, 8k)
//   bit 8k+1: bit (4+k) of b (high nibble, sent first), bit 8k: bit k of b (low nibble)
static uint32_t _sdio_spread[256];

static inline uint8_t sdio_crc7(const uint8_t* data, unsigned len)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < len; i++) {
        for (int b = 7; b >= 0; b--) {
            uint8_t in = (data[i] >> b) & 1u;
            uint8_t top = (crc >> 6) & 1u;
            crc = (uint8_t)((crc << 1) & 0x7fu);
            if (in ^ top) crc ^= 0x09u;
        }
    }
    return crc;
}

static inline void sdio_crc_init(void)
{
    for (unsigned i = 0; i < 256; i++) {
        uint16_t crc = (uint16_t)(i << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
        _sdio_crc16_tbl[i] = crc;
        uint32_t s = 0;
        for (int k = 0; k < 4; k++) {
            s |= ((i >> (4 + k)) & 1u) << (8 * k + 1);
            s |= ((i >> k) & 1u) << (8 * k);
        }
        _sdio_spread[i] = s;
    }
}

// CRC16 of each DAT line for data sent on 4-bit bus (high nibble of each byte first)
//  data: little-endian 32-bit words of the byte stream (byte 0 at bits 7:0 of data[0])
//  out:  16 CRC nibbles in bus order (first nibble at bits 31:28 of out[0]), DAT0 at nibble bit 0
//  sdio_crc_init() must be called before
static void SDIO_CRC_RAM_FUNC(sdio_crc16_4bit)(const uint32_t* data, unsigned nwords, uint32_t out[2])
{
    uint32_t c0 = 0, c1 = 0, c2 = 0, c3 = 0;
    for (unsigned i = 0; i < nwords; i++) {
        uint32_t w = data[i];
        // 8 bits of each DAT line (MSB first) for 4 bytes, DAT k in bits 8k+7..8k
        uint32_t l = (_sdio_spread[w & 0xffu] << 6) | (_sdio_spread[(w >> 8) & 0xffu] << 4) |
                     (_sdio_spread[(w >> 16) & 0xffu] << 2) | _sdio_spread[w >> 24];
        c0 = (c0 << 8) ^ _sdio_crc16_tbl[((c0 >> 8) ^ l) & 0xffu];
        c1 = (c1 << 8) ^ _sdio_crc16_tbl[((c1 >> 8) ^ (l >> 8)) & 0xffu];
        c2 = (c2 << 8) ^ _sdio_crc16_tbl[((c2 >> 8) ^ (l >> 16)) & 0xffu];
        c3 = (c3 << 8) ^ _sdio_crc16_tbl[((c3 >> 8) ^ (l >> 24)) & 0xffu];
    }
    uint32_t hi = 0, lo = 0;
    for (int j = 0; j < 16; j++) {
        int b = 15 - j;
        uint32_t nib = ((c0 >> b) & 1u) | (((c1 >> b) & 1u) << 1) | (((c2 >> b) & 1u) << 2) | (((c3 >> b) & 1u) << 3);
        if (j < 8) {
            hi = (hi << 4) | nib;
        } else {
            lo = (lo << 4) | nib;
        }
    }
    out[0] = hi;
    out[1] = lo;
}

#ifdef __cplusplus
}
#endif
