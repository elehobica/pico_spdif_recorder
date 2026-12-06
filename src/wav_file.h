/*------------------------------------------------------/
/ Copyright (c) 2024, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#pragma once

#include <string>

#include "ff.h"
#include "spdif_rec_wav.h"
#include "wav_header.h"

class wav_file
{
public:
    // === Public class constants ===
    static constexpr int MAX_PATH_LEN = 32;  // max length of wav file path (relative to current directory)

    // === Public class functions ===
    // functions called from core0
    // [experiment] async write of WAV data by SDIO (call only while not standby / recording)
    static void set_async_write(const bool flag);
    // [test] preset size of the file prepared at standby start (the first file of recording) to emulate a long
    // recording: clusters are allocated (fragmented on exFAT like a recorded file) and the file position is
    // moved to the end of them without writing data
    static void set_test_preset_mbytes(const uint32_t mbytes);
    static uint32_t get_test_preset_mbytes();

    // === Constructor and Destructor ===
    // called from core0
    wav_file(const uint32_t suffix, const uint32_t sample_freq, const bits_per_sample_t bits_per_sample);
    virtual ~wav_file();

    // === Public member functions ===
    // functions called from core0
    void sync();
    // functions called from core1
    uint32_t write(const uint32_t* buff, const uint32_t sub_frame_count);
    bool is_sync_required();
    void set_truncate(const float sec);
    void record_queue_ratio(float queue_ratio);
    void report_start() const;
    void report_final() const;
    bool is_data_written() const;
    bool is_opened() const;

protected:
    // === Private class constants ===
    static constexpr int NUM_CHANNELS = spdif_rec_wav::NUM_CHANNELS;
    static constexpr int NUM_SUB_FRAME_BUF = spdif_rec_wav::NUM_SUB_FRAME_BUF;
    static constexpr int WAV_HEADER_SIZE = wav_header::WAV_HEADER_SIZE;
    static constexpr uint32_t MAX_TOTAL_BYTES = 0xfff00000;  // max total bytes of wav data to avoid 32bit overflow
    static constexpr int64_t SEEK_STEP_BYTES = 10 * 1024 * 1024;  // 10MB
#ifndef PERIODIC_SYNC_MBYTES
#define PERIODIC_SYNC_MBYTES 64
#endif
    // periodic f_sync interval to write FAT chain of exFAT gradually instead of at once in finalize (0: disabled)
    static_assert(PERIODIC_SYNC_MBYTES < 4096, "PERIODIC_SYNC_MBYTES must be less than 4096");
    static constexpr uint32_t PERIODIC_SYNC_BYTES = PERIODIC_SYNC_MBYTES * 1024u * 1024u;

    // === Private class functions ===

    // === Private class variables ===
    // [experiment] two halves: the next data is converted into one half while the other is written (async)
    static constexpr int WAV_BUF_WORDS = SPDIF_BLOCK_SIZE*3/4 * NUM_SUB_FRAME_BUF / 2;
    static constexpr int WAV_BUF_HALF_WORDS = WAV_BUF_WORDS / 2;
    static uint32_t _wav_buf[WAV_BUF_WORDS];
    static int _wav_half;
    static uint32_t _test_preset_mbytes;

    // === Private member functions ===
    // functions called from core0
    FRESULT _stepwise_seek(const FSIZE_t pos);
    FRESULT _test_preset(const uint64_t preset_bytes);
    // functions called from core0 and core1
    uint64_t _get_truncate_bytes() const;
    // functions called from core1
    uint32_t _write_core(const uint32_t* buff, const uint32_t sub_frame_count);

    // === Private member variables ===
    FIL                     _fil;
    bool                    _opened;
    std::string             _filename;
    const uint32_t          _sample_freq;
    const bits_per_sample_t _bits_per_sample;
    bool                    _rf64_requested;  // CFG_SUPPORT_RF64_WAV at file creation
    bool                    _rf64_reserved;   // header reserved for RF64 (only when requested and exFAT)
    int                     _header_size;
    uint64_t                _total_bytes;
    uint64_t                _total_time_us;
    float                   _best_bandwidth;
    float                   _worst_bandwidth;
    float                   _worst_queue_ratio;
    bool                    _data_written;
    float                   _truncate_sec;
    uint64_t                _next_sync_bytes;
    volatile bool           _sync_pending;
};

