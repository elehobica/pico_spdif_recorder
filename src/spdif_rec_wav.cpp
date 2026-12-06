/*------------------------------------------------------/
/ Copyright (c) 2024, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#include "spdif_rec_wav.h"

#include <cstring>
#include <cstdarg>

#include "ff.h"
#include "wav_file_status.h"
#include "wav_file_cmd.h"

/*---------------------------------------/
/  Global callback function by spdif_rx
/---------------------------------------*/
void spdif_rx_callback_func(uint32_t* buff, uint32_t sub_frame_count, uint8_t c_bits[SPDIF_BLOCK_SIZE / 16], bool parity_err)
{
    spdif_rec_wav::_push_sub_frame_buf(buff, sub_frame_count);
}

/*-----------------/
/  Local function
/-----------------*/
static inline uint64_t _micros()
{
    return to_us_since_boot(get_absolute_time());
}

/*-----------------/
/  Class variables
/-----------------*/
int            spdif_rec_wav::_folder_num = 0;
int            spdif_rec_wav::_suffix = 1;
char           spdif_rec_wav::_log_filename[spdif_rec_wav::LOG_FILENAME_SIZE];
volatile bool  spdif_rec_wav::_log_ready = false;
volatile bool  spdif_rec_wav::_wav_file_error = false;
uint32_t       spdif_rec_wav::_sub_frame_buf[SPDIF_BLOCK_SIZE * NUM_SUB_FRAME_BUF];
int            spdif_rec_wav::_sub_frame_buf_id = 0;
int            spdif_rec_wav::_adaptive_blank_level = spdif_rec_wav::BLANK_LEVEL;
int            spdif_rec_wav::_adaptive_severe_blank_level = spdif_rec_wav::SEVERE_BLANK_LEVEL;
float          spdif_rec_wav::_blank_sec = 0.0f;
float          spdif_rec_wav::_severe_blank_sec = 0.0f;
float          spdif_rec_wav::_blank_scan_sec = 0.0f;
bool           spdif_rec_wav::_standby_flag = false;
bool           spdif_rec_wav::_recording_flag = false;
bool           spdif_rec_wav::_auto_blank_split = true;
bool           spdif_rec_wav::_support_rf64_wav = false;
bool           spdif_rec_wav::_verbose = false;
volatile bool  spdif_rec_wav::_async_write = false;
queue_t        spdif_rec_wav::_spdif_queue;
queue_t        spdif_rec_wav::_log_queue;
queue_t        spdif_rec_wav::_record_cmd_queue;
queue_t        spdif_rec_wav::_error_queue;

/*------------------------/
/  Public class functions
/------------------------*/
void spdif_rec_wav::set_wait_grant_func(void (*func)())
{
    wav_file_status::set_wait_grant_func(func);
}

bool spdif_rec_wav::is_standby()
{
    return _standby_flag;
}

bool spdif_rec_wav::is_recording()
{
    return _recording_flag;
}

void spdif_rec_wav::set_auto_blank_split(const bool flag)
{
    _auto_blank_split = flag;
}

bool spdif_rec_wav::get_auto_blank_split()
{
    return _auto_blank_split;
}

void spdif_rec_wav::set_support_rf64_wav(const bool flag)
{
    _support_rf64_wav = flag;
}

bool spdif_rec_wav::get_support_rf64_wav()
{
    return _support_rf64_wav;
}

void spdif_rec_wav::set_verbose(const bool flag)
{
    _verbose = flag;
}

bool spdif_rec_wav::get_verbose()
{
    return _verbose;
}

void spdif_rec_wav::set_async_write(const bool flag)
{
    _async_write = flag;
}

bool spdif_rec_wav::get_async_write()
{
    return _async_write;
}

void spdif_rec_wav::set_folder(const int folder_num)
{
    // must be called before core1 starts
    // log file is in current directory (folder to record, see rec_folder)
    _folder_num = folder_num;
    snprintf(_log_filename, sizeof(_log_filename), "log_%03d.txt", _folder_num);
}

int spdif_rec_wav::get_folder()
{
    return _folder_num;
}

int spdif_rec_wav::get_suffix()
{
    return _suffix;
}

bool spdif_rec_wav::take_wav_file_error()
{
    if (!_wav_file_error) return false;
    _wav_file_error = false;
    return true;
}

void spdif_rec_wav::process_wav_file_cmd()
{
    wav_file_cmd::process_wav_file_cmd();
}

void spdif_rec_wav::process_log_file()
{
    // write log messages requested by both cores on core0 instead of the requester itself
    // not to block core1 by FATFS access (e.g. at the moment of split)
    static log_entry_t entry;  // static not to consume stack (called only from core0)
    if (!_log_ready) return;
    while (queue_try_remove(&_log_queue, &entry)) {
        _write_log_entry(entry);
    }
}

void spdif_rec_wav::record_process_loop()
{
    // Initialize class variables
    _standby_flag = false;
    _recording_flag = false;
    _suffix = 1;

    // Local variables for this loop
    uint32_t sample_freq;
    bits_per_sample_t bits_per_sample = bits_per_sample_t::_16BITS;
    wav_file_status prev = wav_file_status(wav_file_status::status_t::FINALIZED);
    wav_file_status cur  = wav_file_status();
    wav_file_status next = wav_file_status();
    uint32_t* buf_ptr = &_sub_frame_buf[SPDIF_BLOCK_SIZE*0];
    int buf_accum = 0;
    int last_buf_id = 0;

    // Initialize queues
    queue_init(&_spdif_queue, sizeof(sub_frame_buf_info_t), SPDIF_QUEUE_LENGTH);
    queue_init(&_record_cmd_queue, sizeof(record_cmd_data_t), RECORD_CMD_QUEUE_LENGTH);
    queue_init(&_error_queue, sizeof(_error_packet_t), ERROR_QUEUE_LENGTH);
    queue_init(&_log_queue, sizeof(log_entry_t), LOG_QUEUE_LENGTH);
    wav_file_status::initialize();
    __compiler_memory_barrier();  // _log_queue must be ready before core0 sees _log_ready
    _log_ready = true;

    printf("spdif_rec_wav process started\r\n");

    while (queue_is_empty(&_record_cmd_queue)) {}

    // Loop
    while (true) {
        if (!queue_is_empty(&_record_cmd_queue)) {
            record_cmd_data_t record_cmd_data;
            queue_remove_blocking(&_record_cmd_queue, &record_cmd_data);
            if (record_cmd_data.cmd != record_cmd_type_t::STANDBY_START_CMD && record_cmd_data.cmd != record_cmd_type_t::START_CMD) continue;

            // initialize variales for a single wav file
            sample_freq = record_cmd_data.param[0];
            bits_per_sample = static_cast<bits_per_sample_t>(record_cmd_data.param[1]);

            if (record_cmd_data.cmd == record_cmd_type_t::STANDBY_START_CMD) {
                // prepare file in advance not to block recording start when sound detected
                if (next.is_equal_status(wav_file_status::status_t::RESET)) {
                    next.req_prepare(_suffix, sample_freq, bits_per_sample);
                }
                _standby_flag = true;
                while (true) {
                    wav_file_status::send_core0_grant();  // core0 can access file anytime during standby
                    if (!queue_is_empty(&_spdif_queue)) {
                        sub_frame_buf_info_t buf_info;
                        // check blank status
                        queue_peek_blocking(&_spdif_queue, &buf_info);
                        blank_status_t blank_status = _scan_blank(&_sub_frame_buf[SPDIF_BLOCK_SIZE * buf_info.buf_id], buf_info.sub_frame_count, sample_freq);
                        if (blank_status == blank_status_t::NOT_BLANK || blank_status == blank_status_t::BLANK_END_DETECTED) {
                            // apply accum as equivalent to PRE_START_SEC, but don't exceed num of buffers sotred
                            int max_buf_accum = static_cast<int>(static_cast<float>(sample_freq) * PRE_START_SEC * NUM_CHANNELS / SPDIF_BLOCK_SIZE) - 1;
                            int buf_id_diff = (buf_info.buf_id + NUM_SUB_FRAME_BUF - last_buf_id) % NUM_SUB_FRAME_BUF;
                            int accum = (buf_id_diff < max_buf_accum) ? buf_id_diff : max_buf_accum;
                            int buf_id = (buf_info.buf_id + NUM_SUB_FRAME_BUF - accum) % NUM_SUB_FRAME_BUF;
                            buf_ptr = &_sub_frame_buf[SPDIF_BLOCK_SIZE * buf_id];
                            buf_accum = accum;
                            break;
                        }
                        queue_remove_blocking(&_spdif_queue, &buf_info);
                    }
                    // check cancel of standby
                    if (!queue_is_empty(&_record_cmd_queue)) {
                        queue_remove_blocking(&_record_cmd_queue, &record_cmd_data);
                        if (record_cmd_data.cmd == record_cmd_type_t::START_CMD || record_cmd_data.cmd == record_cmd_type_t::END_CMD || record_cmd_data.cmd == record_cmd_type_t::END_FOR_SPLIT_CMD) {
                            break;
                        }
                    }
                }
                // check cancel of standby
                if (record_cmd_data.cmd == record_cmd_type_t::END_CMD || record_cmd_data.cmd == record_cmd_type_t::END_FOR_SPLIT_CMD) {
                    _standby_flag = false;
                    // dispose the file prepared for standby (removed because of no samples)
                    // not to reuse it with obsolete sample_freq or bits_per_sample at next start
                    if (!next.is_equal_status(wav_file_status::status_t::RESET)) {
                        next.wait_status(wav_file_status::status_t::PREPARED);
                        const bool opened = next.is_opened();
                        next.req_finalize(false);
                        next.wait_status(wav_file_status::status_t::FINALIZED);
                        next.reset();
                        if (!opened) _notify_wav_file_error();
                    }
                    continue;
                }
            }

            if (next.is_equal_status(wav_file_status::status_t::RESET)) {
                next.req_prepare(_suffix, sample_freq, bits_per_sample);
            }
            next.wait_status(wav_file_status::status_t::PREPARED);
            if (!next.is_opened()) {
                // stop standby / recording because wav file couldn't be created (e.g. path too long)
                // (at split, previous file is already requested to finalize)
                next.req_finalize(false);
                next.wait_status(wav_file_status::status_t::FINALIZED);
                next.reset();
                _standby_flag = false;
                _recording_flag = false;
                // drain remained spdif queue because no file to write
                while (!queue_is_empty(&_spdif_queue)) {
                    sub_frame_buf_info_t buf_info;
                    queue_remove_blocking(&_spdif_queue, &buf_info);
                    last_buf_id = (buf_info.buf_id + 1) % NUM_SUB_FRAME_BUF;
                }
                buf_ptr = &_sub_frame_buf[SPDIF_BLOCK_SIZE*0];
                buf_accum = 0;
                _notify_wav_file_error();
                continue;
            }
            cur = next;
            next.reset();

            _recording_flag = true;
            _standby_flag = false;
            cur.report_start();

            if (_verbose) {
                printf("wav bw required:  %7.2f KB/s\r\n", static_cast<float>((static_cast<uint32_t>(bits_per_sample))*sample_freq*2/8) / 1e3);
            }
            while (true) {
                uint queue_level = queue_get_level(&_spdif_queue);
                cur.record_queue_ratio(static_cast<float>(queue_level) / SPDIF_QUEUE_LENGTH);
                if (queue_level >= _write_bufs()) {
                    while (queue_level > 0) {
                        sub_frame_buf_info_t buf_info;
                        // check blank status
                        if (_auto_blank_split) {
                            queue_peek_blocking(&_spdif_queue, &buf_info);
                            blank_status_t blank_status = _scan_blank(&_sub_frame_buf[SPDIF_BLOCK_SIZE * buf_info.buf_id], buf_info.sub_frame_count, sample_freq);
                            if (cur.is_data_written()) {
                                if (blank_status == blank_status_t::BLANK_END_DETECTED) {
                                    split_recording(bits_per_sample);
                                    break;
                                } else if (blank_status == blank_status_t::BLANK_SKIP) {
                                    end_recording(false);
                                    start_recording(bits_per_sample, true);  // standby start
                                    break;
                                }
                            }
                        }
                        // get and accumulate buffer
                        queue_remove_blocking(&_spdif_queue, &buf_info);
                        buf_accum++;
                        last_buf_id = (buf_info.buf_id + 1) % NUM_SUB_FRAME_BUF;
                        // write file depending on the conditions
                        if (queue_level == 1 || buf_info.buf_id >= NUM_SUB_FRAME_BUF - 1 || buf_accum >= _write_bufs()) {
                            uint32_t sub_frame_count = buf_info.sub_frame_count * buf_accum;
                            cur.write(buf_ptr, sub_frame_count);
                            if (cur.is_sync_required()) {
                                cur.req_sync();  // f_sync on core0 when granted
                            }
                            // update head of buffer to write
                            buf_ptr = &_sub_frame_buf[SPDIF_BLOCK_SIZE * ((buf_info.buf_id + 1) % NUM_SUB_FRAME_BUF)];
                            buf_accum = 0;
                            break;
                        }
                        queue_level = queue_get_level(&_spdif_queue);
                        cur.record_queue_ratio(static_cast<float>(queue_level) / SPDIF_QUEUE_LENGTH);
                    }
                } else if (queue_level < NUM_SUB_FRAME_BUF/4) {
                    if (cur.is_data_written() && next.is_equal_status(wav_file_status::status_t::RESET)) {
                        // prepare next file
                        next.req_prepare(_suffix + 1, sample_freq, bits_per_sample);
                    }
                    wav_file_status::send_core0_grant();
                }

                _handle_errors();

                if (!queue_is_empty(&_record_cmd_queue)) {
                    queue_remove_blocking(&_record_cmd_queue, &record_cmd_data);
                    if (record_cmd_data.cmd == record_cmd_type_t::END_CMD || record_cmd_data.cmd == record_cmd_type_t::END_FOR_SPLIT_CMD) {
                        break;
                    }
                }
            }

            prev.wait_status(wav_file_status::status_t::FINALIZED);
            prev = cur;
            float truncate_sec;
            if (record_cmd_data.cmd == record_cmd_type_t::END_FOR_SPLIT_CMD) {
                truncate_sec = 0.0f;
            } else {
                truncate_sec = _severe_blank_sec - static_cast<float>(buf_accum) * SPDIF_BLOCK_SIZE / sample_freq / NUM_CHANNELS;
            }
            prev.req_finalize(true, truncate_sec);

            if (record_cmd_data.cmd == record_cmd_type_t::END_CMD) {
                _recording_flag = false;
                // note: finalize with truncate of large file (e.g. RF64 over 4 GB) could take long (about 0.84 sec for 20 GB),
                // and samples are not captured until standby restarts after it. therefore, if sound restarts
                // just after blank skip, the beginning of the next file could be lost (see wav_file destructor)
                prev.wait_status(wav_file_status::status_t::FINALIZED);
                if (next.is_equal_status(wav_file_status::status_t::PREPARED)) {
                    next.req_finalize(false);
                    next.wait_status(wav_file_status::status_t::FINALIZED);
                }
                next.reset();

                // drain remained spdif queue to delete samples which should not be included in next wav
                while (!queue_is_empty(&_spdif_queue)) {
                    sub_frame_buf_info_t buf_info;
                    queue_remove_blocking(&_spdif_queue, &buf_info);
                    last_buf_id = (buf_info.buf_id + 1) % NUM_SUB_FRAME_BUF;
                }
                buf_ptr = &_sub_frame_buf[SPDIF_BLOCK_SIZE*0];
                buf_accum = 0;
            }
            _handle_errors();
            _suffix++;
        }
    }
    _handle_errors();
}

void spdif_rec_wav::start_recording(const bits_per_sample_t bits_per_sample, const bool standby)
{
    record_cmd_data_t cmd_data;
    cmd_data.cmd = standby ? record_cmd_type_t::STANDBY_START_CMD : record_cmd_type_t::START_CMD;
    cmd_data.param[0] = static_cast<uint32_t>(spdif_rx_get_samp_freq());
    cmd_data.param[1] = static_cast<uint32_t>(bits_per_sample);
    if (!queue_try_add(&_record_cmd_queue, &cmd_data)) {
        report_error(error_type_t::RECORD_CMD_QUEUE_FULL, static_cast<uint32_t>(cmd_data.cmd));
    }
}

void spdif_rec_wav::end_recording(const bool immediate_split)
{
    record_cmd_data_t cmd_data;
    cmd_data.cmd = immediate_split ? record_cmd_type_t::END_FOR_SPLIT_CMD : record_cmd_type_t::END_CMD;
    cmd_data.param[0] = 0L;
    cmd_data.param[1] = 0L;
    if (!queue_try_add(&_record_cmd_queue, &cmd_data)) {
        report_error(error_type_t::RECORD_CMD_QUEUE_FULL, static_cast<uint32_t>(cmd_data.cmd));
    }
}

void spdif_rec_wav::split_recording(const bits_per_sample_t bits_per_sample)
{
    end_recording(true);
    start_recording(bits_per_sample);
}

/*--------------------------/
/  Protected class functions
/--------------------------*/
void spdif_rec_wav::_handle_errors()
{
    while (!queue_is_empty(&_error_queue)) {
        error_packet_t packet;
        queue_remove_blocking(&_error_queue, &packet);
        switch (packet.type) {
        case error_type_t::ILLEGAL_SUB_FRAME_COUNT:
            log_printf("ERROR: illegal sub_frame_count\r\n");
            break;
        case error_type_t::SPDIF_QUEUE_FULL: {
            int error_count = static_cast<int>(packet.param);
            log_printf("ERROR: _spdif_queue is full x%d\r\n", error_count);
            break;
        }
        case error_type_t::WAV_FILE_CMD_QUEUE_FULL:
            log_printf("ERROR: _wav_file_cmd_queue is full (cmd=%d)\r\n", static_cast<int>(packet.param));
            break;
        case error_type_t::RECORD_CMD_QUEUE_FULL:
            log_printf("ERROR: _record_cmd_queue is full (cmd=%d)\r\n", static_cast<int>(packet.param));
            break;
        case error_type_t::WAV_OPEN_FAIL:
            log_printf("ERROR: wav file open failed\r\n");
            break;
        case error_type_t::WAV_DATA_WRITE_FAIL:
            log_printf("ERROR: wav data write failed\r\n");
            break;
        case error_type_t::WAV_DATA_SYNC_FAIL:
            log_printf("ERROR: wav data sync failed\r\n");
            break;
        case error_type_t::WAV_CLOSE_FAIL:
            log_printf("ERROR: wav file close failed\r\n");
            break;
        case error_type_t::WAV_PATH_TOO_LONG:
            log_printf("ERROR: wav file path too long\r\n");
            break;
        default:
            log_printf("ERROR: unknown error\r\n");
            break;
        }
    }
}

void spdif_rec_wav::_notify_wav_file_error()
{
    _handle_errors();
    log_printf("ERROR: recording stopped because wav file couldn't be created\r\n");
    _wav_file_error = true;  // to be taken by core0
}

void spdif_rec_wav::report_error(const error_type_t type, const uint32_t param)
{
    error_packet_t packet;
    packet.type = type;
    packet.param = param;
    if (!queue_try_add(&_error_queue, &packet)) {
        printf("ERROR: _error_queue is full\r\n");
    }
}

void spdif_rec_wav::log_printf(const char* fmt, ...)
{
    // print on serial immediately and request core0 to write on log file (see process_log_file)
    // work area is static for each core not to consume stack
    // log_printf can be called from both cores at the same time, but never from IRQ (see _push_sub_frame_buf)
    static log_entry_t work[NUM_CORES];
    log_entry_t& entry = work[get_core_num()];
    va_list va;

    // variable arg processing
    va_start(va, fmt);
    vsnprintf(entry.text, sizeof(entry.text), fmt, va);
    va_end(va);

    // print on serial
    printf("%s", entry.text);

    // request to print on log file
    if (!_log_ready || !queue_try_add(&_log_queue, &entry)) {
        printf("ERROR: printing on log file skipped\r\n");
    }
}

void spdif_rec_wav::_push_sub_frame_buf(const uint32_t* buff, const uint32_t sub_frame_count)
{
    // note that reporting errors through _error_queue is mandatory
    //   because log_printf includes file access and mutex from IRQ routine like this function locks whole system.

    static int error_count = 0;

    if (!_standby_flag && !_recording_flag) return;

    if (sub_frame_count != SPDIF_BLOCK_SIZE) {
        report_error(error_type_t::ILLEGAL_SUB_FRAME_COUNT);
        return;
    }

    memcpy(&_sub_frame_buf[SPDIF_BLOCK_SIZE*_sub_frame_buf_id], buff, sub_frame_count * 4);
    sub_frame_buf_info_t buf_info = {_sub_frame_buf_id, sub_frame_count};
    if (queue_try_add(&_spdif_queue, &buf_info)) {
        _sub_frame_buf_id = (_sub_frame_buf_id + 1) % NUM_SUB_FRAME_BUF;
        if (error_count > 0) {
            report_error(error_type_t::SPDIF_QUEUE_FULL, error_count);
        }
        error_count = 0;
    } else {
        error_count++;
        if (error_count >= 1000) {
            report_error(error_type_t::SPDIF_QUEUE_FULL, error_count);
            error_count -= 1000;
        }
    }
}

bool spdif_rec_wav::_wait_core0_grant_unless_idle()
{
    // wait for core0 grant while standby or recording (core1 doesn't send grant when idle, then no need to wait)
    return wav_file_status::blocking_wait_core0_grant_while([]() { return _standby_flag || _recording_flag; });
}

void spdif_rec_wav::_write_log_entry(const log_entry_t& entry)
{
    // log file is kept open not to search directory by f_open every time
    // (f_open takes long when there are many files in the directory)
    static FIL  _log_fil;  // static not to consume stack (called only from core0)
    static bool _log_fil_opened = false;

    for ( ; ; ) {
        FRESULT fr;
        UINT bw;
        const UINT len = strnlen(entry.text, sizeof(entry.text));

        // open log file only at the first message (or after error)
        //  FA_OPEN_APPEND: Opens the file if it is existing (If not, a new file will be created) and the read/write pointer is set end of the file.
        if (!_log_fil_opened) {
            _wait_core0_grant_unless_idle();
            fr = f_open(&_log_fil, _log_filename, FA_WRITE | FA_OPEN_APPEND);
            if (fr != FR_OK) break;
            _log_fil_opened = true;
        }
        _wait_core0_grant_unless_idle();
        fr = f_write(&_log_fil, entry.text, len, &bw);
        if (fr != FR_OK || bw != len) break;
        // f_sync doesn't search directory because the position of directory entry is kept in FIL
        _wait_core0_grant_unless_idle();
        fr = f_sync(&_log_fil);
        if (fr != FR_OK) break;

        return;
    }

    if (_log_fil_opened) {
        f_close(&_log_fil);
        _log_fil_opened = false;
    }
    printf("ERROR: printing on log file failed\r\n");
}

spdif_rec_wav::blank_status_t spdif_rec_wav::_scan_blank(const uint32_t* buff, const uint32_t sub_frame_count, const uint32_t sample_freq)
{
    uint32_t data_accum = 0;
    blank_status_t status = blank_status_t::NOT_BLANK;

    for (int i = 0; i < sub_frame_count; i++) {
        data_accum += std::abs(static_cast<int16_t>(((buff[i] >> 12) & 0xffff)));
    }

    float time_sec = static_cast<float>(sub_frame_count) / NUM_CHANNELS / sample_freq;

    uint32_t ave_level = data_accum / sub_frame_count;
    if (_recording_flag) {
        if (_adaptive_blank_level < BLANK_LEVEL) {
            _adaptive_blank_level = ave_level / 2;
        } else if (ave_level > BLANK_LEVEL) {
            _adaptive_blank_level = BLANK_LEVEL;
        }
        if (_adaptive_severe_blank_level < SEVERE_BLANK_LEVEL) {
            _adaptive_severe_blank_level = ave_level / 2;
        } else if (ave_level > SEVERE_BLANK_LEVEL) {
            _adaptive_severe_blank_level = SEVERE_BLANK_LEVEL;
        }
    } else {
        _adaptive_blank_level = 0;
        _adaptive_severe_blank_level = 0;
    }
    if (ave_level < _adaptive_severe_blank_level) {
        status = (_severe_blank_sec > BLANK_SKIP_SEC) ? blank_status_t::BLANK_SKIP : blank_status_t::BLANK_DETECTED;
        _blank_sec += time_sec;
        _severe_blank_sec += time_sec;
    } else if (ave_level < _adaptive_blank_level || ave_level == 0) {
        status = blank_status_t::BLANK_DETECTED;
        _blank_sec += time_sec;
        _severe_blank_sec = 0.0f;
    } else {
        if (_blank_scan_sec >= BLANK_REPEAT_PROHIBIT_SEC && _blank_sec > BLANK_SEC) {
            if (_verbose) printf("detected blank end\r\n");
            status = blank_status_t::BLANK_END_DETECTED;
            _blank_scan_sec = 0.0f;
        }
        _blank_sec = 0.0f;
        _severe_blank_sec = 0.0f;
    }
    _blank_scan_sec += time_sec;

    return status;
}

/*--------------------------/
/  Public Member functions
/--------------------------*/

/*-----------------------------/
/  Protected Member functions
/-----------------------------*/
