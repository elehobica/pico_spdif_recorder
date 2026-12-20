/*------------------------------------------------------/
/ Copyright (c) 2024, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#include <cstdio>

#include "hardware/adc.h"
#include "pico/aon_timer.h"
#include "pico/cyw43_arch.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/util/datetime.h"
#include "pico/util/queue.h"

#include "config_wifi.h"
#include "ConfigParam.h"
#include "version.h"
#include "ff.h"
#include "ntp_client.h"
#include "rec_folder.h"
#include "sdio_card.h"
#include "sdio_wiring.h"
#include "spdif_rx.h"
#include "spdif_rec_wav.h"
#include "tf_card.h"
#ifdef DEBUG_BUILD
#include "wav_file.h"
#endif

bool picoW = false;
static constexpr uint PIN_LED = 25;  // PICO_DEFAULT_LED_PIN of Pico

static constexpr uint8_t PIN_DCDC_PSM_CTRL = 23;
static constexpr uint8_t PIN_PICO_SPDIF_RX_DATA = 15;

static constexpr uint PIN_SWITCH_24BIT      = 6;
static constexpr uint PIN_BUTTON_START_STOP = 7;
// microSD SDIO (optional): CLK / CMD shared with SPI SCK / MOSI, DAT0 - DAT3 on 4 consecutive pins
static constexpr uint PIN_SDIO_CLK  = 2;
static constexpr uint PIN_SDIO_CMD  = 3;
static constexpr uint PIN_SDIO_DAT0 = 8;

enum class main_error_t {
    CYW43_INIT_ERROR = 0,
    WIFI_CONNECTION_ERROR,
    TIMER_ERROR,
    NTP_ERROR,
    FATFS_ERROR,
    FLASH_PROGRAM_ERROR,
    MAIN_LOOP_ABORTED_ERROR,
    REC_FOLDER_ERROR,
    WAV_FILE_ERROR
};

static repeating_timer_t timer;
static constexpr int INTERVAL_BUTTONS_CHECK_MS = 50;
static constexpr int NUM_SIGNAL_FILTER_STEPS = 2;  // 1 ~ 31
static constexpr uint32_t SIGNAL_FILTER_MASK = ((1UL << NUM_SIGNAL_FILTER_STEPS) - 1);
static constexpr int NUM_SIGNALS = 2;
static uint32_t signal_history[NUM_SIGNALS];
static uint32_t signal_history_filtered_pos[NUM_SIGNALS] = {0UL, 0UL};
static uint32_t signal_history_filtered_neg[NUM_SIGNALS] = {~0UL, ~0UL};

static bool core1_running = false;
static BYTE fs_type = 0;
static float card_size_gb = 0.0f;
// max sampling frequency to record: S/PDIF input above it is ignored (treated as no signal)
// raised to 192 KHz after mount by SDIO; SPI is kept at 96 KHz because its bandwidth margin for 192 KHz is not confirmed
static spdif_rx_samp_freq_t max_samp_freq = SAMP_FREQ_96000;
volatile static bool stable_flg = false;
volatile static bool lost_stable_flg = false;
enum class signal_event_t {
    NONE = 0,
    BUTTON_PUSHED,
    SWITCH_ON,
    SWITCH_OFF
};

static inline uint32_t _millis()
{
    return to_ms_since_boot(get_absolute_time());
}

static bool _check_pico_w()
{
    adc_init();
    auto dir = gpio_get_dir(29);
    auto fnc = gpio_get_function(29);
    adc_gpio_init(29);
    adc_select_input(3);
    auto adc29 = adc_read();
    gpio_set_function(29, fnc);
    gpio_set_dir(29, dir);

    dir = gpio_get_dir(25);
    fnc = gpio_get_function(25);
    gpio_init(25);
    gpio_set_dir(25, GPIO_IN);
    auto gp25 = gpio_get(25);
    gpio_set_function(25, fnc);
    gpio_set_dir(25, dir);

    if (gp25) {
        return true; // Can't tell, so assume yes
    } else if (adc29 < 200) {
        return true; // PicoW
    } else {
        return false;
    }
}

static void _set_led(bool flag)
{
    if (picoW) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, flag);
    } else {
        gpio_put(PIN_LED, flag);
    }
}

static void _on_stable_func(spdif_rx_samp_freq_t samp_freq)
{
    // callback function should be returned as quick as possible
    stable_flg = true;
}

static void _on_lost_stable_func()
{
    // callback function should be returned as quick as possible
    lost_stable_flg = true;
}

static void _spdif_rx_init()
{
    spdif_rx_config_t spdif_rx_config = {
        .data_pin = PIN_PICO_SPDIF_RX_DATA,
        .pio_sm = 0,
        .dma_channel0 = 2,
        .dma_channel1 = 3,
        .alarm_pool = alarm_pool_get_default(),
        .flags = SPDIF_RX_FLAGS_ALL
    };

    spdif_rx_set_max_samp_freq(max_samp_freq);
    spdif_rx_start(&spdif_rx_config);
    spdif_rx_set_callback_on_stable(_on_stable_func);
    spdif_rx_set_callback_on_lost_stable(_on_lost_stable_func);
}

static bool _store_config_param()
{
    // spdif_rx must be stopped while programming flash because interrupts on core0 are disabled meanwhile,
    // then spdif_rx DMA ping-pong keeps chaining without being re-configured by its IRQ handler and overruns its buffer
    uint32_t status = save_and_disable_interrupts();
    spdif_rx_end();
    restore_interrupts(status);

    bool result = ConfigParam::instance().finalize();

    status = save_and_disable_interrupts();
    _spdif_rx_init();
    restore_interrupts(status);

    return result;
}

static const char* _board_name()
{
    if (picoW) {
#if defined(RASPBERRYPI_PICO2_W)
        return "Pico 2 W";
#else
        return "Pico W";
#endif
    }
    return "Pico";
}

static const char* _fs_type_name()
{
    return (fs_type == FS_FAT12) ? "FAT12" :
           (fs_type == FS_FAT16) ? "FAT16" :
           (fs_type == FS_FAT32) ? "FAT32" :
           (fs_type == FS_EXFAT) ? "exFAT" : "unknown format";
}

static void _print_card_info()
{
    printf(" card info: %s %7.2f GB (GB = 1E9 Bytes)\r\n", _fs_type_name(), card_size_gb);
    if (pico_fatfs_get_active_interface() == PICO_FATFS_ACTIVE_SDIO) {
        unsigned delay;
        bool bypass;
        sdio_get_rx_timing(&delay, &bypass);
        // passed: bit i for rx timing index i = delay * 2 + bypass
        printf(" card interface: SDIO 4-bit %5.2f MHz %s (rx delay %u, bypass %d, passed 0x%x)\r\n", sdio_get_clock_hz() * 1e-6,
               sdio_is_high_speed() ? "HS" : "DS", delay, bypass ? 1 : 0, sdio_get_rx_calib_pass());
    } else {
        printf(" card interface: SPI %5.2f MHz\r\n", pico_fatfs_get_clk_fast_freq() * 1e-6);
    }
}

static bool _fatfs_init()
{
    static FATFS fs;  // must be static because FATFS keeps referring to it after mount

    // FATFS configuration: SPI on GP2 - GP5, SDIO on GP2 (CLK), GP3 (CMD) and GP8 - GP11 (DAT0 - DAT3)
    // (GP6 / GP7 are used for the switch and the button, so the SDIO default of pico_fatfs is not used)
    pico_fatfs_spi_config_t fatfs_spi_config = {
        spi0,
        CLK_SLOW_DEFAULT,
        CLK_FAST_DEFAULT,
        PIN_SPI0_MISO_DEFAULT,
        PIN_SPI0_CS_DEFAULT,
        PIN_SPI0_SCK_DEFAULT,
        PIN_SPI0_MOSI_DEFAULT,
        true  // use internal pullup
    };
    pico_fatfs_set_spi_config(&fatfs_spi_config);
    pico_fatfs_sdio_config_t fatfs_sdio_config = {
        pio1,  // pio0 is used by pico_spdif_rx (SDIO needs 30 of 32 instructions)
        SDIO_CLK_FAST_DEFAULT,  // upper limit of SD clock
        PIN_SDIO_CLK,
        PIN_SDIO_CMD,
        PIN_SDIO_DAT0,
        true,  // High Speed if supported
        true   // use internal pullup
    };
    if (!pico_fatfs_set_sdio_config(&fatfs_sdio_config)) {
        printf("ERROR: invalid SDIO configuration\r\n");
    }

    // board for both (MISO / CS also wired to DAT0 / DAT3): SDIO, then SPI if SDIO fails
    //   (e.g. the card was accessed by SPI and stays in SPI mode until power off)
    // otherwise (SPI-only board or SDIO-only board): SPI, then SDIO if SPI fails (on an SDIO-only board,
    //   SPI fails without response as MISO / CS are not wired, and the card stays in SD mode as DAT3 is
    //   kept high by its pull-up)
    const bool wiring = sdio_wiring::detect(fatfs_spi_config.pin_miso, fatfs_spi_config.pin_cs, PIN_SDIO_DAT0);

    // Mount FATFS
    FRESULT fr;
    for (int i = 0; i < 5; i++) {
        pico_fatfs_set_interface(wiring ? PICO_FATFS_IF_AUTO : PICO_FATFS_IF_SPI);
        fr = f_mount(&fs, "", 1);
        if (fr == FR_OK) { break; }
        pico_fatfs_reboot_spi();  // nothing if SPI is not initialized
        if (!wiring) {
            pico_fatfs_set_interface(PICO_FATFS_IF_SDIO);
            fr = f_mount(&fs, "", 1);
            if (fr == FR_OK) { break; }
        }
    }
    const bool sdio = (pico_fatfs_get_active_interface() == PICO_FATFS_ACTIVE_SDIO);
    if (wiring && fr == FR_OK && !sdio) {
        // the card stays in SPI mode until power off once accessed by SPI (e.g. by SPI firmware)
        printf("SDIO wiring detected, but SDIO failed: fall back to SPI (power cycle to use SDIO)\r\n");
    }
    if (fr != FR_OK) {
        printf("FATFS mount error %d\r\n", fr);
        return false;
    }
    printf("FATFS mount ok (%s)\r\n", sdio ? "SDIO" : "SPI");
    if (sdio) {
        max_samp_freq = SAMP_FREQ_192000;
        spdif_rx_set_max_samp_freq(max_samp_freq);
    }

    // Print card info
    fs_type = fs.fs_type;
    card_size_gb = static_cast<float>(fs.csize * fs.n_fatent * 512E-9);

    return true;
}

static void _core1_process()
{
    core1_running = true;
    flash_safe_execute_core_init();  // no access to flash on core1

    spdif_rec_wav::record_process_loop();
    core1_running = false;
}

static void _warn_rf64_wav_unavailable()
{
    if (spdif_rec_wav::get_support_rf64_wav() && fs_type != FS_EXFAT) {
        printf("WARNING: RF64 WAV is not available on FAT32, WAV will be split at 4 GB\r\n");
    }
}

static void _show_help(const bits_per_sample_t bits_per_sample)
{
    printf("---------------------------\r\n");
    printf(" pico_spdif_recorder ver. %s\r\n", APP_VERSION);
    printf(" board: %s\r\n", _board_name());
    _print_card_info();
    printf("---------------------------\r\n");
    printf(" bit resolution:   %d bits\r\n", static_cast<int>(bits_per_sample));
    printf(" max samp freq:    %5.1f KHz\r\n", static_cast<float>(max_samp_freq) * 1e-3f);
    printf(" auto blank split: %s\r\n", spdif_rec_wav::get_auto_blank_split() ? "on" : "off");
    printf(" RF64 WAV:         %s\r\n", spdif_rec_wav::get_support_rf64_wav() ? "on" : "off");
    printf(" verbose:          %s\r\n", spdif_rec_wav::get_verbose() ? "on" : "off");
    printf(" folder to rec:    %03d\r\n", spdif_rec_wav::get_folder());
    printf(" suffix to rec:    %03d\r\n", spdif_rec_wav::get_suffix());
#ifdef DEBUG_BUILD
    printf(" [debug build]\r\n");
    printf(" [test] preset:    %lu MB\r\n", static_cast<unsigned long>(wav_file::get_test_preset_mbytes()));
#endif
    printf("---------------------------\r\n");
    printf("[serial interface help]\r\n");
    printf(" ' ' to start/stop recording\r\n");
    printf(" 'r' to switch 16/24 bits\r\n");
    printf(" 's' to manual split (*1)\r\n");
    printf(" 'b' to toggle auto blank split (*3)\r\n");
    printf(" 'f' to toggle RF64 WAV (*2)\r\n");
    printf(" 'v' to toggle verbose\r\n");
#ifdef DEBUG_BUILD
    printf(" 'p' [test] next preset size of the first file of recording, applied once (0 / 1024 / 2048 / 3072 / 4080 MB)\r\n");
#endif
    if (picoW) {
        printf(" 'w' to configure wifi (*2)\r\n");
    }
    printf(" 'h' to show this help\r\n");
    printf("  (*1) only while recording\r\n");
    printf("  (*2) only while not recording\r\n");
    printf("  (*3) persistence pending while recording\r\n");
    printf("---------------------------\r\n");
    _warn_rf64_wav_unavailable();
}

static void _led_blink_during_wait()
{
    _set_led((_millis() / 100) % 2 == 0);
    if (getchar_timeout_us(1) != PICO_ERROR_TIMEOUT) {
        printf("can't accept any commands during background file process\r\n");
        while (getchar_timeout_us(1) != PICO_ERROR_TIMEOUT) {};  // Discard any input.
    }
    sleep_ms(10);
}

static signal_event_t _scan_buttons()
{
    signal_event_t event;
    uint32_t signal[NUM_SIGNALS] = {
        gpio_get(PIN_SWITCH_24BIT),
        gpio_get(PIN_BUTTON_START_STOP)
    };
    for (int i = 0; i < NUM_SIGNALS; i++) {
        signal_history[i] = (signal_history[i] << 1) | (signal[i] & 0b1);
        if ((signal_history[i] & SIGNAL_FILTER_MASK) == SIGNAL_FILTER_MASK) {
            signal_history_filtered_pos[i] = (signal_history_filtered_pos[i] << 1) | 0b1;
            signal_history_filtered_neg[i] = (signal_history_filtered_neg[i] << 1) | 0b1;
        } else if ((signal_history[i] & SIGNAL_FILTER_MASK) == 0x0) {
            signal_history_filtered_pos[i] = (signal_history_filtered_pos[i] << 1) | 0b0;
            signal_history_filtered_neg[i] = (signal_history_filtered_neg[i] << 1) | 0b0;
        } else {
            signal_history_filtered_pos[i] = (signal_history_filtered_pos[i] << 1) | (signal_history_filtered_pos[i] & 0b1);
            signal_history_filtered_neg[i] = (signal_history_filtered_neg[i] << 1) | (signal_history_filtered_neg[i] & 0b1);
        }
    }
    if ((signal_history_filtered_pos[0] & 0b11) == 0b10) {
        event = signal_event_t::SWITCH_ON;
    } else if ((signal_history_filtered_neg[0] & 0b11) == 0b01) {
        event = signal_event_t::SWITCH_OFF;
    } else if ((signal_history_filtered_pos[1] & 0b11) == 0b10) {
        event = signal_event_t::BUTTON_PUSHED;
    } else {
        event = signal_event_t::NONE;
    }
    return event;
}

static void _toggle_start_stop(const bits_per_sample_t bits_per_sample, bool& wait_sync, bool& user_standy, bool& standby_repeat)
{
    if (spdif_rec_wav::is_standby()) {
        if (user_standy) {
            printf("cancelled\r\n");
            spdif_rec_wav::end_recording();
            user_standy = false;
            standby_repeat = false;
        } else {
            // no command needed because already in standby
            printf("start when sound detected\r\n");
            user_standy = true;
            standby_repeat = true;
        }
    } else if (spdif_rec_wav::is_recording()) {
        spdif_rec_wav::end_recording();
        user_standy = false;
        standby_repeat = false;
    } else if (wait_sync) {
        printf("wait_sync cancelled\r\n");
        wait_sync = false;
        user_standy = false;
        standby_repeat = false;
    } else if (spdif_rx_get_state() == SPDIF_RX_STATE_STABLE) {
        printf("start when sound detected\r\n");
        spdif_rec_wav::start_recording(bits_per_sample, true);  // standby start
        wait_sync = false;
        user_standy = true;
        standby_repeat = true;
    } else {
        printf("start when stable sync detected\r\n");
        wait_sync = true;
        user_standy = true;
        standby_repeat = true;
    }
}

static void _toggle_bit_resolution(bits_per_sample_t& bits_per_sample)
{
    if (bits_per_sample == bits_per_sample_t::_16BITS) {
        bits_per_sample = bits_per_sample_t::_24BITS;
    } else {
        bits_per_sample = bits_per_sample_t::_16BITS;
    }
}

static bool _connect_wifi(const std::string& ssid, const std::string& pass, const int retry = 3)
{
    printf("... connecting Wi-Fi\r\n");

    cyw43_arch_enable_sta_mode();
    for (int i = 0; i < retry; i++) {
        int err = cyw43_arch_wifi_connect_async(ssid.c_str(), pass.c_str(), CYW43_AUTH_WPA2_AES_PSK);
        if (err) {
            printf("failed to start connect: %d (err=%d)\r\n", i, err);
            continue;
        }
        absolute_time_t deadline = make_timeout_time_ms(10000);
        int status = CYW43_LINK_DOWN;
        while (!time_reached(deadline)) {
            // heartbeat (50 ms ON / 950 ms OFF) driven from main thread to avoid SPI race with cyw43
            _set_led((_millis() % 1000) < 50);
            status = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
            if (status == CYW43_LINK_UP) break;
            if (status < 0) break;
            cyw43_arch_poll();
            sleep_ms(10);
        }
        if (status == CYW43_LINK_UP) {
            _set_led(false);
            printf("connected\r\n");
            return true;
        }
        printf("failed to connect: %d (status=%d)\r\n", i, status);
    }
    _set_led(false);
    return false;
}

static void _led_disp_error(const main_error_t error, const bool forever = false)
{
    int n = static_cast<int>(error) + 5;  // start from blink 5 times
    while (true) {
        for (int i = 0; i < n*2; i++) {
            _set_led(false);
            sleep_ms(200);
            if (i < n) _set_led(true);
            sleep_ms(200);
        }
        if (!forever) break;
    }
}

int main()
{
    int count = 0;
    bool wait_sync = false;
    bool user_standy = false;
    bool standby_repeat = true;
    bits_per_sample_t bits_per_sample = bits_per_sample_t::_16BITS;
    bool auto_blank_split_store_pending = false;
    int chr;
    // default RTC time
     struct tm t_rtc = {};
     t_rtc.tm_year  = 2024 - 1900,
     t_rtc.tm_mon   = 1 - 1,
     t_rtc.tm_mday  = 1,
     t_rtc.tm_hour  = 0,
     t_rtc.tm_min   = 0,
     t_rtc.tm_sec   = 0,
     t_rtc.tm_isdst = -1,

    stdio_init_all();
    picoW = _check_pico_w();

    ConfigParam& cfgParam = ConfigParam::instance();
    cfgParam.initialize();

    // serial connection waiting (max 1 sec)
    while (!stdio_usb_connected() && _millis() < 1000) {
        sleep_ms(100);
    }
    printf("\r\n");

    // print configuration parameters in flash
    //cfgParam.printInfo();

    // DCDC PSM control
    // 0: PFM mode (best efficiency)
    // 1: PWM mode (improved ripple)
    gpio_init(PIN_DCDC_PSM_CTRL);
    gpio_set_dir(PIN_DCDC_PSM_CTRL, GPIO_OUT);
    gpio_put(PIN_DCDC_PSM_CTRL, 1); // PWM mode for less Audio noise

    // Button/Switch
    gpio_init(PIN_BUTTON_START_STOP);
    gpio_set_dir(PIN_BUTTON_START_STOP, GPIO_IN);
    gpio_pull_up(PIN_BUTTON_START_STOP);
    gpio_init(PIN_SWITCH_24BIT);
    gpio_set_dir(PIN_SWITCH_24BIT, GPIO_IN);
    gpio_pull_up(PIN_SWITCH_24BIT);

    // spdif_rx initialize
    _spdif_rx_init();

    // Pico / Pico W dependencies
    // cyw43_arch_init() needs to be done after _spdif_rx_init() (by unknown reason)
    if (picoW) {
        if (cyw43_arch_init()) {  // this is needed for driving LED
            printf("cyw43 init failed\r\n");
            _led_disp_error(main_error_t::CYW43_INIT_ERROR, true);
            return 1;
        }
        printf("%s\r\n", _board_name());
        const auto& ssid = cfgParam.P_CFG_WIFI_SSID.get();
        const auto& pass = cfgParam.P_CFG_WIFI_PASS.get();
        // connect Wi-Fi to get time by NTP
        if (ssid.length() > 0 && pass.length() > 0) {
            if (_connect_wifi(ssid, pass)) {
                if (!run_ntp("UTC+0", t_rtc)) {
                    printf("ERROR: failed NTP sync\r\n");
                    _led_disp_error(main_error_t::NTP_ERROR);
                }
            } else {
                printf("ERROR: failed Wi-Fi connection: %s\r\n", ssid.c_str());
                _led_disp_error(main_error_t::WIFI_CONNECTION_ERROR);
            }
        } else {
            printf("No Wi-Fi SSID information. Skip Wi-Fi connection for NTP\r\n");
        }
    } else {
        printf("board: %s\r\n", _board_name());
        // LED
        gpio_init(PIN_LED);
        gpio_set_dir(PIN_LED, GPIO_OUT);
    }
    _set_led(false);

    // RTC
    aon_timer_start_calendar(&t_rtc);

    // FATFS initialize
    if (!_fatfs_init()) {
        _led_disp_error(main_error_t::FATFS_ERROR, true);
        return 1;
    }

    // folder to record for this boot
    int folder_num;
    if (!rec_folder::setup(folder_num)) {
        _led_disp_error(main_error_t::REC_FOLDER_ERROR, true);
        return 1;
    }
    spdif_rec_wav::set_folder(folder_num);

    spdif_rec_wav::set_auto_blank_split(cfgParam.P_CFG_AUTO_BLANK_SPLIT.get());
    spdif_rec_wav::set_support_rf64_wav(cfgParam.P_CFG_SUPPORT_RF64_WAV.get());
    spdif_rec_wav::set_wait_grant_func(_led_blink_during_wait);
    // spdif_rec_wav process runs on Core1
    multicore_reset_core1();
    multicore_launch_core1(_core1_process);

    sleep_ms(500);  // wait for FATFS to be mounted

    // write the first line of the log file now: the log file takes its first cluster at the first write,
    // which would fragment the WAV file being recorded if it happened during recording (e.g. at the first split)
    {
        char card_if[48];
        if (pico_fatfs_get_active_interface() == PICO_FATFS_ACTIVE_SDIO) {
            snprintf(card_if, sizeof(card_if), "SDIO 4-bit %5.2f MHz %s", sdio_get_clock_hz() * 1e-6, sdio_is_high_speed() ? "HS" : "DS");
        } else {
            snprintf(card_if, sizeof(card_if), "SPI %5.2f MHz", pico_fatfs_get_clk_fast_freq() * 1e-6);
        }
        spdif_rec_wav::log_printf("boot: pico_spdif_recorder ver. %s, board: %s, card: %s %.2f GB, %s\r\n",
                                  APP_VERSION, _board_name(), _fs_type_name(), card_size_gb, card_if);
        spdif_rec_wav::process_log_file();  // core1 is idle: written without waiting for grant
    }

    // Discard any input.
    while (getchar_timeout_us(1) != PICO_ERROR_TIMEOUT) {};

    bits_per_sample = gpio_get(PIN_SWITCH_24BIT) ? bits_per_sample_t::_16BITS : bits_per_sample_t::_24BITS;
    _show_help(bits_per_sample);

    while (true) {
        if (!core1_running) {
            printf("ERROR: spdif_rec_wav process_loop exit\r\n");
            break;
        }
        // store auto blank split setting to flash only while not recording (flash program stalls core1)
        if (auto_blank_split_store_pending && !spdif_rec_wav::is_standby() && !spdif_rec_wav::is_recording()) {
            auto_blank_split_store_pending = false;
            bool auto_blank_split = spdif_rec_wav::get_auto_blank_split();
            if (auto_blank_split != cfgParam.P_CFG_AUTO_BLANK_SPLIT.get()) {
                cfgParam.P_CFG_AUTO_BLANK_SPLIT.set(auto_blank_split);
                if (!_store_config_param()) {
                    printf("ERROR: failed to store auto blank split configuration to flash\r\n");
                    _led_disp_error(main_error_t::FLASH_PROGRAM_ERROR);
                }
            }
        }
        // recording (or standby) stopped by core1 because wav file couldn't be created
        if (spdif_rec_wav::take_wav_file_error()) {
            wait_sync = false;
            user_standy = false;
            standby_repeat = false;
            _led_disp_error(main_error_t::WAV_FILE_ERROR);
        }
        if (stable_flg) {
            stable_flg = false;
            printf("detected stable sync @ %d Hz\r\n", spdif_rx_get_samp_freq());
            if (wait_sync) {
                printf("start when sound detected\r\n");
                spdif_rec_wav::start_recording(bits_per_sample, true);  // standby start
                wait_sync = false;
                user_standy = true;
            }
        }
        if (lost_stable_flg) {
            lost_stable_flg = false;
            printf("lost stable sync. waiting for signal\r\n");
            if (spdif_rec_wav::is_standby() || spdif_rec_wav::is_recording()) {
                spdif_rec_wav::end_recording();
                wait_sync = standby_repeat;
                user_standy = false;
            }
        }
        signal_event_t event = _scan_buttons();
        if (event == signal_event_t::BUTTON_PUSHED) {
            _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
        } else if (event == signal_event_t::SWITCH_ON) {
            if (bits_per_sample != bits_per_sample_t::_24BITS) {
                if (spdif_rec_wav::is_standby() || spdif_rec_wav::is_recording()) {
                    _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
                    bits_per_sample = bits_per_sample_t::_24BITS;
                    sleep_ms(100);
                    _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
                } else {
                    bits_per_sample = bits_per_sample_t::_24BITS;
                }
            }
            printf("bit resolution: %d bits\r\n", bits_per_sample);
        } else if (event == signal_event_t::SWITCH_OFF) {
            if (bits_per_sample != bits_per_sample_t::_16BITS) {
                if (spdif_rec_wav::is_standby() || spdif_rec_wav::is_recording()) {
                    _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
                    bits_per_sample = bits_per_sample_t::_16BITS;
                    sleep_ms(100);
                    _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
                } else {
                    bits_per_sample = bits_per_sample_t::_16BITS;
                }
            }
            printf("bit resolution: %d bits\r\n", bits_per_sample);
        } else if ((chr = getchar_timeout_us(1)) != PICO_ERROR_TIMEOUT) {
            char c = static_cast<char>(chr);
            if (c == ' ') {
                _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
            } else if (c == 'r') {
                if (spdif_rec_wav::is_standby() || spdif_rec_wav::is_recording()) {
                    _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
                    _toggle_bit_resolution(bits_per_sample);
                    sleep_ms(100);
                    _toggle_start_stop(bits_per_sample, wait_sync, user_standy, standby_repeat);
                } else {
                    _toggle_bit_resolution(bits_per_sample);
                }
                printf("bit resolution: %d bits\r\n", bits_per_sample);
            } else if (c == 's') {
                if (spdif_rec_wav::is_recording()) {
                    spdif_rec_wav::split_recording(bits_per_sample);
                }
            } else if (c == 'b') {
                bool auto_blank_split = !spdif_rec_wav::get_auto_blank_split();
                spdif_rec_wav::set_auto_blank_split(auto_blank_split);
                printf("auto blank split: %s\r\n", auto_blank_split ? "on" : "off");
                auto_blank_split_store_pending = true;
            } else if (c == 'f') {
                if (!spdif_rec_wav::is_standby() && !spdif_rec_wav::is_recording()) {
                    bool support_rf64_wav = !spdif_rec_wav::get_support_rf64_wav();
                    spdif_rec_wav::set_support_rf64_wav(support_rf64_wav);
                    printf("RF64 WAV: %s\r\n", support_rf64_wav ? "on" : "off");
                    _warn_rf64_wav_unavailable();
                    cfgParam.P_CFG_SUPPORT_RF64_WAV.set(support_rf64_wav);
                    if (!_store_config_param()) {
                        printf("ERROR: failed to store RF64 WAV configuration to flash\r\n");
                        _led_disp_error(main_error_t::FLASH_PROGRAM_ERROR);
                    }
                }
#ifdef DEBUG_BUILD
            } else if (c == 'p') {
                // [test] emulate a long recording by presetting the first file of recording (prepared at standby start)
                // 4080 MB: 15 MB before the forced split at 4 GB without RF64 (MAX_TOTAL_BYTES = 4095 MB)
                static constexpr uint32_t PRESET_MBYTES[] = {0, 1024, 2048, 3072, 4080};
                static constexpr int NUM_PRESETS = sizeof(PRESET_MBYTES) / sizeof(PRESET_MBYTES[0]);
                int idx = 0;
                while (idx < NUM_PRESETS && PRESET_MBYTES[idx] != wav_file::get_test_preset_mbytes()) idx++;
                const uint32_t mbytes = PRESET_MBYTES[(idx + 1) % NUM_PRESETS];
                wav_file::set_test_preset_mbytes(mbytes);
                printf("[test] preset: %lu MB (applied once to the file prepared at next standby start)\r\n", static_cast<unsigned long>(mbytes));
#endif
            } else if (c == 'v') {
                bool verbose = !spdif_rec_wav::get_verbose();
                spdif_rec_wav::set_verbose(verbose);
                printf("verbose: %s\r\n", verbose ? "on" : "off");
            } else if (c == 'w' && picoW) {
                if (!spdif_rec_wav::is_standby() && !spdif_rec_wav::is_recording()) {
                    std::string ssid, pass;
                    if (config_wifi(ssid, pass)) {
                        // trial to connect Wi-Fi
                        if (_connect_wifi(ssid, pass)) {
                            // store to flash
                            cfgParam.P_CFG_WIFI_SSID.set(ssid);
                            cfgParam.P_CFG_WIFI_PASS.set(pass);
                            if (_store_config_param()) {
                                printf("Wi-Fi configuration stored to flash\r\n");
                                if (run_ntp("UTC+0", t_rtc)) {
                                    aon_timer_set_time_calendar(&t_rtc);
                                }
                            } else {
                                printf("ERROR: failed to store Wi-Fi configuration to flash\r\n");
                                _led_disp_error(main_error_t::FLASH_PROGRAM_ERROR);
                            }
                        } else {
                            printf("ERROR: failed Wi-Fi connection: %s\r\n", ssid.c_str());
                            _led_disp_error(main_error_t::WIFI_CONNECTION_ERROR);
                        }
                    }
                }
            } else if (c == 'h') {
                _show_help(bits_per_sample);
            }
            // Discard any input of the rest.
            while (getchar_timeout_us(1) != PICO_ERROR_TIMEOUT) {};
        }
        if (spdif_rec_wav::is_recording()) {
            _set_led((_millis() / 500) % 2 == 0);  // recording: 0.5 s blink
        } else {
            _set_led(true);  // stand-by: steady ON
        }

        // background file process on core0
        spdif_rec_wav::process_wav_file_cmd();
        spdif_rec_wav::process_log_file();

        tight_loop_contents();
        sleep_ms(10);
        count++;
    }

    sleep_ms(1000);  // time to output something to serial

    _led_disp_error(main_error_t::MAIN_LOOP_ABORTED_ERROR, true);

    return 0;
}
