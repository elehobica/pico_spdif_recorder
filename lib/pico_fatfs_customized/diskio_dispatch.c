/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// FatFs disk I/O dispatched to SPI (tf_card_spi.c) or SDIO (pico_sdio)

#include "ff.h"
#include "diskio.h"
#include "diskio_dispatch.h"

#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "tf_card.h"
#include "sdio_card.h"
#include "sdio_diskio.h"

#define SDIO_INIT_TRIES 3  // tries of SDIO initialization in auto mode

DSTATUS spi_disk_initialize(BYTE drv);
DSTATUS spi_disk_status(BYTE drv);
DRESULT spi_disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count);
DRESULT spi_disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count);
DRESULT spi_disk_ioctl(BYTE drv, BYTE cmd, void* buff);
const pico_fatfs_spi_config_t* spi_disk_get_config(void);

static pico_fatfs_if_t _mode = PICO_FATFS_IF_SPI;
static pico_fatfs_if_t _if = PICO_FATFS_IF_SPI;
static bool _wiring_checked = false;
static bool _wiring = false;
static pico_fatfs_if_t _auto_first = PICO_FATFS_IF_SPI;  // interface tried first in auto mode

void pico_fatfs_set_interface(pico_fatfs_if_t mode)
{
    _mode = mode;
    if (_wiring_checked) _auto_first = _wiring ? PICO_FATFS_IF_SDIO : PICO_FATFS_IF_SPI;
}

pico_fatfs_if_t pico_fatfs_get_interface_mode(void)
{
    return _mode;
}

pico_fatfs_if_t pico_fatfs_get_interface(void)
{
    return _if;
}

bool pico_fatfs_is_sdio_wiring_detected(void)
{
    return _wiring;
}

static bool _is_sdio_pin(uint pin)
{
    return pin == SDIO_CLK_PIN || pin == SDIO_CMD_PIN || (pin >= SDIO_DAT0_PIN && pin < SDIO_DAT0_PIN + 4);
}

static bool _is_spi_pin(const pico_fatfs_spi_config_t* cfg, uint pin)
{
    return pin == cfg->pin_miso || pin == cfg->pin_cs || pin == cfg->pin_sck || pin == cfg->pin_mosi;
}

static void _release_pin(uint pin)
{
    gpio_set_function(pin, GPIO_FUNC_NULL);
    gpio_disable_pulls(pin);
}

// true if drv_pin drives sense_pin both high and low against the opposite pull of sense_pin
// (a floating sense_pin follows its pull and fails one of them, also with RP2350-E9 on pull-down)
static bool _probe_connection(uint drv_pin, uint sense_pin)
{
    bool ok = true;
    gpio_init(drv_pin);
    gpio_disable_pulls(drv_pin);
    gpio_init(sense_pin);
    for (int level = 1; level >= 0; level--) {
        if (level) {
            gpio_pull_down(sense_pin);
        } else {
            gpio_pull_up(sense_pin);
        }
        gpio_put(drv_pin, level);
        gpio_set_dir(drv_pin, GPIO_OUT);
        sleep_us(20);
        if (gpio_get(sense_pin) != (bool)level) ok = false;
    }
    gpio_set_dir(drv_pin, GPIO_IN);
    _release_pin(drv_pin);
    _release_pin(sense_pin);
    return ok;
}

static bool _detect_sdio_wiring(const pico_fatfs_spi_config_t* cfg)
{
    // shared card pins: DO / DAT0 and CS / DAT3, connected to different GPIOs on a board for both
    if (_is_sdio_pin(cfg->pin_miso) || _is_sdio_pin(cfg->pin_cs)) return false;
    return _probe_connection(cfg->pin_miso, SDIO_DAT0_PIN) && _probe_connection(cfg->pin_cs, SDIO_DAT0_PIN + 3);
}

// disconnect pins of the other interface wired to the same card pins
static void _release_spi_pins(const pico_fatfs_spi_config_t* cfg)
{
    const uint pins[4] = {cfg->pin_miso, cfg->pin_cs, cfg->pin_sck, cfg->pin_mosi};
    for (int i = 0; i < 4; i++) {
        if (!_is_sdio_pin(pins[i])) _release_pin(pins[i]);
    }
}

static void _release_sdio_pins(const pico_fatfs_spi_config_t* cfg)
{
    const uint pins[6] = {SDIO_CLK_PIN, SDIO_CMD_PIN, SDIO_DAT0_PIN, SDIO_DAT0_PIN + 1, SDIO_DAT0_PIN + 2, SDIO_DAT0_PIN + 3};
    for (int i = 0; i < 6; i++) {
        if (!_is_spi_pin(cfg, pins[i])) _release_pin(pins[i]);
    }
}

static DSTATUS _init_sdio(BYTE drv, const pico_fatfs_spi_config_t* cfg, int tries)
{
    _release_spi_pins(cfg);
    _if = PICO_FATFS_IF_SDIO;
    DSTATUS st = STA_NOINIT;
    for (int i = 0; i < tries && (st & STA_NOINIT); i++) {
        st = sdio_disk_initialize(drv);
    }
    if (st & STA_NOINIT) _release_sdio_pins(cfg);
    return st;
}

static DSTATUS _init_spi(BYTE drv)
{
    _if = PICO_FATFS_IF_SPI;
    return spi_disk_initialize(drv);  // assigns SPI pins
}

// auto mode:
//   board wired for both (SDIO wiring detected): SDIO, then SPI if failed (e.g. the card was accessed by SPI
//     and stays in SPI mode until power off; SPI is tried first after that)
//   otherwise (SPI-only board or SDIO-only board): SPI, then SDIO if failed (on an SDIO-only board, SPI fails
//     without response as MISO / CS are not wired, and the card stays in SD mode as DAT3 is kept high by
//     its pull-up; SDIO is tried first after SDIO worked)
static DSTATUS _init_auto(BYTE drv, const pico_fatfs_spi_config_t* cfg)
{
    if (!_wiring_checked) {
        _wiring = _detect_sdio_wiring(cfg);
        _wiring_checked = true;
        _auto_first = _wiring ? PICO_FATFS_IF_SDIO : PICO_FATFS_IF_SPI;
    }
    DSTATUS st;
    if (_auto_first == PICO_FATFS_IF_SDIO) {
        st = _init_sdio(drv, cfg, SDIO_INIT_TRIES);
        if (!(st & STA_NOINIT)) return st;
        if (_wiring) _auto_first = PICO_FATFS_IF_SPI;
        return _init_spi(drv);
    }
    st = _init_spi(drv);
    if (!(st & STA_NOINIT) || _wiring) return st;  // with SDIO wiring, SDIO failed already (card in SPI mode)
    st = _init_sdio(drv, cfg, SDIO_INIT_TRIES);
    if (!(st & STA_NOINIT)) {
        _auto_first = PICO_FATFS_IF_SDIO;
        return st;
    }
    _if = PICO_FATFS_IF_SPI;
    return st;
}

DSTATUS disk_initialize(BYTE drv)
{
    const pico_fatfs_spi_config_t* cfg = spi_disk_get_config();
    switch (_mode) {
        case PICO_FATFS_IF_SDIO: return _init_sdio(drv, cfg, 1);
        case PICO_FATFS_IF_AUTO: return _init_auto(drv, cfg);
        default:                 return _init_spi(drv);
    }
}

DSTATUS disk_status(BYTE drv)
{
    return (_if == PICO_FATFS_IF_SDIO) ? sdio_disk_status(drv) : spi_disk_status(drv);
}

DRESULT disk_read(BYTE drv, BYTE* buff, LBA_t sector, UINT count)
{
    return (_if == PICO_FATFS_IF_SDIO) ? sdio_disk_read(drv, buff, sector, count) : spi_disk_read(drv, buff, sector, count);
}

#if FF_FS_READONLY == 0
DRESULT disk_write(BYTE drv, const BYTE* buff, LBA_t sector, UINT count)
{
    return (_if == PICO_FATFS_IF_SDIO) ? sdio_disk_write(drv, buff, sector, count) : spi_disk_write(drv, buff, sector, count);
}
#endif

DRESULT disk_ioctl(BYTE drv, BYTE cmd, void* buff)
{
    return (_if == PICO_FATFS_IF_SDIO) ? sdio_disk_ioctl(drv, cmd, buff) : spi_disk_ioctl(drv, cmd, buff);
}
