/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#include "sdio_wiring.h"

#include "hardware/gpio.h"
#include "pico/stdlib.h"

bool sdio_wiring::detect(uint spi_miso, uint spi_cs, uint sdio_dat0)
{
    // on a board for both, MISO and CS are other GPIOs than DAT0 to DAT3
    auto is_dat_pin = [sdio_dat0](uint pin) { return pin >= sdio_dat0 && pin < sdio_dat0 + 4; };
    if (is_dat_pin(spi_miso) || is_dat_pin(spi_cs)) return false;
    return _probe_connection(spi_miso, sdio_dat0) && _probe_connection(spi_cs, sdio_dat0 + 3);
}

// true if drv_pin drives sense_pin both high and low against the opposite pull of sense_pin
// (a floating sense_pin follows its pull and fails one of them, also with RP2350-E9 on pull-down)
bool sdio_wiring::_probe_connection(uint drv_pin, uint sense_pin)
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
        if (gpio_get(sense_pin) != static_cast<bool>(level)) ok = false;
    }
    gpio_set_dir(drv_pin, GPIO_IN);
    _release_pin(drv_pin);
    _release_pin(sense_pin);
    return ok;
}

void sdio_wiring::_release_pin(uint pin)
{
    gpio_set_function(pin, GPIO_FUNC_NULL);
    gpio_disable_pulls(pin);
}
