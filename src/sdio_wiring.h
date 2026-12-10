/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#pragma once

#include "pico/types.h"

// sdio_wiring is helper class (prohibited to instantiate) to detect the board wired for both SPI and SDIO,
// where the card pins DO / DAT0 and CS / DAT3 are connected to two GPIOs each (SPI MISO and SDIO DAT0,
// SPI CS and SDIO DAT3, through resistors). Called before f_mount() (core0 at boot)
class sdio_wiring final
{
public:
    // === Public class functions ===
    // true if spi_miso is connected to sdio_dat0 and spi_cs to sdio_dat0 + 3. Checked by driving the SPI pin
    // high and low and reading the SDIO pin with the opposite pull, so it works without card and without
    // external pull-ups. The pins are left released (GPIO_FUNC_NULL without pulls), as needed for SDIO on
    // the board for both (otherwise the pulls of the SPI pins disturb the SDIO lines through the resistors)
    static bool detect(uint spi_miso, uint spi_cs, uint sdio_dat0);

protected:
    // === Private class functions ===
    static bool _probe_connection(uint drv_pin, uint sense_pin);
    static void _release_pin(uint pin);

    // === Constructor and Destructor (Prohibit) ===
    sdio_wiring() = delete;
    ~sdio_wiring() = delete;
};
