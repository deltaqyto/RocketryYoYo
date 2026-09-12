/**
 * @file hardware.cpp
 * @brief Configure and establish all hardware
 */
#include "hardware.h"

#include "clock.h"
#include "i2c.h"
#include "led.h"
#include "pinmap.h"
#include "spi.h"

namespace {

    // 4 Hz flash
    constexpr rgbled::Program kLedFault{125, 0, 125, 1, 0};

} // namespace

bool hardware::startDevices() {
    rgbled::setCalibration(pinmap::kLedCalibration);
    rgbled::attach();

    const bool clock_ok = clock::init();

    const bool i2c_ok = i2c::init();

    const bool spi_ok = spi::init();

    const bool ready = clock_ok && i2c_ok && spi_ok;

    rgbled::play(ready ? rgbled::Colour::green : rgbled::Colour::red, ready ? rgbled::kSolid : kLedFault);

    return ready;
}
