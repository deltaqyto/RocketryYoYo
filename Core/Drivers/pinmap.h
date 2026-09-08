/**
 * @file pinmap.h
 * @brief Board wiring
 */
#pragma once

#include "stm32f4xx_hal.h"

#include "led.h"

namespace pinmap {

// RGB status LED is wired to PC13/14/15 (hardcoded). Dim during debugging
#ifdef DEBUG
    inline constexpr rgbled::Rgb kLedCalibration{20, 20, 20};
#else
    inline constexpr rgbled::Rgb kLedCalibration{255, 255, 255};
#endif

    /// I2C bus pin struct
    struct I2cPins {
        GPIO_TypeDef* scl_port;
        uint16_t scl_pin;
        GPIO_TypeDef* sda_port;
        uint16_t sda_pin;
    };

    // I2C bus pins
    inline const I2cPins kI2cPins[] = {
        {GPIOB, GPIO_PIN_6, GPIOB, GPIO_PIN_7},
        {GPIOB, GPIO_PIN_10, GPIOB, GPIO_PIN_11},
        {GPIOA, GPIO_PIN_8, GPIOC, GPIO_PIN_9},
    };

} // namespace pinmap
