/**
 * @file i2c.h
 * @brief Bringup of and transfers on the I2C buses
 */
#pragma once

#include <stdint.h>

#include "stm32f4xx_hal.h"

#include "device_types.h"


namespace i2c {

    /// Default transfer timeout. Covers a 32 byte transfer at 100 kHz. Rounded up to whole milliseconds when applied
    inline constexpr uint32_t kTransferTimeoutUs = 4000;

    enum class Bus : uint8_t {
        k1,
        k2,
        k3,
    };

    /// Bring up every I2C bus. False if any bus fails to start
    bool init();

    /// Bring up one I2C peripheral. Can be called again after clearing faults
    bool initBus(Bus bus);

    /// Handle for drivers to transfer on. Null until initBus() has succeeded for that bus
    I2C_HandleTypeDef* handle(Bus bus);

    /// True while the bus is up and its lines are free
    bool ready(Bus bus);

    /// Blocking write to a 7 bit address. kNoResponse if nothing acknowledged, kBusError if the lines were not free or the transfer broke down
    DeviceStatus transmit(Bus bus, uint8_t address, const uint8_t* data, uint16_t length, uint32_t timeout_us = kTransferTimeoutUs);

    /// Blocking read from a 7 bit address, as transmit()
    DeviceStatus receive(Bus bus, uint8_t address, uint8_t* data, uint16_t length, uint32_t timeout_us = kTransferTimeoutUs);

    /// Manually clear the bus. Return false if it failed to clear
    bool recover(Bus bus);

} // namespace i2c
