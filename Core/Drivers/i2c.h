/**
 * @file i2c.h
 * @brief Bringup of and transfers on the I2C buses
 */
#pragma once

#include <stdint.h>

#include "stm32f4xx_hal.h"

#include "device_types.h"


namespace i2c {

    /// Default transfer timeout. Covers a 32 byte transfer at 100 kHz
    inline constexpr uint32_t kTransferTimeoutMs = 4;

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
    DeviceStatus transmit(Bus bus, uint8_t address, const uint8_t* data, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs);

    /// Blocking read from a 7 bit address, as transmit()
    DeviceStatus receive(Bus bus, uint8_t address, uint8_t* data, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs);

    /// Write a register address and read it during one transaction. Same errors as transmit()
    DeviceStatus readRegister(Bus bus, uint8_t address, uint8_t reg, uint8_t* data, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs);

    /// Manually clear the bus. Return false if it failed to clear
    bool recover(Bus bus);

    /// Wrapping count of bus transfers so far
    uint32_t transfers(Bus bus);

    /// Start a background write. False if the bus is down or busy, or the clock is stopped
    bool transmitAsync(Bus bus, uint8_t address, const uint8_t* data, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs);

    /// Start a background read. Same as transmitAsync()
    bool receiveAsync(Bus bus, uint8_t address, uint8_t* data, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs);

    /// Start a background readRegister(). Same as transmitAsync()
    bool readRegisterAsync(Bus bus, uint8_t address, uint8_t reg, uint8_t* data, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs);

    /// True while a background transfer runs
    bool busy(Bus bus);

    /// Outcome of the last background transfer. Set when no longer busy
    DeviceStatus result(Bus bus);

} // namespace i2c
