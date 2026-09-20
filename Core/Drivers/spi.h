/**
 * @file spi.h
 * @brief Bringup of and transfers on the SPI buses
 */
#pragma once

#include <stdint.h>

#include "stm32f4xx_hal.h"

#include "device_types.h"


namespace spi {

    /// ms to wait before declaring a bus fault
    inline constexpr uint32_t kTransferTimeoutMs = 10;

    enum class Bus : uint8_t {
        k1,
        k3,
    };

    /// Clock polarity and phase
    enum class Mode : uint8_t {
        k0, ///< idle low, sampled on the leading edge
        k1, ///< idle low, sampled on the trailing edge
        k2, ///< idle high, sampled on the leading edge
        k3, ///< idle high, sampled on the trailing edge
    };

    /// Bring up every relevant SPI bus. False if any bus fails to start
    bool init();

    /// Bring up one SPI peripheral.
    bool initBus(Bus bus);

    /// True while the bus is online
    bool ready(Bus bus);

    /// A device allocation on a SPI bus
    class Device {
    public:
        /// Provided clock hz is the maximum allowed value, actual will be lower to fit prescaler limits
        constexpr Device(Bus bus, GPIO_TypeDef* cs_port, uint16_t cs_pin, Mode mode, uint32_t clock_hz)
            : bus_(bus),
              cs_port_(cs_port),
              cs_pin_(cs_pin),
              clock_hz_(clock_hz),
              mode_(mode) {
        }

        /// Prepare CS and ensure bus configuration can be used
        bool attach() const;

        /// Read back the actual clock rate used on the bus
        uint32_t clockHz() const;

        /// Full duplex transfer under one transaction, both sides sending `length` bytes
        DeviceStatus transfer(const uint8_t* tx, uint8_t* rx, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs) const;

        /// Write out `length` bytes
        DeviceStatus write(const uint8_t* data, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs) const;

        /// Read in `length` bytes
        DeviceStatus read(uint8_t* rx, uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs) const;

        /// Write then read under one transaction, avoids needing to pad a register address out to following burst length
        DeviceStatus writeThenRead(const uint8_t* tx, uint16_t tx_length, uint8_t* rx, uint16_t rx_length, uint32_t timeout_ms = kTransferTimeoutMs) const;

        /// Keep the chip select held down. False if another device holds the bus
        bool hold() const;

        /// Release the chip select
        void release() const;

        /// Clock out 0xFF bytes with the chip select left up. Refused while the bus is held
        DeviceStatus idleClocks(uint16_t length, uint32_t timeout_ms = kTransferTimeoutMs) const;

    private:
        /// Reconfigure the bus for use by the device
        bool configure() const;

        /// Configure the bus and drive the chip select down. kBusError if another device holds the bus
        DeviceStatus beginFrame() const;

        /// Raise the chip select. Left down while this device holds it
        void endFrame() const;

        Bus bus_;
        GPIO_TypeDef* cs_port_;
        uint16_t cs_pin_;
        uint32_t clock_hz_;
        Mode mode_;
    };

} // namespace spi
