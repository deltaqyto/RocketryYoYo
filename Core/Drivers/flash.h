/**
 * @file flash.h
 * @brief W25Q128JV 16 MB NOR flash driver
 */
#pragma once

#include <stdint.h>

#include "device_types.h"
#include "spi.h"

/// Byte addressable NOR flash. Addresses are byte offsets from the start of the array
class Flash {
public:
    static constexpr spi::Mode kSpiMode = spi::Mode::k0;

    static constexpr uint32_t kMaxClockHz = 104000000;
    static constexpr uint32_t kCapacityBytes = 16777216;

    /// A program is confined to one page
    static constexpr uint32_t kPageBytes = 256;

    /// Smallest erasable unit
    static constexpr uint32_t kSectorBytes = 4096;

    static constexpr uint32_t kBlockBytes = 65536;

    /// Wake the device and check the JEDEC ID. False if the clock is stopped, the bus is down, or the device did not identify
    bool attach(const spi::Device& device);

    /// Put the device in deep power down and release it
    void detach();

    /// Current driver/device status
    DeviceStatus status() const;

    /// True while a program or erase is running. A device that cannot be reached is read as busy
    bool busy();

    /// Blocking, roughly 200 ns per byte at full clock. Can read across page, sector and block boundaries
    bool read(uint32_t address, uint8_t* data, uint16_t length);

    /// Issue program instruction. False if the range crosses a page boundary. 400 us typical, 3 ms max
    bool program(uint32_t address, const uint8_t* data, uint16_t length);

    /// Issue erase on the sector containing address. 45 ms typical, 400 ms max
    bool eraseSector(uint32_t address);

    /// Issue erase on the block containing address. 150 ms typical, 2s max
    bool eraseBlock(uint32_t address);

    /// Issue erase on the chip. 40s typical, 200s max
    bool eraseChip();

private:
    /// Determine if the device is ready and will accept the address-length pair
    bool accepts(uint32_t address, uint32_t length);

    bool command(uint8_t opcode);

    /// Issue an opcode carrying a 24 bit address
    bool addressedCommand(uint8_t opcode, uint32_t address);

    bool readRegister(uint8_t opcode, uint8_t& value);
    bool writeRegister(uint8_t opcode, uint8_t value);

    bool identify();

    /// Clear array protection bits
    bool unlock();

    /// Arm write enable bit
    bool writeEnable();

    /// Poll the busy flag. False if timeout passes
    bool waitIdle(uint32_t timeout_us);

    /// Device comms frame: Opcode, address and up to one page of payload
    uint8_t frame_[4 + kPageBytes] = {};

    const spi::Device* device_ = nullptr;
    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool attached_ = false;
};
