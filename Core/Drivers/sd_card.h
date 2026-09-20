/**
 * @file sd_card.h
 * @brief SD card block driver over SPI
 *
 * SDHC and SDXC only, addressed in 512 byte blocks.
 */
#pragma once

#include <stdint.h>

#include "device_types.h"
#include "spi.h"

class SdCard {
public:
    static constexpr spi::Mode kSpiMode = spi::Mode::k0;
    static constexpr uint32_t kIdentifyClockHz = 400000;
    static constexpr uint32_t kMaxClockHz = 25000000;

    static constexpr uint32_t kBlockBytes = 512;

    /// False if the clock is stopped, no card answered, or it is standard capacity
    bool attach(const spi::Device& identify, const spi::Device& device);

    /// Release the card
    void detach();

    /// Status of last transfer attempt
    DeviceStatus status() const;

    /// Card capacity in blocks
    uint32_t blockCount() const;

    /// True for working cards (or unreachable)
    bool busy();

    /// Blocking read of consecutive blocks
    bool read(uint32_t block, uint8_t* data, uint16_t count);

    /// Blocking write of consecutive blocks. Last transaction is not blocked
    bool write(uint32_t block, const uint8_t* data, uint16_t count);

private:
    /// Check if block count is appropriate and card is ready
    bool accepts(uint32_t block, uint16_t count);

    /// Hold select down
    bool open();

    /// Release select and clock the bus
    void close();

    uint8_t exchange(uint8_t out);

    /// Send a command frame and collect R1. False if no response
    bool command(uint8_t index, uint32_t argument, uint8_t& r1);

    /// Send CMD55
    bool appCommand(uint8_t index, uint32_t argument, uint8_t& r1);

    void readTrailing(uint32_t& value);

    /// Wait for the card to let go of data lines
    bool waitReady(uint32_t timeout_us);

    /// Read a full data block
    bool readData(uint8_t* data, uint16_t length);

    /// Write a full data block
    bool writeData(const uint8_t* data, uint8_t token);

    /// CMD0 to set spi mode
    bool goIdle();

    /// CMD8 to determine v2 card
    bool checkInterface();

    /// ACMD41 until the card leaves idle mode
    bool initialise();

    /// CMD58 for block addressing flag
    bool checkCapacity();

    /// CMD9 for the size in the CSD
    bool readCapacity();

    const spi::Device* device_ = nullptr;
    uint32_t block_count_ = 0;
    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool attached_ = false;
};
