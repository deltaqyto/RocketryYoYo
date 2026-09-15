/**
 * @file flash.cpp
 * @brief W25Q128JV 16 MB NOR flash driver
 */
#include "flash.h"

#include "clock.h"

namespace {

    constexpr uint8_t kCmdWriteEnable = 0x06;
    constexpr uint8_t kCmdReadStatus1 = 0x05;
    constexpr uint8_t kCmdReadStatus2 = 0x35;
    constexpr uint8_t kCmdReadStatus3 = 0x15;
    constexpr uint8_t kCmdWriteStatus1 = 0x01;
    constexpr uint8_t kCmdWriteStatus2 = 0x31;
    constexpr uint8_t kCmdWriteStatus3 = 0x11;
    constexpr uint8_t kCmdFastRead = 0x0B;
    constexpr uint8_t kCmdPageProgram = 0x02;
    constexpr uint8_t kCmdEraseSector = 0x20;
    constexpr uint8_t kCmdEraseBlock = 0xD8;
    constexpr uint8_t kCmdEraseChip = 0xC7;
    constexpr uint8_t kCmdPowerDown = 0xB9;
    constexpr uint8_t kCmdReleasePowerDown = 0xAB;
    constexpr uint8_t kCmdJedecId = 0x9F;

    constexpr uint8_t kBusyBit = 0x01;
    constexpr uint8_t kWriteEnableBit = 0x02;

    constexpr uint8_t kJedecId[] = {0xEF, 0x70, 0x18};
    constexpr uint16_t kJedecBytes = sizeof(kJedecId);

    /// SRP, SEC, TB and BP2:0 in Status 1
    constexpr uint8_t kStatus1Protect = 0xFC;

    /// SRL, QE and CMP in Status 2
    constexpr uint8_t kStatus2Protect = 0x43;

    /// WPS in Status 3
    constexpr uint8_t kStatus3Protect = 0x04;

    /// Size of an opcode plus 24 bit address
    constexpr uint16_t kAddressBytes = 4;

    /// Fast read mode requires a dummy byte after address
    constexpr uint16_t kFastReadBytes = kAddressBytes + 1;

    /// From datasheet, 3 us from release
    constexpr uint32_t kWakeUs = 3;

    /// From datasheet, upper bound on nonvolatile writes
    constexpr uint32_t kStatusWriteUs = 15000;

    /// Generous allowance beyond bus timeout. Counted per KB of read
    constexpr uint32_t kReadTimeoutMsPerKb = 2;

    struct Protection {
        uint8_t read;
        uint8_t write;
        uint8_t mask;
    };

    constexpr Protection kProtection[] = {
        {kCmdReadStatus1, kCmdWriteStatus1, kStatus1Protect},
        {kCmdReadStatus2, kCmdWriteStatus2, kStatus2Protect},
        {kCmdReadStatus3, kCmdWriteStatus3, kStatus3Protect},
    };

    constexpr uint32_t kProtectionCount = sizeof(kProtection) / sizeof(kProtection[0]);

} // namespace

bool Flash::attach(const spi::Device& device) {
    detach();

    device_ = &device;

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    // detach() leaves the part in deep power down, which needs to be cleared
    if (!command(kCmdReleasePowerDown)) {
        return false;
    }

    clock::delayUs(kWakeUs);

    // identify() sets kNoResponse or kWrongDevice
    if (!identify()) {
        return false;
    }

    if (!unlock()) {
        return false;
    }

    attached_ = true;
    status_ = DeviceStatus::kOk;

    return true;
}

void Flash::detach() {
    // Enter deep power down
    if (device_ != nullptr && attached_) {
        command(kCmdPowerDown);
    }

    attached_ = false;
    device_ = nullptr;
    status_ = DeviceStatus::kNotAttached;
}

DeviceStatus Flash::status() const {
    return status_;
}

bool Flash::busy() {
    if (!attached_) {
        return false;
    }

    uint8_t value = 0;

    // Make certain the device is available for use
    if (!readRegister(kCmdReadStatus1, value)) {
        return true;
    }

    return (value & kBusyBit) != 0;
}

bool Flash::read(uint32_t address, uint8_t* data, uint16_t length) {
    if (!accepts(address, length)) {
        return false;
    }

    const uint8_t header[kFastReadBytes] = {kCmdFastRead, static_cast<uint8_t>(address >> 16), static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address), 0};

    const uint32_t timeout_ms = spi::kTransferTimeoutMs + (length / 1024) * kReadTimeoutMsPerKb;

    if (device_->writeThenRead(header, sizeof(header), data, length, timeout_ms) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    status_ = DeviceStatus::kOk;

    return true;
}

bool Flash::program(uint32_t address, const uint8_t* data, uint16_t length) {
    if (!accepts(address, length)) {
        return false;
    }

    // Progamming past page boundaries causes it to wrap over itself
    if (length > kPageBytes || (address % kPageBytes) + length > kPageBytes) {
        return false;
    }

    if (!writeEnable()) {
        return false;
    }

    frame_[0] = kCmdPageProgram;
    frame_[1] = static_cast<uint8_t>(address >> 16);
    frame_[2] = static_cast<uint8_t>(address >> 8);
    frame_[3] = static_cast<uint8_t>(address);

    for (uint16_t index = 0; index < length; index++) {
        frame_[kAddressBytes + index] = data[index];
    }

    // Payload is to be provided in the same transaction
    if (device_->write(frame_, static_cast<uint16_t>(kAddressBytes + length)) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    status_ = DeviceStatus::kOk;

    return true;
}

bool Flash::eraseSector(uint32_t address) {
    if (!accepts(address, 1) || !writeEnable() || !addressedCommand(kCmdEraseSector, address)) {
        return false;
    }

    status_ = DeviceStatus::kOk;

    return true;
}

bool Flash::eraseBlock(uint32_t address) {
    if (!accepts(address, 1) || !writeEnable() || !addressedCommand(kCmdEraseBlock, address)) {
        return false;
    }

    status_ = DeviceStatus::kOk;

    return true;
}

bool Flash::eraseChip() {
    if (!accepts(0, kCapacityBytes) || !writeEnable() || !command(kCmdEraseChip)) {
        return false;
    }

    status_ = DeviceStatus::kOk;

    return true;
}

bool Flash::accepts(uint32_t address, uint32_t length) {
    if (!attached_ || length == 0) {
        return false;
    }

    // Avoid reading past the end of the flash unit
    if (address >= kCapacityBytes || length > kCapacityBytes - address) {
        return false;
    }

    return !busy();
}

bool Flash::command(uint8_t opcode) {
    if (device_ == nullptr) {
        return false;
    }

    if (device_->write(&opcode, 1) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    return true;
}

bool Flash::addressedCommand(uint8_t opcode, uint32_t address) {
    const uint8_t tx[kAddressBytes] = {opcode, static_cast<uint8_t>(address >> 16), static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address)};

    if (device_ == nullptr || device_->write(tx, sizeof(tx)) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    return true;
}

bool Flash::readRegister(uint8_t opcode, uint8_t& value) {
    if (device_ == nullptr || device_->writeThenRead(&opcode, 1, &value, 1) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    return true;
}

bool Flash::writeRegister(uint8_t opcode, uint8_t value) {
    const uint8_t tx[2] = {opcode, value};

    if (device_ == nullptr || device_->write(tx, sizeof(tx)) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    return true;
}

bool Flash::identify() {
    const uint8_t opcode = kCmdJedecId;
    uint8_t id[kJedecBytes] = {};

    if (device_ == nullptr || device_->writeThenRead(&opcode, 1, id, kJedecBytes) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // Detect if the device is not changing its output
    if ((id[0] == 0x00 && id[1] == 0x00 && id[2] == 0x00) || (id[0] == 0xFF && id[1] == 0xFF && id[2] == 0xFF)) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    for (uint16_t index = 0; index < kJedecBytes; index++) {
        if (id[index] != kJedecId[index]) {
            status_ = DeviceStatus::kWrongDevice;
            return false;
        }
    }

    return true;
}

bool Flash::unlock() {
    for (uint32_t index = 0; index < kProtectionCount; index++) {
        const Protection& registers = kProtection[index];
        uint8_t value = 0;

        if (!readRegister(registers.read, value)) {
            return false;
        }

        // Check if the block is already unlocked and skip if so
        if ((value & registers.mask) == 0) {
            continue;
        }

        if (!writeEnable() || !writeRegister(registers.write, static_cast<uint8_t>(value & ~registers.mask))) {
            return false;
        }

        if (!waitIdle(kStatusWriteUs)) {
            return false;
        }
    }

    return true;
}

bool Flash::writeEnable() {
    if (!command(kCmdWriteEnable)) {
        return false;
    }

    uint8_t value = 0;

    if (!readRegister(kCmdReadStatus1, value)) {
        return false;
    }

    // Make sure the write enable bit got reset
    if ((value & kWriteEnableBit) == 0) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    return true;
}

bool Flash::waitIdle(uint32_t timeout_us) {
    const uint64_t deadline_us = clock::micros64() + timeout_us;

    while (clock::micros64() < deadline_us) {
        uint8_t value = 0;

        if (!readRegister(kCmdReadStatus1, value)) {
            return false;
        }

        if ((value & kBusyBit) == 0) {
            return true;
        }
    }

    status_ = DeviceStatus::kStalled;

    return false;
}
