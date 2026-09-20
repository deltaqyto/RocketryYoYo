/**
 * @file sd_card.cpp
 * @brief SD card block driver over SPI
 */
#include "sd_card.h"

#include "clock.h"

/*
 * Written by claude. I'm not handwriting an SD card driver
 * A card comes up in its native mode and only enters SPI mode if it is clocked with its select up, so the first thing it is sent is filler against a released select.
 * From there every exchange is a command frame, an R1 a few bytes behind it, and for the data commands a token and a block behind that. All of it belongs to one transaction, so the select is held down across the lot rather than framing each transfer.
 * Identification runs slow because the card is only specified to take 400 kHz until it is out of it, which is why two devices are handed in rather than one.
 * This is a block device and nothing more. A filesystem goes above it and needs only these reads and writes underneath.
 */

namespace {

    constexpr uint8_t kCmdGoIdle = 0;
    constexpr uint8_t kCmdSendIfCond = 8;
    constexpr uint8_t kCmdSendCsd = 9;
    constexpr uint8_t kCmdReadBlock = 17;
    constexpr uint8_t kCmdWriteBlock = 24;
    constexpr uint8_t kCmdWriteMultiple = 25;
    constexpr uint8_t kCmdAppPrefix = 55;
    constexpr uint8_t kCmdReadOcr = 58;

    constexpr uint8_t kAcmdSendOpCond = 41;

    /// R1 bits
    constexpr uint8_t kR1Idle = 0x01;
    constexpr uint8_t kR1IllegalCommand = 0x04;

    constexpr uint8_t kTokenBlock = 0xFE;
    constexpr uint8_t kTokenMultipleBlock = 0xFC;
    constexpr uint8_t kTokenStop = 0xFD;

    /// Bits 4:1 of the response the card gives a written block
    constexpr uint8_t kWriteResponseMask = 0x1F;
    constexpr uint8_t kWriteAccepted = 0x05;

    constexpr uint8_t kIdle = 0xFF;

    /// Host capacity support in the ACMD41 argument, which is what asks for a block addressed card
    constexpr uint32_t kHostHighCapacity = 0x40000000;

    /// Card capacity status in the OCR, which is what says it is one
    constexpr uint32_t kOcrHighCapacity = 0x40000000;

    /// Power up done, which the card only raises once it has finished initialising
    constexpr uint32_t kOcrReady = 0x80000000;

    /// 3.3 V and the check pattern, echoed back by a card that understood CMD8
    constexpr uint32_t kIfCond = 0x000001AA;
    constexpr uint32_t kIfCondEcho = 0x00000FFF;

    /// The card needs at least 74 with its select up before it will speak SPI
    constexpr uint16_t kInitClocks = 10;

    /// R1 arrives within a few bytes of the frame
    constexpr uint8_t kResponseTries = 8;

    /// Spec allowance for a card to finish a program and let the data line go
    constexpr uint32_t kReadyTimeoutUs = 500000;

    /// Spec allowance between a read command and its data token
    constexpr uint32_t kTokenTimeoutUs = 250000;

    /// A card is given a second to initialise, which is far past what one takes
    constexpr uint32_t kInitTimeoutUs = 1000000;

    /// A card usually answers the first, but takes a few to leave its native mode
    constexpr uint8_t kIdleTries = 10;

    /// Version 2 card, which is the only one addressed in blocks
    constexpr uint8_t kCsdVersion2 = 1;

    constexpr uint16_t kCsdBytes = 16;

    /// The CSD gives the size in half megabyte units
    constexpr uint32_t kCsdSizeBlocks = 1024;

    /// x^7 + x^3 + 1, over the five bytes ahead of it
    uint8_t crc7(const uint8_t* data, uint16_t length) {
        uint8_t crc = 0;

        for (uint16_t index = 0; index < length; index++) {
            uint8_t byte = data[index];

            for (uint8_t bit = 0; bit < 8; bit++) {
                const bool feedback = (((crc >> 6) ^ (byte >> 7)) & 1) != 0;
                crc = static_cast<uint8_t>((crc << 1) ^ (feedback ? 0x09 : 0x00));
                byte = static_cast<uint8_t>(byte << 1);
            }
        }

        return static_cast<uint8_t>(crc & 0x7F);
    }

} // namespace

bool SdCard::attach(const spi::Device& identify, const spi::Device& device) {
    detach();

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    device_ = &identify;

    // Clocked against a released select, which is the only thing that puts a card into SPI mode
    if (identify.idleClocks(kInitClocks) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if (!open()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // Each of these sets its own status on the way out
    const bool ready = goIdle() && checkInterface() && initialise() && checkCapacity();

    close();

    if (!ready) {
        return false;
    }

    // The card only takes the full clock once it is out of identification
    device_ = &device;

    if (!open()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    const bool sized = readCapacity();

    close();

    if (!sized) {
        return false;
    }

    attached_ = true;
    status_ = DeviceStatus::kOk;

    return true;
}

void SdCard::detach() {
    attached_ = false;
    device_ = nullptr;
    block_count_ = 0;
    status_ = DeviceStatus::kNotAttached;
}

DeviceStatus SdCard::status() const {
    return status_;
}

uint32_t SdCard::blockCount() const {
    return block_count_;
}

bool SdCard::busy() {
    if (!attached_) {
        return false;
    }

    if (!open()) {
        return true;
    }

    // The card holds the line down for the whole of a program and releases it when the program is done
    const uint8_t out = kIdle;
    uint8_t value = 0;
    const bool reached = device_->transfer(&out, &value, 1) == DeviceStatus::kOk;

    close();

    return !reached || value != kIdle;
}

bool SdCard::read(uint32_t block, uint8_t* data, uint16_t count) {
    if (data == nullptr || !accepts(block, count)) {
        return false;
    }

    if (!open()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    bool ok = true;

    /* One command per block, rather than a run the card has to be told to stop.
     * The command and the wait for its answer cost a twentieth of what the block itself does, and a stop sent into a card still streaming can have a data byte taken for its answer.
     */
    for (uint16_t index = 0; ok && index < count; index++) {
        uint8_t r1 = 0;
        ok = command(kCmdReadBlock, block + index, r1) && r1 == 0 && readData(data + index * kBlockBytes, kBlockBytes);
    }

    close();

    status_ = ok ? DeviceStatus::kOk : DeviceStatus::kBusError;

    return ok;
}

bool SdCard::write(uint32_t block, const uint8_t* data, uint16_t count) {
    if (data == nullptr || !accepts(block, count)) {
        return false;
    }

    if (!open()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    uint8_t r1 = 0;
    const bool multiple = count > 1;
    const bool started = command(multiple ? kCmdWriteMultiple : kCmdWriteBlock, block, r1) && r1 == 0;
    bool ok = started;

    for (uint16_t index = 0; ok && index < count; index++) {
        ok = writeData(data + index * kBlockBytes, multiple ? kTokenMultipleBlock : kTokenBlock);
    }

    /* The run is closed by a token rather than a command, and the card wants the line to itself first.
     * A run given up partway is still closed, since a card left waiting for blocks would read the next command as one.
     */
    if (multiple && started) {
        ok = waitReady(kReadyTimeoutUs) && ok;
        exchange(kTokenStop);
        exchange(kIdle);
    }

    close();

    status_ = ok ? DeviceStatus::kOk : DeviceStatus::kBusError;

    return ok;
}

bool SdCard::accepts(uint32_t block, uint16_t count) {
    if (!attached_ || count == 0) {
        return false;
    }

    // Avoid reading past the end of the card
    if (block >= block_count_ || count > block_count_ - block) {
        return false;
    }

    return !busy();
}

bool SdCard::open() {
    return device_ != nullptr && device_->hold();
}

void SdCard::close() {
    if (device_ == nullptr) {
        return;
    }

    device_->release();

    // The card keeps driving the data line for one more byte after its select goes up
    device_->idleClocks(1);
}

uint8_t SdCard::exchange(uint8_t out) {
    uint8_t in = kIdle;

    if (device_ == nullptr || device_->transfer(&out, &in, 1) != DeviceStatus::kOk) {
        return kIdle;
    }

    return in;
}

bool SdCard::command(uint8_t index, uint32_t argument, uint8_t& r1) {
    // A card mid program answers nothing, so the line has to come up before the frame goes out
    // goIdle() does its own wait, since CMD0 has to go out whatever the line reads
    if (index != kCmdGoIdle && !waitReady(kReadyTimeoutUs)) {
        return false;
    }

    uint8_t frame[6] = {};
    frame[0] = static_cast<uint8_t>(0x40 | index);
    frame[1] = static_cast<uint8_t>(argument >> 24);
    frame[2] = static_cast<uint8_t>(argument >> 16);
    frame[3] = static_cast<uint8_t>(argument >> 8);
    frame[4] = static_cast<uint8_t>(argument);
    frame[5] = static_cast<uint8_t>((crc7(frame, 5) << 1) | 0x01);

    if (device_->write(frame, sizeof(frame)) != DeviceStatus::kOk) {
        return false;
    }

    for (uint8_t attempt = 0; attempt < kResponseTries; attempt++) {
        const uint8_t value = exchange(kIdle);

        if ((value & 0x80) == 0) {
            r1 = value;
            return true;
        }
    }

    return false;
}

bool SdCard::appCommand(uint8_t index, uint32_t argument, uint8_t& r1) {
    uint8_t prefix = 0;

    if (!command(kCmdAppPrefix, 0, prefix)) {
        return false;
    }

    return command(index, argument, r1);
}

void SdCard::readTrailing(uint32_t& value) {
    value = 0;

    for (uint8_t index = 0; index < 4; index++) {
        value = (value << 8) | exchange(kIdle);
    }
}

bool SdCard::waitReady(uint32_t timeout_us) {
    const uint64_t deadline_us = clock::micros64() + timeout_us;

    do {
        if (exchange(kIdle) == kIdle) {
            return true;
        }
    } while (clock::micros64() < deadline_us);

    return false;
}

bool SdCard::readData(uint8_t* data, uint16_t length) {
    const uint64_t deadline_us = clock::micros64() + kTokenTimeoutUs;
    uint8_t token = kIdle;

    // The card fills the wait with idle bytes and then puts the token in one of them
    do {
        token = exchange(kIdle);
    } while (token == kIdle && clock::micros64() < deadline_us);

    if (token != kTokenBlock) {
        return false;
    }

    // A read transmits whatever the destination holds, and the card is owed a released data line for the whole block
    for (uint16_t index = 0; index < length; index++) {
        data[index] = kIdle;
    }

    if (device_->read(data, length) != DeviceStatus::kOk) {
        return false;
    }

    // The CRC is sent whether or not the card is checking it, so it has to be clocked out either way
    exchange(kIdle);
    exchange(kIdle);

    return true;
}

bool SdCard::writeData(const uint8_t* data, uint8_t token) {
    // Covers the previous block's program as well as the card's own delay before the first
    if (!waitReady(kReadyTimeoutUs)) {
        return false;
    }

    exchange(token);

    if (device_->write(data, kBlockBytes) != DeviceStatus::kOk) {
        return false;
    }

    // CRC checking is off in SPI mode but the two bytes still belong to the frame
    exchange(kIdle);
    exchange(kIdle);

    return (exchange(kIdle) & kWriteResponseMask) == kWriteAccepted;
}

bool SdCard::goIdle() {
    // A card left programming by a previous run holds the line down until it finishes, while one still in its native mode never drives it
    // So the wait is given once and its outcome ignored
    waitReady(kReadyTimeoutUs);

    for (uint8_t attempt = 0; attempt < kIdleTries; attempt++) {
        uint8_t r1 = 0;

        if (command(kCmdGoIdle, 0, r1) && r1 == kR1Idle) {
            return true;
        }
    }

    status_ = DeviceStatus::kNoResponse;

    return false;
}

bool SdCard::checkInterface() {
    uint8_t r1 = 0;

    if (!command(kCmdSendIfCond, kIfCond, r1)) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    // A card from before version 2 refuses the command outright, and no such card is addressed in blocks
    if ((r1 & kR1IllegalCommand) != 0) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    uint32_t echo = 0;
    readTrailing(echo);

    // The voltage the card accepted and the pattern it was given, both handed back
    if ((echo & kIfCondEcho) != kIfCond) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    return true;
}

bool SdCard::initialise() {
    const uint64_t deadline_us = clock::micros64() + kInitTimeoutUs;

    do {
        uint8_t r1 = 0;

        if (!appCommand(kAcmdSendOpCond, kHostHighCapacity, r1)) {
            status_ = DeviceStatus::kNoResponse;
            return false;
        }

        if (r1 == 0) {
            return true;
        }

        // Anything but idle is a card that understood the command and refused it
        if (r1 != kR1Idle) {
            status_ = DeviceStatus::kWrongDevice;
            return false;
        }
    } while (clock::micros64() < deadline_us);

    status_ = DeviceStatus::kSelfTestFailed;

    return false;
}

bool SdCard::checkCapacity() {
    uint8_t r1 = 0;

    if (!command(kCmdReadOcr, 0, r1) || r1 != 0) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    uint32_t ocr = 0;
    readTrailing(ocr);

    if ((ocr & kOcrReady) == 0) {
        status_ = DeviceStatus::kSelfTestFailed;
        return false;
    }

    // A standard capacity card is addressed in bytes, which is a different driver rather than a different constant
    if ((ocr & kOcrHighCapacity) == 0) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    return true;
}

bool SdCard::readCapacity() {
    uint8_t r1 = 0;
    uint8_t csd[kCsdBytes] = {};

    if (!command(kCmdSendCsd, 0, r1) || r1 != 0 || !readData(csd, kCsdBytes)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if ((csd[0] >> 6) != kCsdVersion2) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    const uint32_t size = (static_cast<uint32_t>(csd[7] & 0x3F) << 16) | (static_cast<uint32_t>(csd[8]) << 8) | csd[9];

    block_count_ = (size + 1) * kCsdSizeBlocks;

    if (block_count_ == 0) {
        status_ = DeviceStatus::kSelfTestFailed;
        return false;
    }

    return true;
}
