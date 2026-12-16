/**
 * @file radio.cpp
 * @brief nRF24L01+ 2.4 GHz transceiver driver
 */
#include "radio.h"

#include "clock.h"

/*
 * Written by claude
 * Enhanced ShockBurst does the link layer in hardware: a packet goes out with a CRC, the far end's radio acknowledges it without its firmware being involved, and an unacknowledged packet is retransmitted until the retry count runs out.
 * So the driver only ever queues packets, collects the outcomes and drains what arrived. Nothing here waits on the air.
 * Dynamic payload length is on, which is what lets a packet carry its own length rather than every packet on the link being one fixed size.
 * Chip enable is left high. With the transmit queue empty that is standby-II rather than a transmission, and it costs the 130 us a queued packet would otherwise wait out.
 */

namespace {

    constexpr uint8_t kRegConfig = 0x00;
    constexpr uint8_t kRegEnAa = 0x01;
    constexpr uint8_t kRegEnRxAddr = 0x02;
    constexpr uint8_t kRegSetupAw = 0x03;
    constexpr uint8_t kRegSetupRetr = 0x04;
    constexpr uint8_t kRegRfCh = 0x05;
    constexpr uint8_t kRegRfSetup = 0x06;
    constexpr uint8_t kRegStatus = 0x07;
    constexpr uint8_t kRegObserveTx = 0x08;
    constexpr uint8_t kRegRxAddrP0 = 0x0A;
    constexpr uint8_t kRegTxAddr = 0x10;
    constexpr uint8_t kRegFifoStatus = 0x17;
    constexpr uint8_t kRegDynpd = 0x1C;
    constexpr uint8_t kRegFeature = 0x1D;

    constexpr uint8_t kCmdRead = 0x00;
    constexpr uint8_t kCmdWrite = 0x20;
    constexpr uint8_t kCmdReadRxPayload = 0x61;
    constexpr uint8_t kCmdWriteTxPayload = 0xA0;
    constexpr uint8_t kCmdWriteTxPayloadNoAck = 0xB0;
    constexpr uint8_t kCmdFlushTx = 0xE1;
    constexpr uint8_t kCmdFlushRx = 0xE2;
    constexpr uint8_t kCmdReadRxPayloadWidth = 0x60;
    constexpr uint8_t kCmdNop = 0xFF;

    /// Opens the feature register on parts that come up with it locked
    constexpr uint8_t kCmdActivate = 0x50;
    constexpr uint8_t kActivateKey = 0x73;

    constexpr uint8_t kConfigPowerUp = 0x02;
    constexpr uint8_t kConfigPrimRx = 0x01;

    /// Two byte CRC
    constexpr uint8_t kConfigCrc = 0x0C;

    constexpr uint8_t kStatusRxDr = 0x40;
    constexpr uint8_t kStatusTxDs = 0x20;
    constexpr uint8_t kStatusMaxRt = 0x10;
    constexpr uint8_t kStatusFlags = 0x70;
    constexpr uint8_t kStatusTxFull = 0x01;

    constexpr uint8_t kFifoRxEmpty = 0x01;
    constexpr uint8_t kFifoTxEmpty = 0x10;

    constexpr uint8_t kFeatureDynamicAck = 0x01;
    constexpr uint8_t kFeatureDynamicPayload = 0x04;

    /// Pipe 0, which is the one an acknowledgement comes back to
    constexpr uint8_t kPipe0 = 0x01;

    /// Five byte addresses
    constexpr uint8_t kSetupAw = 0x03;

    /// RF_DR_LOW, which only the plus part carries
    constexpr uint8_t kRfDrLow = 0x20;
    constexpr uint8_t kRfDrHigh = 0x08;

    /// A payload width past the maximum means the packet was corrupted in the queue and the datasheet asks for a flush
    constexpr uint8_t kMaxPayloadWidth = 32;

    /// Datasheet, from power down to standby
    constexpr uint32_t kStartupUs = 1500;

    /// Datasheet, from standby to either transmitting or receiving
    constexpr uint32_t kModeChangeUs = 130;

    /// Datasheet, from the supply coming up. Timed from the clock rather than the call, since the board has been running for some of it already
    constexpr uint64_t kPowerOnResetUs = 100000;

    /// Preamble, address and CRC of a bare acknowledgement
    constexpr uint32_t kAckBytes = 8;

    /// Datasheet, taken once each way
    constexpr uint32_t kTurnaroundUs = 130;

    /// One step of the retransmit delay field
    constexpr uint32_t kRetryStepUs = 250;

    /// Indexed by DataRate
    constexpr uint32_t kBitrateKbps[] = {250, 1000, 2000};

    void enablePortClock(GPIO_TypeDef* port) {
        if (port == GPIOA) {
            __HAL_RCC_GPIOA_CLK_ENABLE();
        } else if (port == GPIOB) {
            __HAL_RCC_GPIOB_CLK_ENABLE();
        } else if (port == GPIOC) {
            __HAL_RCC_GPIOC_CLK_ENABLE();
        }
    }

    /* The retransmit delay has to cover the acknowledgement, or the retry goes out over the top of it and the link fails in a way that looks like range.
     * Turnaround is taken at both ends, so the far end can start answering and this end can be listening again.
     */
    uint32_t ackAirUs(Radio::DataRate rate) {
        return (kAckBytes * 8 * 1000) / kBitrateKbps[static_cast<uint8_t>(rate)];
    }

    uint8_t retryDelay(Radio::DataRate rate) {
        const uint32_t needed_us = ackAirUs(rate) + 2 * kTurnaroundUs;
        const uint32_t steps = (needed_us + kRetryStepUs - 1) / kRetryStepUs;

        // The field counts from one step, and holds four bits
        const uint32_t index = (steps > 0) ? steps - 1 : 0;

        return static_cast<uint8_t>((index > 0x0F) ? 0x0F : index);
    }

} // namespace

Radio::Radio(uint8_t channel, DataRate rate, Power power, uint8_t retries)
    : channel_(channel),
      retries_(retries),
      rate_(rate),
      power_(power) {
}

bool Radio::attach(const spi::Device& device, GPIO_TypeDef* ce_port, uint16_t ce_pin, GPIO_TypeDef* irq_port, uint16_t irq_pin) {
    detach();

    device_ = &device;
    ce_port_ = ce_port;
    ce_pin_ = ce_pin;
    irq_port_ = irq_port;
    irq_pin_ = irq_pin;

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    if (!resolve()) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    enablePortClock(ce_port_);
    enablePortClock(irq_port_);

    // Held down until the part is configured, so it cannot start transmitting into a half written setup
    setCe(false);

    GPIO_InitTypeDef init = {};
    init.Pin = ce_pin_;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ce_port_, &init);

    // The line is open drain and active low, so it needs a pull up to read as idle
    init.Pin = irq_pin_;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(irq_port_, &init);

    const uint64_t elapsed_us = clock::micros64();
    if (elapsed_us < kPowerOnResetUs) {
        clock::delayUs(static_cast<uint32_t>(kPowerOnResetUs - elapsed_us));
    }

    // Everything but the address is written from power down, which is where the part comes up
    if (!writeRegister(kRegConfig, 0)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // identify() and enableFeatures() set their own status
    if (!identify() || !enableFeatures()) {
        return false;
    }

    if (!configure()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if (!writeRegister(kRegConfig, static_cast<uint8_t>(kConfigCrc | kConfigPowerUp))) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    clock::delayUs(kStartupUs);
    setCe(true);

    attached_ = true;
    status_ = DeviceStatus::kOk;

    return true;
}

void Radio::detach() {
    if (device_ != nullptr && attached_) {
        setCe(false);
        writeRegister(kRegConfig, 0);
    }

    if (ce_port_ != nullptr) {
        HAL_GPIO_DeInit(ce_port_, ce_pin_);
    }

    if (irq_port_ != nullptr) {
        HAL_GPIO_DeInit(irq_port_, irq_pin_);
    }

    attached_ = false;
    device_ = nullptr;
    ce_port_ = nullptr;
    irq_port_ = nullptr;
    ce_pin_ = 0;
    irq_pin_ = 0;
    status_ = DeviceStatus::kNotAttached;

    lost_ = 0;
    retransmits_ = 0;
    acked_history_ = 0;
    head_ = 0;
    held_ = 0;
    rf_setup_ = 0;
    setup_retr_ = 0;
    listening_ = false;
    rx_pending_ = false;
}

void Radio::update(const clock::Tick&) {
    if (!attached_) {
        return;
    }

    // Nothing has finished, device is fully drained
    if (!rx_pending_ && HAL_GPIO_ReadPin(irq_port_, irq_pin_) != GPIO_PIN_RESET) {
        return;
    }

    uint8_t status = 0;

    if (!readStatus(status)) {
        status_ = DeviceStatus::kBusError;
        return;
    }

    const uint8_t clear = status & (kStatusRxDr | kStatusTxDs | kStatusMaxRt);

    if ((status & (kStatusTxDs | kStatusMaxRt)) != 0) {
        uint8_t observed = 0;

        // ARC_CNT counts what the last packet cost, and reads as the full allowance on one that gave up
        if (readRegister(kRegObserveTx, observed)) {
            retransmits_ += observed & 0x0F;
        }
    }

    /* A packet that ran out of retries blocks the queue behind it until it is thrown away, and there is no way to throw away just the one.
     * Everything queued goes with it rather than the link stalling on a packet whose moment has passed.
     */
    if ((status & kStatusMaxRt) != 0) {
        lost_++;

        // One flag can stand for several completions, so what sits behind the exhausted packet is read off the device rather than counted
        // Only a full queue is certain, holding exactly the last three writes. A partly filled one may hold one packet or two
        if ((status & kStatusTxFull) != 0) {
            lost_ += ((acked_history_ & 0x01) != 0) + ((acked_history_ & 0x02) != 0);
        }

        command(kCmdFlushTx);
    }

    // This has to be cleared before draining or the chip will not re-raise the flag
    if (clear != 0 && !writeRegister(kRegStatus, clear)) {
        status_ = DeviceStatus::kBusError;
        return;
    }

    bool emptied = false;

    if (!drain(emptied)) {
        // Reset the flag since it didn't empty cleanly
        rx_pending_ = true;
        status_ = DeviceStatus::kBusError;
        return;
    }

    // Flag if there are packets left so they can be processed next loop
    rx_pending_ = !emptied;

    status_ = DeviceStatus::kOk;
}

DeviceStatus Radio::status() const {
    return status_;
}

void Radio::setAddress(const uint8_t (&address)[5]) {
    for (uint32_t index = 0; index < sizeof(address_); index++) {
        address_[index] = address[index];
    }

    if (!attached_) {
        return;
    }

    // Taken in standby, so an address does not change under a packet already on the air
    setCe(false);

    if (!applyAddress()) {
        status_ = DeviceStatus::kBusError;
    }

    setCe(true);
}

bool Radio::setChannel(uint8_t channel) {
    if (channel > kMaxChannel) {
        return false;
    }

    channel_ = channel;

    if (!attached_) {
        return true;
    }

    setCe(false);

    uint8_t written = 0;
    const bool ok = writeRegister(kRegRfCh, channel_) && readRegister(kRegRfCh, written) && written == channel_;

    setCe(true);

    if (!ok) {
        status_ = DeviceStatus::kBusError;
    }

    return ok;
}

bool Radio::listen(bool enabled) {
    if (!attached_) {
        return false;
    }

    if (enabled == listening_) {
        return true;
    }

    setCe(false);

    // The chip freezes if direction is changed while an ack is outbound. Wait for any to clear
    clock::delayUs(kTurnaroundUs + ackAirUs(rate_));

    const uint8_t config = static_cast<uint8_t>(kConfigCrc | kConfigPowerUp | (enabled ? kConfigPrimRx : 0));

    if (!writeRegister(kRegConfig, config)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    listening_ = enabled;

    setCe(true);
    clock::delayUs(kModeChangeUs);

    return true;
}

bool Radio::send(const uint8_t* data, uint8_t length) {
    return queue(kCmdWriteTxPayload, data, length);
}

bool Radio::sendUnacknowledged(const uint8_t* data, uint8_t length) {
    return queue(kCmdWriteTxPayloadNoAck, data, length);
}

bool Radio::transmitIdle() {
    if (!attached_) {
        return false;
    }

    uint8_t fifo = 0;

    if (!readRegister(kRegFifoStatus, fifo)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    return (fifo & kFifoTxEmpty) != 0;
}

bool Radio::flushTransmit() {
    if (!attached_) {
        return false;
    }

    if (!command(kCmdFlushTx)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    return true;
}

uint8_t Radio::receive(uint8_t* data) {
    if (held_ == 0 || data == nullptr) {
        return 0;
    }

    const Packet& packet = queue_[head_];

    for (uint8_t index = 0; index < packet.length; index++) {
        data[index] = packet.data[index];
    }

    head_ = static_cast<uint8_t>((head_ + 1) % kReceiveQueue);
    held_--;

    return packet.length;
}

uint32_t Radio::lost() const {
    return lost_;
}

uint32_t Radio::retransmits() const {
    return retransmits_;
}

bool Radio::resolve() {
    if (channel_ > kMaxChannel || retries_ > kMaxRetries) {
        return false;
    }

    rf_setup_ = static_cast<uint8_t>(static_cast<uint8_t>(power_) << 1);

    if (rate_ == DataRate::k250Kbps) {
        rf_setup_ |= kRfDrLow;
    } else if (rate_ == DataRate::k2Mbps) {
        rf_setup_ |= kRfDrHigh;
    }

    setup_retr_ = static_cast<uint8_t>((retryDelay(rate_) << 4) | retries_);

    return true;
}

bool Radio::writeRegister(uint8_t reg, uint8_t value) {
    const uint8_t frame[2] = {static_cast<uint8_t>(kCmdWrite | reg), value};

    if (device_ == nullptr || device_->write(frame, sizeof(frame)) != DeviceStatus::kOk) {
        return false;
    }

    return true;
}

bool Radio::writeRegister(uint8_t reg, const uint8_t* data, uint16_t length) {
    if (device_ == nullptr || length > sizeof(address_)) {
        return false;
    }

    uint8_t frame[1 + sizeof(address_)] = {};
    frame[0] = static_cast<uint8_t>(kCmdWrite | reg);

    for (uint16_t index = 0; index < length; index++) {
        frame[1 + index] = data[index];
    }

    return device_->write(frame, static_cast<uint16_t>(1 + length)) == DeviceStatus::kOk;
}

bool Radio::readRegister(uint8_t reg, uint8_t& value) {
    const uint8_t opcode = static_cast<uint8_t>(kCmdRead | reg);

    if (device_ == nullptr || device_->writeThenRead(&opcode, 1, &value, 1) != DeviceStatus::kOk) {
        return false;
    }

    return true;
}

bool Radio::command(uint8_t opcode) {
    if (device_ == nullptr || device_->write(&opcode, 1) != DeviceStatus::kOk) {
        return false;
    }

    return true;
}

bool Radio::readStatus(uint8_t& value) {
    uint8_t frame = kCmdNop;

    if (device_ == nullptr || device_->transfer(&frame, &value, 1) != DeviceStatus::kOk) {
        return false;
    }

    return true;
}

bool Radio::identify() {
    uint8_t value = 0;

    if (!writeRegister(kRegRfCh, channel_) || !readRegister(kRegRfCh, value)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // A register that holds what was put in it is the only proof the part is there, since it carries no identity of its own
    if (value != channel_) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    if (!writeRegister(kRegRfSetup, kRfDrLow) || !readRegister(kRegRfSetup, value)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // RF_DR_LOW is reserved on the part without the plus, which also has neither 250 kbps nor dynamic payloads
    if ((value & kRfDrLow) == 0) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    return true;
}

bool Radio::enableFeatures() {
    const uint8_t feature = kFeatureDynamicPayload | kFeatureDynamicAck;
    uint8_t written = 0;

    if (!writeRegister(kRegFeature, feature) || !readRegister(kRegFeature, written)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if (written == feature) {
        return true;
    }

    // Some parts come up with the feature register closed and open it only for this
    const uint8_t activate[2] = {kCmdActivate, kActivateKey};

    if (device_->write(activate, sizeof(activate)) != DeviceStatus::kOk || !writeRegister(kRegFeature, feature) || !readRegister(kRegFeature, written)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // Without dynamic payloads every packet width reads as corrupt
    if (written != feature) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    return true;
}

bool Radio::configure() {
    // Both ends of the link run one pipe, acknowledged, with each packet carrying its own length
    return writeRegister(kRegDynpd, kPipe0)
        && writeRegister(kRegEnAa, kPipe0)
        && writeRegister(kRegEnRxAddr, kPipe0)
        && writeRegister(kRegSetupAw, kSetupAw)
        && writeRegister(kRegSetupRetr, setup_retr_)
        && writeRegister(kRegRfCh, channel_)
        && writeRegister(kRegRfSetup, rf_setup_)
        && applyAddress()
        && command(kCmdFlushTx)
        && command(kCmdFlushRx)
        && writeRegister(kRegStatus, kStatusFlags);
}

bool Radio::applyAddress() {
    // The acknowledgement comes back to pipe 0, which has to be listening on the address the packet went out to
    return writeRegister(kRegTxAddr, address_, sizeof(address_))
        && writeRegister(kRegRxAddrP0, address_, sizeof(address_));
}

bool Radio::drain(bool& emptied) {
    /* The queue filling up leaves the rest with the device.
     * That is what stops a far end being acknowledged for packets nothing has room for, so it learns of the backlog through its own retries instead of silently losing them.
     */
    emptied = false;

    while (held_ < kReceiveQueue) {
        uint8_t fifo = 0;

        if (!readRegister(kRegFifoStatus, fifo)) {
            return false;
        }

        if ((fifo & kFifoRxEmpty) != 0) {
            emptied = true;
            return true;
        }

        const uint8_t width_opcode = kCmdReadRxPayloadWidth;
        uint8_t width = 0;

        if (device_->writeThenRead(&width_opcode, 1, &width, 1) != DeviceStatus::kOk) {
            return false;
        }

        // The datasheet asks for a flush rather than a read, since a width this wide means the queue itself is corrupt
        if (width == 0 || width > kMaxPayloadWidth) {
            emptied = true;
            return command(kCmdFlushRx);
        }

        Packet& packet = queue_[(head_ + held_) % kReceiveQueue];
        const uint8_t payload_opcode = kCmdReadRxPayload;

        if (device_->writeThenRead(&payload_opcode, 1, packet.data, width) != DeviceStatus::kOk) {
            return false;
        }

        packet.length = width;
        held_++;
    }

    return true;
}

void Radio::setCe(bool high) {
    if (ce_port_ == nullptr) {
        return;
    }

    HAL_GPIO_WritePin(ce_port_, ce_pin_, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool Radio::queue(uint8_t opcode, const uint8_t* data, uint8_t length) {
    // A receiving part only sends a queued packet as an acknowledgement payload, which is not enabled
    if (!attached_ || listening_ || data == nullptr || length == 0 || length > kMaxPayload) {
        return false;
    }

    uint8_t status = 0;

    if (!readStatus(status)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if ((status & kStatusTxFull) != 0) {
        return false;
    }

    uint8_t frame[1 + kMaxPayload] = {};
    frame[0] = opcode;

    for (uint8_t index = 0; index < length; index++) {
        frame[1 + index] = data[index];
    }

    if (device_->write(frame, static_cast<uint16_t>(1 + length)) != DeviceStatus::kOk) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // Nothing acknowledges an unacknowledged packet, so it can neither be retried nor counted as lost
    acked_history_ = static_cast<uint8_t>((acked_history_ << 1) | (opcode == kCmdWriteTxPayload ? 1 : 0));

    return true;
}
