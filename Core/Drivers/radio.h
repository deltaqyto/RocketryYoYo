/**
 * @file radio.h
 * @brief nRF24L01+ 2.4 GHz transceiver driver
 */
#pragma once

#include <stdint.h>

#include "stm32f4xx_hal.h"

#include "clock.h"
#include "device_types.h"
#include "spi.h"

class Radio {
public:
    static constexpr spi::Mode kSpiMode = spi::Mode::k0;
    static constexpr uint32_t kMaxClockHz = 10000000;

    static constexpr uint8_t kMaxPayload = 32;

    /// Local packet queue size
    static constexpr uint8_t kReceiveQueue = 3;

    static constexpr uint8_t kMaxChannel = 125;
    static constexpr uint8_t kMaxRetries = 15;

    /// 250 kbps -> 2Mbps is ~9db reduction in sensitivity
    enum class DataRate : uint8_t {
        k250Kbps,
        k1Mbps,
        k2Mbps,
    };

    enum class Power : uint8_t {
        kMinus18Dbm,
        kMinus12Dbm,
        kMinus6Dbm,
        k0Dbm,
    };

    /// Frequency = 2400 + channel MHz, channel 0 - 125. Retries 0 - 15
    Radio(uint8_t channel = 2, DataRate rate = DataRate::k2Mbps, Power power = Power::k0Dbm, uint8_t retries = 3);

    /// False if the clock is stopped, the settings are out of range, the bus is down or a register did not read back
    bool attach(const spi::Device& device, GPIO_TypeDef* ce_port, uint16_t ce_pin, GPIO_TypeDef* irq_port, uint16_t irq_pin);

    void detach();

    /// Collect finished transmissions
    void update(const clock::Tick& tick);

    DeviceStatus status() const;

    void setAddress(const uint8_t (&address)[5]);

    /// Change channel. Increment by 2 min for 2mbps speed. False if invalid
    bool setChannel(uint8_t channel);

    /// Blocks while switching, about 0.3 ms at 2 Mbps and 0.5 ms at 250 kbps. False if not attached or the bus is down
    bool listen(bool enabled);

    /// Queue a packet. (length = 1 to 32 bytes). False while listening or if transmit queue is full
    bool send(const uint8_t* data, uint8_t length);

    /// Queue a fast unacknowledged packet. (length = 1 to 32 bytes). False while listening or if transmit queue is full
    bool sendUnacknowledged(const uint8_t* data, uint8_t length);

    /// True once the transmit queue is empty. False if the bus is down
    bool transmitIdle();

    /// Discard everything waiting to transmit. Not counted as lost. False if the bus is down
    bool flushTransmit();

    /// Copy oldest packet into a kmaxpayload sized buffer. Return length = 0 -> no data
    uint8_t receive(uint8_t* data);

    /// Packets that failed to send
    uint32_t lost() const;

    /// Retransmissions performed so far
    uint32_t retransmits() const;

private:
    struct Packet {
        uint8_t data[kMaxPayload];
        uint8_t length;
    };

    /// Register and validate constructor settings
    bool resolve();

    bool writeRegister(uint8_t reg, uint8_t value);
    bool writeRegister(uint8_t reg, const uint8_t* data, uint16_t length);
    bool readRegister(uint8_t reg, uint8_t& value);

    /// Send a bare opcode and recover status byte
    bool command(uint8_t opcode);

    bool readStatus(uint8_t& value);

    bool identify();

    /// Enable dynamic payloads, per packet acknowledgement. kWrongDevice if unsupported
    bool enableFeatures();

    bool configure();

    bool applyAddress();

    /// Flush arrived packets from device. False if the bus broke down
    bool drain(bool& emptied);

    void setCe(bool high);

    /// Queue a packet with write opcode
    bool queue(uint8_t opcode, const uint8_t* data, uint8_t length);

    Packet queue_[kReceiveQueue] = {};

    const spi::Device* device_ = nullptr;
    GPIO_TypeDef* ce_port_ = nullptr;
    GPIO_TypeDef* irq_port_ = nullptr;
    uint32_t lost_ = 0;
    uint32_t retransmits_ = 0;
    uint16_t ce_pin_ = 0;
    uint16_t irq_pin_ = 0;
    uint8_t address_[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};

    uint8_t acked_history_ = 0;

    uint8_t head_ = 0;
    uint8_t held_ = 0;

    uint8_t rf_setup_ = 0;
    uint8_t setup_retr_ = 0;

    uint8_t channel_;
    uint8_t retries_;
    DataRate rate_;
    Power power_;
    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool listening_ = false;
    bool attached_ = false;

    /// Set when the receive queue filled with packets still in the device
    bool rx_pending_ = false;
};
