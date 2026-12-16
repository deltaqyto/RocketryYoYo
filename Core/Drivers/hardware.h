/**
 * @file hardware.h
 * @brief Configure and establish all hardware
 */
#pragma once

#include <stdint.h>

#include "adc.h"
#include "clock.h"
#include "device_types.h"
#include "spi.h"

class Barometer;
class Flash;
class Gps;
class Imu;
class Magnetometer;
class Pyro;
class Radio;
class SdCard;
class Servo;
class VoltageSense;

namespace hardware {

    /// For convenience, 5 members per error group
    inline constexpr uint8_t kMembersPerGroup = 5;

    /// Red blink codes for each subsystem as high nibble flashes, short pause, low nibble flashes, long pause
    enum class Subsystem : uint8_t {
        kClock = 0x11,
        kI2c = 0x12,
        kSpi = 0x13,
        kAdc = 0x14,

        kImu = 0x21,
        kMag = 0x22,
        kBarometer = 0x23,
        kGps = 0x24,

        kVoltageSense = 0x31,

        kFlash = 0x41,
        kSdCard = 0x42,

        kServo = 0x51,
        kPyro = 0x52,
        kRadio = 0x53,
    };

    /// Bit a subsystem takes in faults()
    constexpr uint32_t faultBit(Subsystem subsystem) {
        const uint32_t code = static_cast<uint32_t>(subsystem);
        return 1u << (((code >> 4) - 1u) * kMembersPerGroup + (code & 0x0Fu) - 1u);
    }

    /// Start up all devices and run their self tests. Green indicator or error blinking result + bool
    bool startDevices();

    /// Detach every device
    void stopDevices();

    /// Update every device and the fault blinker. Call once per loop
    void update(const clock::Tick& tick);

    /// Mask of all failed subsystems
    uint32_t faults();

    /// Mark a subsystem failed
    void reportFault(Subsystem subsystem);

    /// Status of the driver for a subsystem. kNotAttached for the clock and buses, which have none
    DeviceStatus status(Subsystem subsystem);

    Imu& imu();
    Magnetometer& magnetometer();
    Barometer& barometer();
    Gps& gps();
    VoltageSense& voltageSense();
    Flash& flash();
    SdCard& sdCard();
    Servo& servo();
    Pyro& pyro();
    Radio& radio();

    /// ICM-45686 IMU
    extern const spi::Device kImu;

    /// MMC5983MA magnetometer
    extern const spi::Device kMag;

    /// W25Q128JV flash
    extern const spi::Device kFlash;

    /// nRF24L01 radio
    extern const spi::Device kRadio;

    /// SD card before it is out of identification
    extern const spi::Device kSdIdentify;

    /// SD card
    extern const spi::Device kSdCard;

    /// Vbat sense
    extern const adc::Channel kBatterySense;

    /// Servo current sense
    extern const adc::Channel kServoCurrent;

    /// Servo potentiometer
    extern const adc::Channel kServoFeedback;

} // namespace hardware
