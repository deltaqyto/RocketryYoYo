/**
 * @file hardware.cpp
 * @brief Configure and establish all hardware
 */
#include "hardware.h"

#include "adc.h"
#include "barometer.h"
#include "clock.h"
#include "flash.h"
#include "gps.h"
#include "i2c.h"
#include "imu.h"
#include "led.h"
#include "magnetometer.h"
#include "pinmap.h"
#include "pyro.h"
#include "radio.h"
#include "sd_card.h"
#include "servo.h"
#include "spi.h"
#include "voltage_sense.h"

namespace {

    constexpr uint16_t kFlashOnMs = 200;
    constexpr uint16_t kFlashGapMs = 300;

    constexpr uint16_t kGroupPauseMs = 1000;
    constexpr uint16_t kMemberPauseMs = 2500;

    // Mag and IMU have to share a bus. To avoid wasting time on bus reconfiguration, modes and clocks are copied from the slower device
    constexpr uint32_t kSpi3ClockHz = Magnetometer::kMaxClockHz;

    Imu g_imu;
    // 100 Hz is the nearest rate above the fusion interval, and the 200 Hz bandwidth is the narrowest that allows it, at 0.6 mG RMS noise
    Magnetometer g_magnetometer(Magnetometer::Bandwidth::k200Hz, Magnetometer::Rate::k100Hz);
    Barometer g_barometer;
    Gps g_gps;
    VoltageSense g_voltage_sense;
    Flash g_flash;
    SdCard g_sd_card;
    Servo g_servo;
    Pyro g_pyro;
    Radio g_radio;

    uint32_t g_faults = 0;

    // Blink code of current fault
    uint8_t g_code_group = 0;
    uint8_t g_code_member = 0;
    bool g_showing_member = false;

    void record(hardware::Subsystem subsystem, bool ok) {
        if (!ok) {
            g_faults |= hardware::faultBit(subsystem);
        }
    }

    void showDigit(bool member) {
        g_showing_member = member;

        const uint8_t count = member ? g_code_member : g_code_group;
        const uint16_t pause_ms = member ? kMemberPauseMs : kGroupPauseMs;

        rgbled::play(rgbled::Colour::red, rgbled::Program{kFlashOnMs, kFlashGapMs, pause_ms, count, 1});
    }

    /// Point the blink code at the earliest fault, and start the blink if no code is showing
    void showFaults() {
        const bool showing = g_code_group != 0;
        const uint32_t index = static_cast<uint32_t>(__builtin_ctz(g_faults));

        g_code_group = static_cast<uint8_t>(index / hardware::kMembersPerGroup + 1);
        g_code_member = static_cast<uint8_t>(index % hardware::kMembersPerGroup + 1);

        // A code already showing picks up the change at its next digit
        if (!showing) {
            showDigit(false);
        }
    }

    void updateIndicator() {
        if (g_faults == 0 || !rgbled::done()) {
            return;
        }

        showDigit(!g_showing_member);
    }

} // namespace

const spi::Device hardware::kImu{spi::Bus::k3, GPIOA, GPIO_PIN_10, Imu::kSpiMode, kSpi3ClockHz};
const spi::Device hardware::kMag{spi::Bus::k3, GPIOA, GPIO_PIN_14, Magnetometer::kSpiMode, kSpi3ClockHz};

const spi::Device hardware::kFlash{spi::Bus::k1, GPIOA, GPIO_PIN_3, Flash::kSpiMode, Flash::kMaxClockHz};
const spi::Device hardware::kRadio{spi::Bus::k1, GPIOB, GPIO_PIN_9, Radio::kSpiMode, Radio::kMaxClockHz};

// Overload two spi devices for SD card handling to cover different modes
const spi::Device hardware::kSdIdentify{spi::Bus::k1, GPIOC, GPIO_PIN_6, SdCard::kSpiMode, SdCard::kIdentifyClockHz};
const spi::Device hardware::kSdCard{spi::Bus::k1, GPIOC, GPIO_PIN_6, SdCard::kSpiMode, SdCard::kMaxClockHz};

const adc::Channel hardware::kBatterySense{adc::Converter::k1, ADC_CHANNEL_14, adc::SampleTime::k144Cycles};
const adc::Channel hardware::kServoCurrent{adc::Converter::k1, ADC_CHANNEL_10, adc::SampleTime::k28Cycles};
const adc::Channel hardware::kServoFeedback{adc::Converter::k2, ADC_CHANNEL_15, adc::SampleTime::k144Cycles};

bool hardware::startDevices() {
    rgbled::setCalibration(pinmap::kLedCalibration);
    rgbled::attach();

    g_faults = 0;
    g_code_group = 0;
    g_code_member = 0;

    record(Subsystem::kClock, clock::init());

    record(Subsystem::kI2c, i2c::init());
    record(Subsystem::kSpi, spi::init());
    record(Subsystem::kAdc, adc::init());

    // An SD card in native mode does not locks down the bus. It must be put into SPI mode first
    record(Subsystem::kSdCard, kSdIdentify.attach() && kSdCard.attach() && g_sd_card.attach(kSdIdentify, kSdCard));
    record(Subsystem::kFlash, kFlash.attach() && g_flash.attach(kFlash));

    // CE on PB5, IRQ on PB4
    record(Subsystem::kRadio, kRadio.attach() && g_radio.attach(kRadio, GPIOB, GPIO_PIN_5, GPIOB, GPIO_PIN_4));

    record(Subsystem::kImu, kImu.attach() && g_imu.attach(kImu));
    record(Subsystem::kMag, kMag.attach() && g_magnetometer.attach(kMag));
    record(Subsystem::kBarometer, g_barometer.attach(i2c::Bus::k1, Barometer::Address::kCsbLow));
    record(Subsystem::kGps, g_gps.attach(i2c::Bus::k1));

    record(Subsystem::kVoltageSense, g_voltage_sense.attach(kBatterySense));

    record(Subsystem::kServo, g_servo.attach(kServoCurrent, kServoFeedback));
    record(Subsystem::kPyro, g_pyro.attach());

    if (g_faults == 0) {
        rgbled::play(rgbled::Colour::green, rgbled::kSolid);
        return true;
    }

    showFaults();

    return false;
}

void hardware::reportFault(Subsystem subsystem) {
    record(subsystem, false);
    showFaults();
}

void hardware::stopDevices() {
    // Pyro, servo go first for safety
    g_pyro.detach();
    g_servo.detach();

    g_voltage_sense.detach();

    g_gps.detach();
    g_barometer.detach();
    g_magnetometer.detach();
    g_imu.detach();

    g_radio.detach();

    g_flash.detach();
    g_sd_card.detach();
}

void hardware::update(const clock::Tick& tick) {
    const uint32_t imu_pushed = g_imu.samples().end();

    g_imu.update(tick);
    g_magnetometer.update(tick);
    g_gps.update(tick);

    // Skip a loop if it completed a batch drain or a GPS transfer to avoid overrunning time limit
    if (g_imu.samples().end() == imu_pushed && !i2c::busy(i2c::Bus::k1)) {
        g_barometer.update(tick);
    }

    adc::update(tick);
    g_voltage_sense.update(tick);
    g_servo.update(tick);
    g_pyro.update(tick);
    g_radio.update(tick);

    updateIndicator();
}

uint32_t hardware::faults() {
    return g_faults;
}

DeviceStatus hardware::status(Subsystem subsystem) {
    switch (subsystem) {
        case Subsystem::kImu:
            return g_imu.status();
        case Subsystem::kMag:
            return g_magnetometer.status();
        case Subsystem::kBarometer:
            return g_barometer.status();
        case Subsystem::kGps:
            return g_gps.status();
        case Subsystem::kVoltageSense:
            return g_voltage_sense.status();
        case Subsystem::kFlash:
            return g_flash.status();
        case Subsystem::kSdCard:
            return g_sd_card.status();
        case Subsystem::kServo:
            return g_servo.status();
        case Subsystem::kPyro:
            return g_pyro.status();
        case Subsystem::kRadio:
            return g_radio.status();
        case Subsystem::kClock:
        case Subsystem::kI2c:
        case Subsystem::kSpi:
        case Subsystem::kAdc:
            break;
    }

    return DeviceStatus::kNotAttached;
}

Imu& hardware::imu() {
    return g_imu;
}

Magnetometer& hardware::magnetometer() {
    return g_magnetometer;
}

Barometer& hardware::barometer() {
    return g_barometer;
}

Gps& hardware::gps() {
    return g_gps;
}

VoltageSense& hardware::voltageSense() {
    return g_voltage_sense;
}

Flash& hardware::flash() {
    return g_flash;
}

SdCard& hardware::sdCard() {
    return g_sd_card;
}

Servo& hardware::servo() {
    return g_servo;
}

Pyro& hardware::pyro() {
    return g_pyro;
}

Radio& hardware::radio() {
    return g_radio;
}
