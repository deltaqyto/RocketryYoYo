/**
 * @file magnetometer.h
 * @brief MMC5983MA 3-axis magnetometer driver
 *
 * Reading is SI, as tesla
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "device_types.h"
#include "feed.h"
#include "math_types.h"
 #include "sensor_calibration.h"
#include "spi.h"

/// 16 bit 3 axis magnetic field readings
class Magnetometer {
public:
    static constexpr spi::Mode kSpiMode = spi::Mode::k0;
    static constexpr uint32_t kMaxClockHz = 10000000;

    /// Full scale = 8 gauss
    static constexpr float kRangeT = 0.0008f;

    /// Samples held in samples(), 32 ms
    static constexpr uint16_t kFeedDepth = 32;

    /// What the device produced
    struct Sample {
        uint64_t time_ticks; ///< clock::ticks64(), taken at data ready
        uint32_t id; ///< Monotonic increasing id
        int16_t field[3];  // 16 bit readings, 18b is not used
    };

    /// One sample in SI
    struct Reading {
        uint64_t time_ticks;
        uint32_t id;
        Vec3 field; ///< tesla
    };

    using SampleFeed = Feed<Sample, kFeedDepth>;


    /// Decimation filter bandwidth allowed by the sensor. RMS noise and output rate provided
    enum class Bandwidth : uint8_t {
        k100Hz, ///< 0.4 mG 50 Hz
        k200Hz, ///< 0.6 mG 100 Hz
        k400Hz, ///< 0.8 mG 225 Hz
        k800Hz, ///< 1.2 mG 580 Hz, or 1000 Hz in continuous mode
    };


    /// Continuous output rates allowed by the sensor
    enum class Rate : uint8_t {
        kFastest, ///< Pick the maximum possible given bandwidth constraints
        k1Hz,
        k10Hz,
        k20Hz,
        k50Hz,
        k100Hz,
        k200Hz, ///< Only available at Bandwidth::k200Hz
        k1000Hz, ///< Only available at Bandwidth::k800Hz
    };

    /// Field readings per SET/RESET pulse allowed by the sensor
    enum class Degauss : uint8_t {
        kEveryReading, ///< Flips the bridge fully per reading (ie, half data rate)
        k25,
        k75,
        k100,
        k250,
        k500,
        k1000,
        k2000,
    };

    Magnetometer(Bandwidth bandwidth = Bandwidth::k800Hz, Rate rate = Rate::kFastest, Degauss degauss = Degauss::k100);

    /// Reset, check the product ID and start measuring. False if the settings are unreachable, the clock is stopped, the bus is down, or the device did not identify
    bool attach(const spi::Device& device);

    /// Put the device in its lowest power state and release it
    void detach();

    /// Read out a stamped sample. Non-blocking. Call at least once per sample
    void update(const clock::Tick& tick);

    /// Every sample read out. Not cleared by detach()
    const SampleFeed& samples() const;

    /// Current driver/device status
    DeviceStatus status() const;

    /// Configured sample rate
    uint16_t sampleRateHz() const;

    /// Mark time on data ready interrupt
    void onDataReady(uint64_t time_ticks);

    /// Id of the latest sample. Monotonic increasing id
    uint32_t sampleId() const;

    /// Most recent device sample
    Sample sample() const;

    /// Most recent reading
    Reading reading() const;

    /// Convert a sample into a reading
    Reading reading(Sample sample) const;

    /// Raw reading()
    Reading raw(Sample sample) const;

    /// Set corrections
    void setCorrection(const calibration::Field& field, const calibration::FieldAlignment& alignment);

private:
    /// Determine device config matching requirements
    bool resolve();

    /// Claim the data ready capture unit. False if the timer clock will not divide into ticks, or another instance holds it
    bool startCapture();

    void stopCapture();

    bool writeRegister(uint8_t reg, uint8_t value);
    bool readBytes(uint8_t reg, uint8_t* data, uint16_t length);
    bool reset();
    bool identify();
    bool start();

    /// Tick the latest conversion finished at. Captured = did the reading come from the interrupt capture
    uint64_t stampTicks(bool& captured);

    Sample sample_ = {};
    SampleFeed samples_;

    calibration::Field correction_ = {};
    calibration::FieldAlignment alignment_ = {};

    volatile uint64_t ready_ticks_ = 0;
    volatile uint32_t ready_count_ = 0;
    uint32_t reads_ = 0;

    const spi::Device* device_ = nullptr;

    uint64_t last_result_ticks_ = 0;
    uint32_t stall_ticks_ = 0;

    uint16_t resolved_rate_hz_ = 0;

    uint8_t control0_ = 0;
    uint8_t control1_ = 0;
    uint8_t control2_ = 0;

    Bandwidth bandwidth_;
    Rate rate_;
    Degauss degauss_;
    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool attached_ = false;
};
