/**
 * @file barometer.h
 * @brief MS5611-01BA03 barometer driver
 *
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "device_types.h"
#include "feed.h"
#include "i2c.h"

/**
 * Temperature readings are interleaved automatically, taking up a pressure slot.
 * The pressure rate is therefore decimation/((decimation + 1) * conversion time).
 * Ensure that the I2C bus is activated before passing in.
 */
class Barometer {
public:
    /// Samples held in samples(), 38 ms
    static constexpr uint16_t kFeedDepth = 4;

    /// Samples per output (time, RMS pressure and altitude noise provided)
    enum class Oversampling : uint8_t {
        k256, ///< 0.6 ms 65 uBar 60 cm
        k512, ///< 1.17 ms 42 uBar 39 cm
        k1024, ///< 2.28 ms 27 uBar 25 cm
        k2048, ///< 4.54 ms 18 uBar 17 cm
        k4096, ///< 9.04 ms 12 uBar 10 cm
    };

    /// Set by the CSB pin
    enum class Address : uint8_t {
        kCsbHigh = 0x76,
        kCsbLow = 0x77,
    };

    /// What the device produced
    struct Sample {
        uint64_t time_ticks; ///< clock::ticks64() at the start of pressure measurement
        uint32_t id;  ///< Monotonic increasing id
        int32_t pressure;  ///< Pa
        int32_t temperature;  ///< 1/100 deg C
    };

    /// One sample in SI
    struct Reading {
        uint64_t time_ticks;
        uint32_t id;
        float pressure; ///< Pa
        float temperature; ///< degrees Celsius
    };

    using SampleFeed = Feed<Sample, kFeedDepth>;

    /// Decimation = pressure readings per temperature reading. Set sample rate to 0 for maximum rate
    Barometer(Oversampling oversampling = Oversampling::k4096, uint16_t temperature_decimation = 20, uint16_t sample_rate_hz = 0);

    /// Reset, CRC-check the calibration PROM and start converting. False if the clock is stopped, the device did not answer, or the PROM failed its CRC
    bool attach(i2c::Bus bus, Address address);

    /// Abandon the device and wipe stored PROM data
    void detach();

    /// Advance the conversion state machine. Call at least twice per conversion time
    void update(const clock::Tick& tick);

    /// Every compensated sample. Not cleared by detach()
    const SampleFeed& samples() const;

    /// Current driver/device status
    DeviceStatus status() const;

    /// Sea level reference for altitude(), in pascals
    void setReferencePressure(int32_t pascals);

    /// Id of the latest sample. Monotonic increasing id
    uint32_t sampleId() const;

    /// Most recent temperature-compensated reading
    Sample sample() const;

    /// Most recent sample in SI
    Reading reading() const;

    /// Like reading(), with the given sample
    Reading reading(Sample sample) const;

    /// Height of the latest sample above the reference pressure, in centimetres
    int32_t altitude() const;

    /// Like altitude(), with the given pressure in pascals
    int32_t altitude(int32_t pressure) const;

    /// Like altitude(), with the given sample
    int32_t altitude(Sample sample) const;

private:
    /// Currently scheduled conversion
    enum class State : uint8_t {
        kIdle,
        kConvertingPressure,
        kConvertingTemperature,
    };

    bool sendCommand(uint8_t command);
    bool readBytes(uint8_t command, uint8_t* data, uint16_t length);
    bool readProm();
    bool readAdc(uint32_t& raw);
    /// Determine when to fire the next sensor read
    void advanceSchedule(uint64_t now);
    /// Issue a conversion command (flag to set pressure vs temp mode). `advanceSchedule()` should be called alongside it.
    bool startConversion(bool temperature);
    void startPressureIfDue(uint64_t now);

    void compensate();

    uint16_t prom_[8] = {}; // Word 0 is factory data, 1 - 6 is coefficients, 7 is serial code and CRC
    Sample sample_ = {};
    SampleFeed samples_;

    uint64_t conversion_start_ticks_ = 0;
    uint64_t next_sample_ticks_ = 0;
    uint64_t last_result_ticks_ = 0;
    uint32_t stall_ticks_ = 0;

    uint32_t raw_pressure_ = 0;
    uint32_t raw_temperature_ = 0;

    uint32_t sample_interval_ticks_ = 0;

    int32_t reference_pa_ = 101325;

    uint16_t sample_rate_hz_;
    uint16_t decimation_;
    uint16_t decimation_count_ = 0;

    i2c::Bus bus_ = i2c::Bus::k1;
    Address address_ = Address::kCsbHigh;

    Oversampling oversampling_;
    State state_ = State::kIdle;
    DeviceStatus status_ = {};

    bool attached_ = false;
};
