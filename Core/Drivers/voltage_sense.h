/**
 * @file voltage_sense.h
 * @brief Battery voltage readout
 */
#pragma once

#include <stdint.h>

#include "adc.h"
#include "clock.h"
#include "device_types.h"
#include "feed.h"

class VoltageSense {
public:
    /// Vbat = kGain * vsense + kOffsetV
    static constexpr float kGain = 3.0f;
    static constexpr float kOffsetV = 0.0f;

    // Sliding window size
    static constexpr uint16_t kMaxWindow = 128;

    /// Sample average steps per converter count
    static constexpr uint16_t kAverageScale = 16;

    /// Samples held in samples(), 40 ms
    static constexpr uint16_t kFeedDepth = 4;

    struct Sample {
        uint64_t time_ticks; ///< clock::ticks64() for latest voltage reading
        uint32_t id; ///< Monotonic increasing id
        uint16_t voltage_counts;
        uint16_t average_voltage_counts; ///< Window mean in 1/kAverageScale counts
    };

    struct Reading {
        uint64_t time_ticks;
        uint32_t id;
        float voltage; ///< Instantaneous vbat
        float average_voltage; ///< Window average vbat
    };

    using SampleFeed = Feed<Sample, kFeedDepth>;

    /// Window size, sample rate. Rate 0 for maximum rate
    VoltageSense(uint16_t window = 64, uint16_t sample_rate_hz = 100);

    /// False if the window is longer than kMaxWindow, the clock is stopped, or the adc channel will not attach
    bool attach(const adc::Channel& channel);

    void detach();

    /// Try to include new conversions into the window
    void update(const clock::Tick& tick);

    /// Every conversion taken into the window. Not cleared by detach()
    const SampleFeed& samples() const;

    /// Current driver/converter status
    DeviceStatus status() const;

    /// Id of the latest sample. Monotonic increasing id
    uint32_t sampleId() const;

    Sample sample() const;

    Reading reading() const;

    Reading reading(Sample sample) const;

    /// Measured correction from pin volts to battery volts, replacing kGain and kOffsetV. A gain of zero or less is refused and leaves both as they were
    bool setCalibration(float gain, float offset_v);

    float gain() const;

    float offsetV() const;

private:
    /// Update window with new data. kNotAttached while no conversion exists
    DeviceStatus collect();

    /// Convert vsense to vbat
    float correct(float pin_volts) const;

    Sample sample_ = {};
    SampleFeed samples_;

    uint16_t window_[kMaxWindow] = {};
    uint32_t window_sum_ = 0;

    uint64_t next_sample_ticks_ = 0;

    const adc::Channel* channel_ = nullptr;

    float gain_ = kGain;
    float offset_v_ = kOffsetV;

    uint32_t sample_interval_ticks_ = 0;
    uint32_t stall_ticks_ = 0;

    uint16_t window_length_;
    uint16_t window_count_ = 0;
    uint16_t window_next_ = 0;

    uint16_t sample_rate_hz_;

    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool attached_ = false;
};
