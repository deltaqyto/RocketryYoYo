/**
 * @file servo.h
 * @brief Combination servo driver
 */
#pragma once

#include <stdint.h>

#include "adc.h"
#include "clock.h"
#include "device_types.h"
#include "feed.h"

class Servo {
public:
    /// Servo frame period
    static constexpr uint16_t kPeriodUs = 20000;

    /// Pulse widths for full travel range
    static constexpr uint16_t kPulseMinUs = 500;
    static constexpr uint16_t kPulseMaxUs = 2500;

    /// Position for pulse widths
    static constexpr float kPositionAtMinPulse = 180.0f;
    static constexpr float kPositionAtMaxPulse = 0.0f;

    /// INA180A1 gain, in V/V
    static constexpr float kCurrentGain = 20.0f;

    /// 10mR shunt for current sense. Full scale is 16.5 A
    static constexpr float kShuntOhms = 0.01f;

    /// Samples held in samples(), 40 ms
    static constexpr uint16_t kFeedDepth = 4;

    struct Sample {
        uint64_t time_ticks; ///< clock::ticks64() of newest reading
        uint32_t id; ///< Monotonic increasing id
        uint16_t motor_current_counts;
        uint16_t feedback_counts;
    };

    struct Reading {
        uint64_t time_ticks;
        uint32_t id;
        float motor_current; ///< A
        float feedback; ///< Potentiometer position, 0 - 1
    };

    using SampleFeed = Feed<Sample, kFeedDepth>;

    /// Conversions per second on the current, feedback channels. 0 = max rate
    Servo(uint16_t sample_rate_hz = 100);

    /// False if the clock is stopped, a channel will not attach, or another instance holds the timer
    bool attach(const adc::Channel& current, const adc::Channel& feedback);

    void detach();

    /// Take new readings of current and feedback if the sample interval has passed
    void update(const clock::Tick& tick);

    /// Every current and feedback pair taken. Not cleared by detach()
    const SampleFeed& samples() const;

    /// Driver status. One of: kOk, kNotAttached, kClockStopped, kBadConfiguration, kBusError, kStalled
    DeviceStatus status() const;

    /// Enable/disable the servo
    void setEnable(bool enabled);

    bool enabled() const;

    /// Set commanded position
    void setPosition(float position);

    float position() const;

    /// Monotonic increasing id
    uint32_t sampleId() const;

    Sample sample() const;

    Reading reading() const;

    Reading reading(Sample sample) const;

    /// Raw reading()
    Reading raw(Sample sample) const;

    /// Amplifier output at no current
    void setCurrentZero(float amps);

private:
    /// Start motor pwm output. False if the timer is misconfigured or will not start
    bool startPwm();

    void stopPwm();

    /// Schedule new pwm settings
    void applyPulse();

    /// Take counts from both adc channels. kNotAttached until both have new data
    DeviceStatus collect();

    Sample sample_ = {};
    SampleFeed samples_;

    uint64_t next_sample_ticks_ = 0;
    uint64_t current_ticks_ = 0;
    uint64_t feedback_ticks_ = 0;

    const adc::Channel* current_ = nullptr;
    const adc::Channel* feedback_ = nullptr;

    uint32_t sample_interval_ticks_ = 0;
    uint32_t stall_ticks_ = 0;

    float current_zero_a_ = 0.0f;

    uint16_t pulse_us_ = kPulseMaxUs;

    uint16_t sample_rate_hz_;

    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool enabled_ = false;
    bool attached_ = false;
};
