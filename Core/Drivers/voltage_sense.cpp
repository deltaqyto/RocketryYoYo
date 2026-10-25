/**
 * @file voltage_sense.cpp
 * @brief Battery voltage readout
 */
#include "voltage_sense.h"

#include "clock.h"

static_assert(adc::kFullScale * VoltageSense::kAverageScale <= UINT16_MAX, "A full scale doesn't fit in Sample::average_voltage_counts");

/*
 * Voltage sense is calculated as a linear fit modelling the voltage divider and diode drop in the circuitry
 * Average and instantaneous voltages are provided
 */

namespace {

    /// Max sample intervals before marking adc as stalled
    constexpr uint32_t kStallIntervals = 4;

    // Default stall period when using rate = 0
    constexpr uint32_t kMinStallIntervalTicks = clock::kTicksPerSecond / 100;

} // namespace

VoltageSense::VoltageSense(uint16_t window, uint16_t sample_rate_hz)
    : window_length_(window),
      sample_rate_hz_(sample_rate_hz) {
}

bool VoltageSense::attach(const adc::Channel& channel) {
    detach();

    channel_ = &channel;

    if (window_length_ == 0 || window_length_ > kMaxWindow) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    if (!channel.attach()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    sample_interval_ticks_ = (sample_rate_hz_ != 0) ? (clock::kTicksPerSecond / sample_rate_hz_) : 0;
    stall_ticks_ = kStallIntervals * ((sample_interval_ticks_ > kMinStallIntervalTicks) ? sample_interval_ticks_ : kMinStallIntervalTicks);

    attached_ = true;

    next_sample_ticks_ = clock::ticks64();

    // Hold off kOk until update() has collected a sample
    status_ = DeviceStatus::kNotAttached;

    return true;
}

void VoltageSense::detach() {
    if (attached_) {
        channel_->detach();
    }

    channel_ = nullptr;
    attached_ = false;
    status_ = DeviceStatus::kNotAttached;

    sample_ = {};
    window_sum_ = 0;
    window_count_ = 0;
    window_next_ = 0;
    next_sample_ticks_ = 0;
}

void VoltageSense::update(const clock::Tick& tick) {
    if (!attached_) {
        return;
    }

    const uint64_t now = tick.now_ticks;

    if (now < next_sample_ticks_) {
        return;
    }

    const DeviceStatus collected = collect();

    // Leave the slot alone until the adc has a reading
    if (collected == DeviceStatus::kNotAttached) {
        if (sample_.id != 0 && (now - sample_.time_ticks) > stall_ticks_) {
            status_ = DeviceStatus::kStalled;
        }

        return;
    }

    next_sample_ticks_ = now + sample_interval_ticks_;
    status_ = collected;
}

const VoltageSense::SampleFeed& VoltageSense::samples() const {
    return samples_;
}

DeviceStatus VoltageSense::status() const {
    return status_;
}

uint32_t VoltageSense::sampleId() const {
    return sample_.id;
}

VoltageSense::Sample VoltageSense::sample() const {
    return sample_;
}

VoltageSense::Reading VoltageSense::reading() const {
    return reading(sample_);
}

VoltageSense::Reading VoltageSense::reading(Sample sample) const {
    const float voltage = correct(adc::volts(sample.voltage_counts));
    const float mean_counts = static_cast<float>(sample.average_voltage_counts) / static_cast<float>(kAverageScale);
    const float pin_volts = (mean_counts * adc::kReferenceV) / static_cast<float>(adc::kFullScale);

    // Apply correction to average directly since it is all linear
    return {sample.time_ticks, sample.id, voltage, correct(pin_volts)};
}

bool VoltageSense::setCalibration(float gain, float offset_v) {
    if (gain <= 0.0f) {
        return false;
    }

    gain_ = gain;
    offset_v_ = offset_v;

    return true;
}

float VoltageSense::gain() const {
    return gain_;
}

float VoltageSense::offsetV() const {
    return offset_v_;
}

float VoltageSense::correct(float pin_volts) const {
    return (pin_volts * gain_) + offset_v_;
}

DeviceStatus VoltageSense::collect() {
    uint16_t counts = 0;
    uint64_t converted_ticks = 0;

    if (channel_ == nullptr) {
        return DeviceStatus::kBusError;
    }

    const DeviceStatus status = channel_->latest(counts, converted_ticks);

    if (status != DeviceStatus::kOk) {
        return status;
    }

    if (converted_ticks == sample_.time_ticks) {
        return DeviceStatus::kNotAttached;
    }

    if (window_count_ == window_length_) {
        window_sum_ -= window_[window_next_];
    } else {
        window_count_++;
    }

    window_[window_next_] = counts;
    window_sum_ += counts;
    window_next_ = static_cast<uint16_t>((window_next_ + 1) % window_length_);

    sample_.time_ticks = converted_ticks;
    sample_.id++;
    sample_.voltage_counts = counts;

    // Averaging N conversions recovers at most half of log2 N bits. 4 bits therefore covers a 256 window size
    sample_.average_voltage_counts =static_cast<uint16_t>(((window_sum_ * kAverageScale) + (window_count_ / 2)) / window_count_);
    samples_.push(sample_);

    return DeviceStatus::kOk;
}
