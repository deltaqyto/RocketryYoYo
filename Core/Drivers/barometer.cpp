/**
 * @file barometer.cpp
 * @brief MS5611-01BA03 barometer driver
 */
#include "barometer.h"

#include <math.h>

#include "clock.h"

/*
 * Per device operation, it must be commanded to start conversion, and must be read after it is done (bounded amount of time)
 * Early reads spoil the conversion, so delay time is tracked before triggering a read. Native units of device is pascals and 1/100 deg C.
 */

namespace {

    // Command bytes
    constexpr uint8_t kCmdReset = 0x1E;
    constexpr uint8_t kCmdConvertD1 = 0x40; // pressure, OR'd with the oversampling index doubled
    constexpr uint8_t kCmdConvertD2 = 0x50; // temperature, same encoding
    constexpr uint8_t kCmdAdcRead = 0x00;
    constexpr uint8_t kCmdPromRead = 0xA0; // OR'd with the word index doubled

    constexpr uint32_t kPromWords = 8;

    // Datasheet worst case conversion times, indexed by Oversampling
    constexpr uint32_t kConversionUs[] = {600, 1170, 2280, 4540, 9040};

    constexpr uint32_t conversionTicks(Barometer::Oversampling oversampling) {
        return kConversionUs[(uint8_t)oversampling] * clock::kTicksPerUs;
    }

    // No command is answered while the PROM reloads after a reset
    constexpr uint32_t kResetUs = 2800;

    // Sample intervals without a result before conversions count as dead
    constexpr uint32_t kStallIntervals = 4;

    // International barometric formula, over the US Standard Atmosphere 1976 troposphere
    constexpr float kSeaLevelTempK = 288.15f;
    constexpr float kLapseRate = 0.0065f; // K/m
    constexpr float kGravity = 9.80665f; // m/s^2
    constexpr float kAirMolarMass = 0.0289644f; // kg/mol
    constexpr float kGasConstant = 8.31432f; // J/(mol K), the value the 1976 standard is defined with
    constexpr float kBarometricFac = 100.0f * kSeaLevelTempK / kLapseRate; // centimetres
    constexpr float kLapseExponent = kGasConstant * kLapseRate / (kGravity * kAirMolarMass);

    // Datasheet CRC-4 over the eight PROM words, taken with the stored CRC nibble masked out
    uint8_t promCrc4(const uint16_t* prom) {
        uint16_t rem = 0;

        for (uint32_t i = 0; i < kPromWords * 2; i++) {
            // Skip low byte of last word since it contains CRC
            const uint16_t word = ((i >> 1) == (kPromWords - 1)) ? (uint16_t)(prom[i >> 1] & 0xFF00) : prom[i >> 1];
            rem ^= (i & 1) ? (uint16_t)(word & 0x00FF) : (uint16_t)(word >> 8);

            for (uint32_t bit = 0; bit < 8; bit++) {
                rem = (rem & 0x8000) ? (uint16_t)((rem << 1) ^ 0x3000) : (uint16_t)(rem << 1);
            }
        }

        return (uint8_t)((rem >> 12) & 0x0F);
    }

} // namespace

Barometer::Barometer(Oversampling oversampling, uint16_t temperature_decimation, uint16_t sample_rate_hz)
    : sample_rate_hz_(sample_rate_hz),
      decimation_((temperature_decimation != 0) ? temperature_decimation : 1),
      oversampling_(oversampling) {
}

bool Barometer::attach(i2c::Bus bus, Address address) {
    detach();

    bus_ = bus;
    address_ = address;

    // Cannot process delays without a clock
    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    if (!sendCommand(kCmdReset)) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    clock::delayUs(kResetUs);

    if (!readProm()) {
        return false;
    }

    // Figure out conversion tickrate, accounting for temperature reads and maximum sensor rates
    const uint64_t conversion_ticks = conversionTicks(oversampling_);
    const uint32_t floor_ticks = (uint32_t)((conversion_ticks * (decimation_ + 1u) + decimation_ - 1u) / decimation_);
    const uint32_t requested_ticks = (sample_rate_hz_ != 0) ? (clock::kTicksPerSecond + sample_rate_hz_ / 2u) / sample_rate_hz_ : 0;
    sample_interval_ticks_ = (requested_ticks > floor_ticks) ? requested_ticks : floor_ticks;
    stall_ticks_ = sample_interval_ticks_ * kStallIntervals;

    attached_ = true;

    // Draw a temperature sample to prime compensation
    next_sample_ticks_ = clock::ticks64();

    if (!startConversion(true)) {
        attached_ = false;
        status_ = DeviceStatus::kBusError;
        return false;
    }

    last_result_ticks_ = clock::ticks64();
    status_ = DeviceStatus::kOk;

    return true;
}

void Barometer::detach() {
    attached_ = false;
    state_ = State::kIdle;
    status_ = DeviceStatus::kNotAttached;

    for (uint32_t word = 0; word < kPromWords; word++) {
        prom_[word] = 0;
    }

    sample_ = {};
    raw_pressure_ = 0;
    raw_temperature_ = 0;
    conversion_start_ticks_ = 0;
    next_sample_ticks_ = 0;
    last_result_ticks_ = 0;
    sample_interval_ticks_ = 0;
    stall_ticks_ = 0;
    decimation_count_ = 0;
}

void Barometer::update(const clock::Tick& tick) {
    if (!attached_) {
        return;
    }

    if (state_ == State::kIdle) {
        startPressureIfDue(tick.now_ticks);
        return;
    }

    if ((tick.now_ticks - conversion_start_ticks_) < conversionTicks(oversampling_)) {
        // The device still takes commands, so the part has stalled instead of a bus error
        if ((tick.now_ticks - last_result_ticks_) > stall_ticks_) {
            status_ = DeviceStatus::kStalled;
        }

        return;
    }

    uint32_t raw = 0;

    if (!readAdc(raw)) {
        state_ = State::kIdle;
        status_ = DeviceStatus::kBusError;
        return;
    }

    // Discard 0 readings as requesting a reading too early will return 0
    if (raw == 0) {
        startConversion(state_ == State::kConvertingTemperature);
        return;
    }

    if (state_ == State::kConvertingTemperature) {
        raw_temperature_ = raw;
        state_ = State::kIdle;
        startPressureIfDue(tick.now_ticks);
        return;
    }

    raw_pressure_ = raw;
    compensate();
    samples_.push(sample_);
    state_ = State::kIdle;

    last_result_ticks_ = tick.now_ticks;

    status_ = DeviceStatus::kOk;

    decimation_count_++;
    if (decimation_count_ >= decimation_) {
        decimation_count_ = 0;

        if (!startConversion(true)) {
            status_ = DeviceStatus::kBusError;
        }

        return;
    }

    startPressureIfDue(tick.now_ticks);
}

void Barometer::startPressureIfDue(uint64_t now) {
    if (now < next_sample_ticks_) {
        return;
    }

    // Advance schedule before retrying to avoid retry loops
    advanceSchedule(now);

    if (!startConversion(false)) {
        status_ = DeviceStatus::kBusError;
    }
}

DeviceStatus Barometer::status() const {
    return status_;
}

void Barometer::setReferencePressure(int32_t pascals) {
    reference_pa_ = pascals;
}

const Barometer::SampleFeed& Barometer::samples() const {
    return samples_;
}

uint32_t Barometer::sampleId() const {
    return sample_.id;
}

Barometer::Sample Barometer::sample() const {
    return sample_;
}

Barometer::Reading Barometer::reading() const {
    return reading(sample_);
}

Barometer::Reading Barometer::reading(Sample sample) const {
    return {sample.time_ticks, sample.id, (float)sample.pressure, (float)sample.temperature / 100.0f};
}

int32_t Barometer::altitude() const {
    return altitude(sample_.pressure);
}

int32_t Barometer::altitude(int32_t pressure) const {
    if (pressure <= 0 || reference_pa_ <= 0) {
        return 0;
    }

    const float ratio = (float)pressure / (float)reference_pa_;
    return (int32_t)(kBarometricFac * (1.0f - powf(ratio, kLapseExponent)));
}

int32_t Barometer::altitude(Sample sample) const {
    return altitude(sample.pressure);
}

bool Barometer::sendCommand(uint8_t command) {
    return i2c::transmit(bus_, (uint8_t)address_, &command, 1) == DeviceStatus::kOk;
}

bool Barometer::readBytes(uint8_t command, uint8_t* data, uint16_t length) {
    if (!sendCommand(command)) {
        return false;
    }

    return i2c::receive(bus_, (uint8_t)address_, data, length) == DeviceStatus::kOk;
}

bool Barometer::readProm() {
    for (uint32_t word = 0; word < kPromWords; word++) {
        uint8_t raw[2] = {};

        if (!readBytes((uint8_t)(kCmdPromRead | (word << 1)), raw, sizeof(raw))) {
            status_ = DeviceStatus::kBusError;
            return false;
        }

        prom_[word] = (uint16_t)((raw[0] << 8) | raw[1]);
    }

    // An unchanging byte is what both an empty bus and a part holding the line read as, rather than a part that answered badly
    if (prom_[1] == 0 || prom_[1] == 0xFFFF) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    if (promCrc4(prom_) != (prom_[7] & 0x0F)) {
        status_ = DeviceStatus::kSelfTestFailed;
        return false;
    }

    return true;
}

bool Barometer::readAdc(uint32_t& raw) {
    uint8_t bytes[3] = {};

    if (!readBytes(kCmdAdcRead, bytes, sizeof(bytes))) {
        return false;
    }

    raw = ((uint32_t)bytes[0] << 16) | ((uint32_t)bytes[1] << 8) | (uint32_t)bytes[2];
    return true;
}

void Barometer::advanceSchedule(uint64_t now) {
    next_sample_ticks_ += sample_interval_ticks_;

    // Skip any samples that are too far in the past (> 1x sample interval in the past)
    if (now > next_sample_ticks_ + sample_interval_ticks_) {
        next_sample_ticks_ = now + sample_interval_ticks_;
    }
}

bool Barometer::startConversion(bool temperature) {
    const uint8_t base = temperature ? kCmdConvertD2 : kCmdConvertD1;

    if (!sendCommand((uint8_t)(base | ((uint8_t)oversampling_ << 1)))) {
        state_ = State::kIdle;
        return false;
    }

    conversion_start_ticks_ = clock::ticks64();
    state_ = temperature ? State::kConvertingTemperature : State::kConvertingPressure;

    return true;
}

// First and second order compensation as described in the datasheet
void Barometer::compensate() {
    const int64_t d1 = (int64_t)raw_pressure_;
    const int64_t d2 = (int64_t)raw_temperature_;

    const int64_t dt = d2 - ((int64_t)prom_[5] * 256);
    int64_t temp = 2000 + (dt * (int64_t)prom_[6]) / 8388608;
    int64_t off = ((int64_t)prom_[2] * 65536) + (dt * (int64_t)prom_[4]) / 128;
    int64_t sens = ((int64_t)prom_[1] * 32768) + (dt * (int64_t)prom_[3]) / 256;

    if (temp < 2000) {
        const int64_t cold = temp - 2000;
        int64_t off2 = 5 * cold * cold / 2;
        int64_t sens2 = 5 * cold * cold / 4;

        if (temp < -1500) {
            const int64_t frozen = temp + 1500;
            off2 += 7 * frozen * frozen;
            sens2 += 11 * frozen * frozen / 2;
        }

        temp -= (dt * dt) / 2147483648LL;
        off -= off2;
        sens -= sens2;
    }

    sample_.time_ticks = conversion_start_ticks_;
    sample_.pressure = (int32_t)((((d1 * sens) / 2097152) - off) / 32768);
    sample_.temperature = (int32_t)temp;
    sample_.id++;
}
