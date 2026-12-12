/**
 * @file pad.cpp
 * @brief Pad conditions averaged over a window the vehicle stays still through
 */
#include <math.h>

#include <optional>

#include "barometer.h"
#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "feed.h"
#include "flight_parameters.h"
#include "hardware.h"
#include "imu.h"
#include "math_utils.h"
#include "procedures.h"
#include "site_parameters.h"

namespace {

    using calibration::procedures::kHighestDieC;
    using calibration::procedures::kHighestPadC;
    using calibration::procedures::kHighestPressurePa;
    using calibration::procedures::kLowestDieC;
    using calibration::procedures::kLowestPadC;
    using calibration::procedures::kLowestPressurePa;
    using calibration::procedures::kMaxGyroZeroRps;
    using calibration::procedures::kProgressTicks;
    using calibration::Procedure;
    using Phase = Procedure::Phase;

    float g_supplied_c = 0.0f;
    bool g_temperature_supplied = false;

    bool plausiblePadC(float celsius) {
        return celsius >= kLowestPadC && celsius <= kHighestPadC;
    }

    /// Leave the vehicle still on the pad. Any motion starts the window again
    class Pad : public Procedure {
    public:
        const char* name() const override {
            return "pad";
        }

        bool perBoot() const override {
            return true;
        }

        bool ready() const override {
            return hardware::imu().status() == DeviceStatus::kOk && hardware::barometer().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            solved_ = false;
            failure_ = nullptr;
            restart(tick);
        }

        Phase update(const clock::Tick& tick) override {
            Imu::Sample imu_sample = {};

            // Corrected readings, so the zero is what is left on top of the stored corrections
            while (imu_->next(imu_sample)) {
                const Imu::Reading reading = hardware::imu().reading(imu_sample);

                if (!still(reading)) {
                    restart(tick);
                    return Phase::kRunning;
                }

                gyro_sum_.x += reading.gyro.x;
                gyro_sum_.y += reading.gyro.y;
                gyro_sum_.z += reading.gyro.z;
                imu_temperature_sum_ += reading.temperature;
                imu_count_++;
                latest_ticks_ = reading.time_ticks;
            }

            // A window that dropped samples no longer averages the whole of it
            if (imu_->takeMissed() > 0) {
                restart(tick);
                return Phase::kRunning;
            }

            Barometer::Sample baro_sample = {};

            while (barometer_->next(baro_sample)) {
                const Barometer::Reading reading = hardware::barometer().reading(baro_sample);

                pressure_sum_ += reading.pressure;
                baro_temperature_sum_ += reading.temperature;
                baro_count_++;
            }

            if (imu_count_ == 0 || baro_count_ == 0 || latest_ticks_ - start_ticks_ < fsm::flight::kPadWindowTicks) {
                return Phase::kRunning;
            }

            return solve();
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::Run::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_ && failure_ == nullptr};
        }

        uint16_t progress() const override {
            const uint64_t held_ticks = latest_ticks_ - start_ticks_;

            return static_cast<uint16_t>((held_ticks < fsm::flight::kPadWindowTicks ? held_ticks : fsm::flight::kPadWindowTicks) / kProgressTicks);
        }

        uint16_t goal() const override {
            return static_cast<uint16_t>(fsm::flight::kPadWindowTicks / kProgressTicks);
        }

        const char* failure() const override {
            return failure_;
        }

    private:
        void restart(const clock::Tick& tick) {
            imu_.emplace(hardware::imu().samples());
            barometer_.emplace(hardware::barometer().samples());

            start_ticks_ = tick.now_ticks;
            latest_ticks_ = tick.now_ticks;

            gyro_sum_ = {};
            imu_temperature_sum_ = 0.0f;
            imu_count_ = 0;

            pressure_sum_ = 0.0;
            baro_temperature_sum_ = 0.0f;
            baro_count_ = 0;
        }

        bool still(const Imu::Reading& reading) const {
            return fabsf(vec3::length(reading.accel) - site::g) < fsm::flight::kStillAccelToleranceMps2 && vec3::length(reading.gyro) < fsm::flight::kStillRateRps;
        }

        Phase solve() {
            const float imu_count = static_cast<float>(imu_count_);
            const float baro_count = static_cast<float>(baro_count_);

            result_.time_ticks = latest_ticks_;
            result_.gyro_zero = gyro_sum_ / imu_count;
            result_.gyro_zero_c = imu_temperature_sum_ / imu_count;
            result_.pad_pressure_pa = static_cast<float>(pressure_sum_ / static_cast<double>(baro_count_));
            result_.pad_temperature_c = g_temperature_supplied ? g_supplied_c : baro_temperature_sum_ / baro_count;
            result_.temperature_supplied = g_temperature_supplied;
            solved_ = true;

            if (!(vec3::length(result_.gyro_zero) <= kMaxGyroZeroRps)) {
                failure_ = "gyro zero out of range";
            } else if (!(result_.gyro_zero_c >= kLowestDieC && result_.gyro_zero_c <= kHighestDieC)) {
                failure_ = "die temperature out of range";
            } else if (!(result_.pad_pressure_pa >= kLowestPressurePa && result_.pad_pressure_pa <= kHighestPressurePa)) {
                failure_ = "pad pressure out of range";
            } else if (!plausiblePadC(result_.pad_temperature_c)) {
                failure_ = "pad temperature out of range";
            }

            return failure_ == nullptr ? Phase::kDone : Phase::kFailed;
        }

        std::optional<Cursor<Imu::SampleFeed>> imu_;
        std::optional<Cursor<Barometer::SampleFeed>> barometer_;
        calibration::Run result_ = {};

        uint64_t start_ticks_ = 0;
        uint64_t latest_ticks_ = 0;

        Vec3 gyro_sum_ = {};
        float imu_temperature_sum_ = 0.0f;
        uint32_t imu_count_ = 0;

        double pressure_sum_ = 0.0;
        float baro_temperature_sum_ = 0.0f;
        uint32_t baro_count_ = 0;

        const char* failure_ = nullptr;
        bool solved_ = false;
    };

    Pad g_pad;

} // namespace

calibration::Procedure& calibration::procedures::pad() {
    return g_pad;
}

bool calibration::procedures::enterPadTemperature(float celsius) {
    if (!plausiblePadC(celsius)) {
        return false;
    }

    g_supplied_c = celsius;
    g_temperature_supplied = true;

    return true;
}

void calibration::procedures::clearPadTemperature() {
    g_temperature_supplied = false;
}
