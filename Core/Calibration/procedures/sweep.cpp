/**
 * @file sweep.cpp
 * @brief Servo feedback map including hysteresis
 */
#include <math.h>

#include <optional>

#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "feed.h"
#include "fin_control.h"
#include "hardware.h"
#include "procedures.h"
#include "servo.h"

namespace {

    using calibration::procedures::kAverageTicks;
    using calibration::procedures::kFirstSettleTicks;
    using calibration::procedures::kMinTravel;
    using calibration::procedures::kSettleTicks;
    using calibration::procedures::kStallA;
    using calibration::procedures::kStallTicks;
    using calibration::procedures::kSteps;
    using calibration::procedures::kSweepFromDeg;
    using calibration::procedures::kSweepToDeg;
    using calibration::Procedure;
    using Phase = Procedure::Phase;

    /// Free the servo output, then the board drives it across kSweepFromDeg to kSweepToDeg and back
    class Sweep : public Procedure {
    public:
        const char* name() const override {
            return "sweep";
        }

        bool ready() const override {
            return hardware::servo().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            samples_.emplace(fincontrol::samples());
            step_ = 0;
            solved_ = false;
            failure_ = nullptr;
            over_current_ = false;

            fincontrol::setServoDeg(angleAt(0));
            fincontrol::setEnabled(true);

            startStep(tick.now_ticks, kFirstSettleTicks);
        }

        Phase update(const clock::Tick& tick) override {
            Servo::Sample sample = {};

            while (samples_->next(sample)) {
                const Servo::Reading reading = hardware::servo().raw(sample);

                if (!checkCurrent(reading)) {
                    return stopWith("over current, sweep stopped");
                }

                if (reading.time_ticks >= average_from_ticks_) {
                    fraction_sum_ += reading.feedback;
                    fraction_count_++;
                }
            }

            if (tick.now_ticks < average_to_ticks_) {
                return Phase::kRunning;
            }

            if (fraction_count_ == 0) {
                return stopWith("no feedback");
            }

            const float fraction = fraction_sum_ / static_cast<float>(fraction_count_);

            if (step_ < calibration::ServoMap::kPoints) {
                rising_[step_] = fraction;
            } else {
                falling_[pointOf(step_)] = fraction;
            }

            step_++;

            if (step_ == kSteps) {
                fincontrol::setEnabled(false);
                return solve();
            }

            fincontrol::setServoDeg(angleAt(pointOf(step_)));
            startStep(tick.now_ticks, kSettleTicks);

            return Phase::kRunning;
        }

        void abort() override {
            fincontrol::setEnabled(false);
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::ServoMap::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_ && failure_ == nullptr};
        }

        uint16_t progress() const override {
            return step_;
        }

        uint16_t goal() const override {
            return kSteps;
        }

        const char* failure() const override {
            return failure_;
        }

    private:
        static float angleAt(uint8_t point) {
            const float position = static_cast<float>(point) / static_cast<float>(calibration::ServoMap::kPoints - 1);

            return kSweepFromDeg + position * (kSweepToDeg - kSweepFromDeg);
        }

        /// Point a step visits. Up the points, then back down
        static uint8_t pointOf(uint8_t step) {
            return step < calibration::ServoMap::kPoints ? step : static_cast<uint8_t>(kSteps - 1 - step);
        }

        void startStep(uint64_t now_ticks, uint64_t settle_ticks) {
            average_from_ticks_ = now_ticks + settle_ticks;
            average_to_ticks_ = average_from_ticks_ + kAverageTicks;
            fraction_sum_ = 0.0f;
            fraction_count_ = 0;
        }

        /// False once the current has been above the limit for long enough
        bool checkCurrent(const Servo::Reading& reading) {
            if (reading.motor_current < kStallA) {
                over_current_ = false;
                return true;
            }

            if (!over_current_) {
                over_current_ = true;
                over_current_since_ticks_ = reading.time_ticks;
            }

            return reading.time_ticks - over_current_since_ticks_ < kStallTicks;
        }

        Phase stopWith(const char* reason) {
            fincontrol::setEnabled(false);
            failure_ = reason;
            return Phase::kFailed;
        }

        Phase solve() {
            const calibration::ServoMap stored = calibration::get<calibration::ServoMap>();
            result_.direction_deadband = stored.direction_deadband;
            result_.fin_per_servo_deg = stored.fin_per_servo_deg;
            result_.fin_offset_deg = stored.fin_offset_deg;

            for (uint8_t point = 0; point < calibration::ServoMap::kPoints; point++) {
                result_.angle_deg[point] = angleAt(point);
                result_.midline[point] = (rising_[point] + falling_[point]) * 0.5f;
                result_.half_width[point] = (falling_[point] - rising_[point]) * 0.5f;
            }

            solved_ = true;

            const float travel = result_.midline[calibration::ServoMap::kPoints - 1] - result_.midline[0];

            if (fabsf(travel) < kMinTravel) {
                failure_ = "potentiometer did not follow the output";
                return Phase::kFailed;
            }

            for (uint8_t point = 1; point < calibration::ServoMap::kPoints; point++) {
                if ((result_.midline[point] - result_.midline[point - 1]) * travel <= 0.0f) {
                    failure_ = "potentiometer is not monotonic";
                    return Phase::kFailed;
                }
            }

            return Phase::kDone;
        }

        std::optional<Cursor<Servo::SampleFeed>> samples_;
        calibration::ServoMap result_;

        float rising_[calibration::ServoMap::kPoints] = {};
        float falling_[calibration::ServoMap::kPoints] = {};
        float fraction_sum_ = 0.0f;

        uint64_t average_from_ticks_ = 0;
        uint64_t average_to_ticks_ = 0;
        uint64_t over_current_since_ticks_ = 0;
        uint32_t fraction_count_ = 0;

        const char* failure_ = nullptr;
        uint8_t step_ = 0;
        bool over_current_ = false;
        bool solved_ = false;
    };

    Sweep g_sweep;

} // namespace

calibration::Procedure& calibration::procedures::sweep() {
    return g_sweep;
}
