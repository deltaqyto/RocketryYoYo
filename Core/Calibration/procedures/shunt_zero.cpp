/**
 * @file shunt_zero.cpp
 * @brief Servo shunt current zero
 */
#include <math.h>

#include <optional>

#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "feed.h"
#include "hardware.h"
#include "procedures.h"
#include "servo.h"

namespace {

    using calibration::procedures::kMaxZeroA;
    using calibration::procedures::kShuntZeroWindowTicks;
    using calibration::Procedure;
    using Phase = Procedure::Phase;

    /// Average the shunt for a window while the servo is disabled
    class ShuntZero : public Procedure {
    public:
        const char* name() const override {
            return "shunt_zero";
        }

        bool perBoot() const override {
            return true;
        }

        bool ready() const override {
            return hardware::servo().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            samples_.emplace(hardware::servo().samples());
            sum_a_ = 0.0;
            count_ = 0;
            start_ticks_ = tick.now_ticks;
            solved_ = false;
            failure_ = nullptr;
        }

        Phase update(const clock::Tick& tick) override {
            Servo& servo = hardware::servo();

            // If the servo is on, all bets are off and we must reject
            if (servo.enabled()) {
                failure_ = "servo enabled before the zero was taken";
                return Phase::kFailed;
            }

            Servo::Sample sample = {};

            while (samples_->next(sample)) {
                sum_a_ += servo.raw(sample).motor_current;
                count_++;
            }

            if (tick.now_ticks - start_ticks_ < kShuntZeroWindowTicks) {
                return Phase::kRunning;
            }

            if (count_ == 0) {
                failure_ = "no current samples";
                return Phase::kFailed;
            }

            result_.zero_a = static_cast<float>(sum_a_ / static_cast<double>(count_));
            solved_ = true;

            if (fabsf(result_.zero_a) > kMaxZeroA) {
                failure_ = "zero out of range";
                return Phase::kFailed;
            }

            return Phase::kDone;
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::ServoCurrentZero::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_ && failure_ == nullptr};
        }

        uint16_t progress() const override {
            return solved_ ? 1 : 0;
        }

        uint16_t goal() const override {
            return 1;
        }

        const char* failure() const override {
            return failure_;
        }

    private:
        std::optional<Cursor<Servo::SampleFeed>> samples_;
        calibration::ServoCurrentZero result_;

        double sum_a_ = 0.0;
        uint64_t start_ticks_ = 0;
        uint32_t count_ = 0;

        const char* failure_ = nullptr;
        bool solved_ = false;
    };

    ShuntZero g_shunt_zero;

} // namespace

calibration::Procedure& calibration::procedures::shuntZero() {
    return g_shunt_zero;
}
