/**
 * @file voltage_steps.cpp
 * @brief Battery divider calibration using benchtop power supply
 */
#include <math.h>

#include <optional>

#include "adc.h"
#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "feed.h"
#include "hardware.h"
#include "line_fit.h"
#include "procedure_tools.h"
#include "procedures.h"
#include "voltage_sense.h"

namespace {

    using calibration::procedures::kMaxGainError;
    using calibration::procedures::kNearPointV;
    using calibration::procedures::kPoints;
    using calibration::procedures::kPointsV;
    using calibration::procedures::kSettledV;
    using calibration::procedures::kVoltageStepsWindowTicks;
    using calibration::Procedure;
    using calibration::procedures::Span;
    using Phase = Procedure::Phase;

    /// Step a bench supply up through kPointsV, holding each until the window average has settled.
    class VoltageSteps : public Procedure {
    public:
        const char* name() const override {
            return "voltage_steps";
        }

        bool ready() const override {
            return hardware::voltageSense().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            samples_.emplace(hardware::voltageSense().samples());
            fit_.reset();
            next_point_ = 0;
            solved_ = false;
            failure_ = nullptr;
            startWindow(tick.now_ticks);
        }

        Phase update(const clock::Tick& tick) override {
            VoltageSense::Sample sample = {};

            while (samples_->next(sample)) {
                const float counts = static_cast<float>(sample.average_voltage_counts) / static_cast<float>(VoltageSense::kAverageScale);
                const float pin_v = counts * adc::kReferenceV / static_cast<float>(adc::kFullScale);

                window_.add({pin_v, 0.0f, 0.0f});
            }

            if (tick.now_ticks - window_start_ticks_ >= kVoltageStepsWindowTicks) {
                closeWindow();
                startWindow(tick.now_ticks);
            }

            return next_point_ == kPoints ? solve() : Phase::kRunning;
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::Battery::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_ && failure_ == nullptr};
        }

        uint16_t progress() const override {
            return next_point_;
        }

        uint16_t goal() const override {
            return kPoints;
        }

        const char* failure() const override {
            return failure_;
        }

    private:
        void startWindow(uint64_t now_ticks) {
            window_start_ticks_ = now_ticks;
            window_.reset();
        }

        void closeWindow() {
            if (!window_.any || (window_.high.x - window_.low.x) * VoltageSense::kGain > kSettledV) {
                return;
            }

            const float pin_v = window_.middle().x;

            if (fabsf(pin_v * VoltageSense::kGain - kPointsV[next_point_]) < kNearPointV) {
                const double battery_v[1] = {static_cast<double>(kPointsV[next_point_])};

                fit_.add(static_cast<double>(pin_v), battery_v);
                next_point_++;
            }
        }

        Phase solve() {
            double gain = 0.0;

            if (!fit_.slope(0, gain)) {
                failure_ = "gain out of range";
                return Phase::kFailed;
            }

            result_.gain = static_cast<float>(gain);
            result_.offset_v = static_cast<float>(fit_.meanY(0) - gain * fit_.meanX());
            solved_ = true;

            if (!(fabs(gain - static_cast<double>(VoltageSense::kGain)) <= static_cast<double>(VoltageSense::kGain * kMaxGainError))) {
                failure_ = "gain out of range";
                return Phase::kFailed;
            }

            return Phase::kDone;
        }

        std::optional<Cursor<VoltageSense::SampleFeed>> samples_;
        calibration::fits::LineFit<1> fit_;
        calibration::Battery result_;
        Span window_;
        uint64_t window_start_ticks_ = 0;
        const char* failure_ = nullptr;
        uint8_t next_point_ = 0;
        bool solved_ = false;
    };

    VoltageSteps g_voltage_steps;

} // namespace

calibration::Procedure& calibration::procedures::voltageSteps() {
    return g_voltage_steps;
}
