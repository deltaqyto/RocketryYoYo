/**
 * @file soak.cpp
 * @brief Gyroscope bias against temperature from a warm-up soak
 */
#include <math.h>

#include <optional>

#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "feed.h"
#include "hardware.h"
#include "imu.h"
#include "line_fit.h"
#include "procedure_tools.h"
#include "procedures.h"

namespace {

    using calibration::procedures::kBinTicks;
    using calibration::procedures::kMinSpanC;
    using calibration::procedures::kPlateauBins;
    using calibration::procedures::kPlateauC;
    using calibration::procedures::kSoakStillRps;
    using calibration::procedures::kSoakStillSpanMps2;
    using calibration::Procedure;
    using calibration::procedures::Span;
    using Phase = Procedure::Phase;

    /// From cold, hold the board still until the die stops warming
    class Soak : public Procedure {
    public:
        const char* name() const override {
            return "soak";
        }

        bool ready() const override {
            return hardware::imu().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            imu_.emplace(hardware::imu().samples());
            fit_.reset();
            lowest_c_ = 0.0f;
            highest_c_ = 0.0f;
            plateau_c_ = 0.0f;
            latest_c_ = 0.0f;
            checked_bins_ = 0;
            finishing_ = false;
            solved_ = false;
            failure_ = nullptr;
            startBin(tick.now_ticks);
        }

        Phase update(const clock::Tick& tick) override {
            Imu::Sample sample = {};

            while (imu_->next(sample)) {
                const Imu::Reading reading = hardware::imu().raw(sample);

                accel_span_.add(reading.accel);
                bin_rate_[0] += reading.gyro.x;
                bin_rate_[1] += reading.gyro.y;
                bin_rate_[2] += reading.gyro.z;
                bin_c_ += reading.temperature;
                bin_count_++;
            }

            bool plateau = false;

            if (tick.now_ticks - bin_start_ticks_ >= kBinTicks) {
                closeBin();
                startBin(tick.now_ticks);
                plateau = reachedPlateau();
            }

            return plateau || finishing_ ? solve() : Phase::kRunning;
        }

        void finish() override {
            finishing_ = true;
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::GyroThermal::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_ && failure_ == nullptr};
        }

        uint16_t progress() const override {
            return static_cast<uint16_t>(highest_c_ - lowest_c_);
        }

        uint16_t goal() const override {
            return static_cast<uint16_t>(kMinSpanC);
        }

        const char* failure() const override {
            return failure_;
        }

    private:
        void startBin(uint64_t now_ticks) {
            bin_start_ticks_ = now_ticks;
            accel_span_.reset();
            bin_rate_[0] = 0.0;
            bin_rate_[1] = 0.0;
            bin_rate_[2] = 0.0;
            bin_c_ = 0.0;
            bin_count_ = 0;
        }

        void closeBin() {
            if (bin_count_ == 0) {
                return;
            }

            const double count = static_cast<double>(bin_count_);
            const double rate[3] = {bin_rate_[0] / count, bin_rate_[1] / count, bin_rate_[2] / count};
            const float temperature = static_cast<float>(bin_c_ / count);

            // Motion would read as bias. A real bias is far below this limit
            if (sqrt(rate[0] * rate[0] + rate[1] * rate[1] + rate[2] * rate[2]) > kSoakStillRps || accel_span_.widest() > kSoakStillSpanMps2) {
                return;
            }

            if (fit_.count() == 0) {
                lowest_c_ = temperature;
                highest_c_ = temperature;
                plateau_c_ = temperature;
            }

            lowest_c_ = fminf(lowest_c_, temperature);
            highest_c_ = fmaxf(highest_c_, temperature);
            latest_c_ = temperature;

            fit_.add(temperature, rate);
        }

        bool reachedPlateau() {
            const uint32_t bins = fit_.count();

            if (bins == 0 || bins % kPlateauBins != 0 || checked_bins_ == bins) {
                return false;
            }

            checked_bins_ = bins;

            const bool settled = fabsf(latest_c_ - plateau_c_) < kPlateauC;

            plateau_c_ = latest_c_;

            return settled;
        }

        Phase solve() {
            double slope[3] = {};

            if (!fit_.slope(0, slope[0]) || !fit_.slope(1, slope[1]) || !fit_.slope(2, slope[2])) {
                failure_ = "temperature span too small, start from cold";
                return Phase::kFailed;
            }

            result_.drift.reference_c = static_cast<float>(fit_.meanX());
            result_.drift.slope_per_c = {static_cast<float>(slope[0]), static_cast<float>(slope[1]), static_cast<float>(slope[2])};

            // A least squares line runs through the mean, so that is the bias at the reference
            result_.bias = {static_cast<float>(fit_.meanY(0)), static_cast<float>(fit_.meanY(1)), static_cast<float>(fit_.meanY(2))};
            solved_ = true;

            if (highest_c_ - lowest_c_ < kMinSpanC) {
                failure_ = "temperature span too small, start from cold";
                return Phase::kFailed;
            }

            return Phase::kDone;
        }

        std::optional<Cursor<Imu::SampleFeed>> imu_;
        calibration::fits::LineFit<3> fit_;
        calibration::GyroThermal result_;
        Span accel_span_;

        double bin_rate_[3] = {};
        double bin_c_ = 0.0;

        uint64_t bin_start_ticks_ = 0;
        uint32_t bin_count_ = 0;
        uint32_t checked_bins_ = 0;

        float latest_c_ = 0.0f;
        float lowest_c_ = 0.0f;
        float highest_c_ = 0.0f;
        float plateau_c_ = 0.0f;

        const char* failure_ = nullptr;
        bool finishing_ = false;
        bool solved_ = false;
    };

    Soak g_soak;

} // namespace

calibration::Procedure& calibration::procedures::soak() {
    return g_soak;
}
