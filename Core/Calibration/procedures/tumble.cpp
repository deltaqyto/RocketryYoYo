/**
 * @file tumble.cpp
 * @brief Calibration from a tumble of the assembled vehicle
 */
#include <optional>

#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "ellipsoid_fit.h"
#include "feed.h"
#include "hardware.h"
#include "magnetometer.h"
#include "math_utils.h"
#include "procedure_tools.h"
#include "procedures.h"

namespace {

    using calibration::procedures::kAveraged;
    using calibration::procedures::kDirectionTable;
    using calibration::procedures::kDirections;
    using calibration::procedures::kExpectedFieldT;
    using calibration::procedures::kMaxPointsPerDirection;
    using calibration::procedures::kMinPoints;
    using calibration::procedures::kMinRadiusT;
    using calibration::procedures::kPointsPerDirection;
    using calibration::Procedure;
    using calibration::procedures::Span;
    using Phase = Procedure::Phase;

    /// Tumble rocket in all directions, slowly.
    class Tumble : public Procedure {
    public:
        const char* name() const override {
            return "tumble";
        }

        bool ready() const override {
            return hardware::magnetometer().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick&) override {
            mag_.emplace(hardware::magnetometer().samples());
            fit_.reset(kExpectedFieldT);
            span_.reset();
            bin_sum_ = {};
            bin_samples_ = 0;

            for (uint16_t& count : direction_counts_) {
                count = 0;
            }

            finishing_ = false;
            solved_ = false;
            failure_ = nullptr;
        }

        Phase update(const clock::Tick&) override {
            Magnetometer::Sample sample = {};

            while (mag_->next(sample)) {
                const Vec3 field = hardware::magnetometer().raw(sample).field;

                bin_sum_ += field;
                bin_samples_++;

                if (bin_samples_ >= kAveraged) {
                    addPoint(bin_sum_ / static_cast<float>(kAveraged));
                    bin_sum_ = {};
                    bin_samples_ = 0;
                }
            }

            if (finishing_ || progress() == goal()) {
                return solve();
            }

            return Phase::kRunning;
        }

        void finish() override {
            finishing_ = true;
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::Field::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_ && failure_ == nullptr};
        }

        uint16_t progress() const override {
            uint16_t covered = 0;

            for (uint16_t count : direction_counts_) {
                covered += count >= kPointsPerDirection ? 1u : 0u;
            }

            return covered;
        }

        uint16_t goal() const override {
            return kDirections;
        }

        const char* failure() const override {
            return failure_;
        }

        float residual() const override {
            return fit_.residual();
        }

    private:
        void addPoint(Vec3 point) {
            span_.add(point);

            const Vec3 from_centre = point - span_.middle();

            if (vec3::length(from_centre) < kMinRadiusT) {
                return;
            }

            const Vec3 direction = vec3::normalise(from_centre);
            uint8_t nearest = 0;
            float nearest_dot = -2.0f;

            for (uint8_t index = 0; index < kDirections; index++) {
                const float dot = vec3::dot(direction, kDirectionTable[index]);

                if (dot > nearest_dot) {
                    nearest_dot = dot;
                    nearest = index;
                }
            }

            if (direction_counts_[nearest] >= kMaxPointsPerDirection) {
                return;
            }

            direction_counts_[nearest]++;
            fit_.add(point);
        }

        Phase solve() {
            if (!fit_.solveKeepingVolume(result_.axes)) {
                failure_ = "directions covered do not pin down an ellipsoid";
                return Phase::kFailed;
            }

            solved_ = true;

            if (fit_.count() < kMinPoints) {
                failure_ = "too few points for the fit";
                return Phase::kFailed;
            }

            return Phase::kDone;
        }

        std::optional<Cursor<Magnetometer::SampleFeed>> mag_;
        calibration::fits::EllipsoidFit fit_;
        calibration::Field result_;
        Span span_;
        Vec3 bin_sum_ = {};
        uint16_t direction_counts_[kDirections] = {};
        const char* failure_ = nullptr;
        uint8_t bin_samples_ = 0;
        bool finishing_ = false;
        bool solved_ = false;
    };

    Tumble g_tumble;

} // namespace

calibration::Procedure& calibration::procedures::tumble() {
    return g_tumble;
}
