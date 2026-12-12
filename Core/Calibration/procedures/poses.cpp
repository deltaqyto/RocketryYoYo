/**
 * @file poses.cpp
 * @brief Still pose accelerometer calibration
 */
#include <optional>

#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "ellipsoid_fit.h"
#include "feed.h"
#include "hardware.h"
#include "imu.h"
#include "math_utils.h"
#include "procedure_tools.h"
#include "procedures.h"

namespace {

    using calibration::procedures::kAllFaces;
    using calibration::procedures::kDistinctCosine;
    using calibration::procedures::kFaceCosine;
    using calibration::procedures::kGravityMps2;
    using calibration::procedures::kMaxPoses;
    using calibration::procedures::kPosesStillRps;
    using calibration::procedures::kPosesStillSpanMps2;
    using calibration::procedures::kPosesWanted;
    using calibration::procedures::kPosesWindowTicks;
    using calibration::Procedure;
    using calibration::procedures::component;
    using calibration::procedures::Span;
    using Phase = Procedure::Phase;

    /// Record gravity when held still in various poses
    class Poses : public Procedure {
    public:
        const char* name() const override {
            return "poses";
        }

        bool ready() const override {
            return hardware::imu().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            imu_.emplace(hardware::imu().samples());
            fit_.reset(kGravityMps2);
            pose_count_ = 0;
            faces_ = 0;
            finishing_ = false;
            solved_ = false;
            failure_ = nullptr;
            startWindow(tick.now_ticks);
        }

        Phase update(const clock::Tick& tick) override {
            Imu::Sample sample = {};

            while (imu_->next(sample)) {
                const Imu::Reading reading = hardware::imu().raw(sample);

                accel_span_.add(reading.accel);
                accel_sum_x_ += reading.accel.x;
                accel_sum_y_ += reading.accel.y;
                accel_sum_z_ += reading.accel.z;
                window_count_++;

                if (vec3::length(reading.gyro) > kPosesStillRps) {
                    moved_ = true;
                }
            }

            if (tick.now_ticks - window_start_ticks_ >= kPosesWindowTicks) {
                closeWindow();
                startWindow(tick.now_ticks);
            }

            const bool enough = pose_count_ >= kPosesWanted && faces_ == kAllFaces;

            return enough || finishing_ ? solve() : Phase::kRunning;
        }

        void finish() override {
            finishing_ = true;
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::Accel::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_};
        }

        uint16_t progress() const override {
            return pose_count_;
        }

        uint16_t goal() const override {
            return kPosesWanted;
        }

        const char* failure() const override {
            return failure_;
        }

        float residual() const override {
            return fit_.residual();
        }

    private:
        void startWindow(uint64_t now_ticks) {
            window_start_ticks_ = now_ticks;
            accel_span_.reset();
            accel_sum_x_ = 0.0;
            accel_sum_y_ = 0.0;
            accel_sum_z_ = 0.0;
            window_count_ = 0;
            moved_ = false;
        }

        void closeWindow() {
            if (moved_ || window_count_ == 0 || accel_span_.widest() > kPosesStillSpanMps2 || pose_count_ >= kMaxPoses) {
                return;
            }

            const double count = static_cast<double>(window_count_);
            const Vec3 mean = {static_cast<float>(accel_sum_x_ / count), static_cast<float>(accel_sum_y_ / count), static_cast<float>(accel_sum_z_ / count)};
            const Vec3 direction = vec3::normalise(mean);

            for (uint8_t pose = 0; pose < pose_count_; pose++) {
                if (vec3::dot(direction, poses_[pose]) > kDistinctCosine) {
                    return;
                }
            }

            poses_[pose_count_] = direction;
            pose_count_++;
            fit_.add(mean);

            for (uint8_t axis = 0; axis < 3; axis++) {
                const float along = component(direction, axis);

                if (along > kFaceCosine) {
                    faces_ |= static_cast<uint8_t>(1u << (axis * 2));
                } else if (along < -kFaceCosine) {
                    faces_ |= static_cast<uint8_t>(2u << (axis * 2));
                }
            }
        }

        Phase solve() {
            if (!fit_.solve(kGravityMps2, result_.axes)) {
                failure_ = "poses do not pin down an ellipsoid";
                return Phase::kFailed;
            }

            solved_ = true;

            return Phase::kDone;
        }

        std::optional<Cursor<Imu::SampleFeed>> imu_;
        calibration::fits::EllipsoidFit fit_;
        calibration::Accel result_;

        Vec3 poses_[kMaxPoses] = {};
        Span accel_span_;

        double accel_sum_x_ = 0.0;
        double accel_sum_y_ = 0.0;
        double accel_sum_z_ = 0.0;

        uint64_t window_start_ticks_ = 0;
        uint32_t window_count_ = 0;
        const char* failure_ = nullptr;
        uint8_t pose_count_ = 0;
        uint8_t faces_ = 0;
        bool moved_ = false;
        bool finishing_ = false;
        bool solved_ = false;
    };

    Poses g_poses;

} // namespace

calibration::Procedure& calibration::procedures::poses() {
    return g_poses;
}
