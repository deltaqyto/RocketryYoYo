/**
 * @file roll.cpp
 * @brief Sensor alignment to the flight axis, from the vehicle rolled horizontal on a jig
 */
#include <math.h>

#include <optional>

#include "calibration_procedure_constants.h"
#include "calibration_set.h"
#include "feed.h"
#include "hardware.h"
#include "imu.h"
#include "magnetometer.h"
#include "math_utils.h"
#include "navigation.h"
#include "plane_fit.h"
#include "procedure_tools.h"
#include "procedures.h"

/*
 * Rolling turns the vehicle about its own X axis, so gravity and the field each trace a circle about that axis in every sensor's axes.
 * Each circle lies in a plane whose normal is the flight axis in that sensor's axes. A tilted jig only moves the plane along its normal, which leaves the normal as it was.
 * The stored rotation is the smallest one carrying the measured axis onto the nominal one. Roll about the flight axis is not observed, and is left at none.
 */

namespace {

    using calibration::procedures::kAllSectors;
    using calibration::procedures::kMaxAlong;
    using calibration::procedures::kMaxResidualRatio;
    using calibration::procedures::kMinAxisCosine;
    using calibration::procedures::kMinFieldSpreadT;
    using calibration::procedures::kMinGravitySpreadMps2;
    using calibration::procedures::kPrerequisites;
    using calibration::procedures::kRollStillRps;
    using calibration::procedures::kRollStillSpanMps2;
    using calibration::procedures::kRollWindowTicks;
    using calibration::procedures::kSectors;
    using calibration::procedures::kSectorRad;
    using calibration::procedures::kWrites;
    using calibration::Procedure;
    using calibration::RecordList;
    using calibration::fits::PlaneFit;
    using calibration::procedures::Span;
    using Phase = Procedure::Phase;

    /// Flight axis in a sensor's axes as mounted, from that sensor's transform into rocket axes
    Vec3 nominalAxis(Vec3 (*rocket_from)(Vec3)) {
        // Each component is the flight axis projected onto one sensor axis, which holds for a reflection as well as a rotation
        return {rocket_from({1.0f, 0.0f, 0.0f}).x, rocket_from({0.0f, 1.0f, 0.0f}).x, rocket_from({0.0f, 0.0f, 1.0f}).x};
    }

    /// Lay the assembled vehicle horizontal on rollers, then roll it round in steps, holding still at each
    class Roll : public Procedure {
    public:
        const char* name() const override {
            return "roll";
        }

        RecordList prerequisites() const override {
            return {kPrerequisites, sizeof(kPrerequisites) / sizeof(kPrerequisites[0])};
        }

        bool ready() const override {
            return hardware::imu().status() == DeviceStatus::kOk && hardware::magnetometer().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            imu_.emplace(hardware::imu().samples());
            mag_.emplace(hardware::magnetometer().samples());
            gravity_fit_.reset();
            field_fit_.reset();
            sectors_ = 0;
            imu_solved_ = false;
            field_solved_ = false;
            imu_good_ = false;
            field_good_ = false;
            residual_ = -1.0f;
            finishing_ = false;
            failure_ = nullptr;
            startWindow(tick.now_ticks);
        }

        Phase update(const clock::Tick& tick) override {
            Imu::Sample imu_sample = {};

            while (imu_->next(imu_sample)) {
                const Imu::Reading reading = hardware::imu().raw(imu_sample);

                accel_span_.add(reading.accel);
                accel_sum_[0] += reading.accel.x;
                accel_sum_[1] += reading.accel.y;
                accel_sum_[2] += reading.accel.z;
                accel_count_++;

                if (vec3::length(reading.gyro) > kRollStillRps) {
                    moved_ = true;
                }
            }

            Magnetometer::Sample mag_sample = {};

            while (mag_->next(mag_sample)) {
                const Vec3 field = hardware::magnetometer().raw(mag_sample).field;

                field_sum_[0] += field.x;
                field_sum_[1] += field.y;
                field_sum_[2] += field.z;
                field_count_++;
            }

            if (tick.now_ticks - window_start_ticks_ >= kRollWindowTicks) {
                closeWindow();
                startWindow(tick.now_ticks);
            }

            return sectors_ == kAllSectors || finishing_ ? solve() : Phase::kRunning;
        }

        void finish() override {
            finishing_ = true;
        }

        void commit() override {
            if (imu_good_) {
                calibration::put(imu_result_, config::Source::kMeasured);
            }

            if (field_good_) {
                calibration::put(field_result_, config::Source::kMeasured);
            }
        }

        RecordList writes() const override {
            return {kWrites, sizeof(kWrites) / sizeof(kWrites[0])};
        }

        Figures lastResult(config::RecordId record) const override {
            if (record == calibration::FieldAlignment::kId) {
                return {field_solved_ ? &field_result_ : nullptr, sizeof(field_result_), field_good_};
            }

            return {imu_solved_ ? &imu_result_ : nullptr, sizeof(imu_result_), imu_good_};
        }

        uint16_t progress() const override {
            uint16_t taken = 0;

            for (uint8_t sector = 0; sector < kSectors; sector++) {
                taken += (sectors_ >> sector) & 1u;
            }

            return taken;
        }

        uint16_t goal() const override {
            return kSectors;
        }

        const char* failure() const override {
            return failure_;
        }

        /// The worse of the two planes' residual over spread
        float residual() const override {
            return residual_;
        }

    private:
        void startWindow(uint64_t now_ticks) {
            window_start_ticks_ = now_ticks;
            accel_span_.reset();

            for (uint8_t axis = 0; axis < 3; axis++) {
                accel_sum_[axis] = 0.0;
                field_sum_[axis] = 0.0;
            }

            accel_count_ = 0;
            field_count_ = 0;
            moved_ = false;
        }

        void closeWindow() {
            if (moved_ || accel_count_ == 0 || field_count_ == 0 || accel_span_.widest() > kRollStillSpanMps2) {
                return;
            }

            const double accel_count = static_cast<double>(accel_count_);
            const double field_count = static_cast<double>(field_count_);
            const Vec3 accel = {static_cast<float>(accel_sum_[0] / accel_count), static_cast<float>(accel_sum_[1] / accel_count), static_cast<float>(accel_sum_[2] / accel_count)};
            const Vec3 field = {static_cast<float>(field_sum_[0] / field_count), static_cast<float>(field_sum_[1] / field_count), static_cast<float>(field_sum_[2] / field_count)};

            // A scale or soft iron error would turn the plane, so both circles are corrected before their planes are fitted
            const Vec3 gravity = calibration::correct(calibration::get<calibration::Accel>().axes, accel);
            const Vec3 corrected_field = calibration::correct(calibration::get<calibration::Field>().axes, field);

            // Sectors are taken about the nominal flight axis. The misalignment being measured is far inside one sector
            const Vec3 rocket = navigation::rocketFromImu(gravity);
            const float length = vec3::length(rocket);

            if (!(length > 0.0f) || fabsf(rocket.x) > kMaxAlong * length) {
                return;
            }

            const uint8_t sector = static_cast<uint8_t>(static_cast<uint32_t>((atan2f(rocket.z, rocket.y) + kPi) / kSectorRad) % kSectors);
            const uint8_t bit = static_cast<uint8_t>(1u << sector);

            if ((sectors_ & bit) != 0) {
                return;
            }

            sectors_ |= bit;
            gravity_fit_.add(gravity);
            field_fit_.add(corrected_field);
        }

        Phase solve() {
            float gravity_ratio = -1.0f;
            float field_ratio = -1.0f;

            imu_solved_ = align(gravity_fit_, kMinGravitySpreadMps2, nominalAxis(navigation::rocketFromImu), imu_result_.rotation, gravity_ratio, imu_good_);
            field_solved_ = align(field_fit_, kMinFieldSpreadT, nominalAxis(navigation::rocketFromMag), field_result_.rotation, field_ratio, field_good_);
            residual_ = fmaxf(gravity_ratio, field_ratio);

            if (!imu_good_ && !field_good_) {
                failure_ = "neither plane fits, roll further round and hold steadier";
                return Phase::kFailed;
            }

            // The planes are fitted independently, so one that fails costs only its own record
            if (!imu_good_) {
                failure_ = "gravity plane did not fit, imu_align kept";
            } else if (!field_good_) {
                failure_ = "field plane did not fit, field_align kept";
            }

            return Phase::kDone;
        }

        /// Rotation carrying the plane's normal onto nominal. False if the plane does not solve. ratio is residual over spread, and good is set if the fit can be trusted
        static bool align(const PlaneFit& fit, float min_spread, Vec3 nominal, Mat3& out, float& ratio, bool& good) {
            Vec3 normal = {};

            good = false;

            if (!fit.solve(normal)) {
                return false;
            }

            ratio = fit.residual() / fit.spread();

            // The fit leaves the normal's sign open
            if (vec3::dot(normal, nominal) < 0.0f) {
                normal = -normal;
            }

            const float cosine = vec3::dot(normal, nominal);
            const Vec3 axis = vec3::cross(normal, nominal);
            const float sine = vec3::length(axis);

            out = sine > 0.0f ? mat3::fromAxisAngle(axis, atan2f(sine, cosine)) : mat3::kIdentity;
            good = fit.spread() >= min_spread && ratio <= kMaxResidualRatio && cosine >= kMinAxisCosine;

            return true;
        }

        std::optional<Cursor<Imu::SampleFeed>> imu_;
        std::optional<Cursor<Magnetometer::SampleFeed>> mag_;

        PlaneFit gravity_fit_;
        PlaneFit field_fit_;

        calibration::ImuAlignment imu_result_;
        calibration::FieldAlignment field_result_;

        Span accel_span_;

        double accel_sum_[3] = {};
        double field_sum_[3] = {};

        uint64_t window_start_ticks_ = 0;
        uint32_t accel_count_ = 0;
        uint32_t field_count_ = 0;

        float residual_ = -1.0f;

        const char* failure_ = nullptr;
        uint8_t sectors_ = 0;
        bool imu_solved_ = false;
        bool field_solved_ = false;
        bool imu_good_ = false;
        bool field_good_ = false;
        bool moved_ = false;
        bool finishing_ = false;
    };

    Roll g_roll;

} // namespace

calibration::Procedure& calibration::procedures::roll() {
    return g_roll;
}
