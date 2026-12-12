/**
 * @file spin.cpp
 * @brief Gyroscope roll scale from whole turns measured against the field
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
#include "procedure_tools.h"
#include "procedures.h"

namespace {

    using calibration::procedures::kLearnRad;
    using calibration::procedures::kMaxScaleError;
    using calibration::procedures::kMinCircleT;
    using calibration::procedures::kOffAxisFraction;
    using calibration::procedures::kRevolutions;
    using calibration::procedures::kRestSpanRps;
    using calibration::procedures::kRestTicks;
    using calibration::procedures::kSecondsPerTick;
    using calibration::procedures::kSpinMinRps;
    using calibration::Procedure;
    using calibration::procedures::Span;
    using Phase = Procedure::Phase;

    /*
     * Spin the board about X, the roll axis, after a rest.
     * The field's turn in the YZ plane is the true angle, and the gyroscope's integral over the same whole turns is what it reports for that angle. Steady spin is not needed.
     * This fills the X column of the scale matrix only, and Y and Z are left at unity.
     * Spin axis misalignment on the rig cannot be told from cross axis error, so it is carried in the result.
     */
    class Spin : public Procedure {
    public:
        const char* name() const override {
            return "spin";
        }

        bool ready() const override {
            return hardware::imu().status() == DeviceStatus::kOk && hardware::magnetometer().status() == DeviceStatus::kOk;
        }

        void begin(const clock::Tick& tick) override {
            imu_.emplace(hardware::imu().samples());
            mag_.emplace(hardware::magnetometer().samples());
            captured_ = false;
            solved_ = false;
            failure_ = nullptr;
            last_imu_ticks_ = 0;
            reported_ = mat3::kIdentity;
            startRest(tick.now_ticks);
        }

        Phase update(const clock::Tick& tick) override {
            Imu::Sample imu_sample = {};

            while (imu_->next(imu_sample)) {
                const Imu::Reading reading = hardware::imu().raw(imu_sample);
                const float dt_s = last_imu_ticks_ != 0 ? static_cast<float>(reading.time_ticks - last_imu_ticks_) * kSecondsPerTick : 0.0f;

                last_imu_ticks_ = reading.time_ticks;
                onRate(reading.gyro, dt_s);
            }

            Magnetometer::Sample mag_sample = {};

            while (mag_->next(mag_sample)) {
                onField(hardware::magnetometer().raw(mag_sample).field);
            }

            // Sample stamps can run ahead of the pass's tick, so the window is measured on the stamps alone
            if (stage_ == Stage::kRest && last_imu_ticks_ > rest_start_ticks_ && last_imu_ticks_ - rest_start_ticks_ >= kRestTicks) {
                closeRest();
            }

            return captured_ ? solve() : (failure_ != nullptr ? Phase::kFailed : Phase::kRunning);
        }

        void commit() override {
            calibration::put(result_, config::Source::kMeasured);
        }

        calibration::RecordList writes() const override {
            return {&calibration::GyroScale::kId, 1};
        }

        Figures lastResult(config::RecordId) const override {
            return {solved_ ? &result_ : nullptr, sizeof(result_), solved_ && failure_ == nullptr};
        }

        uint16_t progress() const override {
            return captured_ ? 1 : 0;
        }

        uint16_t goal() const override {
            return 1;
        }

        const char* failure() const override {
            return failure_;
        }

    private:
        enum class Stage : uint8_t {
            kRest, ///< Take the zero
            kWaitSpin, ///< Wait for a spin about X
            kLearn, ///< One turn to find the centre of the field's circle
            kCount, ///< Integrate over whole turns
        };

        void startRest(uint64_t now_ticks) {
            stage_ = Stage::kRest;
            rest_start_ticks_ = now_ticks;
            rest_span_.reset();
            rest_x_ = 0.0;
            rest_y_ = 0.0;
            rest_z_ = 0.0;
            rest_count_ = 0;
        }

        void closeRest() {
            if (rest_count_ == 0 || rest_span_.widest() > kRestSpanRps) {
                startRest(last_imu_ticks_);
                return;
            }

            const double count = static_cast<double>(rest_count_);

            zero_ = {static_cast<float>(rest_x_ / count), static_cast<float>(rest_y_ / count), static_cast<float>(rest_z_ / count)};
            stage_ = Stage::kWaitSpin;
        }

        void onRate(Vec3 raw, float dt_s) {
            const Vec3 rate = raw - zero_;

            switch (stage_) {
                case Stage::kRest:
                    rest_span_.add(raw);
                    rest_x_ += raw.x;
                    rest_y_ += raw.y;
                    rest_z_ += raw.z;
                    rest_count_++;
                    break;
                case Stage::kWaitSpin:
                    startIfSpinning(rate);
                    break;
                case Stage::kLearn:
                    learned_rad_ += fabsf(rate.x) * dt_s;
                    break;
                case Stage::kCount:
                    integral_x_ += static_cast<double>(rate.x) * static_cast<double>(dt_s);
                    integral_y_ += static_cast<double>(rate.y) * static_cast<double>(dt_s);
                    integral_z_ += static_cast<double>(rate.z) * static_cast<double>(dt_s);

                    // Stopping early throws the run away, since the turn count has not been reached
                    if (vec3::length(rate) < kSpinMinRps * 0.5f) {
                        startRest(last_imu_ticks_);
                    }

                    break;
            }
        }

        void startIfSpinning(Vec3 rate) {
            const float speed = vec3::length(rate);

            if (speed < kSpinMinRps) {
                return;
            }

            const float off_axis = sqrtf(fmaxf(speed * speed - rate.x * rate.x, 0.0f));

            if (off_axis < speed * kOffAxisFraction) {
                learned_rad_ = 0.0f;
                circle_.reset();
                stage_ = Stage::kLearn;
            }
        }

        void onField(Vec3 field) {
            // The two parts' axes are taken as parallel, so the field turns in its own YZ plane
            const float a = field.y;
            const float b = field.z;

            if (stage_ == Stage::kLearn) {
                circle_.add({a, b, 0.0f});

                if (learned_rad_ >= kLearnRad) {
                    startCount(a, b);
                }
            } else if (stage_ == Stage::kCount) {
                const float phase = atan2f(b - centre_b_, a - centre_a_);

                turned_rad_ += wrapPi(phase - phase_);
                phase_ = phase;

                if (fabsf(turned_rad_) >= kRevolutions * kTwoPi) {
                    capture();
                }
            }
        }

        void startCount(float a, float b) {
            if (circle_.widest() < 2.0f * kMinCircleT) {
                failure_ = "field too small across the spin, turn the rig";
                return;
            }

            const Vec3 centre = circle_.middle();

            centre_a_ = centre.x;
            centre_b_ = centre.y;
            phase_ = atan2f(b - centre_b_, a - centre_a_);
            turned_rad_ = 0.0f;
            integral_x_ = 0.0;
            integral_y_ = 0.0;
            integral_z_ = 0.0;
            stage_ = Stage::kCount;
        }

        void capture() {
            const double angle = static_cast<double>(fabsf(turned_rad_));

            // The spin may run either way round the axis, and the part's handedness says nothing about which
            const double sign = integral_x_ >= 0.0 ? 1.0 : -1.0;

            reported_.m[0][0] = static_cast<float>(integral_x_ * sign / angle);
            reported_.m[1][0] = static_cast<float>(integral_y_ * sign / angle);
            reported_.m[2][0] = static_cast<float>(integral_z_ * sign / angle);

            captured_ = true;
        }

        Phase solve() {
            if (!mat3::inverse(reported_, result_.scale)) {
                failure_ = "scale is singular";
                return Phase::kFailed;
            }

            solved_ = true;

            for (uint8_t row = 0; row < 3; row++) {
                const float expected = row == 0 ? 1.0f : 0.0f;

                if (fabsf(reported_.m[row][0] - expected) > kMaxScaleError) {
                    failure_ = "scale out of range";
                    return Phase::kFailed;
                }
            }

            return Phase::kDone;
        }

        std::optional<Cursor<Imu::SampleFeed>> imu_;
        std::optional<Cursor<Magnetometer::SampleFeed>> mag_;
        calibration::GyroScale result_;

        Mat3 reported_ = mat3::kIdentity;
        Vec3 zero_ = {};
        Span rest_span_;
        Span circle_;

        double rest_x_ = 0.0;
        double rest_y_ = 0.0;
        double rest_z_ = 0.0;
        double integral_x_ = 0.0;
        double integral_y_ = 0.0;
        double integral_z_ = 0.0;

        uint64_t rest_start_ticks_ = 0;
        uint64_t last_imu_ticks_ = 0;
        uint32_t rest_count_ = 0;

        float learned_rad_ = 0.0f;
        float centre_a_ = 0.0f;
        float centre_b_ = 0.0f;
        float phase_ = 0.0f;
        float turned_rad_ = 0.0f;

        const char* failure_ = nullptr;
        Stage stage_ = Stage::kRest;
        bool captured_ = false;
        bool solved_ = false;
    };

    Spin g_spin;

} // namespace

calibration::Procedure& calibration::procedures::spin() {
    return g_spin;
}
