/**
 * @file estimator.h
 * @brief State estimator for orientation, velocity and altitude
 */
#pragma once

#include <stdint.h>

#include "math_types.h"
#include "sensor_calibration.h"
#include "timebase.h"

/* Inputs are in rocket-frame, outputs are in pad frame */

namespace estimation {

    /// Vehicle time accumulated between covariance propagations, in clock ticks
    inline constexpr uint32_t kCovarianceTicks = 60000;

    /// Vehicle time between field corrections, in clock ticks
    inline constexpr uint32_t kFieldTicks = 240000;

    /// Vehicle time the specific force is averaged over for each stationary correction, in clock ticks
    inline constexpr uint32_t kStationaryTicks = 240000;

    /// Vehicle time the specific force and field are averaged over for a new solution's first attitude, in clock ticks
    inline constexpr uint32_t kAlignTicks = 6000000;

    /// Error states
    inline constexpr uint8_t kStates = 13;

    /// Increments held for readout
    inline constexpr uint8_t kStepHistory = 32;

    enum class Mode : uint8_t {
        kUninitialised, ///< Before reset()
        kAligning, ///< No solution has been good yet, so none is handed out
        kNavigating,
        kUnaided, ///< No field or pressure reading taken for a while
        kFailed, ///< Non-finite. Stays until a new solution replaces it
    };

    enum class Source : uint8_t {
        kField,
        kSpecificForce,
        kPressure,
        kZeroVelocity,
        kCount,
    };

    /// Inertial samples already summed into one interval by the feed
    struct Increment {
        timebase::Time time; ///< End of the interval
        uint32_t id; ///< Newest sample folded in
        Vec3 delta_angle_rad; ///< Rocket frame
        Vec3 delta_velocity_mps; ///< Rocket frame, specific force
        float dt_s;
        bool saturated; ///< A sample at full scale on any axis
        bool gapped; ///< Samples missing inside the interval
    };

    /// One increment of the solution
    struct Step {
        timebase::Time time;
        uint32_t id; ///< Newest inertial sample folded into this increment
        Quat attitude; ///< pad_from_rocket
        Vec3 rate_rps; ///< Rocket frame, bias removed
        Vec3 accel_mps2; ///< Pad frame, gravity removed
        Vec3 velocity_mps; ///< Pad frame
        float altitude_m; ///< Above the pad
    };

    /// Derived against an ISA profile with no wind
    struct AirData {
        float airspeed_mps;
        float mach;
        float density_kgpm3;
        float dynamic_pressure_pa;
        float ambient_pressure_pa; ///< ISA at the solution altitude, not the measurement
    };

    /// 1 sigma, from the covariance diagonal
    struct Uncertainty {
        Vec3 attitude_rad;
        Vec3 velocity_mps;
        float altitude_m;
    };

    /// Slowly varying terms carried as states alongside the solution
    struct Estimates {
        Vec3 gyro_bias_rps;
        float accel_bias_x_mps2;
        float accel_scale_x; ///< Multiplier on rocket X, 1 at no error
        float pressure_offset_pa; ///< What the part reads above ISA at the solution altitude
    };

    struct SourceHealth {
        timebase::Time last_accepted;
        uint32_t accepted;
        uint32_t downweighted; ///< Taken at a robust weight under 1
        float weight; ///< Robust weight of the last measurement, 0 to 1
        float innovation; ///< Last innovation over its expected deviation
    };

    class Estimator {
    public:
        /// Start a new solution from the pad conditions in run, alongside the current one until it is good and replaces it.
        // run.gyro_zero is taken in rocket axes. False, and ignored, while one is already in progress
        bool reset(const calibration::Run& run);

        /// Give up a solution still in progress and keep the current one. With none active, an in-progress solution that has its first attitude is used instead
        void discardPartialSolution();

        /// One inertial increment. Steps the solution
        void addIncrement(const Increment& increment);

        /// Only the direction is fused, and only the newest reading held when a correction falls due
        void addField(timebase::Time t, Vec3 field_t);

        void addPressure(timebase::Time t, float pressure_pa);

        /// Admit specific force levelling and zero velocity updates. Dropped once the averaged specific force magnitude leaves g
        void setStationary(bool stationary);

        /// Inflate the field noise over the disturbance window
        void notePyro(timebase::Time t);

        void noteServo(timebase::Time t);

        Mode mode() const;

        /// Newest increment
        const Step& latest() const;

        uint32_t oldestId() const;

        uint32_t newestId() const;

        /// False if the id is no longer held
        bool step(uint32_t id, Step& out) const;

        AirData airData() const;

        AirData airData(const Step& step) const;

        const Uncertainty& uncertainty() const;

        const Estimates& estimates() const;

        const SourceHealth& health(Source source) const;

    private:
        struct Solution {
            Quat attitude = {1.0f, 0.0f, 0.0f, 0.0f};
            Vec3 velocity_mps = {};
            float altitude_m = 0.0f;
            Vec3 gyro_bias_rps = {};
            float accel_bias_x_mps2 = 0.0f;
            float accel_scale_x = 1.0f;
            float pressure_offset_pa = 0.0f;

            float covariance[kStates][kStates] = {};

            /// Field readings on the pad frame
            Vec3 field_pad = {};
            Vec3 field_across_a = {};
            Vec3 field_across_b = {};

            /// From the last increment, bias removed
            Vec3 rate_rps = {};
            Vec3 accel_mps2 = {};

            /// Carried between covariance propagations
            float pending_dt_s = 0.0f;
            bool pending_degraded = false;
            Mat3 pending_rotation = {}; ///< pad_from_rocket summed over time
            Vec3 pending_force = {}; ///< Pad frame velocity change, before gravity
            Vec3 pending_scale = {}; ///< Pad frame velocity change per unit of rocket X scale
            Vec3 pending_angle_rad = {}; ///< Unsigned rotation for each rocket axis
            float pending_velocity_mps = 0.0f;

            float pad_pressure_pa = 0.0f;
            float pad_temperature_c = 0.0f;
        };

        /// Carry a solution forward over one increment
        void integrate(Solution& solution, const Increment& increment, bool degraded);

        /// One covariance propagation, over the increments since the last
        void propagate(Solution& solution);

        /// Age provided as time into the past
        void fuseFieldDirection(Solution& solution, float age_s, bool disturbed);

        /// Specific force as gravity, and zero velocity
        void fuseStationary(Solution& solution, Vec3 force_mps2);

        /// Age provided as time into the past
        void fusePressure(Solution& solution, float age_s);

        /// One row of a correction
        void correct(Solution& solution, const float* row, float residual, float noise, Source source, float* error);

        /// Move the solution by an accumulated correction
        void inject(Solution& solution, const float* error);

        /// Huber weight for a normalised innovation
        float robustWeight(const Solution& solution, Source source, float innovation);

        /// Note a source was taken
        void noteAccepted(const Solution& solution, Source source);

        /// Build the new solution's first attitude and field reference from averages
        void align();

        /// The new solution is fit to replace the current one
        bool good(const Solution& solution) const;

        void promote();

        void clearAlignment();

        void publish(const Increment& increment);

        Solution active_;
        Solution candidate_;
        bool active_ready_ = false;
        bool candidate_running_ = false;
        bool candidate_aligned_ = false;

        /// Averaged towards the active solution's first attitude
        Vec3 align_force_ = {};
        float align_dt_s_ = 0.0f;
        Vec3 align_field_ = {};
        uint32_t align_field_count_ = 0;

        /// Averaged towards the next stationary correction
        Vec3 stationary_force_ = {};
        float stationary_dt_s_ = 0.0f;

        /// Additional measurements waiting for the next increment
        Vec3 field_unit_ = {};
        float pressure_pa_ = 0.0f;
        timebase::Time field_time_ = 0;
        timebase::Time pressure_time_ = 0;
        timebase::Time field_fused_ = 0;
        bool field_waiting_ = false;
        bool pressure_waiting_ = false;

        Step steps_[kStepHistory] = {};
        uint8_t next_step_ = 0;
        uint8_t held_ = 0;

        SourceHealth health_[static_cast<uint8_t>(Source::kCount)] = {};

        Uncertainty uncertainty_ = {};
        Estimates estimates_ = {};

        timebase::Time now_ = 0;
        timebase::Time last_aided_ = 0;
        timebase::Time disturbed_until_ = 0;
        Mode mode_ = Mode::kUninitialised;
        bool stationary_ = false;
    };

} // namespace estimation
