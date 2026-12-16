/**
 * @file estimator.cpp
 * @brief Orientation, velocity and altitude from the inertial, field and pressure readings
 */
#include "estimator.h"

#include <math.h>

#include "clock.h"
#include "math_utils.h"
#include "site_parameters.h"

/*
 * Inputs
 *
 * Inertial increments, summed by the feed rather than here, each one a fixed count of the 3200 Hz output taken as a delta angle and a delta velocity. The count is the feed's, and nothing here assumes a rate beyond the dt each increment carries. Full scale is 313.81 m/s^2 and 69.81 rad/s, and a sample at full scale on any axis marks its increment saturated. An increment spanning missing samples is marked gapped.
 * An increment is a plain sum and carries no coning or sculling correction, so a rotation that turns within the interval is integrated with an error that grows with the roll rate, the pitch rate and the interval length together.
 * Field, 100 samples a second from the flight configuration, a tenth of the 1 kHz loop that services it. RMS noise is 0.6 mG against an earth field of roughly 500 mG. Pyro and servo current disturb it.
 * Pressure, around 90 Hz, stamped at the start of its conversion rather than at the end. The part sits inside the airframe behind large static ports.
 * Pad conditions, measured over a still window for each reset: pressure, temperature, and a gyroscope zero that is the initial bias estimate.
 * Hints: stationary, pyro fired, servo driven.
 *
 * No GNSS reaches here. Its solution is fitted and passed through separately, and in a frame referred to true north rather than this one's magnetic north.
 */

/*
 * Flight
 *
 * Boost exceeds 4 g and velocity peaks at burnout. The flight either stays under Mach 0.8 throughout, or passes Mach from burnout through early coast. Worst case boost is 2 s, coast 25 s and descent about 300 s.
 *
 * The specific force carries attitude information only while the vehicle is still. Through boost it is dominated by thrust along rocket X and its magnitude is far from g; through coast it is drag alone and sits near 0 g. Neither case contains the direction of gravity, and no acceleration estimate recovers it, since any such estimate is taken from the same accelerometer. In flight the attitude comes from the gyroscope and the field.
 * The field vector is fixed in the world at any acceleration. Its magnitude is not trustworthy: calibration error, pyro current and servo current all move it.
 * A single vector observes only the two axes across it, so rotation about the field rests on the gyroscope alone. A roll rate error about an axis near the field therefore accumulates unseen, and only the part of it across the field shows.
 * On the pad a tilt about Y or Z and an accelerometer bias on those axes produce the same reading and cannot be told apart.
 *
 * Pressure at the part follows ambient through the ports with a lag of unknown time constant, and the flow past the ports moves it further as speed rises. A lagging pressure reads high, so altitude reads low through ascent and high through descent.
 * Both errors are biases rather than noise. They are smooth and correlated, so an innovation test does not separate them from a drifting altitude state, and raising the measurement noise does not either, since at 90 Hz the filter averages towards a steady bias whatever noise it is told.
 *
 * An attitude error turns the measured specific force before gravity is removed, so the velocity error it produces is |a| sin(error) across the acceleration rather than along it: 1 degree at 4 g through a 2 s boost is about 1.4 m/s, mostly horizontal, which enters an airspeed magnitude second order.
 * An accelerometer scale error enters along the acceleration. 1 percent at 4 g through a 2 s boost is 0.8 m/s, or 1.3 percent of the velocity that boost gains. It scales with the specific force, so it is largest under thrust.
 * Gyroscope sensitivity to linear acceleration is largest through boost.
 *
 * Nothing observes horizontal velocity or horizontal position at any point in the flight.
 */

/*
 * State
 *
 * One error state filter of kStates, in this order, which is the order the covariance is indexed in:
 *
 *  0 to 2   attitude error about the pad frame axes
 *  3 to 5   velocity in the pad frame
 *  6        altitude above the pad
 *  7 to 9   gyroscope bias in the rocket frame
 *  10       accelerometer bias on rocket X
 *  11       accelerometer scale on rocket X, carried as a multiplier about 1
 *  12       pressure offset, what the part reads above ISA at the solution altitude
 *
 * Accelerometer bias on Y and Z is not carried. Scale is carried on X alone.
 */

/*
 * Solution
 *
 * The state is carried forward once per increment. The covariance is carried forward once kCovarianceTicks of vehicle time has accumulated, which off a 4 sample increment puts state integration at 800 Hz and the covariance at 200 Hz. A Step is published per increment, carrying the id of the newest sample folded into it.
 * The increment length is the only thing bounding the coning error, since the correction needs samples the sum does not keep.
 *
 * reset() starts a second solution alongside the active one, and both take every input. It takes its first attitude from the specific force and field averaged over kAlignTicks, and replaces the active one once its deviations fall under their limits, which only happens while the stationary hint is set. Further reset() calls are ignored until then.
 * Steps always come from the active solution, so a reset never leaves a gap in them.
 *
 * The field is fused as a unit vector once kFieldTicks has passed, so only its direction reaches the attitude. The reading is carried forward to the solution's time by the rate, since at 30 rad/s one increment of staleness is 37 mrad against 2.4 mrad of noise. Its noise represents the field fit's residual rather than the part's noise floor, since that is the larger error and is not white.
 * Specific force and zero velocity are fused only while the stationary hint is set and the magnitude averaged over kStationaryTicks agrees with g. They level the vehicle on the pad.
 * Pressure is fused every increment it arrives in, against ISA at the solution altitude plus the pressure offset, at the part's own noise. The offset decays to zero and its process noise follows the speed, so correlated errors move the offset rather than the altitude whatever the pressure rate, and the altitude is anchored again once speed falls. No Mach or phase threshold enters.
 * Huber weighting is applied to every source for genuine outliers, an ejection transient or a spoiled conversion. Nothing is rejected outright.
 *
 * The filter runs in single precision. Every correction is Joseph form, and the covariance is re-symmetrised afterwards.
 * A saturated or gapped increment propagates at inflated process noise.
 *
 * Steps are addressed by the inertial sample id rather than drained through one cursor, so each consumer holds its own position in the history.
 * Air data comes off a Step against an ISA profile anchored on the active solution's pad conditions, with wind taken as zero and no use made of the barometer's temperature in flight. Ambient pressure is handed out from the profile at the solution altitude rather than from the measurement.
 */

/*
 * Figures still to set
 *
 * No flight precedes the one these have to work on, so each is set at its conservative end rather than tuned against data.
 * Process and measurement noise for each state and source, the pressure offset's time constant and its curve against speed, the Huber threshold, and the deviations a new solution has to reach.
 * The cost of a covariance propagation and a field correction against the loop budget, which decides kCovarianceTicks and kFieldTicks.
 * The roll and pitch rates the airframe reaches, which together with the interval length set the coning error.
 * The gyroscope's sensitivity to linear acceleration, which is a 3x3 mapping acceleration onto rate error and belongs with the unit calibration.
 */

namespace {

    using estimation::kStates;

    // Covariance index of the first element of each state
    constexpr uint8_t kAttitude = 0;
    constexpr uint8_t kVelocity = 3;
    constexpr uint8_t kAltitude = 6;
    constexpr uint8_t kGyroBias = 7;
    constexpr uint8_t kAccelBias = 10;
    constexpr uint8_t kAccelScale = 11;
    constexpr uint8_t kPressureOffset = 12;

    constexpr float kGravityMps2 = site::g;

    // ISA is defined on standard gravity, whatever the local value
    constexpr float kStandardGravityMps2 = 9.80665f;
    constexpr float kGasConstant = 287.05f;
    constexpr float kHeatRatio = 1.4f;
    constexpr float kLapseKpm = 0.0065f;
    constexpr float kIsaExponent = kStandardGravityMps2 / (kGasConstant * kLapseKpm);
    constexpr float kTropopauseK = 216.65f;
    constexpr float kCelsiusToKelvin = 273.15f;

    constexpr float kSecondsPerTick = 1.0f / static_cast<float>(clock::kTicksPerSecond);
    constexpr float kCovarianceS = static_cast<float>(estimation::kCovarianceTicks) * kSecondsPerTick;
    constexpr float kStationaryS = static_cast<float>(estimation::kStationaryTicks) * kSecondsPerTick;
    constexpr float kAlignS = static_cast<float>(estimation::kAlignTicks) * kSecondsPerTick;

    // Everything below is picked at its conservative end, with no flight data behind any of it

    // Process noise, in units per root second. Inertial figures are well above the parts' own to cover vibration
    constexpr float kGyroNoise = 2e-3f;
    constexpr float kAccelNoise = 0.05f;
    constexpr float kAltitudeNoise = 0.01f;
    constexpr float kGyroBiasWalk = 2e-4f;
    constexpr float kAccelBiasWalk = 2e-3f;
    constexpr float kAccelScaleWalk = 1e-4f;

    // Scale and cross axis errors are not carried as states, so they are treated as noise on whatever passes through the part, per rocket axis turned through
    // TODO: Tune this value
    constexpr float kGyroRollScaleError = 1e-3f;
    constexpr float kAccelScaleError = 5e-3f;

    // Y and Z carry the ICM-45686 datasheet sensitivity and cross axis tolerances, summed
    constexpr float kGyroTransverseScaleError = 2e-3f + 2e-3f;

    // A gyroscope scale error under steady spin looks like a bias, so the bias has to be free to move with the rate. Per root second, as a fraction of the rate
    constexpr float kGyroBiasPerRate = 5e-3f;

    // On the variance
    constexpr float kDegradedInflation = 100.0f;

    // Measurement deviations. Field in radians, specific force in m/s^2 averaged over kStationaryTicks, zero velocity in m/s, pressure in pascals
    constexpr float kFieldNoise = 0.03f;
    constexpr float kForceNoise = 0.2f;
    constexpr float kZeroVelocityNoise = 0.05f;
    constexpr float kPressureNoise = 3.0f;

    // Field deviation multiplier over a disturbance, and how long each lasts
    constexpr float kDisturbedFieldScale = 10.0f;
    constexpr timebase::Time kPyroDisturbanceTicks = clock::kTicksPerSecond / 2;
    constexpr timebase::Time kServoDisturbanceTicks = clock::kTicksPerSecond / 20;

    constexpr float kStationaryToleranceMps2 = 1.0f;

    // How long the pressure offset takes to decay, and the deviation it settles to: a floor, a share of dynamic pressure, and the lag of the longest time constant allowed for
    constexpr float kPressureOffsetTauS = 3.0f;
    constexpr float kPressureOffsetFloorPa = 2.0f;
    constexpr float kPressureOffsetPerDynamic = 0.05f;
    constexpr float kAssumedLagS = 0.3f;

    constexpr float kHuberThreshold = 2.0f;

    // A new solution's starting deviations
    constexpr float kInitTiltRad = 0.035f;
    constexpr float kInitHeadingRad = 0.035f;
    constexpr float kInitVelocityMps = 0.2f;
    constexpr float kInitAltitudeM = 1.0f;
    constexpr float kInitGyroBiasRps = 3.5e-3f;
    constexpr float kInitAccelBiasMps2 = 0.2f;
    constexpr float kInitAccelScale = 0.01f;

    // A new solution's deviations before it can replace the active one
    constexpr float kGoodAttitudeRad = 0.0175f;
    constexpr float kGoodVelocityMps = 0.1f;

    // A field reading further from the solution's time than this is passed over
    constexpr float kFieldMaxAgeS = 0.02f;

    constexpr timebase::Time kUnaidedTicks = clock::kTicksPerSecond;

    struct Atmosphere {
        float pressure_pa;
        float temperature_k;
        float density_kgpm3;
    };

    /// ISA lapse from the pad conditions, to the tropopause
    Atmosphere isa(float altitude_m, float pad_pressure_pa, float pad_temperature_c) {
        const float pad_k = pad_temperature_c + kCelsiusToKelvin;
        float temperature_k = pad_k - kLapseKpm * altitude_m;

        if (temperature_k < kTropopauseK) {
            temperature_k = kTropopauseK;
        }

        const float pressure_pa = pad_pressure_pa * powf(temperature_k / pad_k, kIsaExponent);

        return {pressure_pa, temperature_k, pressure_pa / (kGasConstant * temperature_k)};
    }

    /// Steady deviation of the pressure offset at the solution's speed
    float pressureOffsetDeviation(float altitude_m, float vertical_speed_mps, float pad_pressure_pa, float pad_temperature_c) {
        const float density = isa(altitude_m, pad_pressure_pa, pad_temperature_c).density_kgpm3;
        const float speed = fabsf(vertical_speed_mps);
        const float dynamic_pa = 0.5f * density * speed * speed;

        // Vertical speed alone, since horizontal velocity is unobserved and its drift would read as dynamic pressure
        return kPressureOffsetFloorPa + kPressureOffsetPerDynamic * dynamic_pa + kAssumedLagS * density * kStandardGravityMps2 * speed;
    }

    /// Terms of one covariance propagation that are not ones on the diagonal
    struct Transition {
        Mat3 attitude_from_bias;
        Vec3 force;
        Vec3 velocity_from_accel_bias;
        Vec3 velocity_from_accel_scale;
        float altitude_from_velocity;
        float offset_decay;
    };

    /// Replace p with the transition times p. Each column reads the rows it needs before they are overwritten
    void applyTransition(float (&p)[kStates][kStates], const Transition& t) {
        const Mat3& r = t.attitude_from_bias;

        for (uint8_t col = 0; col < kStates; col++) {
            const float a0 = p[kAttitude][col];
            const float a1 = p[kAttitude + 1][col];
            const float a2 = p[kAttitude + 2][col];
            const float b0 = p[kGyroBias][col];
            const float b1 = p[kGyroBias + 1][col];
            const float b2 = p[kGyroBias + 2][col];
            const float bx = p[kAccelBias][col];
            const float sx = p[kAccelScale][col];

            p[kAltitude][col] += t.altitude_from_velocity * p[kVelocity + 2][col];

            p[kVelocity][col] += t.force.z * a1 - t.force.y * a2 + t.velocity_from_accel_bias.x * bx + t.velocity_from_accel_scale.x * sx;
            p[kVelocity + 1][col] += t.force.x * a2 - t.force.z * a0 + t.velocity_from_accel_bias.y * bx + t.velocity_from_accel_scale.y * sx;
            p[kVelocity + 2][col] += t.force.y * a0 - t.force.x * a1 + t.velocity_from_accel_bias.z * bx + t.velocity_from_accel_scale.z * sx;

            p[kAttitude][col] = a0 + r.m[0][0] * b0 + r.m[0][1] * b1 + r.m[0][2] * b2;
            p[kAttitude + 1][col] = a1 + r.m[1][0] * b0 + r.m[1][1] * b1 + r.m[1][2] * b2;
            p[kAttitude + 2][col] = a2 + r.m[2][0] * b0 + r.m[2][1] * b1 + r.m[2][2] * b2;

            p[kPressureOffset][col] *= t.offset_decay;
        }
    }

    void transpose(float (&p)[kStates][kStates]) {
        for (uint8_t row = 0; row < kStates; row++) {
            for (uint8_t col = row + 1; col < kStates; col++) {
                const float held = p[row][col];
                p[row][col] = p[col][row];
                p[col][row] = held;
            }
        }
    }

    void symmetrise(float (&p)[kStates][kStates]) {
        for (uint8_t row = 0; row < kStates; row++) {
            for (uint8_t col = row + 1; col < kStates; col++) {
                const float mean = 0.5f * (p[row][col] + p[col][row]);
                p[row][col] = mean;
                p[col][row] = mean;
            }
        }
    }

    Vec3 axis(uint8_t index) {
        return {index == 0 ? 1.0f : 0.0f, index == 1 ? 1.0f : 0.0f, index == 2 ? 1.0f : 0.0f};
    }

    float element(Vec3 v, uint8_t index) {
        return index == 0 ? v.x : (index == 1 ? v.y : v.z);
    }

} // namespace

bool estimation::Estimator::reset(const calibration::Run& run) {
    if (candidate_running_) {
        return false;
    }

    candidate_ = Solution{};
    candidate_.pad_pressure_pa = run.pad_pressure_pa;
    candidate_.pad_temperature_c = run.pad_temperature_c;

    // The zero is a leftover rate while still, which is what the bias state removes
    candidate_.gyro_bias_rps = run.gyro_zero;

    const float deviations[kStates] = {
        kInitTiltRad,
        kInitTiltRad,
        kInitHeadingRad,
        kInitVelocityMps,
        kInitVelocityMps,
        kInitVelocityMps,
        kInitAltitudeM,
        kInitGyroBiasRps,
        kInitGyroBiasRps,
        kInitGyroBiasRps,
        kInitAccelBiasMps2,
        kInitAccelScale,
        kPressureOffsetFloorPa,
    };

    for (uint8_t state = 0; state < kStates; state++) {
        candidate_.covariance[state][state] = deviations[state] * deviations[state];
    }

    candidate_running_ = true;
    candidate_aligned_ = false;
    clearAlignment();

    if (mode_ == Mode::kUninitialised) {
        mode_ = Mode::kAligning;
    }

    return true;
}

void estimation::Estimator::discardPartialSolution() {
    if (!candidate_running_) {
        return;
    }

    if (active_ready_) {
        candidate_running_ = false;
    } else if (candidate_aligned_) {
        // Nothing else to hand out, and a partial solution beats no steps at all
        promote();
    }
}

void estimation::Estimator::addIncrement(const Increment& increment) {
    if (mode_ == Mode::kUninitialised || increment.dt_s <= 0.0f) {
        return;
    }

    now_ = increment.time;

    const bool degraded = increment.saturated || increment.gapped;
    const bool active_live = active_ready_ && mode_ != Mode::kFailed;

    if (active_live) {
        integrate(active_, increment, degraded);
    }

    if (candidate_running_ && candidate_aligned_) {
        integrate(candidate_, increment, degraded);
    }

    if (candidate_running_ && !candidate_aligned_ && stationary_) {
        align_force_ += increment.delta_velocity_mps;
        align_dt_s_ += increment.dt_s;

        if (align_dt_s_ >= kAlignS && align_field_count_ > 0) {
            align();
        }
    }

    if (stationary_) {
        stationary_force_ += increment.delta_velocity_mps;
        stationary_dt_s_ += increment.dt_s;

        if (stationary_dt_s_ >= kStationaryS) {
            const Vec3 force = stationary_force_ / stationary_dt_s_;

            // Averaged, so that vibration on the pad does not take the hint away
            if (fabsf(vec3::length(force) - kGravityMps2) <= kStationaryToleranceMps2) {
                if (active_live) {
                    fuseStationary(active_, force);
                }

                if (candidate_running_ && candidate_aligned_) {
                    fuseStationary(candidate_, force);
                }

                stationary_force_ = {};
                stationary_dt_s_ = 0.0f;
            } else {
                setStationary(false);
                clearAlignment();
            }
        }
    }

    if (field_waiting_ && timebase::elapsed(field_fused_, now_) >= static_cast<timebase::Duration>(kFieldTicks)) {
        field_waiting_ = false;

        const float age_s = static_cast<float>(timebase::elapsed(field_time_, now_)) * kSecondsPerTick;

        if (fabsf(age_s) <= kFieldMaxAgeS) {
            const bool disturbed = field_time_ < disturbed_until_;

            field_fused_ = now_;
            last_aided_ = now_;

            if (active_live) {
                fuseFieldDirection(active_, age_s, disturbed);
            }

            if (candidate_running_ && candidate_aligned_) {
                fuseFieldDirection(candidate_, age_s, disturbed);
            }
        }
    }

    if (pressure_waiting_) {
        pressure_waiting_ = false;

        const float age_s = static_cast<float>(timebase::elapsed(pressure_time_, now_)) * kSecondsPerTick;

        last_aided_ = now_;

        if (active_live) {
            fusePressure(active_, age_s);
        }

        if (candidate_running_ && candidate_aligned_) {
            fusePressure(candidate_, age_s);
        }
    }

    if (candidate_running_ && candidate_aligned_ && stationary_ && good(candidate_)) {
        promote();
    }

    publish(increment);
}

void estimation::Estimator::addField(timebase::Time t, Vec3 field_t) {
    const Vec3 unit = vec3::normalise(field_t);

    // A dead reading comes back with no length
    if (vec3::lengthSquared(unit) <= 0.0f) {
        return;
    }

    field_unit_ = unit;
    field_time_ = t;
    field_waiting_ = true;

    if (candidate_running_ && !candidate_aligned_ && stationary_) {
        align_field_ += unit;
        align_field_count_++;
    }
}

void estimation::Estimator::addPressure(timebase::Time t, float pressure_pa) {
    pressure_pa_ = pressure_pa;
    pressure_time_ = t;
    pressure_waiting_ = true;
}

void estimation::Estimator::setStationary(bool stationary) {
    stationary_ = stationary;
    stationary_force_ = {};
    stationary_dt_s_ = 0.0f;
}

void estimation::Estimator::notePyro(timebase::Time t) {
    if (t + kPyroDisturbanceTicks > disturbed_until_) {
        disturbed_until_ = t + kPyroDisturbanceTicks;
    }
}

void estimation::Estimator::noteServo(timebase::Time t) {
    if (t + kServoDisturbanceTicks > disturbed_until_) {
        disturbed_until_ = t + kServoDisturbanceTicks;
    }
}

estimation::Mode estimation::Estimator::mode() const {
    return mode_;
}

const estimation::Step& estimation::Estimator::latest() const {
    return steps_[(next_step_ + kStepHistory - 1) % kStepHistory];
}

uint32_t estimation::Estimator::oldestId() const {
    return held_ == 0 ? 0 : steps_[(next_step_ + kStepHistory - held_) % kStepHistory].id;
}

uint32_t estimation::Estimator::newestId() const {
    return held_ == 0 ? 0 : latest().id;
}

bool estimation::Estimator::step(uint32_t id, Step& out) const {
    // From the newest, since readers stay close to it and ids only rise along the history
    for (uint8_t back = 1; back <= held_; back++) {
        const Step& held = steps_[(next_step_ + kStepHistory - back) % kStepHistory];

        if (held.id == id) {
            out = held;
            return true;
        }

        if (held.id < id) {
            return false;
        }
    }

    return false;
}

estimation::AirData estimation::Estimator::airData() const {
    return airData(latest());
}

estimation::AirData estimation::Estimator::airData(const Step& step) const {
    const Atmosphere air = isa(step.altitude_m, active_.pad_pressure_pa, active_.pad_temperature_c);
    const float speed = vec3::length(step.velocity_mps);
    const float sound = sqrtf(kHeatRatio * kGasConstant * air.temperature_k);

    return {speed, speed / sound, air.density_kgpm3, 0.5f * air.density_kgpm3 * speed * speed, air.pressure_pa};
}

const estimation::Uncertainty& estimation::Estimator::uncertainty() const {
    return uncertainty_;
}

const estimation::Estimates& estimation::Estimator::estimates() const {
    return estimates_;
}

const estimation::SourceHealth& estimation::Estimator::health(Source source) const {
    return health_[static_cast<uint8_t>(source)];
}

void estimation::Estimator::integrate(Solution& solution, const Increment& increment, bool degraded) {
    const float dt_s = increment.dt_s;
    const Vec3 angle = increment.delta_angle_rad - solution.gyro_bias_rps * dt_s;
    const float unscaled_x = increment.delta_velocity_mps.x - solution.accel_bias_x_mps2 * dt_s;
    const Vec3 delta = {solution.accel_scale_x * unscaled_x, increment.delta_velocity_mps.y, increment.delta_velocity_mps.z};

    // The force turned with the body through the interval, which is first order in the increment and needs nothing the sum lost
    const Vec3 turned = delta + vec3::cross(angle, delta) * 0.5f;

    const Mat3 pad_from_rocket = quat::toMat3(solution.attitude);
    const Vec3 delta_pad = pad_from_rocket * turned;

    const float previous_down_mps = solution.velocity_mps.z;

    solution.velocity_mps += delta_pad;
    solution.velocity_mps.z += kGravityMps2 * dt_s;

    // Z is down and altitude is up
    solution.altitude_m -= 0.5f * (previous_down_mps + solution.velocity_mps.z) * dt_s;

    solution.attitude = quat::normalise(solution.attitude * quat::fromRotationVector(angle));
    solution.pressure_offset_pa -= solution.pressure_offset_pa * dt_s / kPressureOffsetTauS;

    solution.rate_rps = angle / dt_s;
    solution.accel_mps2 = delta_pad / dt_s;
    solution.accel_mps2.z += kGravityMps2;

    for (uint8_t row = 0; row < 3; row++) {
        for (uint8_t col = 0; col < 3; col++) {
            solution.pending_rotation.m[row][col] += pad_from_rocket.m[row][col] * dt_s;
        }
    }

    solution.pending_force += delta_pad;
    solution.pending_scale += Vec3{pad_from_rocket.m[0][0], pad_from_rocket.m[1][0], pad_from_rocket.m[2][0]} * unscaled_x;
    solution.pending_angle_rad += Vec3{fabsf(angle.x), fabsf(angle.y), fabsf(angle.z)};
    solution.pending_velocity_mps += vec3::length(delta);
    solution.pending_degraded = solution.pending_degraded || degraded;
    solution.pending_dt_s += dt_s;

    // Half an increment early, so the propagation falls on the increment nearest kCovarianceTicks at whatever rate the part really runs
    if (solution.pending_dt_s + 0.5f * dt_s >= kCovarianceS) {
        propagate(solution);
    }
}

void estimation::Estimator::propagate(Solution& solution) {
    const float dt_s = solution.pending_dt_s;
    const Mat3& rotation = solution.pending_rotation;
    const float decay = expf(-dt_s / kPressureOffsetTauS);

    Transition transition = {};

    for (uint8_t row = 0; row < 3; row++) {
        for (uint8_t col = 0; col < 3; col++) {
            transition.attitude_from_bias.m[row][col] = -rotation.m[row][col];
        }
    }

    transition.force = solution.pending_force;
    transition.velocity_from_accel_bias = Vec3{rotation.m[0][0], rotation.m[1][0], rotation.m[2][0]} * -solution.accel_scale_x;
    transition.velocity_from_accel_scale = solution.pending_scale;
    transition.altitude_from_velocity = -dt_s;
    transition.offset_decay = decay;

    // Transition * P * transition', as the transition applied to P and then to the transpose of the result
    applyTransition(solution.covariance, transition);
    transpose(solution.covariance);
    applyTransition(solution.covariance, transition);

    const float inflation = solution.pending_degraded ? kDegradedInflation : 1.0f;
    const Vec3& turned = solution.pending_angle_rad;
    const float roll_error = kGyroRollScaleError * turned.x;
    const float transverse_error = kGyroTransverseScaleError * vec3::length(Vec3{0.0f, turned.y, turned.z});
    const float velocity_error = kAccelScaleError * solution.pending_velocity_mps;

    // Each axis's error can leak into any other, so the sum is spread over all three
    const float attitude_noise = (kGyroNoise * kGyroNoise * dt_s + roll_error * roll_error + transverse_error * transverse_error) * inflation;
    const float velocity_noise = (kAccelNoise * kAccelNoise * dt_s + velocity_error * velocity_error) * inflation;
    const float rate = vec3::length(turned) / dt_s;
    const float bias_noise = (kGyroBiasWalk * kGyroBiasWalk + kGyroBiasPerRate * kGyroBiasPerRate * rate * rate) * dt_s;

    for (uint8_t i = 0; i < 3; i++) {
        solution.covariance[kAttitude + i][kAttitude + i] += attitude_noise;
        solution.covariance[kVelocity + i][kVelocity + i] += velocity_noise;
        solution.covariance[kGyroBias + i][kGyroBias + i] += bias_noise;
    }

    const float offset_deviation = pressureOffsetDeviation(solution.altitude_m, solution.velocity_mps.z, solution.pad_pressure_pa, solution.pad_temperature_c);

    solution.covariance[kAltitude][kAltitude] += kAltitudeNoise * kAltitudeNoise * dt_s;
    solution.covariance[kAccelBias][kAccelBias] += kAccelBiasWalk * kAccelBiasWalk * dt_s;
    solution.covariance[kAccelScale][kAccelScale] += kAccelScaleWalk * kAccelScaleWalk * dt_s;

    // Scaled so the offset settles to its deviation over its own time constant
    solution.covariance[kPressureOffset][kPressureOffset] += offset_deviation * offset_deviation * (1.0f - decay * decay);

    symmetrise(solution.covariance);

    solution.pending_dt_s = 0.0f;
    solution.pending_degraded = false;
    solution.pending_rotation = {};
    solution.pending_force = {};
    solution.pending_scale = {};
    solution.pending_angle_rad = {};
    solution.pending_velocity_mps = 0.0f;

    bool finite = isfinite(solution.velocity_mps.x) && isfinite(solution.velocity_mps.y) && isfinite(solution.velocity_mps.z) && isfinite(solution.altitude_m) && isfinite(solution.attitude.w);

    for (uint8_t state = 0; state < kStates; state++) {
        finite = finite && isfinite(solution.covariance[state][state]);
    }

    if (!finite) {
        if (&solution == &active_) {
            mode_ = Mode::kFailed;
        } else {
            candidate_running_ = false;
        }

        return;
    }

    if (&solution == &active_) {
        uncertainty_.attitude_rad = {sqrtf(solution.covariance[kAttitude][kAttitude]), sqrtf(solution.covariance[kAttitude + 1][kAttitude + 1]), sqrtf(solution.covariance[kAttitude + 2][kAttitude + 2])};
        uncertainty_.velocity_mps = {sqrtf(solution.covariance[kVelocity][kVelocity]), sqrtf(solution.covariance[kVelocity + 1][kVelocity + 1]), sqrtf(solution.covariance[kVelocity + 2][kVelocity + 2])};
        uncertainty_.altitude_m = sqrtf(solution.covariance[kAltitude][kAltitude]);
    }
}

void estimation::Estimator::fuseFieldDirection(Solution& solution, float age_s, bool disturbed) {
    // The world's field turns backwards through the rocket frame as the rocket turns, second order since the rate can reach 87 mrad per increment
    const Vec3 turn = solution.rate_rps * age_s;
    const Vec3 first = vec3::cross(field_unit_, turn);
    const Vec3 carried = vec3::normalise(field_unit_ + first + vec3::cross(first, turn) * 0.5f);

    const Vec3 difference = solution.field_pad - quat::toMat3(solution.attitude) * carried;
    const float deviation = kFieldNoise * (disturbed ? kDisturbedFieldScale : 1.0f);
    const float noise = deviation * deviation;

    float error[kStates] = {};
    const Vec3 across[2] = {solution.field_across_a, solution.field_across_b};

    // Two rows rather than three, since the difference has no component along the field
    for (const Vec3& axis_across : across) {
        const Vec3 sensitivity = vec3::cross(solution.field_pad, axis_across);
        float row[kStates] = {};

        row[kAttitude] = sensitivity.x;
        row[kAttitude + 1] = sensitivity.y;
        row[kAttitude + 2] = sensitivity.z;

        correct(solution, row, vec3::dot(axis_across, difference), noise, Source::kField, error);
    }

    inject(solution, error);
    noteAccepted(solution, Source::kField);
}

void estimation::Estimator::fuseStationary(Solution& solution, Vec3 force_mps2) {
    const float unscaled_x = force_mps2.x - solution.accel_bias_x_mps2;
    const Vec3 force = {solution.accel_scale_x * unscaled_x, force_mps2.y, force_mps2.z};
    const Mat3 pad_from_rocket = quat::toMat3(solution.attitude);
    const Vec3 force_pad = pad_from_rocket * force;
    const Vec3 still_force = {0.0f, 0.0f, -kGravityMps2};

    float error[kStates] = {};

    for (uint8_t i = 0; i < 3; i++) {
        const Vec3 sensitivity = vec3::cross(still_force, axis(i));
        float row[kStates] = {};

        row[kAttitude] = sensitivity.x;
        row[kAttitude + 1] = sensitivity.y;
        row[kAttitude + 2] = sensitivity.z;
        row[kAccelBias] = -pad_from_rocket.m[i][0] * solution.accel_scale_x;
        row[kAccelScale] = pad_from_rocket.m[i][0] * unscaled_x;

        correct(solution, row, element(still_force, i) - element(force_pad, i), kForceNoise * kForceNoise, Source::kSpecificForce, error);
    }

    for (uint8_t i = 0; i < 3; i++) {
        float row[kStates] = {};

        row[kVelocity + i] = 1.0f;

        correct(solution, row, -element(solution.velocity_mps, i), kZeroVelocityNoise * kZeroVelocityNoise, Source::kZeroVelocity, error);
    }

    inject(solution, error);
    noteAccepted(solution, Source::kSpecificForce);
    noteAccepted(solution, Source::kZeroVelocity);
}

void estimation::Estimator::fusePressure(Solution& solution, float age_s) {
    // Z is down, so the altitude when the reading was taken is above now by the speed down over its age
    const Atmosphere air = isa(solution.altitude_m + solution.velocity_mps.z * age_s, solution.pad_pressure_pa, solution.pad_temperature_c);

    float error[kStates] = {};
    float row[kStates] = {};

    row[kAltitude] = -air.density_kgpm3 * kStandardGravityMps2;
    row[kPressureOffset] = 1.0f;

    correct(solution, row, pressure_pa_ - (air.pressure_pa + solution.pressure_offset_pa), kPressureNoise * kPressureNoise, Source::kPressure, error);

    inject(solution, error);
    noteAccepted(solution, Source::kPressure);
}

void estimation::Estimator::correct(Solution& solution, const float* row, float residual, float noise, Source source, float* error) {
    float (&p)[kStates][kStates] = solution.covariance;

    // Rows are sparse, so only the states they touch are walked
    uint8_t active[kStates];
    uint8_t active_count = 0;

    for (uint8_t state = 0; state < kStates; state++) {
        if (row[state] != 0.0f) {
            active[active_count] = state;
            active_count++;
        }
    }

    float projected[kStates];

    for (uint8_t state = 0; state < kStates; state++) {
        float sum = 0.0f;

        for (uint8_t i = 0; i < active_count; i++) {
            sum += p[state][active[i]] * row[active[i]];
        }

        projected[state] = sum;
    }

    float expected = 0.0f;
    float innovation = residual;

    for (uint8_t i = 0; i < active_count; i++) {
        expected += row[active[i]] * projected[active[i]];
        innovation -= row[active[i]] * error[active[i]];
    }

    const float weight = robustWeight(solution, source, innovation / sqrtf(expected + noise));
    const float weighted_noise = noise / weight;
    const float scale = 1.0f / (expected + weighted_noise);

    float gain[kStates];

    for (uint8_t state = 0; state < kStates; state++) {
        gain[state] = projected[state] * scale;
        error[state] += gain[state] * innovation;
    }

    // (I - KH) P, which needs HP alone and P is symmetric, so HP is what was projected above
    for (uint8_t i = 0; i < kStates; i++) {
        for (uint8_t j = 0; j < kStates; j++) {
            p[i][j] -= gain[i] * projected[j];
        }
    }

    float reprojected[kStates];

    for (uint8_t state = 0; state < kStates; state++) {
        float sum = 0.0f;

        for (uint8_t i = 0; i < active_count; i++) {
            sum += p[state][active[i]] * row[active[i]];
        }

        reprojected[state] = sum;
    }

    // Then (I - KH)' on the right, and K R K'
    for (uint8_t i = 0; i < kStates; i++) {
        for (uint8_t j = 0; j < kStates; j++) {
            p[i][j] += (gain[i] * weighted_noise - reprojected[i]) * gain[j];
        }
    }

    symmetrise(p);
}

void estimation::Estimator::inject(Solution& solution, const float* error) {
    const Vec3 attitude_error = {error[kAttitude], error[kAttitude + 1], error[kAttitude + 2]};

    // On the left, since the error is about the pad frame axes
    solution.attitude = quat::normalise(quat::fromRotationVector(attitude_error) * solution.attitude);

    solution.velocity_mps += Vec3{error[kVelocity], error[kVelocity + 1], error[kVelocity + 2]};
    solution.altitude_m += error[kAltitude];
    solution.gyro_bias_rps += Vec3{error[kGyroBias], error[kGyroBias + 1], error[kGyroBias + 2]};
    solution.accel_bias_x_mps2 += error[kAccelBias];
    solution.accel_scale_x += error[kAccelScale];
    solution.pressure_offset_pa += error[kPressureOffset];
}

float estimation::Estimator::robustWeight(const Solution& solution, Source source, float innovation) {
    const float size = fabsf(innovation);
    const float weight = size > kHuberThreshold ? kHuberThreshold / size : 1.0f;

    if (&solution == &active_) {
        SourceHealth& health = health_[static_cast<uint8_t>(source)];

        health.weight = weight;
        health.innovation = innovation;

        if (weight < 1.0f) {
            health.downweighted++;
        }
    }

    return weight;
}

void estimation::Estimator::noteAccepted(const Solution& solution, Source source) {
    if (&solution == &active_) {
        SourceHealth& health = health_[static_cast<uint8_t>(source)];

        health.accepted++;
        health.last_accepted = now_;
    }
}

void estimation::Estimator::align() {
    const Vec3 down = -vec3::normalise(align_force_);
    const Vec3 field = vec3::normalise(align_field_);
    const Vec3 north = vec3::normalise(field - down * vec3::dot(field, down));
    const Vec3 east = vec3::cross(down, north);

    // Pad axes in the rocket frame are the rows of pad_from_rocket
    const Mat3 pad_from_rocket = {{{north.x, north.y, north.z}, {east.x, east.y, east.z}, {down.x, down.y, down.z}}};

    candidate_.attitude = quat::fromMat3(pad_from_rocket);
    candidate_.field_pad = pad_from_rocket * field;

    // The pad frame's X holds the horizontal field, so its Y is square to the field already
    candidate_.field_across_a = {0.0f, 1.0f, 0.0f};
    candidate_.field_across_b = vec3::normalise(vec3::cross(candidate_.field_pad, candidate_.field_across_a));

    candidate_aligned_ = true;
}

bool estimation::Estimator::good(const Solution& solution) const {
    const float attitude_limit = kGoodAttitudeRad * kGoodAttitudeRad;
    const float velocity_limit = kGoodVelocityMps * kGoodVelocityMps;

    for (uint8_t i = 0; i < 3; i++) {
        if (solution.covariance[kAttitude + i][kAttitude + i] > attitude_limit || solution.covariance[kVelocity + i][kVelocity + i] > velocity_limit) {
            return false;
        }
    }

    return true;
}

void estimation::Estimator::promote() {
    active_ = candidate_;
    active_ready_ = true;
    candidate_running_ = false;
    mode_ = Mode::kNavigating;
}

void estimation::Estimator::clearAlignment() {
    align_force_ = {};
    align_dt_s_ = 0.0f;
    align_field_ = {};
    align_field_count_ = 0;
}

void estimation::Estimator::publish(const Increment& increment) {
    if (!active_ready_ || mode_ == Mode::kFailed) {
        return;
    }

    steps_[next_step_] = {increment.time, increment.id, active_.attitude, active_.rate_rps, active_.accel_mps2, active_.velocity_mps, active_.altitude_m};
    next_step_ = (next_step_ + 1) % kStepHistory;

    if (held_ < kStepHistory) {
        held_++;
    }

    estimates_ = {active_.gyro_bias_rps, active_.accel_bias_x_mps2, active_.accel_scale_x, active_.pressure_offset_pa};

    mode_ = timebase::elapsed(last_aided_, now_) > static_cast<timebase::Duration>(kUnaidedTicks) ? Mode::kUnaided : Mode::kNavigating;
}
