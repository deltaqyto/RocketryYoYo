/**
 * @file calibration_procedure_constants.h
 * @brief Every constant used by the calibration procedures, in one place to consult when a calibration has issues
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "math_utils.h"
#include "sensor_calibration.h"
#include "site_parameters.h"

namespace calibration::procedures {

    // pad

    // Beyond anything a pad sees, so only a mistyped or corrupted value is turned away
    inline constexpr float kLowestPadC = -50.0f;
    inline constexpr float kHighestPadC = 70.0f;

    inline constexpr uint64_t kProgressTicks = clock::kTicksPerSecond / 10;

    // TODO: Tune this value
    inline constexpr float kMaxGyroZeroRps = 0.05f;

    // TODO: Tune these values
    inline constexpr float kLowestPressurePa = 30000.0f;
    inline constexpr float kHighestPressurePa = 110000.0f;

    // TODO: Tune these values
    inline constexpr float kLowestDieC = -40.0f;
    inline constexpr float kHighestDieC = 85.0f;


    // poses

    inline constexpr float kGravityMps2 = site::g;

    inline constexpr uint64_t kPosesWindowTicks = 1ull * clock::kTicksPerSecond;
    inline constexpr float kPosesStillRps = 0.1f;
    inline constexpr float kPosesStillSpanMps2 = 0.2f;

    // Solver has 9 terms, so get > 9 poses
    inline constexpr uint8_t kPosesWanted = 12;
    inline constexpr uint8_t kMaxPoses = 24;

    // 25 degrees, as closeby poses are not useful
    inline constexpr float kDistinctCosine = 0.906f;

    // A pose counts for a face when gravity lies within about 45 degrees of its axis
    inline constexpr float kFaceCosine = 0.7f;
    inline constexpr uint8_t kAllFaces = 0x3F;


    // roll

    inline constexpr config::RecordId kPrerequisites[] = {config::RecordId::kAccel, config::RecordId::kField};
    inline constexpr config::RecordId kWrites[] = {config::RecordId::kImuAlignment, config::RecordId::kFieldAlignment};

    inline constexpr uint64_t kRollWindowTicks = 1ull * clock::kTicksPerSecond;
    inline constexpr float kRollStillRps = 0.1f;
    inline constexpr float kRollStillSpanMps2 = 0.2f;

    // One pose per 45 degree sector, so a full set spreads the poses all the way round
    inline constexpr uint8_t kSectors = 8;
    inline constexpr uint8_t kAllSectors = 0xFF;
    inline constexpr float kSectorRad = kTwoPi / static_cast<float>(kSectors);

    // sin 30 degrees. A pose with more of gravity than this along the flight axis is not lying horizontal
    inline constexpr float kMaxAlong = 0.5f;

    // Poses spread over about half a turn or more clear this
    inline constexpr float kMinGravitySpreadMps2 = 0.25f * site::g;

    // The field across the flight axis gives well over this unless the vehicle points along the field
    inline constexpr float kMinFieldSpreadT = 5e-6f;

    // Far past what a round tube on rollers wobbles, so only a broken run fails it
    inline constexpr float kMaxResidualRatio = 0.05f;

    // cos 10 degrees. Far past any mounting error, so only a broken run fails it
    inline constexpr float kMinAxisCosine = 0.985f;

    // shunt zero

    inline constexpr uint64_t kShuntZeroWindowTicks = 1ull * clock::kTicksPerSecond;

    // TODO: Tune this value
    inline constexpr float kMaxZeroA = 0.5f;


    // soak

    inline constexpr uint64_t kBinTicks = 1ull * clock::kTicksPerSecond;
    inline constexpr float kSoakStillRps = 0.2f;
    inline constexpr float kSoakStillSpanMps2 = 1.0f;

    // The die has stopped warming once it moves less than this across a whole check
    inline constexpr uint32_t kPlateauBins = 120;
    inline constexpr float kPlateauC = 0.2f;

    // A narrower run would yield too much noise
    inline constexpr float kMinSpanC = 3.0f;


    // spin

    inline constexpr float kSecondsPerTick = 1.0f / static_cast<float>(clock::kTicksPerSecond);

    inline constexpr uint64_t kRestTicks = 2ull * clock::kTicksPerSecond;
    inline constexpr float kRestSpanRps = 0.1f;
    inline constexpr float kSpinMinRps = 3.0f;

    // sin 25 degrees. Past this the spin is not about X
    inline constexpr float kOffAxisFraction = 0.42f;

    inline constexpr float kLearnRad = 1.5f * kTwoPi;
    inline constexpr float kRevolutions = 20.0f;

    // The horizontal field alone is well above this on a spin about a vertical axis
    inline constexpr float kMinCircleT = 5e-6f;

    // Far outside the part's scale tolerance, so only a broken run fails it
    inline constexpr float kMaxScaleError = 0.1f;


    // sweep

    inline constexpr uint8_t kSteps = 2 * calibration::ServoMap::kPoints;

    // Full commanded travel. Narrow these first if the installed linkage cannot take it
    inline constexpr float kSweepFromDeg = 0.0f;
    inline constexpr float kSweepToDeg = 180.0f;

    inline constexpr uint64_t kFirstSettleTicks = 2ull * clock::kTicksPerSecond;
    inline constexpr uint64_t kSettleTicks = clock::kTicksPerSecond / 2;
    inline constexpr uint64_t kAverageTicks = clock::kTicksPerSecond / 4;

    // A motor start draws more than this only briefly, while a jammed linkage keeps drawing it
    inline constexpr float kStallA = 3.0f;

    // How long the current may stay above kStallA before the procedure treats it as over current
    inline constexpr uint64_t kStallTicks = clock::kTicksPerSecond / 2;

    // Less travel than this says the potentiometer is not following the output
    inline constexpr float kMinTravel = 0.1f;


    // tumble

    // Roughly the geomagnetic field, used to set the scale of numbers in the fit
    inline constexpr float kExpectedFieldT = 5e-5f;

    // 20 samples averaged per point ~ 5 points a second (100hz operating rate)
    inline constexpr uint8_t kAveraged = 20;

    // Below this distance from the moving centre a direction means nothing yet
    inline constexpr float kMinRadiusT = 1e-5f;

    // Six axes and eight corners, spread about evenly
    inline constexpr uint8_t kDirections = 14;
    inline constexpr uint16_t kPointsPerDirection = 25;

    // Keeps a long dwell in one direction from outweighing the rest of the sphere
    inline constexpr uint16_t kMaxPointsPerDirection = 200;

    inline constexpr uint32_t kMinPoints = 100;

    inline constexpr float kCorner = 0.57735f;

    inline constexpr Vec3 kDirectionTable[] = {
        {1.0f, 0.0f, 0.0f},
        {-1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, -1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
        {0.0f, 0.0f, -1.0f},
        {kCorner, kCorner, kCorner},
        {kCorner, kCorner, -kCorner},
        {kCorner, -kCorner, kCorner},
        {kCorner, -kCorner, -kCorner},
        {-kCorner, kCorner, kCorner},
        {-kCorner, kCorner, -kCorner},
        {-kCorner, -kCorner, kCorner},
        {-kCorner, -kCorner, -kCorner},
    };


    // voltage steps

    inline constexpr uint8_t kPoints = 4;

    // Longer than the driver's window takes to fill
    inline constexpr uint64_t kVoltageStepsWindowTicks = 2ull * clock::kTicksPerSecond;

    // At the battery
    inline constexpr float kSettledV = 0.02f;
    inline constexpr float kNearPointV = 0.5f;

    inline constexpr float kMaxGainError = 0.2f;

    inline constexpr float kPointsV[kPoints] = {6.0f, 7.0f, 8.0f, 9.0f};

} // namespace calibration::procedures
