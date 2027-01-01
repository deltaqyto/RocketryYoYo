/**
 * @file flight_parameters.h
 * @brief All flight tuning parameters
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "math_utils.h"
#include "site_parameters.h"

namespace fsm::flight {

    /// Timeouts
    /// Burnout event trigger
    inline constexpr uint64_t kMaxBurnTicks = 5ull * clock::kTicksPerSecond;

    // TODO: Tune figures
    inline constexpr uint64_t kDeviceFaultHoldTicks = 1ull * clock::kTicksPerSecond;
    inline constexpr uint64_t kPadWindowTicks = 2ull * clock::kTicksPerSecond;

    // TODO: set stillness limits. This is set too wide
    // TODO: Measure power on variations to see if it can be calibrated nearby
    /// Largest departure of the specific force magnitude from g for a still reading
    inline constexpr float kStillAccelToleranceMps2 = 1.0f;
    /// Largest rate magnitude for a still reading
    inline constexpr float kStillRateRps = 0.2f;

    // Allow two attempts before flagging an error condition
    /// From the estimator reset to kNavigating
    inline constexpr uint64_t kNavigateTimeoutTicks = 21ull * clock::kTicksPerSecond;

    // TODO: This may not be a good idea to block flight on a battery
    /// Lowest window average battery voltage to fly on, 2S
    inline constexpr float kBatteryFloorV = 7.4f;

    // Averaged to avoid single events breaking the hold
    inline constexpr uint64_t kThrustBlockTicks = clock::kTicksPerSecond / 50;

    // Thrust must last 1 block longer
    inline constexpr uint64_t kThrustHoldTicks = clock::kTicksPerSecond / 10;

    /// Rocket X specific force for thrust
    inline constexpr float kThrustMps2 = 3.0f * site::g;

    // Several readings at the barometer's rate
    inline constexpr uint64_t kLaunchPressureBlockTicks =clock::kTicksPerSecond / 20;

    // Sufficient time to indicate a successful launch
    /// From the start of held thrust to a confirming climb
    inline constexpr uint64_t kLaunchConfirmTicks =5ull * clock::kTicksPerSecond;

    // TODO: set the launch margin. First guess, about 4 m above the pad at sea level
    /// Pressure drop below the pad for a climb
    inline constexpr float kLaunchMarginPa = 50.0f;

    inline constexpr uint64_t kBurnoutHoldTicks = clock::kTicksPerSecond / 10;

    // Todo retune hold ticks
    inline constexpr uint64_t kApogeeHoldTicks = clock::kTicksPerSecond / 10;

    // About 1 s of fall from rest, so altitude noise around the peak cannot pass as descent
    /// Altitude below the highest seen for apogee
    inline constexpr float kApogeeMarginM = 5.0f;

    // Pressure is unreliable through the transonic region.
    /// Apogee is refused at or above this mach
    inline constexpr float kApogeeMachLockout = 0.5f;

    // OpenRocket apogee with 5 s of margin
    /// Apogee backstop, from launch
    inline constexpr uint64_t kLatestApogeeTicks = 35ull * clock::kTicksPerSecond;

    inline constexpr uint64_t kMainHoldTicks = clock::kTicksPerSecond / 2;

    /// Main deployment height above the pad, 500 ft
    inline constexpr float kMainAltitudeM = 500.0f * kMetresPerFoot;

    // Leave the card idle while the drogue charge fires
    /// Wait after apogee before the log snapshot starts
    inline constexpr uint64_t kSnapshotDelayTicks = 2ull * clock::kTicksPerSecond;

    // Leave the card idle by the time the main charge fires
    /// Log snapshot is stopped below this height above the pad, main + 250 ft
    inline constexpr float kSnapshotCutoffM = kMainAltitudeM + 250.0f * kMetresPerFoot;

    // Short against the 250 ft margin, which takes seconds to fall under drogue
    inline constexpr uint64_t kSnapshotHoldTicks = clock::kTicksPerSecond / 4;


    /// Landing

    inline constexpr uint64_t kLandingHoldTicks = 5ull * clock::kTicksPerSecond;

    // About 30 deg/s, so a vehicle rocked by wind on the ground still passes
    inline constexpr float kLandingRateRps = 0.5f;

    // Leaves room for a few degrees of attitude error leaking gravity into the acceleration
    inline constexpr float kLandingAccelMps2 = 2.0f;

    // Far below any descent under canopy
    inline constexpr float kLandingVerticalSpeedMps = 1.0f;

    /// Coning

    // TODO: Tune this value - placeholder hold, no cone metric yet to tune against
    inline constexpr uint64_t kConingHoldTicks = clock::kTicksPerSecond / 2;

    // TODO: Tune this value - Needs to lock for the first flight until Science Package 2 has finished its roll program
    // Consider removal after tuning flights
    /// Altitude above the pad before coning may be detected
    inline constexpr float kConingAltitudeM = 300.0f;

    // TODO: Tune this value
    /// Minimum time from burnout before coning may be detected
    inline constexpr uint64_t kConingBackstopTicks = 5ull * clock::kTicksPerSecond;

    // TODO: Tune this value
    /// Vertical speed magnitude below which the coning detector shuts itself down for good
    inline constexpr float kConingLateVerticalSpeedMps = 10.0f;

    // TODO: Tune this value
    /// Window the low vertical speed must persist over before the coning detector latches off
    inline constexpr uint64_t kConingLateHoldTicks = clock::kTicksPerSecond / 10;

    // TODO: Replace with a real cone metric - rate magnitude alone is a placeholder and fires during commanded roll
    /// Body-rate magnitude treated as coning
    inline constexpr float kConingRateRps = 1.0f;

} // namespace fsm::flight
