/**
 * @file flight.h
 * @brief Timings, events and gate helpers for all flight states
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "estimator.h"
#include "fsm.h"
#include "sensor_calibration.h"

namespace fsm::flight {

    // TODO: Tune figures
    inline constexpr uint64_t kDeviceFaultHoldTicks = 1ull * clock::kTicksPerSecond;
    inline constexpr uint64_t kPadWindowTicks = 2ull * clock::kTicksPerSecond;

    // TODO: Fill out from the openrocket
    inline constexpr uint64_t kMaxBurnTicks = 5ull * clock::kTicksPerSecond;
    inline constexpr uint64_t kLatestApogeeTicks = 35ull * clock::kTicksPerSecond;

    /// Vehicle time for each major flight event. 0 default
    struct Timeline {
        uint64_t launch_ticks; ///< Start of the held launch window
        uint64_t burnout_ticks;
        uint64_t apogee_ticks;
        uint64_t main_ticks;
        uint64_t landed_ticks;
    };

    Timeline& timeline();

    /// Start a new estimator solution from run and mark the vehicle stationary, publishing run if the solution starts. Call only while the vehicle is still
    void resetPad(const calibration::Run& run);

    /// T0 + kLatestApogeeTicks has passed
    bool apogeeOverdue(const clock::Tick& tick);

    /// True if every device needed to fly started without a fault
    bool requiredStarted();

    /// Check every driver needed to fly reports kOk
    bool requiredOk();

    /// Pass if condition remains true for specified duration
    class Hold {
    public:
        explicit Hold(uint64_t duration_ticks);

        /// Mark condition at time_ticks. Returns held()
        bool update(bool condition, uint64_t time_ticks);

        void reset();

        bool held() const;

        /// Time since the condition activated
        uint64_t since() const;

    private:
        uint64_t duration_ticks_;
        uint64_t since_ticks_ = 0;
        uint64_t latest_ticks_ = 0;
        bool active_ = false;
    };

    /// Walk estimator steps in order
    class StepReader {
    public:
        /// Skip to the newest step
        void skip();

        /// Get oldest unread step. False if none exist
        bool next(estimation::Step& out);

    private:
        uint32_t last_id_ = 0;
    };

} // namespace fsm::flight
