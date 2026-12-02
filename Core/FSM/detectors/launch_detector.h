/**
 * @file launch_detector.h
 * @brief Detect launch
 */
#pragma once

#include <stdint.h>

#include <optional>

#include "barometer.h"
#include "feed.h"
#include "flight.h"
#include "imu.h"

namespace fsm::detectors {

    /// Launch thrust detected directly from sensors
    class Launch {
    public:
        Launch();

        void reset();

        void update();

        bool detected() const;

        /// Tick the thrust hold began. Undefined if not detected()
        uint64_t since() const;

    private:
        /// Block mean of rocket X specific force is well above g
        bool thrusting(float accel_x_mps2) const;

        /// Block mean pressure has dropped consistent with climb
        bool climbing(float pressure_pa) const;

        void updateThrust();

        void updateClimb();

        std::optional<Cursor<Imu::SampleFeed>> imu_;
        std::optional<Cursor<Barometer::SampleFeed>> barometer_;

        uint64_t accel_start_ticks_ = 0;
        float accel_x_sum_ = 0.0f;
        uint32_t accel_count_ = 0;

        uint64_t pressure_start_ticks_ = 0;
        double pressure_sum_ = 0.0;
        uint32_t pressure_count_ = 0;

        flight::Hold thrust_;

        // Set once thrust has been held. Cleared if no climb confirms it within the window
        bool latched_ = false;
        bool confirmed_ = false;
        uint64_t latched_since_ticks_ = 0;
        uint64_t latest_ticks_ = 0;
    };

} // namespace fsm::detectors
