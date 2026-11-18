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

    class Launch {
    public:
        void reset();

        void update();

        /// Thrust and barometry indicate launch
        bool detected() const;

        /// Tick of launch detection. Undefined if not detected()
        uint64_t since() const;

    private:
        /// Is X axis force >> g?
        bool thrusting(const Imu::Reading& reading) const;

        /// Pressure has dropped consistent with climb
        bool climbing(const Barometer::Reading& reading) const;

        std::optional<Cursor<Imu::SampleFeed>> imu_;

        flight::Hold thrust_{clock::kTicksPerSecond / 10};
    };

} // namespace fsm::detectors
