/**
 * @file drogue_descent.h
 * @brief Descent under drogue
 */
#pragma once

#include "detectors/landing_detector.h"
#include "detectors/main_altitude_detector.h"
#include "flight.h"
#include "state_base.h"

namespace fsm::states {

    class DrogueDescent : public StateBase {
    public:
        /// Exit::code
        enum ExitCode : uint8_t {
            kBelowMain,
            kSettled,
        };

        void entry(const clock::Tick& tick) override;

        void loop(const clock::Tick& tick) override;

        std::optional<Exit> next(const clock::Tick& tick) override;

    private:
        flight::StepReader steps_;
        flight::Hold below_cutoff_{flight::kSnapshotHoldTicks};
        detectors::MainAltitude main_;
        detectors::Landing landed_;
    };

} // namespace fsm::states
