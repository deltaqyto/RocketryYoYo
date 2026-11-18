/**
 * @file main_altitude_detector.h
 * @brief Detect descent below main altitude
 */
#pragma once

#include "step_detector.h"

namespace fsm::detectors {

    class MainAltitude : public StepDetector {
    public:
        MainAltitude();

    protected:
        bool condition(const estimation::Step& step) override;
    };

} // namespace fsm::detectors
