/**
 * @file burnout_detector.h
 * @brief Detect motor burnout
 */
#pragma once

#include "step_detector.h"

namespace fsm::detectors {

    class Burnout : public StepDetector {
    public:
        Burnout();

    protected:
        bool condition(const estimation::Step& step) override;
    };

} // namespace fsm::detectors
