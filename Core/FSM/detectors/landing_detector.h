/**
 * @file landing_detector.h
 * @brief Detect landing on ground
 */
#pragma once

#include "step_detector.h"

namespace fsm::detectors {

    class Landing : public StepDetector {
    public:
        Landing();

    protected:
        bool condition(const estimation::Step& step) override;
    };

} // namespace fsm::detectors
