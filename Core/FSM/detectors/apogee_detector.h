/**
 * @file apogee_detector.h
 * @brief Detect apogee
 */
#pragma once

#include "step_detector.h"

namespace fsm::detectors {

    class Apogee : public StepDetector {
    public:
        Apogee();

        void reset() override;

    protected:
        /// True if apogee has been found since last reset. Will update max altitude
        bool condition(const estimation::Step& step) override;

    private:
        float max_altitude_m_ = 0.0f;
    };

} // namespace fsm::detectors
