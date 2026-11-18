/**
 * @file step_detector.h
 * @brief Interface for estimator based detectors
 */
#pragma once

#include <stdint.h>

#include "estimator.h"
#include "flight.h"

namespace fsm::detectors {

    /// Detect a held condition using the estimator
    class StepDetector {
    public:
        explicit StepDetector(uint64_t hold_ticks);

        /// Forget all current conditions
        virtual void reset();

        void update(const estimation::Step& step);

        bool detected() const;

        /// Get detection timestamp. Undefined until detected()
        uint64_t since() const;

    protected:
        // Non-virtual to keep operator delete out of the link
        ~StepDetector() = default;

        virtual bool condition(const estimation::Step& step) = 0;

    private:
        flight::Hold hold_;
    };

} // namespace fsm::detectors
