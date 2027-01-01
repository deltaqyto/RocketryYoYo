/**
 * @file coning_detector.h
 * @brief Coning science package
 */
#pragma once

#include "estimator.h"
#include "flight.h"

namespace science::coning {

    /// Boundary between a cone metric and the runtime logic that uses it
    class Detector {
    public:
        virtual bool isConing(const estimation::Step& step) const = 0;

    protected:
        // Non-virtual to keep operator delete out of the link
        ~Detector() = default;
    };

    /// Placeholder cone metric - body-rate magnitude only
    class RateStub : public Detector {
    public:
        bool isConing(const estimation::Step& step) const override;
    };

    /// Runtime logic for coning detection - gates a detector's answer and holds it before reporting detection
    class Coning {
    public:
        void update(const estimation::Step& step);

        bool detected() const;

        /// Forget the current hold. Does not clear the latch
        void reset();

        /// Latch the detector off for good. detected() reads false afterwards
        void shutdown();

    private:
        fsm::flight::Hold hold_{fsm::flight::kConingHoldTicks};

        RateStub stub_;
        Detector& detector_ = stub_;

        /// Once set, detection never reports again, and reset() does not clear it
        bool latched_ = false;

        /// The low vertical speed cutoff must persist for a window before latching
        fsm::flight::Hold late_hold_{fsm::flight::kConingLateHoldTicks};
    };

} // namespace science::coning
