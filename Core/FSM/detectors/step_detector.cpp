/**
 * @file step_detector.cpp
 * @brief Interface for estimator based detectors
 */
#include "step_detector.h"

fsm::detectors::StepDetector::StepDetector(uint64_t hold_ticks)
    : hold_(hold_ticks) {
}

void fsm::detectors::StepDetector::reset() {
    hold_.reset();
}

void fsm::detectors::StepDetector::update(const estimation::Step& step) {
    hold_.update(condition(step), step.time);
}

bool fsm::detectors::StepDetector::detected() const {
    return hold_.held();
}

uint64_t fsm::detectors::StepDetector::since() const {
    return hold_.since();
}
