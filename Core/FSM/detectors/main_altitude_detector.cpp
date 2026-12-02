/**
 * @file main_altitude_detector.cpp
 * @brief Detect descent below main altitude
 */
#include "main_altitude_detector.h"

fsm::detectors::MainAltitude::MainAltitude()
    : StepDetector(flight::kMainHoldTicks) {
}

bool fsm::detectors::MainAltitude::condition(const estimation::Step& step) {
    return step.altitude_m < flight::kMainAltitudeM;
}
