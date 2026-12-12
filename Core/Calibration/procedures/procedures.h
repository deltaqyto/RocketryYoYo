/**
 * @file procedures.h
 * @brief Calibration procedures
 */
#pragma once

#include "procedure.h"

// Notes:
// Procedures must not indirectly read their own calibration data.
// Make sure to set prereqs and affected records
// Set appropriate limits to ensure sanity

namespace calibration::procedures {

    Procedure& poses();
    Procedure& soak();
    Procedure& spin();
    Procedure& tumble();
    Procedure& voltageSteps();
    Procedure& sweep();
    Procedure& roll();
    Procedure& shuntZero();
    Procedure& pad();

    /// Handler: use this pad temperature for every later pad run. False if implausible
    bool enterPadTemperature(float celsius);

    /// Handler: return to the barometer's pad temperature
    void clearPadTemperature();

} // namespace calibration::procedures
