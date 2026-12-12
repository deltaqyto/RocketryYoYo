/**
 * @file procedure_tools.h
 * @brief Helpers for the calibration procedures
 */
#pragma once

#include <math.h>
#include <stdint.h>

#include "math_utils.h"

namespace calibration::procedures {

    /// Running minimum and maximum of a vector
    struct Span {
        Vec3 low = {};
        Vec3 high = {};
        bool any = false;

        void reset() {
            any = false;
        }

        void add(Vec3 value) {
            if (!any) {
                low = value;
                high = value;
                any = true;
                return;
            }

            low = {fminf(low.x, value.x), fminf(low.y, value.y), fminf(low.z, value.z)};
            high = {fmaxf(high.x, value.x), fmaxf(high.y, value.y), fmaxf(high.z, value.z)};
        }

        float widest() const {
            return fmaxf(fmaxf(high.x - low.x, high.y - low.y), high.z - low.z);
        }

        Vec3 middle() const {
            return (low + high) * 0.5f;
        }
    };

    /// Axis 0, 1 or 2 of a vector
    inline float component(Vec3 value, uint8_t axis) {
        return axis == 0 ? value.x : (axis == 1 ? value.y : value.z);
    }

} // namespace calibration::procedures
