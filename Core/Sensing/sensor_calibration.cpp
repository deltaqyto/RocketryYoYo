/**
 * @file sensor_calibration.cpp
 * @brief Measured sensor correction records and application functions
 */
#include "sensor_calibration.h"

namespace {

    using calibration::ServoMap;

    // half_width is signed
    constexpr float kRisingSide = -1.0f;
    constexpr float kFallingSide = 1.0f;
    constexpr float kMidline = 0.0f;

    /// Potentiometer fraction at a point
    float curveAt(const ServoMap& map, uint8_t point, float side) {
        return map.midline[point] + side * map.half_width[point];
    }

    /// First point of the span holding fraction, or of the end span if it falls outside the curve
    uint8_t spanOf(const ServoMap& map, float fraction, float side) {
        // The potentiometer can run either way against the angle
        const bool ascending = curveAt(map, ServoMap::kPoints - 1, side) >= curveAt(map, 0, side);

        uint8_t point = 0;

        while (point < ServoMap::kPoints - 2) {
            const float next = curveAt(map, point + 1, side);

            if (ascending ? fraction <= next : fraction >= next) {
                break;
            }

            point++;
        }

        return point;
    }

    /// Where fraction falls across the span from point, 0 to 1. 0 if the span has no width
    float positionIn(const ServoMap& map, uint8_t point, float fraction, float side) {
        const float from = curveAt(map, point, side);
        const float width = curveAt(map, point + 1, side) - from;

        if (width == 0.0f) {
            return 0.0f;
        }

        const float position = (fraction - from) / width;

        if (position < 0.0f) {
            return 0.0f;
        }

        return position > 1.0f ? 1.0f : position;
    }

} // namespace

Vec3 calibration::correct(const Axes& axes, Vec3 raw) {
    return axes.scale * (raw - axes.bias);
}

Vec3 calibration::driftAt(const Drift& drift, float temperature_c) {
    return drift.slope_per_c * (temperature_c - drift.reference_c);
}

float calibration::servoAngle(const ServoMap& map, float fraction, bool rising) {
    const float side = rising ? kRisingSide : kFallingSide;
    const uint8_t point = spanOf(map, fraction, side);
    const float position = positionIn(map, point, fraction, side);

    return map.angle_deg[point] + position * (map.angle_deg[point + 1] - map.angle_deg[point]);
}

float calibration::servoHysteresis(const ServoMap& map, float fraction) {
    const uint8_t point = spanOf(map, fraction, kMidline);
    const float width = map.midline[point + 1] - map.midline[point];

    if (width == 0.0f) {
        return 0.0f;
    }

    const float position = positionIn(map, point, fraction, kMidline);
    const float half_width = map.half_width[point] + position * (map.half_width[point + 1] - map.half_width[point]);
    const float degrees_per_fraction = (map.angle_deg[point + 1] - map.angle_deg[point]) / width;

    // Works because gap is stored as a fraction
    return fabsf(half_width * degrees_per_fraction);
}
