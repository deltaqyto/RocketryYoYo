/**
 * @file sources.js
 * @brief What the board can stream
 */

/// Board clock ticks in a microsecond
export const TICKS_PER_US = 12;

/// Streamable record types
export const SOURCES = [
  { type: 10, name: "IMU" },
  { type: 4, name: "Magnetometer" },
  { type: 5, name: "Barometer" },
  { type: 6, name: "GPS" },
  { type: 7, name: "PPS" },
  { type: 8, name: "Battery" },
  { type: 9, name: "Servo" },
  { type: 15, name: "Time fit" },
];

/// Record types that per-board calibration applies to
export const CORRECTABLE_TYPES = [4, 8, 9, 10];
