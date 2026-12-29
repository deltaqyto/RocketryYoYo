/**
 * @file plots.js
 * @brief Plot definitions
 */

// Channel colours, as CSS variable names
const X = "--bad";
const Y = "--ok";
const Z = "--accent";

function axes(x, y, z) {
  return [
    { column: x, label: "x", color: X },
    { column: y, label: "y", color: Y },
    { column: z, label: "z", color: Z },
  ];
}

function single(column, label) {
  return [{ column, label, color: Z }];
}

/// One entry per stacked plot. Channels of a plot share a unit and a record type
export const PLOTS = [
  { id: "accel", type: 10, title: "Acceleration", unit: "m/s^2", channels: axes("ax", "ay", "az") },
  { id: "gyro", type: 10, title: "Angular rate", unit: "rad/s", channels: axes("gx", "gy", "gz") },
  { id: "imu_temp", type: 10, title: "IMU temperature", unit: "degC", channels: single("temperature", "T") },
  { id: "field", type: 4, title: "Magnetic field", unit: "uT", channels: axes("mx", "my", "mz") },
  { id: "pressure", type: 5, title: "Pressure", unit: "hPa", channels: single("pressure", "P") },
  { id: "baro_temp", type: 5, title: "Barometer temperature", unit: "degC", channels: single("temperature", "T") },
  { id: "height", type: 6, title: "GPS altitude", unit: "m", channels: single("height", "MSL") },
  { id: "climb", type: 6, title: "GPS vertical speed", unit: "m/s, up positive", channels: single("climb", "v") },
  { id: "satellites", type: 6, title: "GPS satellites", unit: "count", channels: single("satellites", "n") },
  { id: "pps", type: 7, title: "PPS accuracy", unit: "ns", channels: single("accuracy", "acc") },
  {
    id: "battery",
    type: 8,
    title: "Battery voltage",
    unit: "V",
    channels: [
      { column: "voltage", label: "sample", color: Z },
      { column: "average", label: "average", color: Y },
    ],
  },
  { id: "current", type: 9, title: "Servo current", unit: "A", channels: single("current", "I") },
  { id: "feedback", type: 9, title: "Servo feedback", unit: "fraction of full scale", channels: single("feedback", "fb") },
  { id: "fin_angle", type: 9, title: "Fin angle", unit: "deg", channels: single("fin", "angle") },
  { id: "fit_rate", type: 15, title: "Time fit rate", unit: "ppm", channels: single("rate", "rate") },
  { id: "fit_residual", type: 15, title: "Time fit residual", unit: "ns RMS", channels: single("residual", "res") },
];
