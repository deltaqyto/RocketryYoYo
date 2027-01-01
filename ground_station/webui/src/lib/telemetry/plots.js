// Channel colours
const X = "--bad";
const Y = "--ok";
const Z = "--accent";

function axes(x, y, z, avgs) {
  return [
    { column: x, label: "x", color: X, avg: avgs[0] },
    { column: y, label: "y", color: Y, avg: avgs[1] },
    { column: z, label: "z", color: Z, avg: avgs[2] },
  ];
}

function single(column, label, avg) {
  return [{ column, label, color: Z, avg }];
}

/// One entry per stacked plot. Channels of a plot share a unit and a record type
export const PLOTS = [
  { id: "accel", type: 10, title: "Acceleration", unit: "m/s^2", channels: axes("ax", "ay", "az", [{ field: "accel_x_mps2" }, { field: "accel_y_mps2" }, { field: "accel_z_mps2" }]) },
  { id: "gyro", type: 10, title: "Angular rate", unit: "rad/s", channels: axes("gx", "gy", "gz", [{ field: "gyro_x_rps" }, { field: "gyro_y_rps" }, { field: "gyro_z_rps" }]) },
  { id: "imu_temp", type: 10, title: "IMU temperature", unit: "degC", channels: single("temperature", "T", { field: "temp_c" }) },
  { id: "field", type: 4, title: "Magnetic field", unit: "uT", channels: axes("mx", "my", "mz", [{ field: "field_x_ut" }, { field: "field_y_ut" }, { field: "field_z_ut" }]) },
  { id: "pressure", type: 5, title: "Pressure", unit: "hPa", channels: single("pressure", "P", { field: "pressure_pa", scale: 0.01 }) },  // The plot is in hPa
  { id: "baro_temp", type: 5, title: "Barometer temperature", unit: "degC", channels: single("temperature", "T", { field: "temperature_c" }) },
  { id: "height", type: 6, title: "GPS altitude", unit: "m", channels: single("height", "MSL", { field: "height_m" }) },
  { id: "climb", type: 6, title: "GPS vertical speed", unit: "m/s, up positive", channels: single("climb", "v", { field: "velocity_down_mps", scale: -1 }) },  // The plot is up positive while the average field is down positive
  { id: "satellites", type: 6, title: "GPS satellites", unit: "count", channels: single("satellites", "n", { field: "satellites" }) },
  { id: "pps", type: 7, title: "PPS accuracy", unit: "ns", channels: single("accuracy", "acc", { field: "accuracy_ns" }) },
  { id: "battery", type: 8, title: "Battery voltage", unit: "V", channels:
    [{ column: "voltage", label: "sample", color: Z, avg: { field: "voltage_v" } },
     { column: "average", label: "average", color: Y, avg: { field: "average_voltage_v" } },],},
  { id: "current", type: 9, title: "Servo current", unit: "A", channels: single("current", "I", { field: "current_a" }) },
  { id: "feedback", type: 9, title: "Servo feedback", unit: "fraction of full scale", channels: single("feedback", "fb", { field: "feedback" }) },
  { id: "fin_angle", type: 9, title: "Fin angle", unit: "deg", channels: single("fin", "angle", { field: "fin_deg" }) },
  { id: "fin_command_angle", type: 16, title: "Fin command angle", unit: "deg", channels: single("angle", "cmd", { field: "angle_deg" }) },
  { id: "fit_rate", type: 15, title: "Time fit rate", unit: "ppm", channels: single("rate", "rate", { field: "rate_ppm" }) },
  { id: "fit_residual", type: 15, title: "Time fit residual", unit: "ns RMS", channels: single("residual", "res", { field: "residual_ns" }) },
];

/// Selection entry for the moving average overlay of `plotId` over a `windowS` second window
export function avgId(plotId, windowS) {
  return `${plotId}:avg${windowS}`;
}

/// Window in seconds of a selection entry ending ":avg<N>", where N is a positive integer, else null
export function avgWindowOf(id) {
  const match = /:avg([1-9][0-9]*)$/.exec(id);
  return match ? Number(match[1]) : null;
}

/// Raw plot id behind a selection entry, with its ":avgN" suffix stripped
export function baseId(id) {
  return id.replace(/:avg[1-9][0-9]*$/, "");
}

/// Deduplicated record types a selection needs on the wire. Unknown ids are skipped
export function typesFor(ids) {
  const types = [];
  for (const id of ids) {
    const plot = PLOTS.find((p) => p.id === baseId(id));
    if (plot && !types.includes(plot.type)) types.push(plot.type);
  }
  return types;
}
