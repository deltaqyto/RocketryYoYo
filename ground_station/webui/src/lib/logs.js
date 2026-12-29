/**
 * @file logs.js
 * @brief Decoded log runs as plot series
 */
import { PLOTS } from "./telemetry/plots.js";
import { RingSeries } from "./telemetry/series.js";

// Where each plot channel comes from: record type -> [table, {channel: [column, scale]}]
const COLUMNS = {
  4: ["mag", { mx: ["field_x_ut"], my: ["field_y_ut"], mz: ["field_z_ut"] }],
  5: ["baro", { pressure: ["pressure_pa", 0.01], temperature: ["temperature_c"] }],
  6: ["gps", { height: ["height_m"], climb: ["velocity_down_mps", -1], satellites: ["satellites"] }],
  7: ["pps", { accuracy: ["accuracy_ns"] }],
  8: ["battery", { voltage: ["voltage_v"], average: ["average_voltage_v"] }],
  9: ["servo", { current: ["current_a"], feedback: ["feedback"], fin: ["fin_deg"] }],
  10: [
    "imu",
    {
      ax: ["accel_x_mps2"],
      ay: ["accel_y_mps2"],
      az: ["accel_z_mps2"],
      gx: ["gyro_x_rps"],
      gy: ["gyro_y_rps"],
      gz: ["gyro_z_rps"],
      temperature: ["temp_c"],
    },
  ],
  15: ["time_fit", { rate: ["rate_ppm"], residual: ["residual_ns"] }],
};

/// [{plot, series}] for the plots the run has samples for. With `corrected`, calibrated columns are used where they exist
export function buildPlots(tables, corrected) {
  const out = [];
  for (const plot of PLOTS) {
    const [name, channels] = COLUMNS[plot.type];
    const table = tables[name];
    if (!table || !table.time_s.length) continue;
    const sources = plot.channels.map((channel) => {
      const [column, scale = 1] = channels[channel.column];
      const calibrated = table.columns[`${column}_cal`];
      // A column of nulls means the run holds no usable calibration for it
      const useCalibrated = corrected && calibrated !== undefined && calibrated[0] !== null;
      return { values: useCalibrated ? calibrated : table.columns[column], scale, calibrated: useCalibrated };
    });
    const series = new RingSeries(
      plot.channels.map((channel) => channel.column),
      table.time_s.length,
    );
    table.time_s.forEach((time, i) => {
      series.push(
        time * 1e6,
        sources.map(({ values, scale }) => (values[i] === null ? NaN : values[i] * scale)),
      );
    });
    out.push({ plot, series, calibrated: sources.some((source) => source.calibrated) });
  }
  return out;
}
