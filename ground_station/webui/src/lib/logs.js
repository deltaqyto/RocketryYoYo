import { PLOTS } from "./telemetry/plots.js";
import { RingSeries } from "./telemetry/series.js";
import { SOURCES } from "./telemetry/sources.js";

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
  16: ["fin_command", { angle: ["angle_deg"] }],
};

// Backend-derived tables are keyed derived_<type>_<window>s
const DERIVED = /^derived_(\d+)_(\d+)s$/;

// Channel colours cycle through these, as CSS variable names
const PALETTE = ["--accent", "--ok", "--warn", "--bad"];

// Units of the decoded fields that make up derived tables
const FIELD_UNITS = [
  [/^accel_/, "m/s^2"],
  [/^gyro_/, "rad/s"],
  [/^temp_c$/, "degC"],
  [/^temperature_c$/, "degC"],
  [/^pressure_pa$/, "Pa"],
  [/^current_a$/, "A"],
  [/^feedback$/, "fraction of full scale"],
  [/^fin_deg$/, "deg"],
  [/^angle_deg$/, "deg"],
];

function sourceName(type) {
  const source = SOURCES.find((candidate) => candidate.type === type);
  return source ? source.name : `type ${type}`;
}

function fieldUnit(name) {
  const hit = FIELD_UNITS.find(([pattern]) => pattern.test(name));
  return hit ? hit[1] : "";
}

/// Unit label for a derived table, joining the units of its distinct fields
function derivedUnit(names) {
  const units = [];
  for (const name of names) {
    const unit = fieldUnit(name);
    if (unit && !units.includes(unit)) units.push(unit);
  }
  return units.join(" / ");
}

/// [{plot, series, calibrated, derived}] for the plots the run has samples for. With `corrected`, calibrated columns are used where they exist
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
  for (const [key, table] of Object.entries(tables)) {
    const match = DERIVED.exec(key);
    if (!match || !table.time_s.length) continue;
    const names = Object.keys(table.columns);
    if (!names.length) continue;
    const type = Number(match[1]);
    const window = Number(match[2]);
    const series = new RingSeries(names, table.time_s.length);
    table.time_s.forEach((time, i) => {
      series.push(
        time * 1e6,
        names.map((name) => (table.columns[name][i] === null ? NaN : table.columns[name][i])),
      );
    });
    out.push({
      plot: {
        id: key,
        title: `${sourceName(type)} derived averages (${window} s)`,
        unit: derivedUnit(names),
        channels: names.map((name, i) => ({ column: name, label: name, color: PALETTE[i % PALETTE.length] })),
      },
      series,
      derived: true,
    });
  }
  return out;
}
