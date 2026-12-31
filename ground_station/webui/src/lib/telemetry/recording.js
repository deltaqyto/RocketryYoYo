import { DEFAULT_CAPACITY, RingSeries } from "./series.js";

// Columns buffered for each record type, read out of a decoded record
const FIELDS = {
  4: {
    mx: (r) => r.field_ut[0],
    my: (r) => r.field_ut[1],
    mz: (r) => r.field_ut[2],
  },
  5: {
    pressure: (r) => r.pressure_pa / 100,
    temperature: (r) => r.temperature_c,
  },
  6: {
    height: (r) => r.height_m,
    climb: (r) => -r.velocity_down_mps,
    satellites: (r) => r.satellites,
  },
  7: {
    accuracy: (r) => r.accuracy_ns,
  },
  8: {
    voltage: (r) => r.voltage_v,
    average: (r) => r.average_voltage_v,
  },
  9: {
    current: (r) => r.current_a,
    feedback: (r) => r.feedback,
    fin: (r) => r.fin_deg,
  },
  10: {
    ax: (r) => r.accel_mps2[0],
    ay: (r) => r.accel_mps2[1],
    az: (r) => r.accel_mps2[2],
    gx: (r) => r.gyro_rps[0],
    gy: (r) => r.gyro_rps[1],
    gz: (r) => r.gyro_rps[2],
    temperature: (r) => r.temp_c,
  },
  15: {
    rate: (r) => r.rate_ppm,
    residual: (r) => r.residual_ns,
  },
  16: {
    angle: (r) => r.angle_deg,
  },
};

/// Key under which a derived series lives in the series Map
export function derivedKey(type, windowS) {
  return `derived:${type}:${windowS}s`;
}

/// A RingSeries per record type, filled from decoded records
export class Recording {
  constructor(capacity = DEFAULT_CAPACITY) {
    this.capacity = capacity;
    this.clear();
  }

  clear() {
    this.series = new Map();
    this.latestUs = 0;
  }

  add(record) {
    const fields = FIELDS[record.type];
    if (!fields) return;
    let series = this.series.get(record.type);
    if (!series) {
      series = new RingSeries(Object.keys(fields), this.capacity);
      this.series.set(record.type, series);
    }
    const row = Object.values(fields).map((read) => read(record));
    if (series.push(record.t_us, row) && record.t_us > this.latestUs) {
      this.latestUs = record.t_us;
    }
  }

  /// Add one derived moving average entry, values keyed by SI field name and null for non-finite
  addDerived(entry) {
    const key = derivedKey(entry.source, entry.window_s);
    let series = this.series.get(key);
    if (!series) {
      series = new RingSeries(Object.keys(entry.values), this.capacity);
      this.series.set(key, series);
    }
    // Null values must stay NaN rather than become zero in the Float32Array
    const row = series.names.map((name) => entry.values[name] ?? NaN);
    if (series.push(entry.t_us, row) && entry.t_us > this.latestUs) {
      this.latestUs = entry.t_us;
    }
  }

  get(type) {
    return this.series.get(type) || null;
  }

  /// Ring for one derived stream, or null before its first entry
  getDerived(type, windowS) {
    return this.series.get(derivedKey(type, windowS)) || null;
  }

  /// Rows lost to full rings
  get overwritten() {
    let total = 0;
    for (const series of this.series.values()) total += series.overwritten;
    return total;
  }

  clone() {
    const copy = new Recording(this.capacity);
    for (const [type, series] of this.series) copy.series.set(type, series.clone());
    copy.latestUs = this.latestUs;
    return copy;
  }
}
