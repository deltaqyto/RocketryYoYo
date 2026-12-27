/**
 * @file series.js
 * @brief Ring buffer of timestamped samples
 */

/// Samples held per ring unless told otherwise
export const DEFAULT_CAPACITY = 1 << 17;

/// Ring of timestamped rows in typed arrays. Times are in us and must not decrease
export class RingSeries {
  constructor(names, capacity = DEFAULT_CAPACITY) {
    this.names = names;
    this.capacity = capacity;
    this.times = new Float64Array(capacity);
    this.columns = names.map(() => new Float32Array(capacity));
    this.start = 0;
    this.length = 0;
    this.overwritten = 0;
  }

  /// Append a row, overwriting the oldest when full. False for a row older than the newest one
  push(timeUs, row) {
    if (this.length > 0 && timeUs < this.time(this.length - 1)) {
      return false;
    }
    const slot = (this.start + this.length) % this.capacity;
    this.times[slot] = timeUs;
    for (let c = 0; c < this.columns.length; c++) {
      this.columns[c][slot] = row[c];
    }
    if (this.length < this.capacity) {
      this.length += 1;
    } else {
      this.start = (this.start + 1) % this.capacity;
      this.overwritten += 1;
    }
    return true;
  }

  time(i) {
    return this.times[(this.start + i) % this.capacity];
  }

  value(column, i) {
    return this.columns[column][(this.start + i) % this.capacity];
  }

  column(name) {
    return this.names.indexOf(name);
  }

  /// Index of the first row at or after timeUs, or length if there is none
  lowerBound(timeUs) {
    let lo = 0;
    let hi = this.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.time(mid) < timeUs) {
        lo = mid + 1;
      } else {
        hi = mid;
      }
    }
    return lo;
  }

  /// Time step above which rows in [from, to) are separated by a gap
  gapThresholdUs(from, to) {
    const steps = [];
    // A spread of neighbouring pairs estimates the median without sorting every step
    const stride = Math.max(1, Math.floor((to - from) / 64));
    for (let i = from + 1; i < to; i += stride) {
      steps.push(this.time(i) - this.time(i - 1));
    }
    steps.sort((a, b) => a - b);
    const median = steps.length ? steps[steps.length >> 1] : 0;
    return Math.max(10 * median, 1e6);
  }

  clone() {
    const copy = new RingSeries(this.names, this.capacity);
    copy.times.set(this.times);
    this.columns.forEach((column, c) => copy.columns[c].set(column));
    copy.start = this.start;
    copy.length = this.length;
    copy.overwritten = this.overwritten;
    return copy;
  }
}
