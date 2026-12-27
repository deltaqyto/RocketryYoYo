import { writable } from "svelte/store";

// Live link state, fed by GET /api/link/state and the /ws "link" messages
export const link = writable({
  state: "disconnected",
  port: null,
  error: null,
  local: null,
  peer: null,
});

// Telemetry subscription state. Samples are held outside the stores, so subscribers never update per sample
export const stream = writable({
  sources: [],
  since: 0, // when `sources` was last set, ms epoch
  lastSources: [], // offered as a re-subscribe once `sources` empties
  subscribing: false,
  error: "",
  catalogue: null,
  stopped: "", // why the backend stopped the stream
  stats: {
    frames: 0,
    samplesPerSecond: 0,
    dropped: 0,
    overwritten: 0,
    lastFrameAt: 0,
    bootUs: null,
    bootEpochMs: null,
    calibrated: {},
  },
});

// Record types ticked in the subscribe panel
export const selection = writable([10, 5, 8]);

// The log download job, fed by GET /api/log/download and the /ws "bulk_progress" messages
export const download = writable({ state: "idle", received: 0, total: null, bytes_per_second: 0, error: null, file_id: null });

// Latest calibration runner snapshot
export const calibProgress = writable(null);

// Ring buffer of board events (faults, FSM transitions, pyro, completions)
export const events = writable([]);

// Counts every push, so it keeps advancing once the ring is full
let lastSeq = 0;

export function latestSeq() {
  return lastSeq;
}

export function pushEvent(message) {
  events.update((list) => {
    lastSeq += 1;
    const next = [{ ...message, seq: lastSeq, at: new Date().toLocaleTimeString() }, ...list];
    return next.slice(0, 100);
  });
}
