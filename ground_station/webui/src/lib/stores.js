import { writable } from "svelte/store";
import { PLOTS, avgId } from "./telemetry/plots.js";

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

// The log download job, fed by GET /api/log/download and the /ws "bulk_progress" messages
export const download = writable({ state: "idle", received: 0, total: null, bytes_per_second: 0, error: null, file_id: null });

// Latest calibration runner snapshot
export const calibProgress = writable(null);

// Ring buffer of board events (faults, FSM transitions, pyro, completions)
export const events = writable([]);

// Latest vehicle status
export const vehicle = writable({
  fsm: null, // {state_id, name} of the current FSM state
  faults: 0, // u32 fault mask
  faultNames: [], // fault mask decoded to names
  subsystems: {}, // subsystem name to DeviceStatus name
  payloadB64: "", // raw status payload, kept for the detail dump
  paired: null, // radio pairing flag
  radio: null,
  streamed: 0,
  delivered: 0,
  failed: 0,
  received: 0,
  lost: 0,
  retransmits: 0,
  error: "", // message of the last failed poll, empty after a clean one
});

// Counts every push, so it keeps advancing once the ring is full
let lastSeq = 0;

export function latestSeq() {
  return lastSeq;
}

// Slow commands answer accepted and finish later as a deferred.complete event (code 5) carrying the completed_command name.
// Pass the latestSeq() taken before the request, since the completion can beat the HTTP response back.
export function findCompletion(list, seqFrom, command) {
  return list.find((e) => e.seq > seqFrom && e.kind === "event" && e.code === 5 && e.completed_command === command);
}

export function pushEvent(message) {
  events.update((list) => {
    lastSeq += 1;
    const next = [{ ...message, seq: lastSeq, at: new Date().toLocaleTimeString() }, ...list];
    return next.slice(0, 100);
  });
}

// Moving average windows offered for derived overlays, in seconds
export const DERIVED_WINDOWS = [1, 5, 15];

// Plots ticked in the telemetry page's plots popover
const PLOT_SELECTION_DEFAULT = ["accel", "gyro", "imu_temp", "pressure", "baro_temp", "battery"];
const PLOT_SELECTION_KEY = "yoyo.plotSelection";

/// The stored value if it is an array of known raw or avg plot ids, else null
function validPlotSelection(value) {
  if (!Array.isArray(value)) return null;
  const known = new Set();
  for (const plot of PLOTS) {
    known.add(plot.id);
    for (const w of DERIVED_WINDOWS) {
      known.add(avgId(plot.id, w));
    }
  }
  return value.every((id) => typeof id === "string" && known.has(id)) ? [...value] : null;
}

function loadPlotSelection() {
  try {
    const stored = validPlotSelection(JSON.parse(localStorage.getItem(PLOT_SELECTION_KEY)));
    if (stored) return stored;
  } catch (e) { /* empty */ }
  return [...PLOT_SELECTION_DEFAULT];
}

export const plotSelection = writable(loadPlotSelection());

plotSelection.subscribe((ids) => {
  try {
    localStorage.setItem(PLOT_SELECTION_KEY, JSON.stringify(ids));
  } catch (e) { /* empty */ }
});
