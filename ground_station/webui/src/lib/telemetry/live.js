import { api } from "../api.js";
import { link, stream } from "../stores.js";
import { Recording } from "./recording.js";
import { CORRECTABLE_TYPES } from "./sources.js";

// Pending records that force a drain, as animation frames stop in a hidden browser tab
const MAX_PENDING = 5000;
const STATS_PERIOD_MS = 1000;

/// Everything received live
export const recording = new Recording();

const listeners = new Set();
let pending = [];
let scheduled = false;

let catalogue = null;
let lastSeq = null;
let lastBootUs = null;

let frames = 0;
let dropped = 0;
let samples = 0;
let lastFrameAt = 0;
let bootEpochMs = null;
let calibrated = {};
let samplesPerSecond = 0;
let statsAt = Date.now();

function patch(changes) {
  stream.update((s) => ({ ...s, ...changes }));
}

/// Call fn after records enter or leave `recording`. Returns the remover
export function onRecords(fn) {
  listeners.add(fn);
  return () => listeners.delete(fn);
}

function notify() {
  for (const fn of listeners) fn();
}

function drain() {
  if (pending.length === 0) return;
  const batch = pending;
  pending = [];
  for (const record of batch) recording.add(record);
  notify();
}

function scheduleDrain() {
  if (scheduled) return;
  scheduled = true;
  requestAnimationFrame(() => {
    scheduled = false;
    drain();
  });
}

export function clearRecording() {
  pending = [];
  recording.clear();
  notify();
}

function noteCalibration(message) {
  // A backend that does not say which types are uncorrected gets no badges
  if (!message.uncalibrated) return;
  for (const { type } of message.records) {
    if (CORRECTABLE_TYPES.includes(type)) calibrated[type] = !message.uncalibrated.includes(type);
  }
}

// The backend sends null for NaN, which arithmetic would turn into zero
function restoreNaN(value) {
  if (value === null) return NaN;
  return Array.isArray(value) ? value.map(restoreNaN) : value;
}

/// Take one WS `telemetry` message
export function ingest(message) {
  frames += 1;
  lastFrameAt = Date.now();
  if (lastSeq !== null && message.seq > lastSeq + 1) {
    dropped += message.seq - lastSeq - 1;
  }
  lastSeq = message.seq;

  if (message.catalogue_hash !== catalogue) {
    catalogue = message.catalogue_hash;
    patch({ catalogue });
  }
  for (const record of message.records) {
    for (const key in record) record[key] = restoreNaN(record[key]);
  }

  // Board uptime going backwards is a reboot, and its timestamps start again
  if (lastBootUs !== null && message.boot_us < lastBootUs) {
    clearRecording();
    bootEpochMs = null;
  }
  lastBootUs = message.boot_us;
  // Held steady against arrival jitter, so wall clock labels do not flicker
  const epoch = lastFrameAt - message.boot_us / 1000;
  if (bootEpochMs === null || Math.abs(epoch - bootEpochMs) > 1000) {
    bootEpochMs = epoch;
  }

  noteCalibration(message);
  samples += message.records.length;
  for (const record of message.records) pending.push(record);
  if (pending.length >= MAX_PENDING) {
    drain();
  } else {
    scheduleDrain();
  }

  // Derived entries are already averages, so they feed the rings directly
  if (message.derived) {
    for (const entry of message.derived) recording.addDerived(entry);
  }
}

function flushStats() {
  const now = Date.now();
  samplesPerSecond = Math.round((samples * 1000) / Math.max(1, now - statsAt));
  samples = 0;
  statsAt = now;
  patch({
    stats: {
      frames,
      samplesPerSecond,
      dropped,
      overwritten: recording.overwritten,
      lastFrameAt,
      bootUs: lastBootUs,
      bootEpochMs,
      calibrated: { ...calibrated },
    },
  });
}

function resetCounters() {
  frames = 0;
  dropped = 0;
  samples = 0;
  lastFrameAt = 0;
  lastSeq = null;
  calibrated = {};
}

function followLink(state) {
  if (state.state !== "connected") {
    lastSeq = null;
    catalogue = null;
    patch({ catalogue: null, error: "" });
  }
  const sources = (state.stream && state.stream.sources) || [];
  const stopped = (state.stream && state.stream.error) || "";
  stream.update((s) => ({
    ...s,
    sources,
    stopped,
    since: sources.join() === s.sources.join() ? s.since : Date.now(),
    lastSources: sources.length ? sources : s.lastSources,
  }));
}

/// Follow the link store and publish stats. Returns the stopper
export function startTelemetry() {
  const unsubscribe = link.subscribe(followLink);
  const timer = setInterval(flushStats, STATS_PERIOD_MS);
  return () => {
    unsubscribe();
    clearInterval(timer);
  };
}

/// Replace the board's subscription. An empty list stops the stream
export async function subscribe(sources) {
  patch({ subscribing: true, error: "" });
  if (sources.length) resetCounters();
  try {
    const reply = await api.streamSubscribe(sources);
    link.update((l) => ({ ...l, stream: { sources: reply.sources } }));
    // An explicit stop leaves nothing to offer as a re-subscribe
    patch(reply.sources.length ? { since: Date.now() } : { lastSources: [] });
  } catch (e) {
    patch({ error: e.message });
  } finally {
    patch({ subscribing: false });
  }
}
