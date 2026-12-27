import { writable } from "svelte/store";

// Live link state, fed by GET /api/link/state and the /ws "link" messages
export const link = writable({
  state: "disconnected",
  port: null,
  error: null,
  local: null,
  peer: null,
});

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
