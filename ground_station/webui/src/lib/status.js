// Shared status poller feeding the vehicle store while the link is connected

import { api } from "./api.js";
import { link, vehicle } from "./stores.js";

const POLL_INTERVAL_MS = 2000;

// Snapshot of the store's initial values, so a disconnect can restore the shape without duplicating it
let initial = null;
const readInitial = vehicle.subscribe((value) => (initial = value));
readInitial();

let stop = null;

export function startStatusPolling() {
  if (stop) {
    return stop;
  }
  let timer = null;
  let inFlight = false;

  async function pollFlight() {
    const [status, fsm] = await Promise.all([api.status(), api.fsmState()]);
    vehicle.update((v) => ({
      ...v,
      fsm: { state_id: fsm.state_id, name: fsm.name },
      faults: status.faults !== undefined ? status.faults : 0,
      faultNames: status.fault_names || [],
      subsystems: status.subsystems || {},
      payloadB64: status.payload_b64 || "",
      error: "",
    }));
  }

  // A missing ground board answers with an error, which only hides the radio block
  async function pollGround() {
    let ground = null;
    try {
      ground = await api.groundStatus();
    } catch {
      /* no ground board on this link */
    }
    if (!ground) {
      vehicle.update((v) => ({ ...v, paired: null, radio: null }));
      return;
    }
    vehicle.update((v) => ({
      ...v,
      paired: ground.paired,
      radio: ground.radio,
      streamed: ground.streamed || 0,
      delivered: ground.delivered || 0,
      failed: ground.failed || 0,
      received: ground.received || 0,
      lost: ground.lost || 0,
      retransmits: ground.retransmits || 0,
    }));
  }

  async function poll() {
    if (inFlight) {
      return;
    }
    inFlight = true;
    try {
      await pollFlight();
    } catch (e) {
      vehicle.update((v) => ({ ...v, error: e.message }));
    }
    await pollGround();
    inFlight = false;
  }

  const unsubscribeLink = link.subscribe(({ state }) => {
    if (state === "connected") {
      poll();
      if (timer === null) {
        timer = setInterval(poll, POLL_INTERVAL_MS);
      }
    } else {
      clearInterval(timer);
      timer = null;
      vehicle.set(structuredClone(initial));
    }
  });

  stop = () => {
    unsubscribeLink();
    if (timer !== null) {
      clearInterval(timer);
      timer = null;
    }
    stop = null;
    vehicle.set(structuredClone(initial));
  };
  return stop;
}