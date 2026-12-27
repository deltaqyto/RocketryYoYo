// Client for the local backend contract

async function request(method, path, body) {
  const init = { method, headers: {} };
  if (body !== undefined) {
    init.headers["Content-Type"] = "application/json";
    init.body = JSON.stringify(body);
  }
  const res = await fetch(path, init);
  let data = null;
  try {
    data = await res.json();
  } catch {
    /* no body */
  }
  if (!res.ok) {
    throw apiError(res.status, data && data.detail);
  }
  return data;
}

// Backend errors arrive as {detail: string}, {detail: {refusal, name, ...}} or,
// for a request that failed validation, {detail: [{loc, msg}, ...]}
function apiError(status, detail) {
  let message;
  if (typeof detail === "string") {
    message = detail;
  } else if (Array.isArray(detail)) {
    message = detail.map((d) => `${(d.loc || []).slice(-1)[0]}: ${d.msg}`).join(", ");
  } else if (detail && typeof detail === "object") {
    message = `${detail.name || "refused"} (code ${detail.refusal})${detail.detail ? ` on ${detail.detail}` : ""}`;
  } else {
    message = `HTTP ${status}`;
  }
  const err = new Error(message);
  err.status = status;
  return err;
}

export const api = {
  // link
  linkState: () => request("GET", "/api/link/state"),
  connect: (port) => request("POST", "/api/link/connect", { port: port || null }),
  disconnect: () => request("POST", "/api/link/disconnect"),

  // boards and flashing
  boards: () => request("GET", "/api/boards"),
  flashJob: () => request("GET", "/api/flash/job"),
  flashStart: (body) => request("POST", "/api/flash/start", body),

  // catalog
  commands: () => request("GET", "/api/commands"),

  // status / fsm / diag
  status: () => request("GET", "/api/status"),
  fsmState: () => request("GET", "/api/fsm/state"),
  fsmJump: (target) => request("POST", "/api/fsm/jump", { target }),
  diagEnter: () => request("POST", "/api/diag/enter"),

  // calibration
  calibProcedures: () => request("GET", "/api/calib/procedures"),
  calibProgress: () => request("GET", "/api/calib/progress"),
  calibStart: (procedure) => request("POST", "/api/calib/start", { procedure }),
  calibFinish: () => request("POST", "/api/calib/finish"),
  calibAbort: () => request("POST", "/api/calib/abort"),
  calibUnity: (record) => request("POST", "/api/calib/unity", { record }),
  calibForget: (record) => request("POST", "/api/calib/forget", { record }),

  calibInput: (celsius) => request("POST", "/api/calib/input", { celsius }),

  // telemetry
  streamSubscribe: (sources) => request("POST", "/api/stream/subscribe", { sources }),

  // ground board
  groundStatus: () => request("GET", "/api/ground/status"),

  // config
  configGet: (id) => request("GET", `/api/config/records/${id}`),
  configSet: (id, version, source, bytesB64) =>
    request("PUT", `/api/config/records/${id}`, {
      version,
      source,
      bytes_b64: bytesB64,
    }),

  // log
  downloadState: () => request("GET", "/api/log/download"),
  downloadStart: () => request("POST", "/api/log/download"),
  downloadCancel: () => request("DELETE", "/api/log/download"),
  logFiles: () => request("GET", "/api/log/files"),
  logSummary: (file) => request("GET", `/api/log/files/${file}/summary`),
  logRun: (file, run) => request("GET", `/api/log/files/${file}/runs/${run}`),
  logUpload: async (blob) => {
    const res = await fetch("/api/log/files", { method: "POST", body: blob });
    const data = await res.json().catch(() => null);
    if (!res.ok) {
      throw apiError(res.status, data && data.detail);
    }
    return data;
  },
  logWipe: (token) => request("POST", "/api/log/wipe", { token }),

  // pyro
  pyroTestMode: (enter) => request("POST", "/api/pyro/test-mode", { enter }),
  pyroFire: (charge, token) => request("POST", "/api/pyro/fire", { charge, token }),
  pyroReset: () => request("POST", "/api/pyro/reset"),
};

// WebSocket to the backend event stream. Reconnects every 2 s while closed.
export function openEventSocket(onMessage) {
  let ws = null;
  let closedByUser = false;
  let retry = null;

  function connect() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    ws = new WebSocket(`${proto}://${location.host}/ws`);
    ws.onmessage = (ev) => {
      try {
        onMessage(JSON.parse(ev.data));
      } catch {
        /* ignore malformed */
      }
    };
    ws.onclose = () => {
      ws = null;
      if (!closedByUser) {
        retry = setTimeout(connect, 2000);
      }
    };
    ws.onerror = () => ws && ws.close();
  }

  connect();
  return {
    close() {
      closedByUser = true;
      clearTimeout(retry);
      if (ws) ws.close();
    },
  };
}

// hex helpers for the config editor
export function hexToBase64(hex) {
  const clean = hex.replace(/\s/g, "");
  if (/[^0-9a-fA-F]/.test(clean)) {
    throw new Error("Payload may only contain hex digits and spaces");
  }
  if (clean.length % 2 !== 0) {
    throw new Error("Payload has an odd number of hex digits");
  }
  const bytes = new Uint8Array(clean.length / 2);
  for (let i = 0; i < bytes.length; i++) {
    bytes[i] = parseInt(clean.substr(i * 2, 2), 16);
  }
  let bin = "";
  bytes.forEach((b) => (bin += String.fromCharCode(b)));
  return btoa(bin);
}

export function base64ToHex(b64) {
  const bin = atob(b64);
  let out = "";
  for (let i = 0; i < bin.length; i++) {
    out += bin.charCodeAt(i).toString(16).padStart(2, "0");
  }
  return out;
}
