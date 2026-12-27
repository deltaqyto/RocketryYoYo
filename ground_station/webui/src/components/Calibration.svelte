<script>
  import { onMount, onDestroy } from "svelte";
  import { api } from "../lib/api.js";
  import { calibProgress, link, events, latestSeq } from "../lib/stores.js";

  // Procedure id -> name table. The backend only returns bare u8 ids; these ids follow the
  // firmware enum ProcedureId in Core/Calibration/procedure.h (declaration order 0..8).
  // Best-effort labels - if a code shows as "procedure N", extend this table rather
  // than guessing.
  const PROCEDURES = [
    { id: 0, name: "poses" },
    { id: 1, name: "soak" },
    { id: 2, name: "spin" },
    { id: 3, name: "tumble" },
    { id: 4, name: "voltage_steps" },
    { id: 5, name: "sweep" },
    { id: 6, name: "roll" },
    { id: 7, name: "shunt_zero" },
    { id: 8, name: "pad" },
  ];

  // calib.finish is honored only by poses/soak/tumble/roll; the others ignore it,
  // so finish is offered for those four ids only.
  const FINISHABLE = new Set([0, 1, 3, 6]);

  function procName(id) {
    const p = PROCEDURES.find((p) => p.id === id);
    const name = p ? p.name : `procedure ${id}`;
    // Display label only - the table above keeps the firmware enum spelling
    return name.charAt(0).toUpperCase() + name.slice(1);
  }

  let procedures = $state.raw(null); // array of u8 ids from GET /api/calib/procedures
  let selected = $state(null);
  let startedId = $state(null); // id we last started successfully (null if unknown, e.g. after reload)
  let recordId = $state(0); // unity/forget record id (0 = all for unity)
  let padCelsius = $state(null);
  let error = $state("");
  let busy = $state(false);
  let timer = null;
  let pendingCommand = null; // "calib.unity" or "calib.forget" until its completion event
  // Only completions newer than the request count. Taken before it, since the completion
  // can beat the HTTP response back
  let seqAtRequest = 0;

  // The backend pushes calib.progress over /ws whenever the runner snapshot changes;
  // the store is the single source of truth, refreshProgress() only re-syncs it.
  const progress = $derived($calibProgress);

  // The backend sends runner_state as an int plus the decoded name; key off the name so
  // this keeps working if the enum layout ever shifts.
  const running = $derived(!!progress && progress.runner_state_name === "running");
  const finishNote = $derived(
    !running
      ? ""
      : startedId === null
      ? "Unknown which procedure is running after a page reload - abort and restart it instead."
      : FINISHABLE.has(startedId)
      ? ""
      : `${procName(startedId)} ignores calib.finish (it needs its full set) - use Abort.`
  );

  // Fetch the list once connected, and again after a reconnect
  $effect(() => {
    if ($link.state !== "connected") {
      procedures = null;
    } else if (procedures === null) {
      refreshProcedures();
    }
  });

  onMount(() => events.subscribe(checkCompletion));

  onMount(() => {
    refreshProgress();
    startPolling();
  });

  onDestroy(() => clearInterval(timer));

  // Slow fallback only: the backend pushes calib.progress on /ws whenever the runner
  // snapshot changes, so this just re-syncs after a WS drop or an external change we
  // might have missed while disconnected.
  function startPolling() {
    clearInterval(timer);
    timer = setInterval(() => {
      if ($link.state !== "connected") return;
      if (procedures === null) refreshProcedures();
      refreshProgress();
    }, 5000);
  }

  async function refreshProcedures() {
    try {
      const res = await api.calibProcedures();
      // Clear the failure of an earlier attempt, but keep a later command's error
      if (procedures === null) error = "";
      procedures = res.procedures || [];
      if (selected === null || !procedures.includes(selected)) {
        selected = procedures.length ? procedures[0] : null;
      }
    } catch (e) {
      error = e.message;
    }
  }

  async function refreshProgress() {
    try {
      calibProgress.set(await api.calibProgress());
    } catch (e) {
      // Keep the last known panel on transient hiccups, but surface link-level problems.
      if (e.status === 503 || e.status === 502 || e.status === 504) error = e.message;
    }
  }

  async function act(fn) {
    busy = true;
    error = "";
    let ok = false;
    try {
      await fn();
      ok = true;
    } catch (e) {
      error = e.message; // api.js normalizes refusals to "<name> (code ...)" strings
    } finally {
      busy = false;
    }
    return ok;
  }

  async function start() {
    if (selected === null) return;
    const id = selected;
    if (await act(() => api.calibStart(id))) {
      startedId = id;
      await refreshProgress();
    }
  }

  async function finish() {
    if (await act(api.calibFinish)) await refreshProgress();
  }

  async function abort() {
    if (await act(api.calibAbort)) {
      startedId = null;
      await refreshProgress();
    }
  }

  // Per-boot records (servo_zero, pad) are refused by the board with "measured on every
  // power-up"; that refusal surfaces through the normalized api.js error message.
  async function unity() {
    await recordCommand("calib.unity", () => api.calibUnity(recordId));
  }

  async function forget() {
    const id = recordId;
    if (!window.confirm(`Forget record ${id} and every record that depends on it?`)) return;
    await recordCommand("calib.forget", () => api.calibForget(id));
  }

  // The board answers accepted and saves afterwards, so the result arrives as an event
  async function recordCommand(name, request) {
    seqAtRequest = latestSeq();
    if (await act(request)) {
      pendingCommand = name;
      checkCompletion($events);
    }
  }

  async function checkCompletion(list) {
    if (!pendingCommand) return;
    const completion = list.find(
      (e) => e.seq > seqAtRequest && e.kind === "event" && e.code === 5 && e.completed_command === pendingCommand
    );
    if (!completion) return;
    const name = pendingCommand;
    pendingCommand = null;
    if (completion.status === "refused") {
      error = `${name} refused${completion.refusal_name ? `: ${completion.refusal_name}` : ""}`;
    }
    // forget drops transitively dependent records, so re-fetch the tables afterwards.
    await refreshProcedures();
    await refreshProgress();
  }
</script>

<div class="panel">
  <h2>Calibration</h2>

  {#if $link.state !== "connected"}
    <p class="muted">Connect the link first.</p>
  {:else}
    <h2>Procedures</h2>
    {#if error}
      <p class="error">{error}</p>
    {/if}
    {#if !procedures}
      <p class="muted">Loading...</p>
    {:else if !procedures.length}
      <p class="muted">The board reports no procedures.</p>
    {:else}
      {#each procedures as id (id)}
        <label>
          <input type="radio" name="procedure" value={id} bind:group={selected} />
          <span class="mono">{id}</span> {procName(id)}
        </label>
      {/each}
      <div class="row">
        <button onclick={start} disabled={busy || selected === null}>Start</button>
        <button
          class="danger"
          onclick={abort}
          disabled={busy || !running}
        >Abort</button>
        {#if running && FINISHABLE.has(startedId)}
          <button onclick={finish} disabled={busy}>Finish early</button>
        {/if}
      </div>
      {#if finishNote}
        <p class="muted">{finishNote}</p>
      {/if}
    {/if}

    {#if progress}
      <h2>Runner</h2>
      <div class="row">
        <span class="badge" class:ok={running} class:bad={!running && progress.runner_state_name === "failed"}>
          {progress.runner_state_name.charAt(0).toUpperCase() + progress.runner_state_name.slice(1)}
        </span>
        <span>
          Progress {progress.progress} / {progress.goal}
        </span>
        <span>Residual {progress.residual >= 0 ? progress.residual.toFixed(3) : "-"}</span>
      </div>
    {/if}

    <h2>Records</h2>
    <div class="row">
      <label>Record ID <input type="number" min="0" bind:value={recordId} /></label>
      <button onclick={unity} disabled={busy}>Unity (0 = all)</button>
      <button class="danger" onclick={forget} disabled={busy || recordId === null}>Forget</button>
    </div>
    <p class="muted">
      Per-boot records (servo_zero, pad) are measured on every power-up and cannot be
      unity'd or forgotten. Forget also drops records that depend on it.
    </p>

    <h2>Operator inputs</h2>
    <div class="row">
      <label>Pad temperature (degC) <input type="number" step="0.1" bind:value={padCelsius} /></label>
      <button onclick={() => act(() => api.calibInput(padCelsius))} disabled={busy || padCelsius === null}>Set</button>
      <button onclick={() => act(() => api.calibInput(null))} disabled={busy}>Use barometer</button>
    </div>
  {/if}
</div>
