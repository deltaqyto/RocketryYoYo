<script>
  import { onMount, onDestroy } from "svelte";
  import { api } from "../lib/api.js";
  import { link, events } from "../lib/stores.js";

  let status = null;
  let fsm = null;
  let error = "";
  let timer = null;

  // Telemetry frames arrive as WS `telemetry` messages on the events ring buffer.
  // Decoding is a later phase; for now we just count them and keep the last stamp.
  let telCount = 0;
  let telAt = "";
  let unsubEvents = null;
  let prevHead = null;

  // Capitalize a protocol-supplied word for display
  function cap(s) {
    return s ? s.charAt(0).toUpperCase() + s.slice(1) : s;
  }

  async function refresh() {
    if ($link.state !== "connected") return;
    try {
      const [s, f] = await Promise.all([api.status(), api.fsmState()]);
      status = s;
      fsm = f;
      error = "";
    } catch (e) {
      error = e.message;
    }
  }

  onMount(() => {
    refresh();
    refreshGround();
    timer = setInterval(async () => {
      await refresh();
      await refreshGround();
    }, 2000);
    unsubEvents = events.subscribe((list) => {
      const head = list[0];
      if (head && head !== prevHead) {
        prevHead = head;
        if (head.kind === "telemetry") {
          telCount += 1;
          telAt = head.at;
        }
      }
    });
  });
  onDestroy(() => {
    clearInterval(timer);
    if (unsubEvents) unsubEvents();
  });

  // State ids in the firmware's enum order
  const STATES = ["calibration", "armed", "boost", "burnout", "coast", "apogee", "drogue_descent", "main", "main_descent", "landed", "error", "bench", "pyro_test"];
  let target = 0;
  let ground = null; // only a ground board answers

  async function control(fn) {
    try {
      await fn();
      await refresh();
    } catch (e) {
      error = e.message;
    }
  }

  function jump() {
    if (!window.confirm(`Force the flight computer into ${cap(STATES[target])}? Outside the ground states it stops answering.`)) return;
    control(() => api.fsmJump(target));
  }

  async function refreshGround() {
    if ($link.state !== "connected") return;
    try {
      ground = await api.groundStatus();
    } catch {
      ground = null;
    }
  }
</script>

<div class="panel">
  <h2>Flight controller</h2>
  {#if $link.state !== "connected"}
    <p class="muted">Connect the link to see statuses.</p>
  {:else if error.startsWith("no_peer")}
    <p class="muted">No flight board is paired with the ground board.</p>
  {:else if error}
    <p class="error">{error}</p>
  {:else if !status}
    <p class="muted">Loading…</p>
  {:else}
    <div class="row">
      <strong>FSM:</strong>
      {#if fsm}
        <span class="badge ok">{fsm.name ? cap(fsm.name) : "?"}</span>
        <span class="muted mono">State ID {fsm.state_id}</span>
      {:else}
        <span class="badge">?</span>
      {/if}
    </div>
    {#if status.subsystems}
      <div class="row">
        <strong>Subsystems:</strong>
        {#each Object.entries(status.subsystems) as [name, value]}
          <span class="muted">{name}:</span>
          <span class="badge" class:ok={value === "ok"} class:bad={value !== "ok"}>{value}</span>
        {/each}
      </div>
    {/if}
    <div class="row">
      <strong>Fault mask:</strong>
      <span class="mono">{status.faults !== undefined ? "0x" + status.faults.toString(16) : "n/a"}</span>
      {#if status.faults !== undefined}
        {#if status.faults !== 0}
          <span class="badge bad">{(status.fault_names || []).join(", ")}</span>
        {:else}
          <span class="badge ok">None</span>
        {/if}
      {/if}
    </div>
    <details>
      <summary class="muted">Raw status payload</summary>
      <code>{status.payload_b64}</code>
    </details>
  {/if}
  {#if $link.state === "connected"}
    <div class="row">
      <button on:click={() => control(api.diagEnter)}>Enter bench</button>
      <label>
        State
        <select bind:value={target}>
          {#each STATES as name, id}
            <option value={id}>{cap(name)}</option>
          {/each}
        </select>
      </label>
      <button class="danger" on:click={jump}>Force state</button>
    </div>
  {/if}
</div>

{#if ground && $link.state === "connected"}
  <div class="panel">
    <h2>Radio link</h2>
    <div class="row">
      <span class="badge" class:ok={ground.paired} class:bad={!ground.paired}>{ground.paired ? "Paired" : "Not paired"}</span>
      <span class="muted">Radio {ground.radio}</span>
      <span class="mono">Delivered {ground.delivered} · Failed {ground.failed} · Received {ground.received} · Lost {ground.lost} · Retransmits {ground.retransmits}</span>
    </div>
  </div>
{/if}

<div class="panel">
  <h2>Telemetry</h2>
  {#if telCount === 0}
    <p class="muted">No frames received yet.</p>
  {:else}
    <div class="row">
      <span class="badge ok">{telCount} frame{telCount === 1 ? "" : "s"}</span>
      <span class="muted">Last at {telAt}</span>
    </div>
    <p class="muted">Frames are counted only — decoding arrives in a later phase.</p>
  {/if}
</div>

<div class="panel">
  <h2>Recent events</h2>
  {#if $events.length === 0}
    <p class="muted">Nothing yet.</p>
  {:else}
    <table>
      <thead>
        <tr><th>Time</th><th>Event</th><th>Detail</th></tr>
      </thead>
      <tbody>
        {#each $events as ev}
          <tr>
            <td class="mono">{ev.at}</td>
            <td>{ev.name}</td>
            <td class="mono">
              {ev.completed_command ? "Completed: " + ev.completed_command : ev.detail || ev.payload_b64 || ""}
            </td>
          </tr>
        {/each}
      </tbody>
    </table>
  {/if}
</div>