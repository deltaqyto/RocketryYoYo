<script>
  import { api } from "../lib/api.js";
  import { cap } from "../lib/format.js";
  import { link, events, stream, vehicle } from "../lib/stores.js";

  // Ground states the firmware allows to force-jump into (fsm::isGroundJumpTarget)
  const GROUND_STATES = [
    { id: 0, name: "pad_calibration" },
    { id: 9, name: "landed" },
    { id: 10, name: "error" },
    { id: 11, name: "diagnostics" },
  ];
  // Subsystems whose status is not ok, paired with reason
  const faultySubsystems = $derived(
    Object.entries($vehicle.subsystems).filter(([, status]) => status !== "ok")
  );

  let target = $state(0);
  let controlError = $state("");

  async function control(fn) {
    try {
      await fn();
      controlError = "";
    } catch (e) {
      controlError = e.message;
    }
  }

  function jump() {
    const state = GROUND_STATES.find((s) => s.id === target);
    if (!window.confirm(`Force the flight computer into ${cap(state.name)}?`)) return;
    control(() => api.fsmJump(target));
  }
</script>

<div class="panel">
  <h2>Faults</h2>
  {#if $link.state !== "connected"}
    <p class="muted">Pair with a flight unit to load faults.</p>
  {:else if $vehicle.error.startsWith("no_peer")}
    <p class="muted">No flight unit is paired yet</p>
  {:else if $vehicle.error}
    <p class="error">{$vehicle.error}</p>
  {:else if !$vehicle.fsm}
    <p class="muted">Loading...</p>
  {:else if faultySubsystems.length}
    <table class="faults-table">
      <thead>
        <tr><th>Subsystem</th><th>Reason</th></tr>
      </thead>
      <tbody>
        {#each faultySubsystems as [name, status]}
          <tr>
            <td class="mono">{name}</td>
            <td class="mono fault-reason">{status}</td>
          </tr>
        {/each}
      </tbody>
    </table>
  {:else if $vehicle.faultNames.length}
    <!-- No per-subsystem status in the payload: fall back to the decoded fault mask -->
    <ul class="fault-list">
      {#each $vehicle.faultNames as name}
        <li><span class="badge bad">{cap(name)}</span></li>
      {/each}
    </ul>
  {:else}
    <p class="muted">No faults</p>
  {/if}
</div>

{#if $link.state === "connected"}
  <div class="panel">
    <h2>Flight controller</h2>
    <div class="row">
      <button onclick={() => control(api.diagEnter)}>Enter diagnostics</button>
      <label>
        State
        <select bind:value={target}>
          {#each GROUND_STATES as state (state.id)}
            <option value={state.id}>{cap(state.name)}</option>
          {/each}
        </select>
      </label>
      <button class="danger" onclick={jump}>Force state</button>
    </div>
    {#if controlError}
      <p class="error">{controlError}</p>
    {/if}
    {#if $vehicle.payloadB64}
      <details>
        <summary class="muted">Raw status payload</summary>
        <code>{$vehicle.payloadB64}</code>
      </details>
    {/if}
  </div>
{/if}

{#if $link.state === "connected" && $vehicle.paired !== null}
  <div class="panel">
    <h2>Radio link</h2>
    <div class="row">
      <span class="badge {$vehicle.paired ? 'ok' : 'bad'}">{$vehicle.paired ? "Paired" : "Not paired"}</span>
      <span class="muted">Radio {$vehicle.radio}</span>
      <span class="mono">Delivered {$vehicle.delivered} | Failed {$vehicle.failed} | Received {$vehicle.received} | Lost {$vehicle.lost} | Retransmits {$vehicle.retransmits}</span>
    </div>
  </div>
{/if}

<div class="panel">
  <h2>Telemetry</h2>
  <div class="row">
    <span class="badge {$stream.sources.length ? 'ok' : ''}">{$stream.sources.length ? "Subscribed" : "Not subscribed"}</span>
    <span class="mono">
      Frames {$stream.stats.frames} | {$stream.stats.samplesPerSecond} samples/s | Dropped frames {$stream.stats.dropped}
    </span>
    {#if $stream.stats.lastFrameAt}
      <span class="muted">Last at {new Date($stream.stats.lastFrameAt).toLocaleTimeString()}</span>
    {/if}
  </div>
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

<style>
  .faults-table {
    table-layout: fixed;
  }

  .faults-table th:first-child,
  .faults-table td:first-child {
    width: 20%;
  }

  .fault-list {
    list-style: none;
    margin: 0;
    padding: 0;
    display: flex;
    flex-direction: column;
    gap: 0.3rem;
  }

  /* Exact DeviceStatus reason */
  .fault-reason {
    color: var(--bad);
    overflow-wrap: anywhere;
  }
</style>
