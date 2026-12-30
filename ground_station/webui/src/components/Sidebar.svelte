<script>
  import { link, vehicle } from "../lib/stores.js";

  let { controls } = $props();

  const connected = $derived($link.state === "connected");
  const noPeer = $derived($vehicle.error.startsWith("no_peer"));

  function cap(s) {
    return s ? s.charAt(0).toUpperCase() + s.slice(1) : s;
  }
</script>

<aside class="sidebar">
  <section class="panel">
    <h2>Status</h2>
    {#if !connected}
      <p class="muted">Pair with a fight unit to load vehicle status.</p>
    {:else if noPeer}
      <p class="muted">No flight unit is paired.</p>
    {:else if $vehicle.error}
      <p class="error">{$vehicle.error}</p>
    {:else if !$vehicle.fsm}
      <p class="muted">Loading...</p>
    {:else}
      <div class="block">
        <strong>FSM</strong>
        <div class="row">
          <span class="badge ok">{$vehicle.fsm.name ? cap($vehicle.fsm.name) : "?"}</span>
          <span class="muted mono">State ID {$vehicle.fsm.state_id}</span>
        </div>
      </div>
      <div class="block">
        <strong>Subsystems</strong>
        <table>
          <thead>
            <tr><th>Subsystem</th><th>Status</th></tr>
          </thead>
          <tbody>
            {#each Object.entries($vehicle.subsystems) as [name, value]}
              <tr>
                <td class="muted">{name}</td>
                <td><span class="badge {value === 'ok' ? 'ok' : 'bad'}">{value === 'ok' ? "Ok" : "Failed"}</span></td>
              </tr>
            {/each}
          </tbody>
        </table>
      </div>
    {/if}
    {#if connected && $vehicle.paired !== null}
      <div class="block">
        <strong>Radio</strong>
        <table>
          <tbody>
            <tr>
              <td class="muted">Pairing</td>
              <td><span class="badge {$vehicle.paired ? 'ok' : 'bad'}">{$vehicle.paired ? "Paired" : "Not paired"}</span></td>
            </tr>
            {#if $vehicle.radio}
              <tr>
                <td class="muted">Status</td>
                <td><span class="badge {$vehicle.radio === 'ok' ? 'ok' : 'bad'}">{$vehicle.radio === 'ok' ? "Ok" : "Failed"}</span></td>
              </tr>
            {/if}
            <tr>
              <td class="muted">Streamed</td>
              <td class="mono value">{$vehicle.streamed}</td>
            </tr>
            <tr>
              <td class="muted">Delivered</td>
              <td class="mono value">{$vehicle.delivered}</td>
            </tr>
            <tr>
              <td class="muted">Failed</td>
              <td class="mono value">{$vehicle.failed}</td>
            </tr>
            <tr>
              <td class="muted">Received</td>
              <td class="mono value">{$vehicle.received}</td>
            </tr>
            <tr>
              <td class="muted">Lost</td>
              <td class="mono value">{$vehicle.lost}</td>
            </tr>
            <tr>
              <td class="muted">Retransmits</td>
              <td class="mono value">{$vehicle.retransmits}</td>
            </tr>
          </tbody>
        </table>
      </div>
    {/if}
  </section>

  {#if controls}
    <section class="panel">
      {@render controls()}
    </section>
  {/if}
</aside>

<style>
  .sidebar {
    display: flex;
    flex-direction: column;
  }

  .block {
    margin-bottom: 0.7rem;
  }

  .block strong {
    display: block;
    margin-bottom: 0.3rem;
  }

  /* Shared column grid for the sidebar tables: the label column is a fixed
     width and the value column is right-aligned */
  .sidebar table {
    table-layout: fixed;
  }

  .sidebar th:first-child,
  .sidebar td:first-child {
    width: 55%;
  }

  .sidebar th:last-child,
  .sidebar td:last-child {
    text-align: right;
  }

  .value {
    font-variant-numeric: tabular-nums;
  }
</style>
