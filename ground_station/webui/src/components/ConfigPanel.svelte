<script>
  import { onMount, onDestroy } from "svelte";
  import { api, hexToBase64, base64ToHex } from "../lib/api.js";
  import { link, events, latestSeq } from "../lib/stores.js";

  let recordId = $state(0);
  let record = $state.raw(null); // {record_id, version, length, source, crc, data_b64}
  let hex = $state("");
  let version = $state(0);
  let source = $state("measured");
  let error = $state("");
  let busy = $state(false);
  let pendingSet = $state(false);
  // Only completions newer than the set should clear the pending badge. Taken before the
  // request, since the completion can beat the HTTP response back
  let seqAtSet = 0;
  let unsubscribe = null;

  onMount(() => {
    unsubscribe = events.subscribe(checkCompletion);
  });

  function checkCompletion(list) {
    if (!pendingSet) return;
    const completion = list.find(
      (e) => e.seq > seqAtSet && e.kind === "event" && e.code === 5 && e.completed_command === "config.set"
    );
    if (!completion) return;
    pendingSet = false;
    if (completion.status === "refused") {
      error = `config.set refused${completion.refusal_name ? `: ${completion.refusal_name}` : ""}`;
    }
  }

  onDestroy(() => unsubscribe && unsubscribe());

  async function get() {
    busy = true;
    error = "";
    record = null;
    try {
      record = await api.configGet(recordId);
      hex = record.data_b64 ? base64ToHex(record.data_b64) : "";
      version = record.version || 0;
    } catch (e) {
      error = e.message;
    } finally {
      busy = false;
    }
  }

  async function set() {
    busy = true;
    error = "";
    seqAtSet = latestSeq();
    try {
      const res = await api.configSet(recordId, version, source, hexToBase64(hex));
      if (res.accepted) {
        // Slow op: the completion arrives later as a deferred.complete event
        // on the WebSocket (event code 5, completed_command "config.set").
        pendingSet = true;
        checkCompletion($events);
      } else {
        pendingSet = false;
      }
    } catch (e) {
      error = e.message;
    } finally {
      busy = false;
    }
  }
</script>

<div class="panel">
  <h2>Config records</h2>
  {#if $link.state !== "connected"}
    <p class="muted">Connect the link first.</p>
  {:else}
    <div class="row">
      <label>Record ID <input type="number" min="0" bind:value={recordId} /></label>
      <button onclick={get} disabled={busy}>Get</button>
    </div>

    {#if record}
      <table>
        <tbody>
          <tr><td class="muted">Version</td><td class="mono">{record.version}</td></tr>
          <tr><td class="muted">Length</td><td class="mono">{record.length}</td></tr>
          <tr>
            <td class="muted">Source</td>
            <!-- record source codes: 1 = measured, 2 = unity, 3 = stale -->
            <td>
              {["", "Measured", "Unity", "Stale"][record.source] || `Unknown (${record.source})`}
            </td>
          </tr>
          <tr><td class="muted">CRC</td><td class="mono">0x{(record.crc >>> 0).toString(16)}</td></tr>
        </tbody>
      </table>
    {/if}

    <h2>Set record</h2>
    <div class="row">
      <label>Version <input type="number" min="0" bind:value={version} /></label>
      <label>
        Source
        <select bind:value={source}>
          <option value="measured">Measured</option>
          <option value="unity">Unity</option>
        </select>
      </label>
    </div>
    <div class="row">
      <textarea rows="5" style="width:100%" placeholder="Payload bytes as hex" bind:value={hex}></textarea>
    </div>
    <div class="row">
      <button class="danger" onclick={set} disabled={busy}>Set record</button>
      {#if pendingSet}
        <span class="badge warn">Accepted - waiting for the completion event</span>
      {/if}
    </div>
    <p class="muted">
      config.set is staged and applied on the next boot; the board answers accepted
      and the completion arrives as an event (see the Dashboard event list).
    </p>
  {/if}

  {#if error}
    <p class="error">{error}</p>
  {/if}
</div>