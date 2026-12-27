<script>
  import { api } from "../lib/api.js";
  import { link, events, latestSeq } from "../lib/stores.js";

  // Typed out by the operator; only the board validates it
  let phrase = "";
  let wiping = false; // until the completion event
  // Only completions newer than the request count
  let seqAtWipe = 0;
  let busy = false;
  let error = "";
  let downloaded = null; // bytes in the last download
  let recent = [];

  $: recent = $events.slice(0, 20);
  $: checkWipe($events);

  function checkWipe(list) {
    if (!wiping) return;
    const done = list.find(
      (e) => e.seq > seqAtWipe && e.kind === "event" && e.code === 5 && e.completed_command === "log.wipe"
    );
    if (done) wiping = false;
  }

  async function wipe() {
    busy = true;
    error = "";
    downloaded = null;
    seqAtWipe = latestSeq();
    try {
      const res = await api.logWipe(phrase);
      wiping = !!res.accepted;
      checkWipe($events);
    } catch (e) {
      error = e.message;
    } finally {
      phrase = ""; // clear the typed phrase whatever the outcome
      busy = false;
    }
  }

  async function download() {
    busy = true;
    error = "";
    downloaded = null;
    try {
      const blob = await api.logDownload();
      const url = URL.createObjectURL(blob);
      const anchor = document.createElement("a");
      anchor.href = url;
      anchor.download = "yoyo_log.DMP";
      anchor.click();
      URL.revokeObjectURL(url);
      downloaded = blob.size;
    } catch (e) {
      error = e.message;
    } finally {
      busy = false;
    }
  }
</script>

<div class="panel">
  <h2>Flight log</h2>
  {#if $link.state !== "connected"}
    <p class="muted">Connect the link first.</p>
  {:else}
    <div class="row">
      <button on:click={download} disabled={busy || wiping}>Download log</button>
      {#if downloaded !== null}
        <span class="muted">{downloaded} bytes</span>
      {/if}
    </div>
    <p class="muted">The download is the raw flash pages.</p>
    <div class="row">
      <label>Wipe token <input type="text" bind:value={phrase} autocomplete="off" placeholder="Type the token the board expects" /></label>
      <button class="danger" on:click={wipe} disabled={busy || wiping || phrase.trim() === ""}>Wipe log</button>
      {#if wiping}
        <span class="muted">Wiping…</span>
      {/if}
    </div>
  {/if}
  {#if error}
    <p class="error">{error}</p>
  {/if}
</div>

<div class="panel">
  <h2>Live events</h2>
  {#if recent.length}
    <table>
      <thead>
        <tr><th class="muted">Time</th><th class="muted">Kind</th><th>Event</th></tr>
      </thead>
      <tbody>
        {#each recent as e (e.seq)}
          <tr>
            <td class="mono">{e.at || ""}</td>
            <td class="muted">{e.kind ? e.kind.charAt(0).toUpperCase() + e.kind.slice(1) : ""}</td>
            <td class="mono">
              {e.name ? `${e.name}${e.code !== undefined ? ` (${e.code})` : ""}` : e.code !== undefined ? `Code ${e.code}` : JSON.stringify(e)}
              {e.detail || ""}
            </td>
          </tr>
        {/each}
      </tbody>
    </table>
  {:else}
    <p class="muted">No events received yet.</p>
  {/if}
</div>
