<script>
  import { onMount } from "svelte";
  import { api } from "../lib/api.js";
  import { download, link, events, latestSeq } from "../lib/stores.js";
  import LogViewer from "./logs/LogViewer.svelte";

  // Typed out by the operator; only the board validates it
  let phrase = $state("");
  let wiping = $state(false); // until the completion event
  // Only completions newer than the request count
  let seqAtWipe = 0;
  let busy = $state(false);
  let error = $state("");

  const recent = $derived($events.slice(0, 20));
  const downloading = $derived($download.state === "running" || $download.state === "waiting");

  onMount(() => events.subscribe(checkWipe));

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

  async function run(action) {
    error = "";
    try {
      download.set(await action());
    } catch (e) {
      error = e.message;
    }
  }

  const kib = (bytes) => `${(bytes / 1024).toFixed(0)} KiB`;
</script>

<div class="panel">
  <h2>Flight log</h2>
  <div class="row">
    {#if downloading}
      <button onclick={() => run(api.downloadCancel)}>Cancel download</button>
    {:else}
      <button onclick={() => run(api.downloadStart)} disabled={$link.state !== "connected" || wiping}>Download log</button>
    {/if}
    {#if $download.state !== "idle"}
      <span class="badge" class:ok={$download.state === "done"} class:warn={$download.state === "waiting"} class:bad={$download.state === "failed"}>
        {$download.state}
      </span>
      <span class="mono">
        {kib($download.received)}{#if $download.total !== null} of {kib($download.total)}{/if}
        {#if $download.state === "running"} | {kib($download.bytes_per_second)}/s{/if}
      </span>
    {/if}
  </div>
  {#if downloading && $download.total}
    <progress value={$download.received} max={$download.total}></progress>
  {/if}
  {#if $download.error}
    <p class="muted">{$download.error}</p>
  {/if}
  {#if $link.state !== "connected"}
    <p class="muted">Connect the link to download or wipe.</p>
  {:else}
    <div class="row">
      <label>Wipe token <input type="text" bind:value={phrase} autocomplete="off" placeholder="Type the token the board expects" /></label>
      <button class="danger" onclick={wipe} disabled={busy || wiping || downloading || phrase.trim() === ""}>Wipe log</button>
      {#if wiping}
        <span class="muted">Wiping...</span>
      {/if}
    </div>
  {/if}
  {#if error}
    <p class="error">{error}</p>
  {/if}
</div>

<LogViewer />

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
