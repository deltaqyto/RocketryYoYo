<script>
  /**
   * @file SubscribePanel.svelte
   * @brief Source checkboxes and the start, stop and re-subscribe controls
   */
  import { onMount } from "svelte";
  import { link, stream, selection } from "../../lib/stores.js";
  import { subscribe } from "../../lib/telemetry/live.js";
  import { SOURCES } from "../../lib/telemetry/sources.js";

  const SILENT_MS = 5000;

  onMount(() => {
    if ($stream.sources.length) selection.set($stream.sources);
  });

  function names(types) {
    return SOURCES.filter((s) => types.includes(s.type))
      .map((s) => s.name)
      .join(", ");
  }

  const connected = $derived($link.state === "connected");
  const active = $derived($stream.sources.length > 0);
  // Re-evaluated on each stats flush, which keeps `Date.now()` current
  const silent = $derived(connected && active && Date.now() - Math.max($stream.stats.lastFrameAt, $stream.since) > SILENT_MS);
</script>

<div class="panel">
  <h2>Sources</h2>
  <div class="row">
    {#each SOURCES as source (source.type)}
      <label>
        <input type="checkbox" value={source.type} bind:group={$selection} />
        {source.name}
      </label>
    {/each}
  </div>
  <div class="row">
    <!-- Applying an empty selection to an active stream stops it -->
    <button onclick={() => subscribe($selection)} disabled={!connected || $stream.subscribing || (!active && !$selection.length)}>
      {active ? "Update" : "Start"}
    </button>
    <button onclick={() => subscribe([])} disabled={!connected || !active || $stream.subscribing}>Stop</button>
    {#if connected && !active && $stream.lastSources.length}
      <button onclick={() => subscribe($stream.lastSources)} disabled={$stream.subscribing}>
        Re-subscribe ({names($stream.lastSources)})
      </button>
    {/if}
  </div>
  <div class="row">
    {#if active}
      <span class="badge ok">Subscribed</span>
      <span class="muted">{names($stream.sources)}</span>
    {:else}
      <span class="badge">Not subscribed</span>
    {/if}
  </div>
  {#if silent}
    <div class="row">
      <span class="badge warn">No frames for over {SILENT_MS / 1000} s</span>
      <span class="muted">The board may have dropped the subscription.</span>
      <button onclick={() => subscribe($stream.sources)} disabled={$stream.subscribing}>Re-subscribe</button>
    </div>
  {/if}
  {#if !connected}
    <p class="muted">Connect the link to subscribe.</p>
  {/if}
  {#if $stream.error}
    <p class="error">{$stream.error}</p>
  {/if}
</div>
