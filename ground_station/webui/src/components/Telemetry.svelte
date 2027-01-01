<script>
  /**
   * @file Telemetry.svelte
   * @brief Telemetry tab: stream stats and scrolling plots in a fluid grid
   */
  import { onDestroy } from "svelte";
  import { link, plotSelection, stream } from "../lib/stores.js";
  import { clearRecording, onRecords, recording, subscribe } from "../lib/telemetry/live.js";
  import { PLOTS, avgWindowOf, baseId, typesFor } from "../lib/telemetry/plots.js";
  import { CORRECTABLE_TYPES, SOURCES } from "../lib/telemetry/sources.js";
  import PlotCanvas from "./telemetry/PlotCanvas.svelte";
  import Popover from "./Popover.svelte";
  import SubscribePanel from "./telemetry/SubscribePanel.svelte";

  const windows = [10, 30, 60, 300];
  const SILENT_MS = 5000;
  let span = $state(30);
  let frozen = $state.raw(null); // copy of the recording while frozen
  let revision = $state(0);
  let autoStartTried = false;
  let autoStartBlocked = false;

  onDestroy(
    onRecords(() => {
      revision += 1;
    }),
  );

  // `revision` is an argument so the view follows the recording's mutations
  function view(source, seconds, _revision) {
    const endUs = source.latestUs;
    const startUs = endUs - seconds * 1e6;
    return { source, startUs, endUs };
  }

  const shown = $derived(view(frozen || recording, span, revision));
  const plots = $derived.by(() => {
    const sel = $plotSelection;
    return PLOTS.filter((plot) => sel.some((id) => baseId(id) === plot.id));
  });
  // A raw plot and its overlay count as one ticked plot
  const selectedPlotCount = $derived(new Set($plotSelection.map(baseId)).size);
  const stats = $derived($stream.stats);
  const active = $derived($stream.sources.length > 0);
  const connected = $derived($link.state === "connected");
  // Re-evaluated on each stats flush, which keeps `Date.now()` current
  const silent = $derived(connected && active && Date.now() - Math.max($stream.stats.lastFrameAt, $stream.since) > SILENT_MS);

  // One overlay per ticked avg entry of the plot, so several windows share one chart
  function overlaysFor(plot) {
    const overlays = [];
    for (const id of $plotSelection) {
      const windowS = avgWindowOf(id);
      if (windowS === null || baseId(id) !== plot.id) continue;
      const series = shown.source.getDerived(plot.type, windowS);
      if (!series) continue;
      // Each overlay keeps its raw channel's colour
      const channels = plot.channels
        .filter((channel) => channel.avg)
        .map((channel) => ({
          column: channel.avg.field,
          scale: channel.avg.scale ?? 1,
          label: `${channel.label} avg ${windowS}s (station)`,
          color: channel.color,
        }));
      if (channels.length) overlays.push({ series, channels });
    }
    return overlays;
  }

  // Start the stream for the current selection once per visit, unless the user stopped it
  function maybeAutoStart() {
    if (autoStartTried || autoStartBlocked) return;
    if ($link.state !== "connected") return;
    if ($stream.subscribing || $stream.sources.length || $stream.stopped) return;
    const types = typesFor($plotSelection);
    if (!types.length) return;
    autoStartTried = true;
    subscribe(types);
  }

  // The Telemetry tab remounts on every visit, so the one-shot flags reset with it
  $effect(() => {
    $link.state;
    maybeAutoStart();
  });

  function names(types) {
    return SOURCES.filter((s) => types.includes(s.type))
      .map((s) => s.name)
      .join(", ");
  }

  // Stop is explicit, so the auto-start on the next visit must not undo it
  function stop() {
    autoStartBlocked = true;
    subscribe([]);
  }

  function toggleFreeze() {
    frozen = frozen ? null : recording.clone();
  }

  function clear() {
    frozen = null;
    clearRecording();
  }
</script>

<div class="panel">
  {#if $stream.stopped}
    <p class="error">{$stream.stopped}</p>
  {/if}
  <div class="row">
    <Popover label={`Change Plots (${selectedPlotCount})`}>
      <SubscribePanel />
    </Popover>
    <label>
      Window
      <select bind:value={span}>
        {#each windows as seconds}
          <option value={seconds}>{seconds} s</option>
        {/each}
      </select>
    </label>
    <button onclick={toggleFreeze}>{frozen ? "Resume" : "Freeze"}</button>
    <button onclick={clear}>Clear</button>
    <button onclick={stop} disabled={!active || $stream.subscribing}>Stop</button>
    {#if frozen}
      <span class="badge warn">Frozen</span>
    {/if}
    <span class="mono info">
      Frames {stats.frames} | {stats.samplesPerSecond} samples/s | Dropped frames {stats.dropped} | Aged out {stats.overwritten}
    </span>
  </div>
  <div class="row">
    {#if active}
      <span class="badge ok">Subscribed</span>
      <span class="muted">{names($stream.sources)}</span>
    {:else}
      <span class="badge">Not subscribed</span>
    {/if}
    {#if $stream.catalogue}
      <span class="mono info">Catalogue {$stream.catalogue}</span>
    {/if}
    {#if stats.bootEpochMs !== null}
      <span class="mono">Board booted about {new Date(stats.bootEpochMs).toLocaleTimeString()}</span>
    {/if}
  </div>
  {#if silent}
    <div class="row">
      <span class="badge warn">No frames for over {SILENT_MS / 1000} s</span>
      <button onclick={() => subscribe($stream.sources)} disabled={$stream.subscribing}>Re-subscribe</button>
    </div>
  {/if}
  {#if $stream.error}
    <p class="error">{$stream.error}</p>
  {/if}
</div>

{#if $link.state !== "connected"}
  <p class="muted">Connect the link first.</p>
{:else if plots.length}
  <div class="plot-grid">
    {#each plots as plot (plot.id)}
      <div class="panel">
        <div class="row">
          <strong>{plot.title}</strong>
          <span class="muted">{plot.unit}</span>
          {#if CORRECTABLE_TYPES.includes(plot.type) && stats.calibrated[plot.type] !== undefined}
            <span class="badge {stats.calibrated[plot.type] ? 'ok' : 'warn'}">
              {stats.calibrated[plot.type] ? "Calibrated" : "Nominal units"}
            </span>
          {/if}
        </div>
        <PlotCanvas
          series={shown.source.get(plot.type)}
          channels={$plotSelection.includes(plot.id) ? plot.channels : []}
          overlays={overlaysFor(plot)}
          startUs={shown.startUs}
          endUs={shown.endUs}
          epochMs={stats.bootEpochMs}
          {revision}
        />
      </div>
    {/each}
  </div>
{:else}
  <p class="muted">Tick plots with the Change Plots button - the stream starts automatically.</p>
{/if}

<style>
  /* Pushes the trailing stream info to the right edge of the row */
  .info {
    margin-left: auto;
  }

  .plot-grid {
    display: grid;
    grid-template-columns: repeat(auto-fill, minmax(400px, 1fr));
    gap: 0.9rem;
  }

  /* The grid gap replaces the stacked panels' own spacing */
  .plot-grid .panel {
    margin-bottom: 0;
  }
</style>