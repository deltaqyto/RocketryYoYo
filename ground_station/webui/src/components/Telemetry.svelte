<script>
  /**
   * @file Telemetry.svelte
   * @brief Telemetry tab: subscription, stream stats and scrolling plots
   */
  import { onDestroy } from "svelte";
  import { stream } from "../lib/stores.js";
  import { clearRecording, onRecords, recording } from "../lib/telemetry/live.js";
  import { PLOTS } from "../lib/telemetry/plots.js";
  import { CORRECTABLE_TYPES } from "../lib/telemetry/sources.js";
  import SubscribePanel from "./telemetry/SubscribePanel.svelte";
  import PlotCanvas from "./telemetry/PlotCanvas.svelte";

  const windows = [10, 30, 60, 300];
  let span = $state(30);
  let axisUnit = $state("time");
  let frozen = $state.raw(null); // copy of the recording while frozen
  let revision = $state(0);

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

  function visiblePlots({ source, startUs }, subscribed) {
    return PLOTS.filter((plot) => {
      const series = source.get(plot.type);
      const inWindow = series && series.length && series.time(series.length - 1) >= startUs;
      return inWindow || subscribed.includes(plot.type);
    });
  }

  const shown = $derived(view(frozen || recording, span, revision));
  const plots = $derived(visiblePlots(shown, $stream.sources));
  const stats = $derived($stream.stats);

  function toggleFreeze() {
    frozen = frozen ? null : recording.clone();
  }

  function clear() {
    frozen = null;
    clearRecording();
  }
</script>

<SubscribePanel />

<div class="panel">
  {#if $stream.stopped}
    <p class="error">{$stream.stopped}</p>
  {/if}
  <div class="row">
    <label>
      Window
      <select bind:value={span}>
        {#each windows as seconds}
          <option value={seconds}>{seconds} s</option>
        {/each}
      </select>
    </label>
    <label>
      X axis
      <select bind:value={axisUnit}>
        <option value="time">Time since boot</option>
        <option value="ticks">Ticks</option>
      </select>
    </label>
    <button onclick={toggleFreeze}>{frozen ? "Resume" : "Freeze"}</button>
    <button onclick={clear}>Clear</button>
    {#if frozen}
      <span class="badge warn">Frozen</span>
    {/if}
  </div>
  <div class="row">
    <span class="mono">
      Frames {stats.frames} | {stats.samplesPerSecond} samples/s | Dropped frames {stats.dropped} | Aged out {stats.overwritten}
    </span>
    {#if $stream.catalogue}
      <span class="muted mono">Catalogue {$stream.catalogue}</span>
    {/if}
    {#if stats.bootEpochMs !== null}
      <span class="muted">Board booted about {new Date(stats.bootEpochMs).toLocaleTimeString()}</span>
    {/if}
  </div>
</div>

{#each plots as plot (plot.id)}
  <div class="panel">
    <div class="row">
      <strong>{plot.title}</strong>
      <span class="muted">{plot.unit}</span>
      {#if CORRECTABLE_TYPES.includes(plot.type) && stats.calibrated[plot.type] !== undefined}
        <span class="badge" class:ok={stats.calibrated[plot.type]} class:warn={!stats.calibrated[plot.type]}>
          {stats.calibrated[plot.type] ? "Calibrated" : "Nominal units"}
        </span>
      {/if}
    </div>
    <PlotCanvas
      series={shown.source.get(plot.type)}
      channels={plot.channels}
      startUs={shown.startUs}
      endUs={shown.endUs}
      {axisUnit}
      epochMs={stats.bootEpochMs}
      {revision}
    />
  </div>
{:else}
  <p class="muted">Pick sources and start the stream to see plots.</p>
{/each}
