<script>
  /**
   * @file PlotCanvas.svelte
   * @brief One time-series plot of a RingSeries over a given time range
   */
  import { onMount, onDestroy } from "svelte";
  import uPlot from "uplot";
  import "uplot/dist/uPlot.min.css";
  import { TICKS_PER_US } from "../../lib/telemetry/sources.js";

  let {
    series = null, // RingSeries, or null before its first sample
    channels = [], // [{column, label, color}]
    startUs = 0,
    endUs = 0,
    axisUnit = "time", // "time" or "ticks"
    epochMs = null, // wall clock at time zero, if known
    revision = 0, // change it to redraw after `series` is mutated
    syncKey = "plots", // plots sharing a key share a crosshair
  } = $props();

  const HEIGHT = 160;

  let container;
  let chart = null;
  let request = 0;
  let observer = null;
  let latest = []; // newest x and channel values in range

  // Chart x values are seconds or ticks
  function toX(timeUs) {
    return axisUnit === "ticks" ? timeUs * TICKS_PER_US : timeUs * 1e-6;
  }

  function toUs(x) {
    return axisUnit === "ticks" ? x / TICKS_PER_US : x * 1e6;
  }

  // Enough decimals to tell apart values `step` apart
  function format(v, step) {
    const decimals = Math.min(6, Math.max(0, -Math.floor(Math.log10(step))));
    return v.toFixed(decimals);
  }

  function formatTime(x) {
    // The first draw precedes the first update
    if (!Number.isFinite(x)) return "-";
    let text = axisUnit === "ticks" ? `${Math.round(x)}` : `${x.toFixed(3)} s`;
    if (epochMs !== null) {
      text += ` | ${new Date(epochMs + toUs(x) / 1000).toLocaleTimeString()}`;
    }
    return text;
  }

  // Rows in range as uPlot columns. null breaks a line, undefined is skipped over
  function collect() {
    const data = [[], ...channels.map(() => [])];
    latest = [toX(endUs), ...channels.map(() => NaN)];
    if (!series) return data;
    // One row beyond each edge, so traces run off the plot
    const from = Math.max(0, series.lowerBound(startUs) - 1);
    const to = Math.min(series.length, series.lowerBound(endUs) + 1);
    const columns = channels.map((channel) => series.column(channel.column));
    const gap = series.gapThresholdUs(from, to);
    let previous = null;
    for (let i = from; i < to; i++) {
      const t = series.time(i);
      // uPlot needs unique x values
      if (t === previous) continue;
      if (previous !== null && t - previous > gap) {
        data[0].push(toX((previous + t) / 2));
        for (let c = 1; c < data.length; c++) data[c].push(null);
      }
      previous = t;
      data[0].push(toX(t));
      columns.forEach((column, c) => {
        const v = series.value(column, i);
        const finite = Number.isFinite(v);
        data[c + 1].push(finite ? v : undefined);
        if (finite && t <= endUs) latest[c + 1] = v;
      });
    }
    return data;
  }

  function update() {
    if (!chart) return;
    const data = collect();
    chart.batch(() => {
      chart.setData(data, false);
      if (endUs > startUs) {
        chart.setScale("x", { min: toX(startUs), max: toX(endUs) });
      }
    });
    // The legend follows the crosshair, or shows the newest values without one
    if (chart.cursor.left >= 0) {
      chart.setCursor({ left: chart.cursor.left, top: chart.cursor.top }, false);
    } else {
      chart.setLegend({ idx: null });
    }
  }

  // Any number of changes between two display refreshes cost one update
  function schedule() {
    if (!chart || request) return;
    request = requestAnimationFrame(() => {
      request = 0;
      update();
    });
  }

  // Redraw when any of these change
  $effect(() => {
    series;
    channels;
    startUs;
    endUs;
    axisUnit;
    epochMs;
    revision;
    schedule();
  });

  // Pads the data's extent, giving a flat trace a range to sit in
  function yRange(_chart, low, high) {
    if (!Number.isFinite(low) || !Number.isFinite(high)) return [0, 1];
    const pad = high > low ? (high - low) * 0.05 : Math.max(Math.abs(high) * 0.01, 0.5);
    return [low - pad, high + pad];
  }

  function options() {
    const style = getComputedStyle(container);
    const css = (name) => style.getPropertyValue(name).trim();
    const axis = {
      stroke: css("--muted"),
      font: "11px Consolas, monospace",
      grid: { stroke: css("--border"), width: 1 },
      ticks: { show: false },
    };
    return {
      width: container.clientWidth,
      height: HEIGHT,
      scales: {
        x: { time: false, auto: false },
        y: { range: yRange },
      },
      axes: [
        {
          ...axis,
          size: 28,
          space: () => (axisUnit === "ticks" ? 140 : 90),
          values: (_chart, splits, _axis, _space, step) => splits.map((v) => format(v, step) + (axisUnit === "ticks" ? "" : " s")),
        },
        // A fixed width keeps stacked plots aligned
        {
          ...axis,
          size: 76,
          values: (_chart, splits, _axis, _space, step) => splits.map((v) => format(v, step)),
        },
      ],
      series: [
        { label: "t", value: (_chart, x, _series, i) => formatTime(i === null ? latest[0] : x) },
        ...channels.map((channel, c) => ({
          label: channel.label,
          stroke: css(channel.color),
          width: 1,
          value: (_chart, v, _series, i) => {
            const shown = i === null ? latest[c + 1] : v;
            return Number.isFinite(shown) ? `${Number(shown.toPrecision(6))}` : "-";
          },
        })),
      ],
      cursor: {
        y: false,
        // Updates set the x range, so it would undo uPlot's own drag and double click zoom
        drag: { x: false, y: false, setScale: false },
        bind: { dblclick: () => null },
        sync: { key: syncKey, scales: ["x", null] },
      },
    };
  }

  onMount(() => {
    chart = new uPlot(options(), [[], ...channels.map(() => [])], container);
    observer = new ResizeObserver(() => {
      if (container.clientWidth) {
        chart.setSize({ width: container.clientWidth, height: HEIGHT });
      }
    });
    observer.observe(container);
    schedule();
  });
  onDestroy(() => {
    if (observer) observer.disconnect();
    cancelAnimationFrame(request);
    if (chart) chart.destroy();
  });
</script>

<div bind:this={container} class="plot"></div>
