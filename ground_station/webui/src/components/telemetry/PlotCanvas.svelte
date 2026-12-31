<script>
  /**
   * @file PlotCanvas.svelte
   * @brief One time-series plot of a RingSeries over a given time range
   */
  import { onMount, onDestroy } from "svelte";
  import uPlot from "uplot";
  import "uplot/dist/uPlot.min.css";

  let {
    series = null, // RingSeries, or null before its first sample
    channels = [], // [{column, label, color}]
    overlays = [], // [{series, channels}], each drawn dashed alongside the raw ones
    startUs = 0,
    endUs = 0,
    epochMs = null, // wall clock at time zero, if known
    revision = 0, // change it to redraw after `series` is mutated
    syncKey = "plots", // plots sharing a key share a crosshair
  } = $props();

  const HEIGHT = 160;

  let container;
  let chart = null;
  let builtKey = ""; // signature the current chart was created with
  let request = 0;
  let observer = null;
  let latest = []; // newest x and channel values in range

  // Chart x values are seconds
  function toX(timeUs) {
    return timeUs * 1e-6;
  }

  function toUs(x) {
    return x * 1e6;
  }

  // Three decimals, kept visible: toFixed does not drop the trailing zeros the way a plain number-to-string would
  function formatValue(v) {
    if (!Number.isFinite(v)) return "-";
    return v.toFixed(3);
  }

  // Enough decimals to tell apart values `step` apart
  function format(v, step) {
    const decimals = Math.min(6, Math.max(0, -Math.floor(Math.log10(step))));
    return v.toFixed(decimals);
  }

  function formatTime(x) {
    // The first draw precedes the first update
    if (!Number.isFinite(x)) return "-";
    let text = `${x.toFixed(3)} s`;
    if (epochMs !== null) {
      text += ` | ${new Date(epochMs + toUs(x) / 1000).toLocaleTimeString()}`;
    }
    return text;
  }

  // Rows in range as uPlot columns. null breaks a line, undefined is skipped over
  function collect() {
    // Column layout is [x, raw channels, overlay channels flattened in overlay order]
    const rings = overlays.map((overlay) => ({
      series: overlay.series,
      channels: overlay.channels,
      // A column missing from the ring resolves to -1 and stays empty
      columns: overlay.channels.map((channel) => (overlay.series ? overlay.series.column(channel.column) : -1)),
      hit: 0,
    }));
    const data = [[], ...channels.map(() => []), ...overlays.flatMap((overlay) => overlay.channels.map(() => []))];
    latest = [toX(endUs), ...channels.map(() => NaN), ...overlays.flatMap((overlay) => overlay.channels.map(() => NaN))];
    if (!series) return data;
    // One row beyond each edge, so traces run off the plot
    const from = Math.max(0, series.lowerBound(startUs) - 1);
    const to = Math.min(series.length, series.lowerBound(endUs) + 1);
    const columns = channels.map((channel) => series.column(channel.column));
    // Data column of each ring's first channel
    const offsets = [];
    let offset = channels.length;
    for (const ring of rings) {
      offsets.push(offset);
      offset += ring.columns.length;
    }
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
      // Each ring keeps its own cursor so it picks up the newest sample at or before t
      rings.forEach((ring, k) => {
        ring.channels.forEach((channel, c) => {
          let v;
          const column = ring.columns[c];
          if (column >= 0) {
            while (ring.hit < ring.series.length && ring.series.time(ring.hit) <= t) ring.hit += 1;
            if (ring.hit > 0) v = ring.series.value(column, ring.hit - 1);
          }
          const scaled = Number.isFinite(v) ? v * (channel.scale ?? 1) : undefined;
          const at = offsets[k] + 1 + c;
          data[at].push(scaled);
          if (scaled !== undefined && t <= endUs) latest[at] = scaled;
        });
      });
    }
    return data;
  }

  // Series labels and counts are fixed at creation, so any change in either means a fresh chart
  function legendKey() {
    return JSON.stringify({ raw: channels.map((channel) => channel.label), avg: overlays.flatMap((overlay) => overlay.channels.map((channel) => channel.label)) });
  }

  function create() {
    if (chart) chart.destroy();
    builtKey = legendKey();
    chart = new uPlot(options(), [[], ...channels.map(() => []), ...overlays.flatMap((overlay) => overlay.channels.map(() => []))], container);
  }

  function update() {
    if (!chart) return;
    const data = collect();
    if (legendKey() !== builtKey) create();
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
    overlays;
    startUs;
    endUs;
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
          space: () => 90,
          values: (_chart, splits, _axis, _space, step) => splits.map((v) => format(v, step) + " s"),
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
          value: (_chart, v, _series, i) => formatValue(i === null ? latest[c + 1] : v),
        })),
        ...overlays.flatMap((overlay) => overlay.channels).map((channel, c) => ({
          label: channel.label,
          stroke: css(channel.color),
          width: 1,
          // Dashed so computed averages read apart from board data
          dash: [5, 3],
          value: (_chart, v, _series, i) => formatValue(i === null ? latest[channels.length + 1 + c] : v),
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
    create();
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
