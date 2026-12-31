<script>
  /**
   * @file SubscribePanel.svelte
   * @brief Plots popover body - per-plot raw and derived checkboxes, applied on every change
   */
  import { DERIVED_WINDOWS, link, plotSelection, stream } from "../../lib/stores.js";
  import { subscribe } from "../../lib/telemetry/live.js";
  import { PLOTS, avgId, baseId, typesFor } from "../../lib/telemetry/plots.js";
  import { SOURCES } from "../../lib/telemetry/sources.js";

  // Section disclosure state; collapsed sections carry a selection count
  let openSections = $state(Object.fromEntries(SOURCES.map((s) => [s.type, true])));

  function sectionCount(source) {
    const plotIds = new Set(PLOTS.filter((plot) => plot.type === source.type).map((plot) => plot.id));
    return new Set($plotSelection.map(baseId).filter((id) => plotIds.has(id))).size;
  }

  // Compare record types as sorted sets, so applying an unchanged set is skipped
  function sameTypeSet(a, b) {
    const key = (types) => [...types].sort((p, q) => p - q).join();
    return key(a) === key(b);
  }

  // While disconnected, only the stored choice is updated
  function commit(next) {
    plotSelection.set(next);
    if ($link.state !== "connected") return;
    const types = typesFor(next);
    // Re-subscribing for an identical type set would needlessly reset frontend stats
    if (!sameTypeSet(types, $stream.sources)) subscribe(types);
  }

  // Toggles are explicit rather than bind:group so whole groups can be added or cleared
  function toggleEntry(id, checked) {
    const next = [...$plotSelection];
    if (checked && !next.includes(id)) next.push(id);
    const at = next.indexOf(id);
    if (!checked && at >= 0) next.splice(at, 1);
    commit(next);
  }

  // A subsection's entries are its bare id plus every derived window entry
  function entryIds(plot) {
    return [plot.id, ...DERIVED_WINDOWS.map((w) => avgId(plot.id, w))];
  }

  // Parent ticks when any of its entries is selected; unticking it removes the whole subsection
  function togglePlot(plot, checked) {
    const ids = entryIds(plot);
    const next = $plotSelection.filter((id) => !ids.includes(id));
    if (checked) {
      next.push(plot.id);
      // Ticking the parent selects the raw plot and its first window, nothing else
      if (DERIVED_WINDOWS.length) {
        next.push(avgId(plot.id, DERIVED_WINDOWS[0]));
      }
    }
    commit(next);
  }
</script>

<p class="muted">Tick the plots to stream.</p>

<div class="plot-list">
  {#each SOURCES as source (source.type)}
    {@const plots = PLOTS.filter((plot) => plot.type === source.type)}
    {#if plots.length}
      <details bind:open={openSections[source.type]}>
        <summary>
          {source.name}
          {#if !openSections[source.type]}
            <span class="count">{sectionCount(source)} selected</span>
          {/if}
        </summary>
        {#each plots as plot (plot.id)}
          {@const ids = entryIds(plot)}
          {@const shown = $plotSelection.filter((id) => ids.includes(id)).length}
          <details class="plot">
            <summary>
              <!-- stopPropagation keeps clicking the checkbox from also toggling the details enclosing it -->
              <input
                type="checkbox"
                aria-label={plot.title}
                checked={ids.some((id) => $plotSelection.includes(id))}
                onclick={(e) => e.stopPropagation()}
                onchange={(e) => togglePlot(plot, e.currentTarget.checked)}
              />
              {plot.title}
              {#if shown}
                <span class="count">{shown} shown</span>
              {/if}
            </summary>
            <div class="children">
              <label>
                <input type="checkbox" checked={$plotSelection.includes(plot.id)} onclick={(e) => e.stopPropagation()} onchange={(e) => toggleEntry(plot.id, e.currentTarget.checked)} />
                Unfiltered
              </label>
              {#each DERIVED_WINDOWS as w (w)}
                {@const id = avgId(plot.id, w)}
                <label class="child">
                  <input type="checkbox" checked={$plotSelection.includes(id)} onclick={(e) => e.stopPropagation()} onchange={(e) => toggleEntry(id, e.currentTarget.checked)} />
                  {w} s avg
                </label>
              {/each}
            </div>
          </details>
        {/each}
      </details>
    {/if}
  {/each}
</div>

<style>
  .plot-list label {
    display: flex;
    align-items: center;
    gap: 0.4rem;
    margin-right: 0;
    color: var(--text);
  }

  .plot-list summary {
    display: flex;
    align-items: center;
    gap: 0.5rem;
    cursor: pointer;
    color: var(--text);
  }

  /* Group and plot headers inside summaries carry a quiet selection count */
  .plot-list .count {
    color: var(--muted);
    font-size: 0.8rem;
  }

  .plot-list details.plot > summary {
    font-size: 0.85rem;
  }

  /* Derived entries sit under the parent checkbox, indented and muted */
  .plot-list .children {
    padding-left: 1.4rem;
  }

  .plot-list label.child {
    color: var(--muted);
  }
</style>
