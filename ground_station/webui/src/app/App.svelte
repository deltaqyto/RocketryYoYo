<script>
  import { onMount } from "svelte";
  import { api, openEventSocket } from "../lib/api.js";
  import { calibProgress, download, link, pushEvent } from "../lib/stores.js";
  import { ingest, startTelemetry } from "../lib/telemetry/live.js";
  import { startStatusPolling } from "../lib/status.js";
  import TopBar from "../components/TopBar.svelte";
  import Sidebar from "../components/Sidebar.svelte";
  import SubscribePanel from "../components/telemetry/SubscribePanel.svelte";
  import Dashboard from "../components/Dashboard.svelte";
  import Telemetry from "../components/Telemetry.svelte";
  import Calibration from "../components/Calibration.svelte";
  import ConfigPanel from "../components/ConfigPanel.svelte";
  import Logs from "../components/Logs.svelte";
  import PyroTest from "../components/PyroTest.svelte";
  import Flash from "../components/Flash.svelte";

  let page = $state("dashboard");

  onMount(() => {
    // Prime the link state, then keep it live over the WebSocket
    api.linkState().then((s) => link.set(s)).catch(() => {});
    api.downloadState().then((s) => download.set(s)).catch(() => {});
    startTelemetry();
    openEventSocket((message) => {
      if (message.kind === "telemetry") {
        ingest(message);
      } else if (message.kind === "link") {
        link.set(message);
      } else if (message.kind === "calib.progress") {
        calibProgress.set(message);
      } else if (message.kind === "bulk_progress") {
        download.set(message);
      } else {
        pushEvent(message);
      }
    });
    startStatusPolling();
  });
</script>

<div class="shell">
  <div class="top">
    <TopBar active={page} onNavigate={(id) => (page = id)} />
  </div>

  {#snippet telemetryControls()}
    <SubscribePanel />
  {/snippet}

  <Sidebar controls={page === "telemetry" ? telemetryControls : undefined} />

  <main class="main">
    {#if page === "dashboard"}
      <Dashboard />
    {:else if page === "telemetry"}
      <Telemetry />
    {:else if page === "calibration"}
      <Calibration />
    {:else if page === "config"}
      <ConfigPanel />
    {:else if page === "logs"}
      <Logs />
    {:else if page === "pyro"}
      <PyroTest />
    {:else if page === "flash"}
      <Flash />
    {/if}
  </main>
</div>
