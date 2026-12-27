<script>
  import { onMount } from "svelte";
  import { api, openEventSocket } from "../lib/api.js";
  import { calibProgress, download, link, pushEvent } from "../lib/stores.js";
  import { ingest, startTelemetry } from "../lib/telemetry/live.js";
  import LinkBar from "../components/LinkBar.svelte";
  import Dashboard from "../components/Dashboard.svelte";
  import Telemetry from "../components/Telemetry.svelte";
  import Calibration from "../components/Calibration.svelte";
  import ConfigPanel from "../components/ConfigPanel.svelte";
  import Logs from "../components/Logs.svelte";
  import PyroTest from "../components/PyroTest.svelte";
  import Flash from "../components/Flash.svelte";

  const tabs = [
    ["dashboard", "Dashboard"],
    ["telemetry", "Telemetry"],
    ["calibration", "Calibration"],
    ["config", "Config"],
    ["logs", "Logs"],
    ["pyro", "Pyro Test"],
    ["flash", "Firmware"],
  ];
  let active = $state("dashboard");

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
  });
</script>

<h1>YoYo Ground Station</h1>
<LinkBar />

<nav class="tabs">
  {#each tabs as [id, label]}
    <button class:active={active === id} onclick={() => (active = id)}>{label}</button>
  {/each}
</nav>

{#if active === "dashboard"}
  <Dashboard ontelemetry={() => (active = "telemetry")} />
{:else if active === "telemetry"}
  <Telemetry />
{:else if active === "calibration"}
  <Calibration />
{:else if active === "config"}
  <ConfigPanel />
{:else if active === "logs"}
  <Logs />
{:else if active === "pyro"}
  <PyroTest />
{:else if active === "flash"}
  <Flash />
{/if}
