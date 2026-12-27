<script>
  import { onMount } from "svelte";
  import { api, openEventSocket } from "../lib/api.js";
  import { calibProgress, link, pushEvent } from "../lib/stores.js";
  import LinkBar from "../components/LinkBar.svelte";
  import Dashboard from "../components/Dashboard.svelte";
  import Calibration from "../components/Calibration.svelte";
  import ConfigPanel from "../components/ConfigPanel.svelte";
  import Logs from "../components/Logs.svelte";
  import PyroTest from "../components/PyroTest.svelte";
  import Flash from "../components/Flash.svelte";

  const tabs = [
    ["dashboard", "Dashboard"],
    ["calibration", "Calibration"],
    ["config", "Config"],
    ["logs", "Logs"],
    ["pyro", "Pyro Test"],
    ["flash", "Firmware"],
  ];
  let active = "dashboard";

  onMount(() => {
    // Prime the link state, then keep it live over the WebSocket
    api.linkState().then((s) => link.set(s)).catch(() => {});
    openEventSocket((message) => {
      if (message.kind === "link") {
        link.set(message);
      } else if (message.kind === "calib.progress") {
        calibProgress.set(message);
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
    <button class:active={active === id} on:click={() => (active = id)}>{label}</button>
  {/each}
</nav>

{#if active === "dashboard"}
  <Dashboard />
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