<script>
  import { onMount } from "svelte";
  import { api } from "../lib/api.js";
  import { events, link } from "../lib/stores.js";

  let { active, onNavigate } = $props();

  const tabs = [
    ["dashboard", "Dashboard"],
    ["telemetry", "Telemetry"],
    ["calibration", "Calibration"],
    ["config", "Config"],
    ["logs", "Logs"],
    ["pyro", "Pyro Test"],
    ["flash", "Firmware"],
  ];

  const connected = $derived($link.state === "connected");
  const eventCount = $derived($events.length);

  // Board select and connect controls
  let port = $state("");
  let busy = $state(false);
  let error = $state("");
  let consoles = $state.raw([]);

  function cap(s) {
    return s ? s.charAt(0).toUpperCase() + s.slice(1) : s;
  }

  async function listBoards() {
    try {
      consoles = (await api.boards()).consoles;
      if (!consoles.some((c) => c.port === port)) port = "";
    } catch (e) {
      error = e.message;
    }
  }

  onMount(listBoards);

  async function connect() {
    busy = true;
    error = "";
    try {
      const s = await api.connect(port || null);
      link.set(s);
    } catch (e) {
      error = e.message;
      try {
        link.set(await api.linkState());
      } catch {
        /* ignore */
      }
    } finally {
      busy = false;
    }
  }

  async function disconnect() {
    busy = true;
    error = "";
    try {
      link.set(await api.disconnect());
    } catch (e) {
      error = e.message;
    } finally {
      busy = false;
    }
  }
</script>

<header class="topbar">
  <div class="nav-row">
    <nav class="tabs">
      {#each tabs as [id, label]}
        <button class={active === id ? 'active' : ''} onclick={() => onNavigate(id)}>{label}</button>
      {/each}
    </nav>

    <div class="nav-right">
      <button class="events" onclick={() => onNavigate("dashboard")}>
        Events{#if eventCount}<span class="count">{eventCount}</span>{/if}
      </button>

      <span class="sep"></span>

      <div class="link-controls">
      <select bind:value={port} disabled={connected || busy}>
        <option value="">Attached board</option>
        {#each consoles as c (c.port)}
          <option value={c.port}>{c.port} - {c.role ? `${cap(c.role)} board` : "Role unknown"}</option>
        {/each}
      </select>
      <button onclick={listBoards} disabled={busy || connected}>Refresh</button>
      {#if !connected}
        <button onclick={connect} disabled={busy}>Connect</button>
      {:else}
        <button onclick={disconnect} disabled={busy}>Disconnect</button>
      {/if}
      </div>
    </div>
  </div>

  <div class="status-row">
    <div class="link-status">
      <span class="badge {connected ? 'ok' : ''} {$link.state === 'error' || $link.state === 'disconnected' ? 'bad' : ''} {$link.state === 'connecting' ? 'warn' : ''}">
        {cap($link.state)}
      </span>
      {#if $link.port}
        <span class="muted">on {$link.port}</span>
      {/if}
      {#if connected && $link.peer}
        <span class="muted">
          protocol {$link.peer.version}, layout {$link.peer.enum_layout_id}
        </span>
      {:else if connected}
        <span class="badge warn">Ground board, no flight board linked</span>
      {/if}
      {#if error}
        <span class="error">{error}</span>
      {/if}
    </div>
  </div>
</header>

<style>
  .topbar {
    display: flex;
    flex-direction: column;
    gap: 0.5rem;
    padding: 0.5rem 1rem 0.6rem;
    margin-bottom: 0.9rem;
    border-bottom: 1px solid var(--border);
    background: var(--panel);
  }

  .nav-row,
  .status-row {
    display: flex;
    align-items: center;
    gap: 1rem;
    flex-wrap: wrap;
  }

  /* The bar itself ends with a border, so the tabs do not need their own */
  .nav-row nav.tabs {
    margin-bottom: 0;
    border-bottom: none;
    padding-bottom: 0;
  }

  /* Everything global packs against the right edge of the bar */
  .nav-right,
  .link-status {
    display: flex;
    align-items: center;
    gap: 0.6rem;
    flex-wrap: wrap;
    margin-left: auto;
  }

  /* Vertical rule between the events button and the connection system */
  .sep {
    width: 1px;
    align-self: stretch;
    background: var(--border);
  }

  button.events {
    display: inline-flex;
    align-items: center;
    gap: 0.4rem;
    border-radius: 10px;
    padding: 0.2rem 0.7rem;
    font-size: 0.85rem;
  }

  .count {
    min-width: 1.2rem;
    padding: 0 0.3rem;
    border-radius: 8px;
    background: var(--accent);
    color: var(--bg);
    font-size: 0.75rem;
    font-weight: 600;
    text-align: center;
  }
</style>
