<script>
  import { onMount } from "svelte";
  import { api } from "../lib/api.js";
  import { link } from "../lib/stores.js";

  let port = $state("");
  let busy = $state(false);
  let error = $state("");
  let consoles = $state.raw([]);

  // Capitalize a protocol-supplied word for display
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

  const connected = $derived($link.state === "connected");
  const mismatch = $derived(
    connected &&
      $link.peer &&
      $link.local &&
      ($link.peer.version !== $link.local.protocol_version ||
        $link.peer.enum_layout_id !== $link.local.enum_layout_id)
  );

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

<div class="panel">
  <div class="row">
    <strong>Link:</strong>
    <span
      class="badge"
      class:ok={connected}
      class:bad={$link.state === "error" || $link.state === "disconnected"}
      class:warn={$link.state === "connecting"}
    >
      {cap($link.state)}
    </span>
    {#if $link.port}
      <span class="muted">on {$link.port}</span>
    {/if}
    {#if connected && $link.peer}
      <span class="muted">
        Board: protocol v{$link.peer.version}, layout {$link.peer.enum_layout_id}
      </span>
    {:else if connected}
      <span class="badge warn">Ground board, no flight board linked</span>
    {/if}
  </div>

  {#if mismatch}
    <p class="error">
      PROTOCOL MISMATCH: the board and this station disagree on the protocol version
      or enum layout. There is no compatibility across versions - update one side.
    </p>
  {/if}

  <div class="row">
    <select bind:value={port} disabled={connected}>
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

  {#if error}
    <p class="error">{error}</p>
  {/if}
</div>
