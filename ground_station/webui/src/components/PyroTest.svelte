<script>
  import { onMount, onDestroy } from "svelte";
  import { api } from "../lib/api.js";
  import { link } from "../lib/stores.js";

  // Drogue and main drive no channel
  const charges = [
    [0, "Drogue (virtual)"],
    [1, "Main (virtual)"],
    [2, "Yo-yo 1a"],
    [3, "Yo-yo 1b"],
  ];

  // Read back from the board, which leaves the test state by itself
  let inTestState = $state(false);
  let timer = null;
  let charge = $state(2);
  let token = $state("");
  let error = $state("");
  let busy = $state(false);

  // Double confirmation: stage 1 opens the dialog, stage 2 needs an explicit
  // acknowledgement checkbox. The token is only checked by the board.
  let confirmOpen = $state(false);
  let acknowledged = $state(false);

  const canFire = $derived(inTestState && token.trim() !== "" && !busy);

  // Returns true when the call succeeded so callers only mirror state on success.
  async function act(fn) {
    busy = true;
    error = "";
    let ok = false;
    try {
      await fn();
      ok = true;
    } catch (e) {
      error = e.message; // api.js normalizes refusals to "<name> (code ...)" strings
    } finally {
      busy = false;
    }
    return ok;
  }

  async function refreshState() {
    if ($link.state !== "connected") {
      inTestState = false;
    } else {
      try {
        inTestState = (await api.fsmState()).name === "pyro_test";
      } catch {
        inTestState = false;
      }
    }
    if (!inTestState) confirmOpen = false;
  }

  onMount(() => {
    refreshState();
    timer = setInterval(refreshState, 1000);
  });
  onDestroy(() => clearInterval(timer));

  async function setTestMode(enter) {
    await act(() => api.pyroTestMode(enter));
    token = ""; // always disarm the fire flow on a mode change, accepted or not
    await refreshState();
  }

  function askFire() {
    if (!canFire) return;
    acknowledged = false;
    confirmOpen = true;
  }

  async function reallyFire() {
    if (!acknowledged) return;
    confirmOpen = false;
    try {
      await act(() => api.pyroFire(charge, token));
    } finally {
      token = ""; // always disarm the fire field, accepted or not
    }
  }

  async function reset() {
    await act(api.pyroReset);
  }
</script>

<div class="panel">
  <h2>Pyro Test</h2>

  {#if $link.state !== "connected"}
    <p class="muted">Connect the link first.</p>
  {:else}
    <div class="row">
      <strong>State:</strong>
      <span class="badge" class:bad={!inTestState} class:ok={inTestState}>
        {inTestState ? "Pyro Test" : "Normal"}
      </span>
      {#if !inTestState}
        <button onclick={() => setTestMode(true)} disabled={busy}>Enter pyro test state</button>
      {:else}
        <button onclick={() => setTestMode(false)} disabled={busy}>Exit pyro test state</button>
      {/if}
      <button onclick={reset} disabled={busy}>Reset</button>
    </div>

    <div class="row">
      <label>
        Charge
        <select bind:value={charge} disabled={!inTestState}>
          {#each charges as [id, name]}
            <option value={id}>{name}</option>
          {/each}
        </select>
      </label>
      <label>
        Confirm token
        <input
          type="text"
          bind:value={token}
          placeholder="Type the token the board expects"
          disabled={!inTestState}
          size="20"
        />
      </label>
      <button class="danger" onclick={askFire} disabled={!canFire}>Fire</button>
    </div>
  {/if}

  {#if error}
    <p class="error">{error}</p>
  {/if}
</div>

{#if confirmOpen}
  <!-- Stage 2 of the double confirmation -->
  <div class="panel" style="border-color: var(--bad)">
    <h2>Confirm fire - {charges.find(([id]) => id === charge)[1]}</h2>
    <p class="error">
      This sends a fire command to a real charge. There is no way to take it back.
    </p>
    <div class="row">
      <label>
        <input type="checkbox" bind:checked={acknowledged} />
        I understand this fires the charge for real
      </label>
    </div>
    <div class="row">
      <button class="danger" onclick={reallyFire} disabled={!acknowledged}>Confirm fire</button>
      <button onclick={() => (confirmOpen = false)}>Cancel</button>
    </div>
  </div>
{/if}
