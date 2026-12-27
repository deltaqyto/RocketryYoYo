<script>
  import { onMount, onDestroy } from "svelte";
  import { api } from "../lib/api.js";

  let boards = { consoles: [], dfu: [], dfu_util: true, busy: false };
  let selected = "";
  let source = "flight"; // "flight", "ground" or "file"
  let file = null; // {name, b64, role}
  let override = false;
  let job = null;
  let timer = null;
  let error = "";
  let loading = false;

  // Capitalize a protocol-supplied word for display
  function cap(s) {
    return s ? s.charAt(0).toUpperCase() + s.slice(1) : s;
  }

  $: targets = [
    ...boards.consoles.map((c) => ({
      key: `console:${c.port}`,
      label: `${c.port} — ${c.role ? `${cap(c.role)} board` : "Role unknown"} (${c.serial || "no serial"})`,
      role: c.role,
      body: { kind: "console", port: c.port, serial: c.serial },
    })),
    ...boards.dfu.map((d) => ({
      key: `dfu:${d.serial || d.path}`,
      label: `DFU device ${d.serial || d.path} — Role unknown`,
      role: null,
      body: { kind: "dfu", serial: d.serial, path: d.path },
    })),
  ];
  $: target = targets.find((t) => t.key === selected) || null;
  $: imageRole = source === "file" ? file && file.role : source;
  $: needsOverride = !!target && (source !== "file" || !!file) && (!imageRole || target.role !== imageRole);
  // An override covers one pairing of image and board only
  $: targetRole = target && target.role;
  $: selected, imageRole, targetRole, file, (override = false);
  $: running = !!job && job.running;
  $: ready = !running && (source !== "file" || !!file);

  async function refresh() {
    loading = true;
    error = "";
    try {
      boards = await api.boards();
    } catch (e) {
      error = e.message;
    } finally {
      loading = false;
    }
  }

  async function poll() {
    try {
      const wasRunning = running;
      job = await api.flashJob();
      if (job && job.running) {
        timer = setTimeout(poll, 700);
      } else if (wasRunning) {
        await refresh();
      }
    } catch (e) {
      error = e.message;
      timer = setTimeout(poll, 2000);
    }
  }

  async function pickFile(event) {
    const chosen = event.target.files[0];
    if (!chosen) {
      file = null;
      return;
    }
    const bytes = new Uint8Array(await chosen.arrayBuffer());
    let text = "";
    for (let i = 0; i < bytes.length; i += 0x8000) {
      text += String.fromCharCode(...bytes.subarray(i, i + 0x8000));
    }
    const match = text.match(/YOYO_IMAGE_ROLE=(flight|ground)\x00/);
    file = { name: chosen.name, b64: btoa(text), role: match ? match[1] : null };
  }

  async function start(flash) {
    error = "";
    const body = { override };
    if (flash) body.target = target.body;
    if (source === "file") body.file_b64 = file.b64;
    else body.build_role = source;
    try {
      job = await api.flashStart(body);
      clearTimeout(timer);
      timer = setTimeout(poll, 700);
    } catch (e) {
      error = e.message;
    }
  }

  onMount(async () => {
    await poll();
    await refresh();
  });
  onDestroy(() => clearTimeout(timer));
</script>

<div class="panel">
  <h2>Firmware</h2>

  <div class="row">
    <label>
      Board
      <select bind:value={selected} disabled={running}>
        <option value="">None selected</option>
        {#each targets as t (t.key)}
          <option value={t.key}>{t.label}</option>
        {/each}
      </select>
    </label>
    <button on:click={refresh} disabled={loading || running}>Refresh</button>
  </div>
  {#if !boards.dfu_util}
    <p class="error">dfu-util is not installed, so nothing can be flashed. Run tools\install.bat.</p>
  {/if}
  <p class="muted">
    To manually enter boot mode: <br>
    Slide board boot switch to the left, <br>
    Press the board reset button (left of the boot switch), <br>
    Then press the refresh button on this page.
  </p>

  <div class="row">
    <label>
      Image
      <select bind:value={source} disabled={running}>
        <option value="flight">Build flight board firmware</option>
        <option value="ground">Build ground board firmware</option>
        <option value="file">A .bin file</option>
      </select>
    </label>
    {#if source === "file"}
      <input type="file" accept=".bin" on:change={pickFile} disabled={running} />
      {#if file}
        <span class="muted">{file.name}: {file.role ? `${cap(file.role)} board image` : "Board not stated"}</span>
      {/if}
    {/if}
  </div>

  {#if needsOverride}
    <div class="row">
      <label class="error">
        <input type="checkbox" bind:checked={override} disabled={running} />
        {#if !imageRole}
          Override: this file does not say which board it is for. Flash it anyway
        {:else if !target.role}
          Override: the board's role cannot be read. Flash {cap(imageRole)} software to it anyway
        {:else}
          Override: put {cap(imageRole)} software on the {cap(target.role)} board
        {/if}
      </label>
    </div>
  {/if}

  <div class="row">
    <button on:click={() => start(true)} disabled={!ready || !target || !boards.dfu_util || (needsOverride && !override)}>
      {source === "file" ? "Flash" : "Build and flash"}
    </button>
    {#if source !== "file"}
      <button on:click={() => start(false)} disabled={!ready}>Build only</button>
    {/if}
  </div>

  {#if error}
    <p class="error">{error}</p>
  {/if}
</div>

{#if job}
  <div class="panel">
    <div class="row">
      <span class="badge" class:warn={job.running} class:ok={!job.running && job.ok} class:bad={!job.running && !job.ok}>
        {job.running ? cap(job.stage) : job.ok ? "Done" : "Failed"}
      </span>
      <span class:error={!job.running && !job.ok}>{job.message}</span>
    </div>
    <pre class="mono log">{job.log.join("\n")}</pre>
  </div>
{/if}

<style>
  .log {
    max-height: 18rem;
    overflow: auto;
    white-space: pre-wrap;
  }
</style>
