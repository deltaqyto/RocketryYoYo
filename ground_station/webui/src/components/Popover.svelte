<script>
  let { label, children } = $props();

  let wrapper;
  let open = $state(false);

  function onEscape(event) {
    if (event.key === "Escape") open = false;
  }

  function onPointerDown(event) {
    if (!wrapper.contains(event.target)) open = false;
  }

  // The panel re-mounts its content on every open, so listeners live only while open
  $effect(() => {
    if (!open) return;
    document.addEventListener("pointerdown", onPointerDown);
    document.addEventListener("keydown", onEscape);
    return () => {
      document.removeEventListener("pointerdown", onPointerDown);
      document.removeEventListener("keydown", onEscape);
    };
  });
</script>

<div class="popover" bind:this={wrapper}>
  <button onclick={() => (open = !open)} aria-expanded={open}>
    {label}
  </button>
  {#if open}
    <div class="popover-panel">
      {@render children()}
    </div>
  {/if}
</div>
