import { defineConfig } from "vite";
import { svelte } from "@sveltejs/vite-plugin-svelte";

export default defineConfig({
  plugins: [svelte()],
  server: {
    host: "127.0.0.1",
    port: 5173,
    proxy: {
      "/api": {
        target: "http://127.0.0.1:8383",
        changeOrigin: true,
      },
      "/ws": {
        target: "ws://127.0.0.1:8383",
        ws: true,
      },
    },
  },
  build: {
    outDir: "build",
  },
});
