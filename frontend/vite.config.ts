import fs from "node:fs";
import path from "node:path";
import { defineConfig } from "vite";
import type { Plugin } from "vite";

function stampServiceWorkerVersion(): Plugin {
  return {
    name: "stamp-sw-version",
    closeBundle() {
      const swPath = path.resolve(process.cwd(), "dist/sw.js");
      if (!fs.existsSync(swPath)) return;
      const raw = fs.readFileSync(swPath, "utf-8");
      const version = (process.env.GITHUB_SHA || "").slice(0, 8) || String(Date.now());
      fs.writeFileSync(swPath, raw.replace("__BUILD_VERSION__", version), "utf-8");
    },
  };
}

export default defineConfig({
  base: "./",
  server: {
    port: 5173,
    host: true,
  },
  build: {
    outDir: "dist",
    sourcemap: false,
  },
  plugins: [stampServiceWorkerVersion()],
});
