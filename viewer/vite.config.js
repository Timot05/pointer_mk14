import { defineConfig } from 'vite'
import { svelte } from '@sveltejs/vite-plugin-svelte'
import tailwindcss from '@tailwindcss/vite';
import wasm from "vite-plugin-wasm";
import topLevelAwait from 'vite-plugin-top-level-await';
import fs from 'fs';
import path from 'path';

function dekWatcher() {
  const filePath = process.env.WATCH;
  if (!filePath) return { name: 'dek-watcher' };
  const resolved = path.resolve(filePath);
  return {
    name: 'dek-watcher',
    configureServer(server) {
      server.watcher.add(resolved);
      server.watcher.on('change', (changedPath) => {
        if (path.resolve(changedPath) !== resolved) return;
        try {
          const content = fs.readFileSync(resolved, 'utf-8');
          server.ws.send({ type: 'custom', event: 'dek-update', data: { content } });
          console.log('dek-watcher: pushed update');
        } catch (e) { console.warn('dek-watcher: failed to read', resolved, e); }
      });
      console.log(`dek-watcher: watching ${resolved}`);
    }
  };
}

// https://vite.dev/config/
export default defineConfig({
  plugins: [wasm(), svelte(), tailwindcss(), topLevelAwait(), dekWatcher()],
  optimizeDeps: {
    //noDiscovery: true, 
    exclude: ["opencascade.js/dist/opencascade.full.wasm"]
  },
  define: {
    global: 'globalThis',
  },
  server: {},
  build: {
    assetsDir: '_app'
  }
})
