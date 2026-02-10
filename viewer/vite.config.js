import { defineConfig } from 'vite'
import { svelte } from '@sveltejs/vite-plugin-svelte'
import tailwindcss from '@tailwindcss/vite';
import wasm from "vite-plugin-wasm";
import topLevelAwait from 'vite-plugin-top-level-await';

// https://vite.dev/config/
export default defineConfig({
  plugins: [wasm(), svelte(), tailwindcss(), topLevelAwait()],
  optimizeDeps: {
    //noDiscovery: true, 
    exclude: ["opencascade.js/dist/opencascade.full.wasm"]
  },
  define: {
    global: 'globalThis',
  },
  server: {
    proxy: {
      '/eval': 'http://localhost:2014',
      '/output': 'http://localhost:2014',
      '/model': 'http://localhost:2014',
    }
  },
  build: {
    rollupOptions: {
      output: {
        manualChunks: {
          'monaco-editor': ['monaco-editor']
        }
      }
    }
  }
})
