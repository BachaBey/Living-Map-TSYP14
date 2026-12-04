import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

// base './' so the built app works from any folder of a web server (dist/ can be copied anywhere)
export default defineConfig({
  plugins: [react()],
  base: './',
  build: { chunkSizeWarningLimit: 1600 },  // three.js + MQTT in one bundle is expected
});
