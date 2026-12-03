import path from 'node:path'
import tailwindcss from '@tailwindcss/vite'
import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

// The dashboard (dashboard.py, Flask on :5000) serves the build from web/dist.
// `npm run dev` proxies every API route to it for live development.
const API = ['/api', '/telemetry', '/delivery', '/tuning', '/ffb', '/vehicle_tuning', '/season',
  '/daycycle', '/windows', '/drones', '/shutdown', '/signal', '/keybinds', '/sessions', '/download', '/rl']

export default defineConfig({
  plugins: [react(), tailwindcss()],
  resolve: { alias: { '@': path.resolve(__dirname, './src') } },
  server: { proxy: Object.fromEntries(API.map((p) => [p, 'http://localhost:5000'])) },
  // four pages: the dashboard, the Paper 1 / Paper 2 results pages (/paper1, /paper2) and the
  // research page (/research: run, compare and export every study)
  // 4 ページ：ダッシュボード、Paper 1・2 結果ページ、研究ページ（/research）
  build: { outDir: 'dist', emptyOutDir: true, chunkSizeWarningLimit: 1500,
    rollupOptions: { input: { main: path.resolve(__dirname, 'index.html'), paper1: path.resolve(__dirname, 'paper1.html'),
      paper2: path.resolve(__dirname, 'paper2.html'), research: path.resolve(__dirname, 'research.html') } } },
})
