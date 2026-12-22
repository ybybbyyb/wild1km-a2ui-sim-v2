import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'
export default defineConfig({
  plugins: [react()],
  server: {host:'127.0.0.1', port:5494, strictPort:true},
  preview: {host:'127.0.0.1', port:5494, strictPort:true},
  build: {rollupOptions:{ input:{main:'index.html',trench_candidate:'trench_candidate.html'} }}
})
