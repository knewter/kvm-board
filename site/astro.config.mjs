import { defineConfig } from 'astro/config';
import tailwindcss from '@tailwindcss/vite';

export default defineConfig({
  outDir: './dist',
  vite: {
    plugins: [tailwindcss()],
    server: {
      // DaisyUI with 17 themes takes >60s to process on first load
      timeout: 120000,
    },
  },
});
