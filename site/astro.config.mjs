import { defineConfig } from 'astro/config';
import tailwindcss from '@tailwindcss/vite';

export default defineConfig({
  outDir: './dist',
  vite: {
    plugins: [tailwindcss()],
    esbuild: { target: 'es2022' },
  },
});
