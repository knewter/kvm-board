import { defineConfig } from 'astro/config';
import tailwindcss from '@tailwindcss/vite';

export default defineConfig({
  outDir: './dist',
  vite: {
    plugins: [tailwindcss()],
    server: {
      proxy: {
        '/api': 'http://localhost:8080',
        '/ws': { target: 'ws://localhost:8080', ws: true },
        '/rtc': { target: 'http://localhost:1984', rewrite: (path: string) => path.replace(/^\/rtc/, '') },
      },
    },
  },
});
