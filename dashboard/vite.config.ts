/// <reference types="vitest" />
import { defineConfig } from "vite";
import react from "@vitejs/plugin-react-swc";
import path from "path";

// The built dashboard goes straight to robot/dashboard/, where robot_hub.py serves it.
// During development (npm run dev) the API calls are passed to a running robot: ROBOT=http://ROBOT-IP:5000
const robot = process.env.ROBOT ?? "http://localhost:5000";

export default defineConfig({
  base: "./",
  plugins: [react()],
  resolve: {
    alias: { "@": path.resolve(__dirname, "./src") },
  },
  server: {
    port: 8081,
    proxy: { "/api": robot, "/hub": robot },
  },
  build: {
    outDir: "../robot/dashboard",
    emptyOutDir: true,
    assetsInlineLimit: 0,
  },
  test: {
    environment: "node",
  },
});
