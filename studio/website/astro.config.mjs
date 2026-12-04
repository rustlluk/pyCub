import tailwindcss from "@tailwindcss/vite";
import { defineConfig } from "astro/config";
import mdx from "@astrojs/mdx";
import sitemap from "@astrojs/sitemap";
import { mkdtempSync, readdirSync, rmSync, symlinkSync } from "node:fs";
import { tmpdir } from "node:os";
import { fileURLToPath, pathToFileURL } from "node:url";
import path from "path";
import { loadEnv } from "vite";
import { packagePresentations } from "../presentations/package.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const env = loadEnv(process.env.NODE_ENV ?? "production", process.cwd(), "PUBLIC_");
const siteUrl =
  process.env.PUBLIC_SITE_URL || env.PUBLIC_SITE_URL || "https://pycub.lukasrustler.cz";
let devPublicDir;

export default defineConfig({
  site: siteUrl,
  base: "/",
  envPrefix: "PUBLIC_",
  i18n: {
    defaultLocale: "en",
    locales: ["en", "cs"],
    routing: {
      prefixDefaultLocale: false,
    },
  },
  vite: {
    plugins: [tailwindcss()],
    resolve: {
      alias: {
        "@": path.resolve(__dirname, "./src"),
      },
    },
  },
  server: {
    port: 5200,
  },
  integrations: [
    {
      name: "pycub-presentations",
      hooks: {
        "astro:build:done": ({ dir }) => {
          packagePresentations(new URL("presentations/", dir));
        },
        "astro:config:setup": ({ command, config, updateConfig }) => {
          if (command !== "dev") return;
          devPublicDir = mkdtempSync(path.join(tmpdir(), "pycub-studio-public-"));
          try {
            const publicDir = fileURLToPath(config.publicDir);
            for (const entry of readdirSync(publicDir, { withFileTypes: true })) {
              symlinkSync(
                path.join(publicDir, entry.name),
                path.join(devPublicDir, entry.name),
                entry.isDirectory() ? "junction" : "file",
              );
            }
            packagePresentations(path.join(devPublicDir, "presentations"));
            updateConfig({ publicDir: pathToFileURL(devPublicDir + path.sep) });
          } catch (error) {
            rmSync(devPublicDir, { recursive: true, force: true });
            throw error;
          }
        },
        "astro:server:setup": ({ server }) => {
          // Vite matches public files by their explicit paths.
          server.middlewares.use((request, _response, next) => {
            request.url = request.url?.replace(/^\/presentations\/(?=\?|$)/, "/presentations/index.html");
            next();
          });
        },
        "astro:server:done": () => {
          if (devPublicDir) rmSync(devPublicDir, { recursive: true, force: true });
        },
      },
    },
    mdx(),
    sitemap({
      i18n: {
        defaultLocale: "en",
        locales: {
          en: "en-US",
          cs: "cs-CZ",
        },
      },
    }),
  ],
});
