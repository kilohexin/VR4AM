import basicSsl from '@vitejs/plugin-basic-ssl';
import {defineConfig, type Connect, type Plugin, type ProxyOptions} from 'vite';

function proxy(prefix: string, port: number, ws = false): ProxyOptions {
  return {target: `http://127.0.0.1:${port}`, ws, rewrite: path => path.slice(prefix.length)};
}

// Explicit UI selection. The browser cannot supply an SDK address or change
// the scope of the already-started real service.
const docker = '/teleop/docker';
const real = '/teleop/real';

type TeleopRequest = Parameters<Connect.NextHandleFunction>[0] & {url?: string; method?: string};

export const redirectLegacyTeleopPage = (
  request: TeleopRequest,
  response: Parameters<Connect.NextHandleFunction>[1],
  next: Parameters<Connect.NextHandleFunction>[2],
): void => {
  const path = request.url?.split('?', 1)[0].replace(/\/$/, '');
  const destination = path === docker ? '/?mode=docker' : path === real ? '/?mode=real'
    : path === '/teleop' ? '/' : null;
  if (!destination || (request.method !== 'GET' && request.method !== 'HEAD')) {
    next();
    return;
  }
  response.writeHead(307, {Location: destination, 'Cache-Control': 'no-store'});
  response.end();
};

const originalEntry: Plugin = {
  name: 'teleop-legacy-bookmarks',
  configureServer(server) {
    server.middlewares.use(redirectLegacyTeleopPage);
  },
  configurePreviewServer(server) {
    server.middlewares.use(redirectLegacyTeleopPage);
  },
};

const routes = {
  [`${docker}/ws/v1/teleop`]: proxy(docker, 8780, true),
  [`${docker}/simulation/sweep-settings`]: proxy(docker, 8780),
  [`${real}/ws/v1/teleop`]: proxy(real, 8769, true),
  [`${real}/control/sweep-settings`]: proxy(real, 8769),
};

export default defineConfig({
  define: {'import.meta.env.VITE_UNIFIED_TELEOP': true},
  plugins: [basicSsl(), originalEntry],
  server: {https: {}, proxy: routes},
  preview: {https: {}, proxy: routes},
});
