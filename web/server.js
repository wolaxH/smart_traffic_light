// Local web server for the smart-traffic simulation.
//  - serves the 3D web app from ./public
//  - forwards /api/* to the signal controller: either ../pico/Final/main.py running
//    on this laptop (python main.py -> localhost:8080) or the real Pico 2 W
//
// Usage:
//   node server.js                      -> controller at http://localhost:8080
//   node server.js --pico 192.168.1.50  -> forwards to the real Pico
//   PICO_URL=http://192.168.1.50 node server.js
// The target can also be changed at runtime from the web UI.

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const PORT = Number(process.env.PORT) || 3000;
const PICO_TIMEOUT_MS = 1500;

const LOCAL_CONTROLLER = 'http://localhost:8080';

function normalizeTarget(t) {
  if (!t || t === 'local') return LOCAL_CONTROLLER;
  t = String(t).trim().replace(/\/+$/, '');
  if (!/^https?:\/\//.test(t)) t = 'http://' + t;
  return t;
}

const argIdx = process.argv.indexOf('--pico');
let target = normalizeTarget(argIdx > -1 ? process.argv[argIdx + 1] : process.env.PICO_URL);

const STATIC_ROOTS = {
  '/vendor/three/': path.join(__dirname, 'node_modules', 'three'),
  '/': path.join(__dirname, 'public'),
};
const MIME = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8', '.json': 'application/json', '.png': 'image/png',
  '.svg': 'image/svg+xml', '.ico': 'image/x-icon',
};

function sendJson(res, code, obj) {
  res.writeHead(code, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' });
  res.end(JSON.stringify(obj));
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    let data = '';
    req.on('data', c => { data += c; if (data.length > 1e6) req.destroy(); });
    req.on('end', () => resolve(data));
    req.on('error', reject);
  });
}

function parseJson(s) { try { return s ? JSON.parse(s) : {}; } catch { return null; } }

async function handleProxy(req, res, url, body) {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), PICO_TIMEOUT_MS);
  try {
    const r = await fetch(target + url.pathname + url.search, {
      method: req.method,
      headers: body ? { 'Content-Type': 'application/json' } : undefined,
      body: req.method === 'GET' || req.method === 'HEAD' ? undefined : body,
      signal: ctrl.signal,
    });
    const text = await r.text();
    res.writeHead(r.status, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' });
    res.end(text);
  } catch (err) {
    sendJson(res, 502, { error: `Pico unreachable at ${target}: ${err.name === 'AbortError' ? 'timeout' : err.message}` });
  } finally {
    clearTimeout(timer);
  }
}

function serveStatic(req, res, url) {
  let pathname = decodeURIComponent(url.pathname);
  if (pathname === '/') pathname = '/index.html';
  for (const [prefix, root] of Object.entries(STATIC_ROOTS)) {
    if (!pathname.startsWith(prefix)) continue;
    const file = path.normalize(path.join(root, pathname.slice(prefix.length)));
    if (!file.startsWith(root)) break;   // path traversal guard
    return fs.readFile(file, (err, data) => {
      if (err) { res.writeHead(404); return res.end('Not found'); }
      res.writeHead(200, { 'Content-Type': MIME[path.extname(file)] ?? 'application/octet-stream' });
      res.end(data);
    });
  }
  res.writeHead(404); res.end('Not found');
}

const server = http.createServer(async (req, res) => {
  const url = new URL(req.url, `http://${req.headers.host}`);
  try {
    // local-only endpoint: which controller are we talking to?
    if (url.pathname === '/local/target') {
      if (req.method === 'POST') {
        const json = parseJson(await readBody(req));
        if (!json) return sendJson(res, 400, { error: 'invalid JSON' });
        target = normalizeTarget(json.target);
        console.log(`Controller target -> ${target}`);
      }
      return sendJson(res, 200, { target });
    }
    if (url.pathname.startsWith('/api/')) {
      const body = req.method === 'GET' ? '' : await readBody(req);
      return handleProxy(req, res, url, body);
    }
    serveStatic(req, res, url);
  } catch (err) {
    console.error(err);
    sendJson(res, 500, { error: err.message });
  }
});

server.listen(PORT, () => {
  console.log(`Smart traffic sim running at http://localhost:${PORT}`);
  console.log(`Controller target: ${target}`);
});
