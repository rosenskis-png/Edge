// Edge Ski: keeps the game on the device so it plays offline once added to
// the Home Screen. Cache first; each build gets a new stamp, and only this
// game's own older caches (prefix edgeski-) are removed.
const V = 'edgeski-3b14454d16a6';
const FILES = ['./', 'index.html', 'worker.js', 'edge_wasm.wasm', 'three.module.min.js', 'manifest.webmanifest', 'icon-180.png', 'icon-512.png'];
self.addEventListener('install', e => e.waitUntil(caches.open(V).then(c => c.addAll(FILES)).then(() => self.skipWaiting())));
self.addEventListener('activate', e => e.waitUntil(caches.keys().then(ks => Promise.all(ks.filter(k => k.startsWith('edgeski-') && k !== V).map(k => caches.delete(k)))).then(() => self.clients.claim())));
self.addEventListener('fetch', e => {
  if (e.request.method !== 'GET') return;
  e.respondWith(caches.open(V).then(async c => {
    const hit = await c.match(e.request, { ignoreSearch: true });
    if (hit) return hit;
    try {
      const r = await fetch(e.request);
      if (r.ok) c.put(e.request, r.clone());
      return r;
    } catch (err) {
      const h = e.request.mode === 'navigate' && await c.match('index.html');
      if (h) return h;
      throw err;
    }
  }));
});
