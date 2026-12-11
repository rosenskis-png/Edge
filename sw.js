// Edge flight build: keeps the game on the device, so that once added to
// the Home Screen (iPhone) it plays offline. Cache first; a new build gets
// a new stamp from build.sh, and the new cache replaces the old one.
const V = 'edge-e2eedca241ac';
const FILES = ['./', 'index.html', 'worker.js', 'edge_wasm.wasm', 'three.module.min.js', 'scenery.js', 'venue.js', 'ragdoll.js', 'manifest.webmanifest', 'icon-180.png', 'icon-512.png'];
self.addEventListener('install', e => e.waitUntil(caches.open(V).then(c => c.addAll(FILES)).then(() => self.skipWaiting())));
self.addEventListener('activate', e => e.waitUntil(caches.keys().then(ks => Promise.all(ks.filter(k => k !== V).map(k => caches.delete(k)))).then(() => self.clients.claim())));
self.addEventListener('fetch', e => {
  if (e.request.method !== 'GET') return;
  e.respondWith(caches.open(V).then(async c => {
    const hit = await c.match(e.request, { ignoreSearch: true });
    if (hit) return hit;
    try {
      const r = await fetch(e.request);
      if (r.ok || r.type === 'opaque') c.put(e.request, r.clone());
      return r;
    } catch (err) {
      const h = e.request.mode === 'navigate' && await c.match('index.html');
      if (h) return h;
      throw err;
    }
  }));
});
