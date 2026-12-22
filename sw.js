// Offline cache: after the first visit the dashboard opens with no internet.
// Bump VERSION whenever a file changes so the head unit picks up the new copy.
const VERSION = 'e46dash-v54';
const FILES = ['./', './index.html', './live.html', './drive_state.js', './guide.html', './manifest.json', './icon-192.png', './icon-512.png'];

self.addEventListener('install', e => {
  e.waitUntil(caches.open(VERSION).then(c => c.addAll(FILES.map(f => new Request(f, { cache: 'reload' })))).then(() => self.skipWaiting()));
});
self.addEventListener('activate', e => {
  e.waitUntil(caches.keys().then(keys => Promise.all(keys.filter(k => k !== VERSION).map(k => caches.delete(k))))
    .then(() => self.clients.claim()));
});
// Network first (so updates arrive when online), cache when offline.
self.addEventListener('fetch', e => {
  if (e.request.method !== 'GET' || new URL(e.request.url).origin !== self.location.origin) return;   // never cache the live feed / map
  e.respondWith(
    // 'no-cache' = always ask GitHub (cheap 304 if unchanged): GitHub Pages sends max-age=600, so a plain fetch could
    // hand back the phone's 10-minute-old copy and hide a fresh upload (20 Dec, v47 buttons missing in Bluefy).
    fetch(e.request, { cache: 'no-cache' }).then(r => {
      const copy = r.clone();
      caches.open(VERSION).then(c => c.put(e.request, copy));
      return r;
    }).catch(() => caches.match(e.request, { ignoreSearch: true }))
  );
});
