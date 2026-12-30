const key = "sepika-web-__VERSION__";
const files = "__FILES__";
self.addEventListener("install", (e) =>
  e.waitUntil((async () => {
    const requests = Object.entries(files).map(([url, integrity]) =>
      new Request(url, { integrity })
    );
    const cache = await caches.open(key);
    try {
      await cache.addAll(requests);
    } catch (error) {
      await caches.delete(key);
      throw error;
    }
  })()));
self.addEventListener("activate", (e) =>
  e.waitUntil((async () => {
    for (const k of await caches.keys()) {
      if (k.startsWith("sepika-web-") && k !== key) await caches.delete(k);
    }
    await self.clients.claim();
  })()));
self.addEventListener("fetch", (e) => {
  const url = new URL(e.request.url);
  if (
    e.request.method !== "GET" || url.origin !== self.location.origin ||
    !Object.hasOwn(files, url.pathname)
  ) return;
  e.respondWith(
    caches.open(key).then((c) => c.match(url.pathname)).then((r) => r || fetch(e.request)),
  );
});
