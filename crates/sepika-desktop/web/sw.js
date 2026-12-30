const scope = self.registration.scope;
const prefix = "sepika-web:" + scope + ":";
const key = prefix + "__VERSION__";
const files = new Map(
  Object.entries("__FILES__").map(([file, integrity]) => [new URL(file, scope).href, integrity]),
);
self.addEventListener("install", (e) =>
  e.waitUntil((async () => {
    const requests = Array.from(files, ([url, integrity]) =>
      new Request(url, { integrity, cache: "reload" }));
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
      if (k.startsWith(prefix) && k !== key) await caches.delete(k);
    }
    await self.clients.claim();
  })()));
self.addEventListener("fetch", (e) => {
  if (e.request.method !== "GET") return;
  const url = new URL(e.request.url);
  url.search = "";
  const asset = url.href === scope + "index.html" ? scope : url.href;
  if (!files.has(asset)) return;
  e.respondWith(
    caches.open(key).then((c) => c.match(asset)).then((r) => r || fetch(e.request)),
  );
});
