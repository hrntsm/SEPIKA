const key = "sepika-web-__VERSION__";
const paths = [
  "/OFL.txt",
  "/worker.js",
  "/bridge.js",
  "/",
  "/storage.js",
  "/sepika.js",
  "/sepika_bg.wasm",
];
self.addEventListener("install", (e) => e.waitUntil(caches.open(key).then((c) => c.addAll(paths))));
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
    !paths.includes(url.pathname)
  ) return;
  e.respondWith(
    caches.open(key).then((c) => c.match(url.pathname)).then((r) => r || fetch(e.request)),
  );
});
