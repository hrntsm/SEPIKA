const http = require("node:http");
const fs = require("node:fs");
const path = require("node:path");

const base = process.env.SEPIKA_BASE_PATH || "/";
const files = new Map([
  ["/LICENSE.txt", ["LICENSE.txt", "text/plain; charset=utf-8"]],
  ["/LICENSE-LAPACK.txt", ["LICENSE-LAPACK.txt", "text/plain; charset=utf-8"]],
  ["/OFL.txt", ["OFL.txt", "text/plain; charset=utf-8"]],
  ["/worker.js", ["worker.js", "text/javascript"]],
  ["/bridge.js", ["bridge.js", "text/javascript"]],
  ["/sw.js", ["sw.js", "text/javascript"]],
  ["/touch.js", ["touch.js", "text/javascript"]],
  ["/startup.js", ["startup.js", "text/javascript"]],
  ["/storage.js", ["storage.js", "text/javascript"]],
  ["/", ["index.html", "text/html; charset=utf-8"]],
  ["/sepika.js", ["sepika.js", "text/javascript"]],
  ["/sepika_bg.wasm", ["sepika_bg.wasm", "application/wasm"]],
]);
const root = path.resolve(process.argv[2] || "target/sepika-web");
const server = http.createServer((req, res) => {
  const asset = req.url.startsWith(base) ? "/" + req.url.slice(base.length) : null;
  if (!files.has(asset)) return res.writeHead(404).end();
  const [name, type] = files.get(asset);

  const file = path.join(root, name);
  if (!fs.existsSync(file)) return res.writeHead(404).end();

  const br = type === "application/wasm" &&
    req.headers["accept-encoding"]?.split(",").some((entry) => {
      const [coding, quality] = entry.trim().split(/\s*;\s*q=/i);
      return coding.toLowerCase() === "br" && (quality === undefined || Number(quality) > 0);
    }) && fs.existsSync(file + ".br");
  const source = br ? file + ".br" : file;
  const stat = fs.statSync(source);
  res.setHeader("Vary", "Accept-Encoding");
  res.setHeader("Cache-Control", "no-cache");
  if (br) res.setHeader("Content-Encoding", "br");
  res.writeHead(200, {
    "Content-Type": type,
    "Content-Length": stat.size,
  });
  fs.createReadStream(source).pipe(res);
});
server.listen(Number(process.env.SEPIKA_PORT || 48737), "127.0.0.1", () => {
  const url = "http://127.0.0.1:" + server.address().port + base;
  console.log(
    "SEPIKA Web版 | 設計に使う場合は Windows 版で再計算してください。確定編集と計算記録をこのブラウザ内で物件ごとに自動保存します。\n" +
      url + "\nCtrl+C で終了",
  );
});

module.exports = server;
