const http = require("node:http");
const fs = require("node:fs");
const path = require("node:path");

const files = new Map([
  ["/OFL.txt", ["OFL.txt", "text/plain; charset=utf-8"]],
  ["/worker.js", ["worker.js", "text/javascript"]],
  ["/bridge.js", ["bridge.js", "text/javascript"]],
  ["/sw.js", ["sw.js", "text/javascript"]],
  ["/storage.js", ["storage.js", "text/javascript"]],
  ["/", ["index.html", "text/html; charset=utf-8"]],
  ["/sepika.js", ["sepika.js", "text/javascript"]],
  ["/sepika_bg.wasm", ["sepika_bg.wasm", "application/wasm"]],
]);
const root = path.resolve(process.argv[2] || "target/sepika-web");
const server = http.createServer((req, res) => {
  if (!files.has(req.url)) return res.writeHead(404).end();
  const [name, type] = files.get(req.url);

  const file = path.join(root, name);
  if (!fs.existsSync(file)) return res.writeHead(404).end();

  res.writeHead(200, {
    "Content-Type": type,
    "Content-Length": fs.statSync(file).size,
    "Cache-Control": "no-cache",
  });
  fs.createReadStream(file).pipe(res);
});
server.listen(Number(process.env.SEPIKA_PORT || 48737), "127.0.0.1", () => {
  const url = "http://127.0.0.1:" + server.address().port + "/";
  console.log(
    "SEPIKA 試用専用 | 表示例の計算とHTML計算書。設計判断には使えません。確定編集と計算記録をこのブラウザ内で物件ごとに自動保存します。\n" +
      url + "\nCtrl+C で終了",
  );
});

module.exports = server;
