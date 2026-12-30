// 手元の試験物件で画面更新の間隔を測る。処理速度を合否条件には使わない。
const { chromium } = require("playwright-core");
const assert = require("node:assert/strict");
process.env.SEPIKA_PORT = "0";
const server = require("./serve.cjs");
let transferred = 0;
server.on("request", (req, res) => {
  if (req.url === "/sepika_bg.wasm" && res.statusCode === 200) {
    const suffix = res.getHeader("Content-Encoding") === "br" ? ".br" : "";
    const file = require("node:path").join(process.argv[2], "sepika_bg.wasm" + suffix);
    transferred += require("node:fs").statSync(file).size;
  }
});
async function measure(page, file) {
  await page.addInitScript(() => {
    let last = performance.now();
    globalThis.measurement = { gap: 0, wait: 0, starts: 0, ends: 0 };
    const m = globalThis.measurement;
    const frame = () => {
      const now = performance.now();
      m.gap = Math.max(m.gap, now - last);
      last = now;
      requestAnimationFrame(frame);
    };
    requestAnimationFrame(frame);
    document.addEventListener("calculation-state", (event) => {
      if (event.detail) {
        m.begin = performance.now();
        m.starts++;
      } else {
        m.wait = performance.now() - m.begin;
        m.ends++;
      }
    });
  });
  const ready = async (state) => {
    await page.waitForFunction((k) =>
      document.querySelector("#status").dataset.mark === k &&
      (k === "start" || document.querySelector("#sheet")?.width === 1440) &&
      document.querySelector("canvas:not(#sheet)")?.width === 1440, state);
    await page.evaluate(() =>
      new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(() => resolve())))
    );
    return Math.round(await page.evaluate(() => performance.now()));
  };
  const memory = (target) =>
    target.evaluate(async () => {
      const { default: init } = await import("/sepika.js");
      return Math.round((await init()).memory.buffer.byteLength / 1048576);
    });
  await page.goto("http://127.0.0.1:" + server.address().port + "/");
  const firstMs = await ready("start");
  await page.waitForFunction(() => navigator.serviceWorker.controller);
  console.log({ firstMs, transferred, mainMiB: await memory(page) });
  await page.locator("#input").setInputFiles(file);
  await ready("saved");
  await page.context().setOffline(true);
  const res = await page.reload();
  assert(res.fromServiceWorker());
  await ready("start");
  await page.keyboard.press("Enter");
  const restoreMs = await ready("opened");
  console.log({ restoreMs, mainMiB: await memory(page) });
  for (
    const command of ["prepare", "solve", "check", "seismic", "save", "save", "calculate", "save"]
  ) {
    await page.waitForTimeout(450);
    await page.keyboard.type(command);
    await page.evaluate(() => {
      globalThis.measurement.gap = 0;
      globalThis.measurement.wait = 0;
    });
    const download = command === "save" ? page.waitForEvent("download") : null;
    await page.keyboard.press("Enter");
    if (command === "calculate") {
      await page.waitForTimeout(450);
      await page.mouse.click(380, 691);
      await page.waitForFunction(
        () => document.querySelector("#status").dataset.mark === "saved",
        null,
        { timeout: 90000 },
      );
    } else {
      await page.waitForTimeout(command === "check" ? 3600 : 1600);
    }
    await page.waitForFunction(() => globalThis.measurement.starts === globalThis.measurement.ends);
    const { gap, wait } = await page.evaluate(() => globalThis.measurement);
    if (command === "seismic") await page.keyboard.press("Escape");
    const worker = page.workers()[0];
    const size = download
      ? require("node:fs").statSync(await (await download).path()).size
      : undefined;
    console.log(
      JSON.stringify({
        command,
        maxGapMs: Math.round(gap),
        workerMs: Math.round(wait),
        mainMiB: await memory(page),
        workerMiB: worker ? await memory(worker) : 0,
        size,
      }),
    );
  }
  if (process.env.SEPIKA_WAIT_IDLE) {
    await page.waitForTimeout(62000);
    assert.equal(page.workers().length, 0);
    console.log("待機後に計算用 Worker を解放");
  }
}
server.once("listening", async () => {
  let browser;
  try {
    browser = await chromium.launch({ channel: process.argv[3] || "chrome", headless: true });
    console.log(browser.version());
    const page = await browser.newPage({ viewport: { width: 1440, height: 940 } });
    await measure(page, process.argv[4]);
  } catch (e) {
    console.error(e);
    process.exitCode = 1;
  } finally {
    await browser?.close();
    server.close();
    server.closeAllConnections();
  }
});
