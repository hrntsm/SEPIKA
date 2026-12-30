const { chromium } = require("playwright-core");
const assert = require("node:assert/strict");
process.env.SEPIKA_PORT = "0";
const server = require("./serve.cjs");

async function test(channel) {
  const browser = await chromium.launch({
    channel,
    headless: true,
    args: ["--enable-unsafe-webgpu", "--enable-unsafe-swiftshader", "--use-angle=swiftshader"],
  });
  console.log(channel, browser.version());
  const page = await browser.newPage({ viewport: { width: 1440, height: 940 } });
  page.setDefaultTimeout(30000);
  const errors = [];
  page.on("pageerror", (err) => {
    errors.push(err.message);
    console.error(err);
  });
  const mark = async (key) => {
    await page.waitForFunction((k) => document.querySelector("#status")?.dataset.mark === k, key);
    console.log(await page.locator("#status").innerText());
  };
  const ready = async () => {
    await page.waitForFunction(() =>
      document.querySelector("#sheet")?.width === 1440 &&
      document.querySelector("canvas:not(#sheet)")?.width === 1440 &&
      navigator.serviceWorker.controller
    );
    await frame();
  };
  const frame = () =>
    page.evaluate(() =>
      new Promise((resolve) =>
        requestAnimationFrame(() =>
          requestAnimationFrame(() => requestAnimationFrame(() => resolve()))
        )
      )
    );
  const command = async (text) => {
    await page.keyboard.type(text);
    await page.keyboard.press("Enter");
    await frame();
  };
  // GPUI はキャンバス描画のため、同じ画面内の地域係数 Z の表示を比較する。
  const field = () => page.screenshot({ clip: { x: 314, y: 727, width: 42, height: 18 } });
  const download = async () => {
    const event = page.waitForEvent("download");
    await command("save");
    const file = await event;
    assert.match(file.suggestedFilename(), /\.ovika$/i);
    const data = [];
    for await (const chunk of await file.createReadStream()) data.push(chunk);
    return Buffer.concat(data);
  };
  try {
    await page.goto("http://127.0.0.1:" + server.address().port + "/");
    await mark("sample");
    assert.equal(await page.title(), "SEPIKA Web版");
    await ready();
    const cdp = await page.context().newCDPSession(page);
    const compose = (text) =>
      cdp.send("Input.imeSetComposition", {
        text,
        selectionStart: text.length,
        selectionEnd: text.length,
      });
    const input = async () => {
      await frame();
      return page.screenshot({ clip: { x: 88, y: 891, width: 90, height: 18 } });
    };
    await page.keyboard.type("G1");
    const prefix = await input();
    await compose("はり");
    const preedit = await input();
    await compose("梁");
    await cdp.send("Input.insertText", { text: "梁" });
    const committed = await input();
    assert(!preedit.equals(prefix) && !committed.equals(preedit) && !committed.equals(prefix));
    await compose("てすと");
    await compose("");
    assert((await input()).equals(committed), "変換を取り消すと確定済みの文字が変わります");
    await page.keyboard.press("Escape");
    await frame();
    const sample = await download();
    const load = () =>
      page.locator("#input").setInputFiles({
        name: "例題.ovika",
        mimeType: "application/octet-stream",
        buffer: sample,
      });
    await load();
    await mark("saved");
    await command("seismic");
    const initial = await field();
    await page.mouse.click(110, 710);
    await frame();
    await page.evaluate(() => {
      const status = document.querySelector("#status");
      new MutationObserver((changes) => {
        if (changes.some((change) => change.oldValue === "waiting")) status.dataset.changed = "yes";
      }).observe(status, {
        attributes: true,
        attributeFilter: ["data-mark"],
        attributeOldValue: true,
      });
    });
    await page.keyboard.type("0.9");
    await page.keyboard.press("Enter");
    await page.waitForFunction(() => document.querySelector("#status").dataset.changed === "yes");
    await mark("saved");
    await command("seismic");
    const edited = await field();
    assert(!edited.equals(initial), "地域係数 Z が更新されていません");
    await page.context().setOffline(true);
    const response = await page.reload();
    assert(response.fromServiceWorker());
    await mark("restored");
    await ready();
    await command("seismic");
    assert((await field()).equals(edited), "再読込後に地域係数 Z が一致しません");
    // 最初の応答を止め、処理時間に依存せず Esc と再実行を確認する。
    await page.evaluate(() => {
      globalThis.runs = [];
      document.addEventListener("calculation-state", (e) => globalThis.runs.push(e.detail));
      const NativeWorker = globalThis.Worker;
      globalThis.Worker = class extends NativeWorker {
        constructor(...args) {
          super(...args);
          globalThis.Worker = NativeWorker;
          this.addEventListener("message", (event) => event.stopImmediatePropagation());
        }
      };
    });
    await command("check");
    await page.waitForFunction(() => globalThis.runs.length === 1);
    await page.keyboard.press("Escape");
    await page.waitForFunction(() => globalThis.runs.length === 2);
    await frame();
    await command("check");
    await page.waitForFunction(() => globalThis.runs.length === 4);
    await frame();
    assert.deepEqual(await page.evaluate(() => globalThis.runs), [true, false, true, false]);
    await mark("restored");
    await command("calculate");
    await page.mouse.click(380, 691);
    await mark("saved");
    const recorded = await download();
    assert(recorded.length > sample.length, "計算記録を含む OVIKA を取得できません");
    if (process.env.SEPIKA_HANDOFF_DIR) {
      const path = require("node:path");
      require("node:fs").writeFileSync(
        path.join(process.env.SEPIKA_HANDOFF_DIR, channel + ".ovika"),
        recorded,
      );
    }
    const failNextWrite = () =>
      page.evaluate(() => {
        const put = IDBObjectStore.prototype.put;
        IDBObjectStore.prototype.put = function (...args) {
          if (this.name === "files") {
            IDBObjectStore.prototype.put = put;
            throw new DOMException("容量不足を模擬", "QuotaExceededError");
          }
          return put.apply(this, args);
        };
      });
    await failNextWrite();
    await load();
    await mark("error");
    assert((await download()).length > 0);
    await page.locator("#library").click();
    await page.locator("#projects").waitFor({ state: "visible" });
    await page.keyboard.press("Escape");
    await page.locator("#projects").waitFor({ state: "hidden" });
    await frame();
    await page.mouse.click(407, 20);
    await mark("saved");
    await failNextWrite();
    await load();
    await mark("error");
    for (const discard of [false, true]) {
      await page.locator("#library").click();
      const answer = page.waitForEvent("dialog").then(async (d) => {
        const message = d.message();
        if (discard) await d.accept();
        else await d.dismiss();
        assert.match(message, /破棄/);
      });
      await page.locator("#entries").getByRole("button", { name: "開く" }).first().click();
      await answer;
      await mark(discard ? "opened" : "error");
    }
    assert.deepEqual(errors, []);
  } catch (error) {
    console.error(
      await page.locator("#status").innerText({ timeout: 1000 }).catch(() => "状態取得失敗"),
    );
    await page.screenshot({ path: "failure-" + channel + ".png", timeout: 3000 }).catch(() => {});
    throw error;
  } finally {
    await browser.close();
  }
}
server.once("listening", async () => {
  try {
    await test(process.argv[3] || "chrome");
  } catch (error) {
    console.error(error);
    process.exitCode = 1;
  } finally {
    server.close();
    server.closeAllConnections();
  }
});
