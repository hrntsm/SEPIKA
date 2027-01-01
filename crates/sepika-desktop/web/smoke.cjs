const { chromium } = require("playwright-core");
const assert = require("node:assert/strict");
process.env.SEPIKA_PORT = "0";
const base = process.env.SEPIKA_BASE_PATH || "/";
const server = require("./serve.cjs");

async function testStartupErrors(browser, url) {
  for (const feature of ["WebGPU", "WebAssembly"]) {
    const page = await browser.newPage({
      viewport: { width: 390, height: 844 },
      serviceWorkers: "block",
    });
    try {
      await page.addInitScript((feature) => {
        const key = feature === "WebGPU" ? "gpu" : "locks";
        Object.defineProperty(navigator, key, { value: undefined });
      }, feature);
      let fetched = false;
      await page.route("**/sepika_bg.wasm", (route) => {
        fetched = true;
        return route.fulfill({ contentType: "application/wasm", body: "invalid" });
      });
      await page.goto(url);
      const message = page.getByRole("alert");
      await message.waitFor({ state: "visible" });
      assert((await message.innerText()).includes(feature));
      assert.equal(fetched, feature === "WebAssembly");
      assert(await message.evaluate((el) => el.scrollWidth <= el.clientWidth));
    } finally {
      await page.close();
    }
  }
}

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
  // 物件ダイアログの close とスタートへの遷移はそれぞれ一覧を取得する。
  // 前者の遅れて届く完了通知を後者の描画待ちに使わない。
  const withCatalogRefresh = async (action) => {
    await page.evaluate(() => {
      const refresh = globalThis.refreshStart;
      globalThis.catalogReady = false;
      globalThis.refreshStart = async () => {
        globalThis.refreshStart = refresh;
        await refresh();
        globalThis.catalogReady = true;
      };
    });
    await action();
    await page.waitForFunction(() => globalThis.catalogReady);
    await frame();
  };
  const returnToStart = () => withCatalogRefresh(() => command("start"));
  // GPUI はキャンバス描画のため、同じ画面内の地域係数 Z の表示を比較する。
  const field = () => page.screenshot({ clip: { x: 109, y: 734, width: 42, height: 18 } });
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
    const url = "http://127.0.0.1:" + server.address().port + base;
    await require("./mobile.test.cjs")(browser, url);
    await testStartupErrors(browser, url);
    await page.goto(url);
    const start = async () => {
      await mark("start");
      await page.waitForFunction(() =>
        document.querySelector("canvas:not(#sheet)")?.width === 1440
      );
      await frame();
    };
    await start();
    await page.keyboard.press("F1");
    await page.keyboard.type("size");
    await page.keyboard.press("Escape");
    await frame();
    await page.keyboard.press("Enter");
    await mark("new");
    assert.match(await page.locator("#status").innerText(), /青葉事務所/);
    assert.equal(await page.title(), "SEPIKA Web版");
    await ready();
    const scope = await page.evaluate(async () => (await navigator.serviceWorker.ready).scope);
    assert.equal(scope, url);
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
    // GitHub への遷移を止め、外部に送信せず下書きと長文の引継ぎを確認する。
    await page.evaluate(() => {
      globalThis.issueUrls = [];
      globalThis.originalOpen = globalThis.open;
      globalThis.open = (url) => {
        globalThis.issueUrls.push(url);
        return null;
      };
      navigator.clipboard.writeText = (text) => {
        globalThis.issueCopy = text;
        return Promise.resolve();
      };
    });
    await command("reportissue");
    assert(await page.locator("#library").isHidden());
    const evidence = () => page.screenshot({ clip: { x: 857, y: 90, width: 240, height: 50 } });
    const originalEvidence = await evidence();
    await page.keyboard.type("G1 & A");
    await page.keyboard.press("Tab");
    await compose("はり");
    await cdp.send("Input.insertText", { text: "梁の検定条件" });
    await page.keyboard.press("Tab");
    await cdp.send("Input.insertText", { text: "検定を開く" });
    await page.keyboard.press("Shift+Tab");
    const reviewIssue = async (withModel = false) => {
      const count = await page.evaluate(() => globalThis.issueUrls.length);
      await page.keyboard.press("Control+Enter");
      await frame();
      await page.mouse.click(1180, 893);
      await frame();
      assert.equal(await page.evaluate(() => globalThis.issueUrls.length), count);
      for (const y of [140, 210, 275]) {
        await page.mouse.click(875, y);
        await frame();
      }
      if (withModel) {
        await page.mouse.click(875, 520);
        await frame();
        const event = page.waitForEvent("download");
        await page.mouse.click(930, 565);
        const file = await event;
        assert.equal(file.suggestedFilename(), "SEPIKA-model.zip");
        const data = [];
        for await (const chunk of await file.createReadStream()) data.push(chunk);
        assert(Buffer.concat(data).includes("model.ovika"));
      }
      await page.mouse.click(1180, 893);
      await frame();
      return new URL(await page.evaluate(() => globalThis.issueUrls.at(-1)));
    };
    const issue = await reviewIssue(true);
    assert.equal(issue.origin + issue.pathname, "https://github.com/hrntsm/SEPIKA/issues/new");
    assert.equal(issue.searchParams.get("template"), "contact.yml");
    assert.equal(issue.searchParams.get("title"), "G1 & A");
    const body = issue.searchParams.get("report");
    assert.match(body, /^【入力・操作性】/);
    assert.match(body, /梁の検定条件/);
    assert.match(body, /操作・再現手順\n検定を開く/);
    assert.doesNotMatch(body, /青葉事務所|部材の位置|部材の入力条件|モデルの規模|直近のメッセージ|ovika/i);
    await page.keyboard.press("Escape");
    await frame();
    await page.keyboard.press("Control+a");
    const long = "比較した条件".repeat(70);
    await cdp.send("Input.insertText", { text: long });
    await frame();
    assert((await evidence()).equals(originalEvidence), "長文で報告項目の欄が移動しました");
    assert(!(await reviewIssue()).searchParams.has("report"));
    const copied = await page.evaluate(() => globalThis.issueCopy);
    assert(copied.includes(long) && !copied.includes("梁の検定条件"));
    await page.keyboard.press("Escape");
    await page.keyboard.press("Escape");
    await frame();
    assert(await page.locator("#library").isVisible());
    await page.evaluate(() => {
      delete navigator.clipboard.writeText;
      delete globalThis.issueUrls;
      delete globalThis.issueCopy;
      globalThis.open = globalThis.originalOpen;
      delete globalThis.originalOpen;
    });
    const sample = await download();
    await page.evaluate(() => {
      globalThis.lessonRuns = [];
      document.addEventListener(
        "calculation-state",
        (event) => globalThis.lessonRuns.push(event.detail),
      );
    });
    await command("check");
    await page.waitForFunction(() => globalThis.lessonRuns.length === 2);
    await frame();
    // 初回の検定結果から 2階 G1 の変更案を開き、確定後に再検定する。
    await page.mouse.click(312, 775);
    await frame();
    await page.keyboard.press("Enter");
    await mark("saved");
    assert.match(await page.locator("#status").innerText(), /青葉事務所/);
    await command("check");
    await page.waitForFunction(() => globalThis.lessonRuns.length === 4);
    await frame();
    assert(!(await download()).equals(sample));
    const load = () =>
      page.locator("#input").setInputFiles({
        name: "例題.ovika",
        mimeType: "application/octet-stream",
        buffer: sample,
      });
    await load();
    await page.waitForFunction(() =>
      document.querySelector("#status").innerText.includes("例題.ovika")
    );
    await mark("saved");
    await command("seismic");
    const initial = await field();
    await page.mouse.click(110, 743);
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
    for (const license of ["OFL.txt", "LICENSE.txt", "LICENSE-LAPACK.txt"]) {
      assert(await page.evaluate(async (name) => (await fetch(name)).ok, license));
    }
    await start();
    await page.keyboard.press("Enter");
    await mark("opened");
    await ready();
    await command("seismic");
    assert((await field()).equals(edited), "再読込後に地域係数 Z が一致しません");
    await page.keyboard.press("Escape");
    await frame();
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
    await mark("opened");
    await command("calculate");
    await page.mouse.click(380, 691);
    await mark("saved");
    const recorded = await download();
    assert(recorded.length > sample.length, "計算記録を含む OVIKA を取得できません");
    const handoff = (name, bytes) => {
      if (!process.env.SEPIKA_HANDOFF_DIR) return;
      const path = require("node:path");
      require("node:fs").writeFileSync(
        path.join(process.env.SEPIKA_HANDOFF_DIR, channel + name + ".ovika"),
        bytes,
      );
    };
    handoff("", recorded);
    await command("report");
    await page.mouse.click(1370, 690);
    await frame();
    const report = page.waitForEvent("download");
    await page.mouse.click(1385, 690);
    const zip = await report;
    assert.match(zip.suggestedFilename(), /\.zip$/i);
    const payload = require("node:fs").readFileSync(await zip.path());
    assert(payload.includes(Buffer.from("html/06_応力解析.html")));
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
      await withCatalogRefresh(async () => {
        await page.locator("#entries").getByRole("button", { name: "開く" }).first().click();
        await answer;
      });
      await mark(discard ? "opened" : "error");
    }
    // 一覧へ戻った Enter が次の画面に伝わらず、新規物件に元の物件を上書きしない。
    await returnToStart();
    await page.mouse.click(258, 245);
    await frame();
    await page.keyboard.press("Control+a");
    await page.keyboard.type("5000/3000/3200");
    // 「作成する」から「戻る」「空の建物」の順に逆送りして選択、作成する。
    await page.keyboard.press("Shift+Tab");
    await page.keyboard.press("Shift+Tab");
    await page.keyboard.press("Enter");
    await frame();
    await page.keyboard.press("Enter");
    await mark("saved");
    assert.match(await page.locator("#status").innerText(), /新規物件/);
    await page.reload();
    await start();
    await page.keyboard.press("Enter");
    await mark("opened");
    assert.match(await page.locator("#status").innerText(), /新規物件/);
    handoff("-empty", await download());
    await returnToStart();
    await cdp.send("Input.insertText", { text: "青葉" });
    await page.keyboard.press("Enter");
    await page.waitForFunction(() =>
      document.querySelector("#status").innerText.includes("青葉事務所")
    );
    await mark("opened");
    // 描画できない端末でも保存済みの物件を退避できる。
    await page.addInitScript(() => {
      Object.defineProperty(navigator, "gpu", { value: { requestAdapter: async () => null } });
    });
    await page.reload();
    await mark("error");
    await page.locator("#library").click();
    const project = page.locator(".project").filter({ hasText: "青葉事務所" }).first();
    assert(await project.getByRole("button", { name: "開く" }).isDisabled());
    const rescue = page.waitForEvent("download");
    await project.getByRole("button", { name: "出力" }).click();
    assert.match((await rescue).suggestedFilename(), /青葉事務所.*\.ovika$/i);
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
