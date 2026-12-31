const assert = require("node:assert/strict");

module.exports = async function mobile(browser, url) {
  const page = await browser.newPage({
    viewport: { width: 390, height: 844 },
    deviceScaleFactor: 1,
    hasTouch: true,
    isMobile: true,
  });
  const errors = [];
  page.on("pageerror", (err) => errors.push(err.message));
  const frame = () =>
    page.evaluate(() =>
      new Promise((resolve) =>
        requestAnimationFrame(() =>
          requestAnimationFrame(() => requestAnimationFrame(() => resolve()))
        )
      )
    );
  const mark = (key) =>
    page.waitForFunction((k) => document.querySelector("#status").dataset.mark === k, key);
  const tap = async (x, y) => {
    await page.touchscreen.tap(x, y);
    await frame();
  };
  const rotate = async (width, height) => {
    await page.setViewportSize({ width, height });
    await page.waitForFunction(
      (w) => document.querySelector("#sheet").width === w * devicePixelRatio,
      width,
    );
    await frame();
  };
  const cdp = await page.context().newCDPSession(page);
  const input = (type, points) =>
    cdp.send("Input.dispatchTouchEvent", {
      type,
      touchPoints: points.map(([x, y], id) => ({ x, y, id })),
    });
  const diagram = () =>
    page.screenshot({ clip: { x: 10, y: 120, width: 370, height: 470 }, scale: "css" });
  try {
    await page.goto(url);
    await mark("start");
    await page.waitForFunction(() =>
      document.querySelector("canvas:not(#sheet)")?.width === 390 * devicePixelRatio
    );
    await frame();
    await tap(80, 340);
    await mark("new");
    assert.match(await page.locator("#status").innerText(), /青葉事務所/);
    const initial = await diagram();
    for (let i = 0; i < 2; ++i) {
      await input("touchStart", [[195, 409]]);
      await input("touchEnd", []);
    }
    await page.waitForTimeout(350);
    await frame();
    assert(!initial.equals(await diagram()), "ダブルタップで拡大できません");
    await tap(356, 26);
    assert(initial.equals(await diagram()), "ダブルタップで部材の選択まで変わりました");
    await input("touchStart", [[135, 310], [245, 310]]);
    await input("touchMove", [[65, 290], [325, 290]]);
    await input("touchEnd", [[65, 290]]);
    await input("touchEnd", []);
    await frame();
    assert(!initial.equals(await diagram()), "2本指で拡大できません");
    await tap(356, 26);
    assert(initial.equals(await diagram()), "全体表示で選択と図面が復元されません");
    await input("touchStart", [[110, 310]]);
    await input("touchMove", [[165, 355]]);
    await input("touchEnd", []);
    await frame();
    assert(!initial.equals(await diagram()), "伏図が移動していません");
    await tap(356, 26);
    await rotate(1180, 820);
    await rotate(820, 1180);
    await rotate(390, 844);
    assert(initial.equals(await diagram()), "画面回転後に選択または図面が変わりました");
    // X2・Y2 の柱と大梁が重なる位置。取消した場合は Y1 の G1 の選択を維持する。
    const crossing = async () => {
      await tap(139, 409);
      await page.waitForTimeout(350);
      await frame();
    };
    await crossing();
    const candidates = await diagram();
    assert(!initial.equals(candidates), "交点の候補が開きません");
    await tap(362, 371);
    assert(initial.equals(await diagram()), "候補を取り消すと選択が変わりました");
    await crossing();
    await tap(120, 423);
    const column = await diagram();
    assert(!candidates.equals(column) && !initial.equals(column), "候補の柱を選択できません");
    await tap(350, 780);
    await tap(210, 482); // 選択解除
    await tap(43, 780);
    const cleared = await diagram();
    assert(!cleared.equals(column), "部材の選択を解除できません");
    await tap(350, 780);
    await tap(27, 482); // 矩形
    await input("touchStart", [[126, 396]]);
    await input("touchMove", [[152, 422]]);
    await input("touchEnd", []);
    await frame();
    await tap(43, 780); // 矩形終了
    assert(column.equals(await diagram()), "矩形で完全包含した柱を選択できません");
    // 長押しで部材情報を開き、図面に戻っても選択は残る。
    await input("touchStart", [[195, 409]]);
    await page.waitForTimeout(560);
    await input("touchEnd", []);
    await frame();
    const withMember = await diagram();
    await tap(43, 780);
    assert(!withMember.equals(await diagram()), "長押しで部材情報が開きません");
    await tap(350, 780);
    const save = page.waitForEvent("download");
    await tap(119, 404);
    assert.match((await save).suggestedFilename(), /\.ovika$/i);
    const project = await diagram();
    await tap(193, 632);
    const sections = await diagram();
    assert(!project.equals(sections), "断面リストを開けません");
    await tap(175, 445);
    assert(!sections.equals(await diagram()), "断面リストから部材に移れません");
    // 例題の対象材は「2階の断面を変更」で選び直される。
    await rotate(1024, 768);
    await page.evaluate(() => {
      globalThis.mobileRuns = [];
      document.addEventListener(
        "calculation-state",
        (event) => globalThis.mobileRuns.push(event.detail),
      );
    });
    await tap(514, 704);
    await tap(652, 106);
    await page.waitForFunction(() => globalThis.mobileRuns.length === 2);
    await frame();
    const check = () =>
      page.screenshot({ clip: { x: 25, y: 185, width: 548, height: 355 }, scale: "css" });
    const first = await check();
    // 2階の G1 の変更案を確認して確定し、同じ伏図で再検定する。
    await tap(901, 157);
    const preview = await check();
    await tap(849, 704); // 一字消去
    assert(!preview.equals(await check()), "寸法を消去しても古い断面の変更案が残っています");
    const field = () =>
      page.screenshot({ clip: { x: 8, y: 691, width: 220, height: 25 }, scale: "css" });
    const shortened = await field();
    await tap(790, 704); // 123
    await tap(817, 629); // 3
    const typed = await field();
    assert(!typed.equals(shortened), "数字キーが寸法欄に反映されません");
    await tap(849, 704);
    await tap(110, 704);
    await cdp.send("Input.imeSetComposition", { text: "３", selectionStart: 1, selectionEnd: 1 });
    await frame();
    await cdp.send("Input.insertText", { text: "３" });
    await frame();
    assert(typed.equals(await field()), "全角数字と数字キーで入力結果が異なります");
    await tap(1000, 704); // 変更を取り消して例題の案に戻る
    await tap(901, 157);
    assert(preview.equals(await check()), "再選択時に断面の変更案が復元されません");
    await tap(954, 704);
    await mark("saved");
    await frame();
    await tap(652, 106);
    await page.waitForFunction(() => globalThis.mobileRuns.length === 4);
    await frame();
    assert.deepEqual(await page.evaluate(() => globalThis.mobileRuns), [true, false, true, false]);
    assert(!first.equals(await check()), "断面変更後に検定比図が更新されません");
    await tap(710, 704); // 履歴
    const buttons = () =>
      page.screenshot({ clip: { x: 625, y: 60, width: 387, height: 41 }, scale: "css" });
    const changed = await buttons();
    await tap(717, 80);
    assert(!changed.equals(await buttons()), "断面変更を元に戻せません");
    await tap(924, 80);
    assert(changed.equals(await buttons()), "断面変更をやり直せません");
    assert.deepEqual(errors, []);
  } catch (e) {
    await page.screenshot({ path: "mobile-failure.png", scale: "css" }).catch(() => {});
    throw e;
  } finally {
    await page.close();
  }
};
