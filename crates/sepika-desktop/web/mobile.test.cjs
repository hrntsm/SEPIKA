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
  async function checkEditors() {
    const edit = () => tap(276, 25);
    const preview = () => tap(318, 780);
    const cancel = () => tap(363, 780);
    const revise = () => tap(270, 780);
    const header = () =>
      page.screenshot({ clip: { x: 10, y: 100, width: 370, height: 70 }, scale: "css" });
    await edit();
    await tap(48, 508); // 選択した G1 の断面詳細
    const original = await diagram();
    await tap(185, 780);
    await tap(109, 656);
    await tap(109, 656);
    await tap(260, 706);
    await tap(185, 780);
    const deeper = await diagram();
    assert(!original.equals(deeper), "数字キーで梁せいを変更できません");
    await preview();
    assert(!deeper.equals(await diagram()), "断面の変更案を表示できません");
    await revise();
    assert(deeper.equals(await diagram()), "修正に戻ると断面の入力値が消えました");
    await cancel();
    await tap(107, 405); // 材料
    await tap(181, 397); // SN400
    const material = await header();
    await preview();
    assert(!material.equals(await header()), "断面材料の変更案が表示されません");
    await revise();
    assert(material.equals(await header()), "材料の修正で選択した鋼種が変わりました");
    await cancel();
    await edit();
    await tap(164, 405); // 解析条件
    await tap(96, 405); // i 端ねじりを保持
    const condition = await header();
    await preview();
    assert(!condition.equals(await header()), "解析条件の変更案が表示されません");
    await revise();
    assert(condition.equals(await header()), "解析条件の修正に戻れません");
    await cancel();
    await edit();
    await tap(232, 405); // 選択部材の表入力
    await tap(30, 24);
    await tap(228, 78); // 部材剛性
    await cancel();
    await edit();
    await tap(307, 405); // 地震力条件
    const keys = () =>
      page.screenshot({ clip: { x: 10, y: 285, width: 370, height: 130 }, scale: "css" });
    const pad = await keys();
    await tap(337, 394); // Z = 0 は範囲外
    const invalid = await diagram();
    await tap(290, 780);
    assert(!invalid.equals(await diagram()), "地域係数の入力エラーが表示されません");
    assert(pad.equals(await keys()), "入力エラーで数字キーの位置が変わりました");
    await tap(92, 780);
    await tap(43, 780);
  }

  async function checkGrid() {
    await tap(276, 25);
    await tap(232, 405);
    await tap(30, 24);
    await tap(228, 78);
    const table = () =>
      page.screenshot({ clip: { x: 6, y: 52, width: 378, height: 160 }, scale: "css" });
    const first = await table();
    await tap(165, 25); // 図面
    assert(!first.equals(await table()), "表入力から図面を確認できません");
    await tap(32, 25);
    assert(first.equals(await table()), "図面の確認後に表が戻りません");
    await tap(365, 25); // せん断の列
    assert(!first.equals(await table()), "表の列を切り替えられません");
    await tap(320, 25);
    assert(first.equals(await table()), "曲げの列に戻れません");
    await tap(195, 145);
    await tap(78, 24); // 範囲
    await tap(325, 145);
    const range = await table();
    assert(!first.equals(range), "2列目まで選択を延ばせません");
    await tap(185, 780);
    await tap(222, 705); // 0 倍は採用不可
    await tap(185, 780);
    await tap(318, 780);
    assert(range.equals(await table()), "剛性倍率 0 が変更案になりました");
    await tap(270, 780); // 消去
    await tap(185, 780);
    await tap(99, 705); // 2 倍
    await tap(185, 780);
    await tap(318, 780);
    const changes = await table();
    assert(!range.equals(changes), "表の変更前後を確認できません");
    await tap(270, 780); // 修正
    assert(range.equals(await table()), "修正時に範囲が変わりました");
    await tap(318, 780);
    assert(changes.equals(await table()), "変更案を再確認できません");
    await tap(318, 780);
    const edited = await table();
    assert(!changes.equals(edited) && !first.equals(edited), "表の変更を確定できません");
    await rotate(1024, 768);
    await rotate(390, 844);
    assert(edited.equals(await table()), "回転後に表の値または選択が変わりました");
    await tap(362, 780);
    await tap(315, 25);
    await tap(100, 546); // 一括変更を元に戻す
    await tap(43, 780);
  }
  async function checkDrawing(cleared) {
    // 青葉事務所の X2・Y1 から X3・Y2 へ水平ブレース。交点の選択色が入らない中央部で比較する。
    const center = () =>
      page.screenshot({ clip: { x: 176, y: 432, width: 38, height: 30 }, scale: "css" });
    const empty = await center();
    const point = async (x, y) => {
      await tap(x, y);
      await page.waitForTimeout(350);
      await frame();
    };
    await tap(315, 25); // 作図
    await tap(110, 405); // ブレース
    const ready = await diagram();
    await input("touchStart", [[139, 386]]);
    await page.waitForTimeout(560);
    await input("touchMove", [[139, 461]]);
    await frame();
    assert(!ready.equals(await diagram()), "長押しでスナップ候補が表示されません");
    await input("touchCancel", []);
    await frame();
    assert(ready.equals(await diagram()), "中断した長押しの候補が残りました");
    await input("touchStart", [[139, 386]]);
    await page.waitForTimeout(560);
    await input("touchMove", [[139, 461]]);
    await input("touchEnd", []);
    await frame();
    const first = await diagram();
    assert(!ready.equals(first), "指を離した位置に始点が入りません");
    await point(251, 386);
    const draft = await diagram();
    assert(!draft.equals(first), "ブレースの変更案が表示されません");
    await tap(349, 707); // 1点戻す
    assert(first.equals(await diagram()), "終点の解除で始点まで変わりました");
    await point(251, 386);
    assert(draft.equals(await diagram()), "終点を指定し直しても変更案が復元されません");
    await tap(316, 780); // 確定
    const added = await center();
    assert(!empty.equals(added), "ブレースが確定後の伏図にありません");
    const history = async (x) => {
      await tap(315, 25);
      await tap(x, 546);
      await tap(43, 780);
    };
    await history(100);
    assert(empty.equals(await center()), "元に戻してもブレースが残りました");
    await history(292);
    assert(!empty.equals(await center()), "やり直してもブレースが復元されません");
    await history(100);
    await tap(315, 25);
    await tap(25, 453); // 小梁
    const region = await diagram();
    await point(195, 423);
    const divided = await diagram();
    assert(!divided.equals(region), "小梁の等分配置案が表示されません");
    await tap(30, 706); // 変更案
    await rotate(1024, 768);
    await rotate(390, 844);
    await tap(25, 706); // 図面
    assert(divided.equals(await diagram()), "画面回転で小梁の変更案が消えました");
    await tap(364, 780); // 終了
    assert(cleared.equals(await diagram()), "確定せずに終了した小梁が残りました");
  }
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
    await checkEditors();
    assert(initial.equals(await diagram()), "未確定の詳細編集で図面が変化しました");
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
    await checkDrawing(cleared);
    await checkGrid();
    assert(cleared.equals(await diagram()), "表の変更を取り消した後に図面が戻りません");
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
    await tap(195, 780);
    const calculationMenu = await diagram();
    await tap(81, 563);
    assert(!calculationMenu.equals(await diagram()), "スマホでモデル診断を開けません");
    await tap(195, 378);
    assert(calculationMenu.equals(await diagram()), "モデル診断から計算に戻れません");
    await tap(43, 780);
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
    const details = () =>
      page.screenshot({ clip: { x: 625, y: 170, width: 380, height: 375 }, scale: "css" });
    await tap(677, 267); // モデル診断・層応答
    await tap(810, 146); // 準備計算
    const findings = await details();
    await tap(695, 341); // Error のみ
    assert(!findings.equals(await details()), "診断を重要度で絞り込めません");
    await tap(645, 341);
    assert(findings.equals(await details()), "全件に戻しても診断一覧が復元されません");
    await tap(767, 249); // 重量内訳
    const weights = await details();
    assert(!findings.equals(weights), "準備後の重量内訳を開けません");
    await tap(763, 220); // R階
    assert(!weights.equals(await details()), "階別の重量内訳へ移れません");
    await tap(650, 120); // 診断へ
    await tap(878, 145); // 層応答
    const ex = await details();
    await tap(846, 166);
    assert(!ex.equals(await details()), "層応答を標準 EY に切り替えられません");
    await tap(805, 166);
    assert(ex.equals(await details()), "標準 EX の層応答を復元できません");
    await tap(749, 80);
    await tap(652, 106);
    await page.waitForFunction(() => globalThis.mobileRuns.length === 2);
    await frame();
    const check = () =>
      page.screenshot({ clip: { x: 25, y: 185, width: 548, height: 355 }, scale: "css" });
    const first = await check();
    const panel = () =>
      page.screenshot({ clip: { x: 625, y: 170, width: 380, height: 375 }, scale: "css" });
    await tap(724, 345); // 超過
    const exceeded = await panel();
    await tap(747, 120); // 未検定あり
    assert(!exceeded.equals(await panel()), "超過と未検定ありを区別できません");
    await tap(675, 120);
    assert(exceeded.equals(await panel()), "超過した部材を再表示できません");
    await tap(733, 198);
    const member = await panel();
    assert(!member.equals(exceeded), "検定比一覧から部材を開けません");
    await tap(694, 192); // 部材詳細で短期に変更
    assert(!member.equals(await panel()), "部材詳細で短期に変更できません");
    await tap(643, 192);
    assert(member.equals(await panel()), "長期に戻したときの部材詳細が一致しません");
    await tap(514, 704);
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
