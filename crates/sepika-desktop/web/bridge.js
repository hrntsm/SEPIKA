let worker, result, pending, seq = 0, active = 0;
const queue = [];
let idleTimer;
globalThis.sepikaShowContact = (active) => {
  document.querySelector("#library").closest("aside").hidden = active;
};
globalThis.sepikaCopyContactPng = async (data) => {
  try {
    const png = new Blob([data], { type: "image/png" });
    await navigator.clipboard.write([new ClipboardItem({ "image/png": png })]);
  } catch {
    alert("画像をコピーできませんでした。クリップボードの権限を確認してください。");
  }
};
function releaseWorker() {
  worker?.terminate();
  worker = null;
}
function signal(event) {
  if (!pending) {
    queue.push(event);
    return;
  }
  const f = pending;
  pending = undefined;
  f(event);
}
function finish(text, dispose) {
  active = 0;
  document.dispatchEvent(new CustomEvent("calculation-state", { detail: false }));
  // WASM の線形メモリは縮小できない。続けて計算しないときは Worker ごと解放する。
  if (dispose) releaseWorker();
  else idleTimer = setTimeout(releaseWorker, 60000);
  signal(text);
}
globalThis.nextCalculation = () =>
  queue.length ? Promise.resolve(queue.shift()) : new Promise((f) => pending = f);
globalThis.calculationBytes = () => {
  const data = result;
  result = null;
  return data;
};
globalThis.cancelCalculation = () => {
  if (!active) return;
  queue.length = 0;
  finish("停止", true);
};
globalThis.beginCalculation = (view) => {
  clearTimeout(idleTimer);
  document.dispatchEvent(new CustomEvent("calculation-state", { detail: true }));
  const job = active = ++seq;
  const bytes = view.slice();
  try {
    worker ??= new Worker(new URL("./worker.js", import.meta.url), {
      type: "module",
      name: "SEPIKA 計算",
    });
    worker.onerror = (e) => {
      if (active === job) finish("計算処理を開始できません　" + e.message, true);
    };
    worker.onmessageerror = () => {
      if (active === job) finish("結果の受信に失敗しました", true);
    };
    worker.onmessage = ({ data }) => {
      if (data.job !== active || active !== job) return;
      if (data.progress) signal("progress:" + data.progress);
      else if (data.error) finish(data.error, true);
      else {
        result = data.bytes;
        finish("done", false);
      }
    };
    worker.postMessage({ job, bytes }, [bytes.buffer]);
  } catch (e) {
    finish(String(e), true);
  }
};
