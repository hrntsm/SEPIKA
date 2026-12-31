import "./bridge.js";
import "./touch.js";
import init from "./sepika.js";
import { enableProjectOpen, prepareStorage, setStatus } from "./storage.js";

function showStartupError(message) {
  setStatus("error", "起動できません");
  const alert = document.getElementById("startup-error");
  alert.textContent = message;
  alert.hidden = false;
}
async function session() {
  await prepareStorage();
  const adapter = await navigator.gpu?.requestAdapter().catch(() => null);
  if (!adapter) {
    showStartupError(
      "この環境では WebGPU を利用できません。OS とブラウザを更新するか、WebGPU 対応の PC で Chrome または Edge をお使いください。",
    );
    return;
  }
  await enableOffline();
  await init();
  enableProjectOpen();
}
function startupFailed(error) {
  console.error(error);
  showStartupError(
    !globalThis.WebAssembly || error instanceof WebAssembly.CompileError
      ? "WebAssembly を読み込めません。OS とブラウザを更新してから、もう一度お試しください。"
      : "Web版を起動できません。通信状態を確認し、SEPIKA のタブをすべて閉じてから開き直してください。",
  );
}
if (navigator.locks) {
  navigator.locks.request("sepika-workspaces", { ifAvailable: true }, async (lock) => {
    if (!lock) {
      setStatus("locked", "ほかのタブを閉じて再読込してください");
      return;
    }
    // 同一物件を別タブから同時に更新させないため、タブが閉じるまでロックを保つ。
    await session().catch(startupFailed);
    await new Promise(() => {});
  }).catch(startupFailed);
} else await session().catch(startupFailed);

async function enableOffline() {
  const cache = document.getElementById("cache");
  try {
    const registration = await navigator.serviceWorker.register("./sw.js", {
      updateViaCache: "none",
    });
    const showCache = () => {
      if (registration.waiting && registration.active) {
        cache.textContent = "更新あり　保存後に全タブを閉じて再起動";
      } else if (registration.active) {
        cache.textContent = "オフライン対応";
      } else {
        cache.textContent = registration.installing ? "オフライン準備中" : "キャッシュ未確認";
      }
    };
    const watch = () => {
      registration.installing?.addEventListener("statechange", showCache);
      showCache();
    };
    registration.addEventListener("updatefound", watch);
    watch();
    // 初回はオフライン用に取得した WASM をそのまま起動に使う。
    const first = registration.installing ?? registration.active;
    if (!navigator.serviceWorker.controller && first) {
      await new Promise((resolve) => {
        const done = () => {
          if (first.state === "activated" || first.state === "redundant") resolve();
        };
        first.addEventListener("statechange", done);
        done();
      });
    }
  } catch (e) {
    cache.textContent = "キャッシュ未確認";
    console.error(e);
  }
}
