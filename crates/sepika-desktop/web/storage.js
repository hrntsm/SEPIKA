import "./bridge.js";
import init from "./sepika.js";
const el = (id) => document.getElementById(id);
const dlg = el("projects"), input = el("input"), list = el("entries"), button = el("library");
const set = (mark, text) => {
  el("status").textContent = text;
  el("status").dataset.mark = mark;
};
let db, active, incoming, dirty = false, rev = 0, saveFailed = false, waiting, busy = false;
const queue = [];
function notify(event) {
  if (waiting) {
    const f = waiting;
    waiting = null;
    f(event);
  } else queue.push(event);
}
globalThis.nextProjectEvent = () =>
  queue.length ? Promise.resolve(queue.shift()) : new Promise((cb) => waiting = cb);
globalThis.projectBytes = () => incoming.data;
function database() {
  return new Promise((resolve, reject) => {
    const req = indexedDB.open("sepika-workspaces", 1);
    req.onupgradeneeded = () => {
      for (const store of ["catalog", "files", "state"]) req.result.createObjectStore(store);
    };
    req.onerror = () => reject(req.error);
    req.onsuccess = () => resolve(req.result);
  });
}
function tx(write, op) {
  return new Promise((resolve, reject) => {
    const t = db.transaction(["catalog", "files", "state"], write ? "readwrite" : "readonly");
    const get = (k) => t.objectStore(k);
    try {
      const req = op(get("catalog"), get("files"), get("state"));
      t.oncomplete = () => resolve(req?.result);
    } catch (error) {
      // 途中で put 自体が例外を投げた場合も、先行する一覧の更新を残さない。
      t.abort();
      reject(error);
      return;
    }
    t.onabort = () => reject(t.error ?? new Error("書き込み中止"));
  });
}
const fresh = (name) => ({ id: crypto.randomUUID(), name });
const normalize = (s) => /\.ovika$/i.test(s) ? s : s + ".ovika";
const failed = (e) =>
  set("error", "自動保存失敗　OVIKA 出力で退避してください　" + (e?.message || e));
globalThis.projectError = (e) => {
  saveFailed = true;
  failed(e);
};
function commit(data, name, serial) {
  saveFailed = false;
  const id = ++rev;
  active ??= fresh(normalize(name));
  const info = { ...active, saved: Date.now(), bytes: data.length };
  active = info;
  dirty = true;
  set("saving", "保存中…");
  tx(true, (cat, files, state) => {
    cat.put(info, info.id);
    files.put(data, info.id);
    state.put(info.id, "active");
  }).then(() => {
    // 保存中の追加入力を保存済みと表示しない。
    if (id !== rev) return;
    dirty = false;
    notify("saved:" + serial);
    set("saved", "自動保存済み　" + info.name);
  }).catch((e) => {
    if (id !== rev) return;
    globalThis.projectError(e);
    notify("failed:" + serial);
  });
}
globalThis.newBrowserProject = (sample) => {
  const base = sample ? "青葉事務所（例題）" : "新規物件";
  active = fresh(base + " " + new Date().toLocaleString("sv-SE").replace(/:/g, "-") + ".ovika");
  set(sample ? "sample" : "new", base);
};
globalThis.projectChanged = () => {
  saveFailed = false;
  rev++;
  dirty = true;
  set("waiting", "変更あり　保存待ち");
};
globalThis.storeOvika = (view, title, download, serial) => {
  if (download) globalThis.sepikaDownloadZip(view, active?.name || normalize(title));
  else commit(view.slice(), title, serial);
};
function load(info, data, mode) {
  if (incoming || busy || (dirty && !saveFailed)) {
    set("blocked", "処理の完了をお待ちください");
    return;
  }
  if (!data) {
    set("rejected", "物件データがありません");
    return;
  }
  if (
    dirty &&
    !confirm(
      "自動保存に失敗した作業があります。必要なら先に OVIKA を出力してください。未保存の変更を破棄して別の物件を開きますか？",
    )
  ) return;
  incoming = { info, data, mode };
  notify(mode + ":" + info.name);
}
globalThis.projectOpened = (ok, text, serial) => {
  const { info, data, mode } = incoming;
  incoming = null;
  if (!ok) {
    set("rejected", "読込失敗　" + text);
    return;
  }
  active = info;
  dirty = false;
  saveFailed = false;
  if (mode === "import") {
    commit(data, info.name, serial);
    return;
  }
  const current = ++rev;
  tx(true, (_, __, s) => s.put(info.id, "active")).then(() => {
    if (current === rev) set("opened", "開きました　" + info.name);
  }).catch(failed);
};
globalThis.pickOvika = () => {
  input.value = "";
  input.click();
};
input.onchange = async () => {
  try {
    const f = input.files[0];
    if (!f) return;
    const name = await unique(f.name);
    load(fresh(name), new Uint8Array(await f.arrayBuffer()), "import");
  } catch (e) {
    set("rejected", "読込失敗　" + e);
  }
};
const catalog = () => tx(false, (c) => c.getAll());
const bytes = (id) => tx(false, (_, f) => f.get(id));
async function unique(name) {
  const used = new Set((await catalog()).map((r) => r.name));
  for (let k = 2, base = name; used.has(name); k++) {
    name = base.replace(/\.ovika$/i, "") + " (" + k + ").ovika";
  }
  return name;
}
function control(label, fn, disabled = false) {
  const b = document.createElement("button");
  b.textContent = label;
  b.disabled = disabled;
  b.onclick = async () => {
    try {
      await fn();
    } catch (e) {
      el("feedback").textContent = String(e);
    }
  };
  return b;
}
async function render() {
  const rows = (await catalog()).sort((a, b) => b.saved - a.saved);
  list.replaceChildren();
  el("feedback").textContent = rows.length ? "" : "保存した物件はまだありません";
  for (const r of rows) {
    const current = active?.id === r.id;
    const row = document.createElement("div"), label = document.createElement("div");
    row.className = "project";
    const title = document.createElement("strong");
    title.textContent = r.name;
    const meta = document.createElement("small");
    meta.textContent = (current ? "作業中　" : "") + new Date(r.saved).toLocaleString("ja-JP") +
      "　" + Math.ceil(r.bytes / 1024) + " KB";
    label.append(title, meta);
    row.append(
      label,
      control("開く", async () => {
        const data = await bytes(r.id);
        dlg.close();
        load(r, data, "switch");
      }, current),
      control("複製", async () => {
        const name = await unique(r.name),
          copy = { ...fresh(name), saved: Date.now(), bytes: r.bytes };
        const data = await bytes(r.id);
        if (!data) throw Error("物件データがありません");
        await tx(true, (c, f) => {
          c.put(copy, copy.id);
          f.put(data, copy.id);
        });
        await render();
      }),
      control("保存名", async () => {
        const name = prompt("自動保存と出力に使う名前", r.name.replace(/\.ovika$/i, ""))?.trim();
        if (!name) return;
        if (/[\\/:*?"<>|]/.test(name)) throw Error("ファイル名に使えない記号があります");
        const newName = normalize(name);
        if ((await catalog()).some((a) => a.name === newName && a.id !== r.id)) {
          throw Error("同名の保存データがあります");
        }
        r.name = newName;
        await tx(true, (c) => c.put(r, r.id));
        if (current) {
          active = r;
          if (!dirty) set("saved", "自動保存済み　" + r.name);
        }
        await render();
      }),
      control("出力", async () => globalThis.sepikaDownloadZip(await bytes(r.id), r.name)),
      control("削除", async () => {
        if (!confirm("「" + r.name + "」の自動保存を削除しますか？")) return;
        await tx(true, (c, f) => {
          c.delete(r.id);
          f.delete(r.id);
        });
        await render();
      }, current),
    );
    list.append(row);
  }
}
button.onclick = async () => {
  if ((dirty && !saveFailed) || incoming || busy || !db) return;
  dlg.showModal();
  await render();
};
globalThis.addEventListener("beforeunload", (e) => {
  if (dirty) {
    e.preventDefault();
    e.returnValue = true;
  }
});
document.addEventListener("calculation-state", (e) => {
  busy = e.detail;
  button.disabled = busy;
});
const refocus = () => document.querySelector("textarea")?.focus({ preventScroll: true });
dlg.onclose = () => {
  refocus();
  globalThis.refreshStart();
};
for (const name of ["pointerdown", "pointerup", "mousedown", "mouseup", "keydown", "keyup"]) {
  dlg.addEventListener(name, (e) => e.stopPropagation());
  button.addEventListener(name, (e) => e.stopPropagation());
}
async function refreshStart() {
  const id = await tx(false, (_, __, s) => s.get("active"));
  const rows = (await catalog()).sort((a, b) =>
    Number(b.id === id) - Number(a.id === id) || b.saved - a.saved
  );
  notify(
    "catalog:" + JSON.stringify(rows.map((r) => ({
      id: r.id,
      name: r.name,
      detail: new Date(r.saved).toLocaleString("ja-JP"),
    }))),
  );
}
globalThis.refreshStart = () => refreshStart().catch(failed);
globalThis.openRecent = async (id) => {
  try {
    const info = await tx(false, (c) => c.get(id));
    if (!info) throw Error("物件が見つかりません");
    load(info, await bytes(id), "switch");
  } catch (error) {
    set("rejected", "読込失敗　" + error);
    globalThis.refreshStart();
  }
};
async function session() {
  try {
    db = await database();
    await refreshStart();
    set("start", "スタート");
  } catch (e) {
    failed(e);
  }
  await enableOffline();
  await init();
}
if (navigator.locks) {
  navigator.locks.request("sepika-workspaces", { ifAvailable: true }, async (lock) => {
    if (!lock) {
      set("locked", "ほかのタブを閉じて再読込してください");
      return;
    }
    // 同一物件を別タブから同時に更新させないため、タブが閉じるまでロックを保つ。
    await session();
    await new Promise(() => {});
  }).catch((e) => {
    console.error(e);
    set("error", "起動できません　" + e);
  });
} else await session();

async function enableOffline() {
  try {
    const registration = await navigator.serviceWorker.register("./sw.js", {
      updateViaCache: "none",
    });
    const showCache = () => {
      if (registration.waiting && registration.active) {
        el("cache").textContent = "更新あり　保存後に全タブを閉じて再起動";
      } else if (registration.active) {
        el("cache").textContent = "オフライン対応";
      } else {
        el("cache").textContent = registration.installing ? "オフライン準備中" : "キャッシュ未確認";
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
    el("cache").textContent = "キャッシュ未確認";
    console.error(e);
  }
}
