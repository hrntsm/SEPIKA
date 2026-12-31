use super::*;
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace=globalThis,js_name=nextProjectEvent)]
    async fn next_event() -> JsValue;
    #[wasm_bindgen(js_namespace=globalThis,js_name=projectBytes)]
    fn project_bytes() -> Vec<u8>;
    #[wasm_bindgen(js_namespace=globalThis,js_name=pickOvika)]
    pub(super) fn pick();
    #[wasm_bindgen(js_namespace=globalThis,js_name=refreshStart)]
    fn refresh_start();
    #[wasm_bindgen(js_namespace=globalThis,js_name=openRecent)]
    fn open_recent(id: &str);
    #[wasm_bindgen(js_namespace=globalThis,js_name=storeOvika)]
    fn store(bytes: &[u8], name: &str, download: bool, serial: u32);
    #[wasm_bindgen(js_namespace=globalThis,js_name=projectOpened)]
    fn opened(ok: bool, text: &str, serial: u32);
    #[wasm_bindgen(js_namespace=globalThis,js_name=projectChanged)]
    pub(crate) fn changed();
    #[wasm_bindgen(js_namespace=globalThis,js_name=newBrowserProject)]
    pub(super) fn new_project(title: &str);
    #[wasm_bindgen(js_namespace=globalThis,js_name=projectError)]
    pub(super) fn error(text: &str);
}

impl start::Start {
    pub(super) fn load_recent(&mut self) {
        refresh_start();
    }
}

impl Shell {
    pub(super) fn open_recent(&mut self, i: usize, _cx: &mut Context<Self>) {
        if let Some(item) = self.start.recent.get(i) {
            open_recent(&item.id);
        }
    }
    pub(super) fn request_save(
        &mut self,
        _as_new: bool,
        _cx: &mut Context<Self>,
    ) -> anyhow::Result<String> {
        self.download_project()
    }
    pub(super) fn choose_file(&mut self, _cx: &mut Context<Self>) {
        pick();
    }

    pub(super) fn save_recovery(&mut self, serial: u32) -> anyhow::Result<()> {
        let p = &mut self.state.project;
        let bytes = self.autosave.archive(p)?;
        store(bytes, &p.title, false, serial);
        Ok(())
    }
    pub(super) fn download_project(&mut self) -> anyhow::Result<String> {
        let p = &mut self.state.project;
        let bytes = self.autosave.archive(p)?;
        store(bytes, &p.title, true, 0);
        Ok("OVIKA のダウンロードを開始しました".into())
    }
    pub(super) fn listen_storage(&mut self, cx: &mut Context<Self>) {
        cx.spawn(async move |this, cx| {
            loop {
                let event = next_event().await.as_string().unwrap_or_default();
                if this
                    .update(cx, |shell, cx| {
                        if let Some((mode, name)) = event.split_once(':') {
                            if mode == "catalog" {
                                match serde_json::from_str(name) {
                                    Ok(rows) => shell.start.recent = rows,
                                    Err(_) => {
                                        shell.start.message = "物件一覧を読み込めません".into()
                                    }
                                }
                                cx.notify();
                                return;
                            }
                            if matches!(mode, "saved" | "failed") {
                                if let Ok(serial) = name.parse() {
                                    shell.autosave.finish(serial, mode == "saved");
                                    cx.notify();
                                }
                                return;
                            }
                            if shell.loading
                                || shell.contact.is_some()
                                || shell.editor.in_progress()
                                || shell.editor.guard.is_some()
                                || shell.review.editing_conditions()
                            {
                                opened(
                                    false,
                                    "処理の完了または編集中の操作の確定・取消後に開いてください",
                                    0,
                                );
                                return;
                            }
                            let data = project_bytes();
                            match Project::from_ovika(name.into(), &data) {
                                Ok(p) => {
                                    let text = "読み込みました";
                                    shell.log(format!("{name}　{} 件を{text}", p.members.len()));
                                    shell.install_project(p, ProjectOrigin::Opened);
                                    let serial = if mode == "import" {
                                        shell.autosave.importing()
                                    } else {
                                        0
                                    };
                                    opened(true, text, serial);
                                }
                                Err(e) => {
                                    shell.log(format!("Error　{name}　{e}"));
                                    shell.start.message = format!("読込失敗　{e}");
                                    opened(false, &e.to_string(), 0);
                                }
                            }
                        }
                        cx.notify()
                    })
                    .is_err()
                {
                    break;
                }
            }
        })
        .detach();
    }
}
