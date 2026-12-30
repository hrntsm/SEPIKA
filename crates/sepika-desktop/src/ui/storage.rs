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
    #[wasm_bindgen(js_namespace=globalThis,js_name=storeOvika)]
    fn store(bytes: &[u8], name: &str, download: bool);
    #[wasm_bindgen(js_namespace=globalThis,js_name=projectOpened)]
    fn opened(ok: bool, text: &str);
    #[wasm_bindgen(js_namespace=globalThis,js_name=projectChanged)]
    pub(crate) fn changed();
    #[wasm_bindgen(js_namespace=globalThis,js_name=newBrowserProject)]
    pub(crate) fn new_project();
    #[wasm_bindgen(js_namespace=globalThis,js_name=projectError)]
    fn error(text: &str);
}

impl Shell {
    pub(super) fn download_project(&mut self) -> anyhow::Result<String> {
        let p = &mut self.state.project;
        let bytes = p.session.ovika_bytes().map_err(anyhow::Error::msg)?;
        store(&bytes, &p.title, true);
        Ok("OVIKA のダウンロードを開始しました".into())
    }
    pub(super) fn listen_storage(&mut self, cx: &mut Context<Self>) {
        cx.spawn(async move |this, cx| {
            loop {
                let event = next_event().await.as_string().unwrap_or_default();
                if this
                    .update(cx, |shell, cx| {
                        if event == "save" {
                            let p = &mut shell.state.project;
                            match p.session.ovika_bytes() {
                                Ok(data) => store(&data, &p.title, false),
                                Err(e) => {
                                    error(&e);
                                    shell.log(format!("Error　自動保存できません　{e}"))
                                }
                            }
                        } else if let Some((mode, name)) = event.split_once(':') {
                            if shell.loading {
                                opened(false, "処理中のため開けません");
                                return;
                            }
                            let data = project_bytes();
                            match Project::from_ovika(name.into(), &data) {
                                Ok(p) => {
                                    let text = if mode == "resume" {
                                        "自動保存から復元しました"
                                    } else {
                                        "読み込みました"
                                    };
                                    shell.log(format!("{name}　{} 件を{text}", p.members.len()));
                                    shell.install_project(p);
                                    opened(true, text);
                                }
                                Err(e) => {
                                    shell.log(format!("Error　{name}　{e}"));
                                    opened(false, &e.to_string());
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
