use super::progress;
use wasm_bindgen::prelude::*;
#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace=globalThis,js_name=beginCalculation)]
    pub(super) fn begin(data: &[u8]);
    #[wasm_bindgen(js_namespace=globalThis,js_name=cancelCalculation)]
    pub(super) fn cancel();
    #[wasm_bindgen(js_namespace=globalThis,js_name=nextCalculation)]
    pub(super) async fn next() -> JsValue;
    #[wasm_bindgen(js_namespace=globalThis,js_name=calculationBytes)]
    pub(super) fn response() -> Vec<u8>;
    #[wasm_bindgen(js_namespace=globalThis,js_name=calculationProgress)]
    pub(super) fn advance(stage: &str);
}
#[wasm_bindgen]
pub fn execute(bytes: &[u8]) -> Result<Vec<u8>, JsValue> {
    sepika_app::app::App::web_calculate(bytes, |stage| {
        advance(progress(stage));
        Ok(())
    })
    .map_err(|e| JsValue::from_str(&e))
}

use super::{Arc, AtomicBool, Calculation, Context, Scope, Shell};
use sepika_app::app::{App, calculation::PendingCalculation};

pub(super) struct Run(PendingCalculation);
impl Run {
    pub(super) fn start(
        app: &App,
        scope: Scope,
        _: Arc<AtomicBool>,
        _: &mut Context<Shell>,
    ) -> Result<Self, String> {
        let (data, pending) = app.web_request(scope)?;
        begin(&data);
        Ok(Self(pending))
    }

    pub(super) async fn wait(
        self,
        update: impl FnMut(String) -> bool,
    ) -> Result<Calculation, String> {
        self.0.complete(&receive(update).await?)
    }
}

pub(super) async fn receive(mut update: impl FnMut(String) -> bool) -> Result<Vec<u8>, String> {
    loop {
        let event = next().await.as_string().unwrap_or_default();
        if event == "done" {
            return Ok(response());
        }
        let Some(text) = event.strip_prefix("progress:") else {
            return Err(event);
        };
        if !update(text.to_owned()) {
            cancel();
            return Err("画面を閉じたため計算を停止しました".into());
        }
    }
}

pub(in crate::ui) fn preview(
    app: &App,
) -> Result<impl Future<Output = Result<PreviewResponse, String>> + use<>, String> {
    let (data, pending) = app.web_ratio_request()?;
    begin(&data);
    Ok(async move { Ok((pending, receive(|_| true).await?)) })
}
type PreviewResponse = (sepika_app::app::calculation::PendingRatios, Vec<u8>);
