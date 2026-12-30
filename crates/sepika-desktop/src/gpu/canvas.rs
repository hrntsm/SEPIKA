use super::{Layer, w};
use crate::scene::Sheet;
use anyhow::{Context, Result, bail};
use std::{cell::RefCell, rc::Rc};
use wasm_bindgen::JsCast;

pub struct Renderer(Rc<RefCell<Option<Result<Layer>>>>);
impl Renderer {
    pub fn new(_: &gpui::Window) -> Result<Self> {
        let out = Rc::new(RefCell::new(None));
        let slot = out.clone();
        wasm_bindgen_futures::spawn_local(async move {
            let result = Layer::new().await;
            *slot.borrow_mut() = Some(result);
        });
        Ok(Self(out))
    }
    pub fn draw(&mut self, sheets: &mut [Sheet], size: [f32; 2], scale: f32) -> Result<bool> {
        match self.0.borrow_mut().as_mut() {
            None => Ok(false),
            Some(Err(e)) => bail!("{e:#}"),
            Some(Ok(layer)) => layer.draw(sheets, size, scale),
        }
    }
}

impl Layer {
    async fn new() -> Result<Self> {
        let canvas = web_sys::window()
            .and_then(|w| w.document())
            .and_then(|d| d.get_element_by_id("sheet"))
            .context("図面の描画先が見つかりません")?
            .dyn_into::<web_sys::HtmlCanvasElement>()
            .map_err(|_| anyhow::anyhow!("図面の描画先が Canvas ではありません"))?;
        let instance = w::Instance::default();
        let surface = instance.create_surface(w::SurfaceTarget::Canvas(canvas))?;
        Self::initialize(instance, surface).await
    }
}
