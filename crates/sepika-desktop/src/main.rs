#![cfg_attr(windows, windows_subsystem = "windows")]

#[cfg(any(windows, target_arch = "wasm32", test))]
#[cfg_attr(not(any(windows, target_arch = "wasm32")), allow(dead_code))]
mod cad;
#[cfg(any(windows, target_arch = "wasm32", test))]
#[cfg_attr(not(any(windows, target_arch = "wasm32")), allow(dead_code))]
mod editing;
#[cfg(any(windows, target_arch = "wasm32"))]
mod gpu;
#[cfg(any(windows, target_arch = "wasm32"))]
mod icons;
#[cfg(any(windows, target_arch = "wasm32", test))]
#[cfg_attr(not(any(windows, target_arch = "wasm32")), allow(dead_code))]
mod pick;
#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod prefs;
#[cfg(any(windows, target_arch = "wasm32", test))]
#[cfg_attr(not(any(windows, target_arch = "wasm32")), allow(dead_code))]
mod project;
#[cfg(any(windows, target_arch = "wasm32", test))]
#[cfg_attr(not(any(windows, target_arch = "wasm32")), allow(dead_code))]
mod scene;
#[cfg(any(windows, target_arch = "wasm32", test))]
#[cfg_attr(not(any(windows, target_arch = "wasm32")), allow(dead_code))]
mod state;
#[cfg(any(windows, target_arch = "wasm32"))]
mod ui;

#[cfg(not(any(windows, target_arch = "wasm32")))]
fn main() {
    eprintln!("SEPIKAの新画面はWindows専用です。");
}

#[cfg(any(windows, target_arch = "wasm32"))]
fn main() {
    use gpui::{
        App, Bounds, WindowBackgroundAppearance, WindowBounds, WindowOptions, prelude::*, px, size,
    };
    #[cfg(windows)]
    let application = gpui_platform::application();
    #[cfg(target_arch = "wasm32")]
    let application = {
        if web_sys::window().is_none() {
            return;
        }
        gpui_platform::web_init();
        gpui_platform::single_threaded_web()
    };
    application.run(|cx: &mut App| {
        #[cfg(target_arch = "wasm32")]
        cx.text_system()
            .add_fonts(vec![std::borrow::Cow::Borrowed(include_bytes!(
                "../../sepika-pdf/fonts/BIZUDPGothic-Regular.ttf"
            ))])
            .expect("日本語フォントを読み込めません");
        let mut options = WindowOptions {
            window_bounds: Some(WindowBounds::Windowed(Bounds::centered(
                None,
                size(px(1280.), px(822.)),
                cx,
            ))),
            window_min_size: Some(size(px(960.), px(640.))),
            #[cfg(target_arch = "wasm32")]
            window_background: WindowBackgroundAppearance::Opaque,
            #[cfg(windows)]
            window_background: WindowBackgroundAppearance::Transparent,
            ..Default::default()
        };
        if let Some(bar) = options.titlebar.as_mut() {
            bar.title = Some("SEPIKA  |  建物入力".into());
        }
        cx.open_window(options, |window, cx| {
            let main = window.window_handle().window_id();
            cx.on_window_closed(move |cx, id| {
                if id == main {
                    cx.quit()
                }
            })
            .detach();
            cx.new(|cx| ui::Shell::new(window, cx))
        })
        .detach_and_log_err(cx);
        cx.activate(true);
    });
}
