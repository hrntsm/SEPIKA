#![cfg_attr(windows, windows_subsystem = "windows")]

#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod cad;
#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod editing;
#[cfg(windows)]
mod gpu;
#[cfg(windows)]
mod icons;
#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod pick;
#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod prefs;
#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod project;
#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod scene;
#[cfg(any(windows, test))]
#[cfg_attr(not(windows), allow(dead_code))]
mod state;
#[cfg(windows)]
mod ui;

#[cfg(not(windows))]
fn main() {
    eprintln!("SEPIKAの新画面はWindows専用です。");
}

#[cfg(windows)]
fn main() {
    use gpui::{
        App, Bounds, WindowBackgroundAppearance, WindowBounds, WindowOptions, prelude::*, px, size,
    };
    gpui_platform::application().run(|cx: &mut App| {
        let mut options = WindowOptions {
            window_bounds: Some(WindowBounds::Windowed(Bounds::centered(
                None,
                size(px(1280.), px(822.)),
                cx,
            ))),
            window_min_size: Some(size(px(960.), px(640.))),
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
