use gpui::{Svg, prelude::*, px, svg};

pub fn squid() -> &'static [u8] {
    // GPUI は SVG の不透明部分を単色で描くため、元アイコンの背景を除く。
    static MARK: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    MARK.get_or_init(|| {
        include_str!("../../../assets/squid.svg").replace("<rect", "<rect display=\"none\"")
    })
    .as_bytes()
}

pub fn icon(name: &str, side: f32) -> Svg {
    let path = match name {
        "folder" => "M2 18V5Q2 4 3 4H9L12 7H20Q21 7 21 8V10M2 19L5 11H23L20 20H3Z",
        "book" => "M12 6Q7 3 2 5V19Q7 17 12 20Q17 17 22 19V5Q17 3 12 6V20",
        "pick" => "M4 3L20.5 12.5L13 14L10.5 21Z M13 14L18.5 21",
        "plane" => "M2 10L12 5L22 10L12 15Z M2 10V14L12 19L22 14V10 M12 15V19",
        "column" => "M6 5L12 2L18 5V19L12 22L6 19Z M6 5L12 8L18 5 M12 8V22",
        "girder" => "M2 8L16 2L22 5L8 11Z M2 15L8 18L22 12 M5 10V16 M8 18V11 M22 5V12 M19 7V13",
        "brace" => "M3 4H21V20H3Z M3 4L21 20 M3 20L21 4",
        "story" => "M2 7L12 2L22 7L12 12Z M2 12L12 17L22 12 M2 17L12 22L22 17",
        "sect" => "M5 3H19V6H14V18H19V21H5V18H10V6H5Z",
        "joint" => {
            "M2 8H8M16 8H22M2 16H8M16 16H22M8 4H16V20H8Z M11.5 8H12.5 M11.5 12H12.5M11.5 16H12.5"
        }
        "hide" => "M2 12Q12 -2 22 12Q12 26 2 12Z M9 12a3 3 0 1 1 6 0a3 3 0 1 1 -6 0",
        "cube" => "M3 7L12 2L21 7V17L12 22L3 17Z M3 7L12 12L21 7 M12 12V22",
        "plan" => "M4 2V22M20 2V22M2 5H22M2 19H22M12 5V19M4 12H20",
        "node" => "M5 5L17 7L12 19Z M3 3H7V7H3Z M15 5H19V9H15Z M10 17H14V21H10Z",
        "data" => "M3 4H21V20H3Z M3 9H21M3 14H21M10 4V20",
        "split" => "M2 4H22V20H2Z M12 4V20",
        "max" => "M9 4H4V9 M15 4H20V9 M4 15V20H9 M15 20H20V15",
        "reset" => "M3 9V3H9M15 3H21V9M21 15V21H15M9 21H3V15 M7 8H17V16H7Z",
        "step" => "M2 19H22 M4 18V10 M12 18V3 M20 18V10 M4 10L12 3L20 10",
        "plus" => "M12 4V20M4 12H20",
        "minus" => "M4 12H20",
        "left" => "M14 5L7 12L14 19",
        "right" => "M10 5L17 12L10 19",
        "dim" => "M3 4V20M21 4V20M3 12H21M6 9L3 12L6 15M18 9L21 12L18 15",
        "flow" => "M4 5H20M4 5V20M4 14L9 11L14 18L21 9",
        "edit" => "M3 21L4 15L17 2L22 7L9 20Z M14 5L19 10 M4 15L9 20",
        "stack" => "M2 7L12 2L22 7L12 12Z M2 12L12 17L22 12 M2 17L12 22L22 17",
        "cmd" => "M4 6L10 12L4 18M12 18H21",
        "doc" => "M3 4H12L21 13L13 21L3 11Z M7.5 8H8M11 14L15 10",
        "house" => "M4 21V6L14 3V21M14 9L20 11V21M2 21H22M8 9H10M8 13H10M8 17H10M17 14V15",
        "load" => "M2 17H22V21H2ZM7 3V13M3.5 9.5L7 13L10.5 9.5M17 3V13M13.5 9.5L17 13L20.5 9.5",
        "solver" => {
            "M6 16L10 6M13 5L18 8M19 11L17 17M7 19L14 19M12 7L15 17M7 17L18 10 M3 17H7V21H3Z M9 3H13V7H9Z M17 7H21V11H17Z M14 17H18V21H14Z"
        }
        "result" => "M3 3V21H22M6 15L11 10L15 13L21 5M16 5H21V10",
        "report" => "M5 2.5H14L19 7.5V21.5H5Z M14 2.5V8H19M8.5 12H15.5M8.5 16H14",
        "palette" => {
            "M12 3C6 3 2.5 7.5 2.5 12.5C2.5 18 7 21 11 21C16 21 12 16 15.5 15.5H18C24 15.5 22 3 12 3Z M7 11H7.6M10 7.5H10.6M15 7.5H15.6M17.5 11H18.1"
        }
        _ => "",
    };
    let image = svg().size(px(side));
    #[cfg(target_arch = "wasm32")]
    let image = image.flex_shrink_0();
    image.data(format!(r#"<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24"><path d="{path}" fill="none" stroke="black" stroke-width="1.55" stroke-linecap="round" stroke-linejoin="round"/></svg>"#).as_bytes())
}
