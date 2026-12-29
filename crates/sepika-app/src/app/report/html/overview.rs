use super::super::{markup::escape, ReportInfo};
use crate::section_view::perspective;
use sepika_core::model::Model;
use std::fmt::Write;

pub(in super::super) fn cover(model: &Model, info: &ReportInfo) -> String {
    let Some(view) = perspective::svg(model) else {
        return String::new();
    };
    let name = if info.building.trim().is_empty() {
        "建物概要"
    } else {
        &info.building
    };
    let mut out = format!(
        r#"<section class="overview"><div><h2>{}</h2><dl>"#,
        escape(name)
    );
    for (key, label) in [
        ("structure", "構造・規模"),
        ("usage", "用途"),
        ("assumptions", "架構の条件"),
        ("specifications", "主な仕様"),
    ] {
        if let Some(value) = info.outline.get(key).filter(|v| !v.trim().is_empty()) {
            write!(out, "<dt>{label}</dt><dd>").unwrap();
            super::list(&mut out, value.lines());
            out.push_str("</dd>");
        }
    }
    out.push_str("</dl></div><figure>");
    if view.contains(r#"class="profile""#) {
        out.push_str(
            r#"<input id="show-axes" type="checkbox"><label for="show-axes">線図で見る</label>"#,
        );
    }
    out.push_str(&view);
    out.push_str("<figcaption>架構パース</figcaption></figure></section>");
    out
}
