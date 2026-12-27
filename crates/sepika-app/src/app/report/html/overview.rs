use super::super::{markup::escape, ReportInfo};
use sepika_core::{
    ids::NodeId,
    model::{ElementKind, Model},
};
use std::fmt::Write;

pub(in super::super) fn cover(model: &Model, info: &ReportInfo) -> String {
    let Some(view) = perspective(model) else {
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
            write!(out, "<dt>{label}</dt><dd>{}</dd>", escape(value)).unwrap();
        }
    }
    write!(out,"</dl></div><figure>{view}<figcaption>架構パース　生成時入力の部材軸・床領域・壁領域</figcaption></figure></section>").unwrap();
    out
}

fn perspective(model: &Model) -> Option<String> {
    let mut shapes = Vec::new();
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let coords = |nodes: &[NodeId]| {
        nodes
            .iter()
            .map(|&id| model.node(id).map(|n| n.coord))
            .collect::<Option<Vec<_>>>()
    };
    let mut add = |points: Vec<[f64; 3]>, style: &'static str| -> Option<()> {
        for p in &points {
            for i in 0..3 {
                if !p[i].is_finite() {
                    return None;
                }
                min[i] = min[i].min(p[i]);
                max[i] = max[i].max(p[i]);
            }
        }
        shapes.push((points, style));
        Some(())
    };
    for floor in &model.floor_regions {
        if !floor.slab_ids.is_empty() && floor.boundary.len() >= 3 {
            add(
                coords(&floor.boundary)?,
                r##"fill="#68c5b4" fill-opacity=".36" stroke="#238576""##,
            )?;
        }
        for beam in &floor.secondary_beams {
            if let Some((a, b)) = model.secondary_member_end_points(beam) {
                add(vec![a, b], r##"stroke="#006961" stroke-width="2.5""##)?;
            }
        }
    }
    for wall in &model.wall_regions {
        if !wall.wall_plate_ids.is_empty() && wall.boundary.len() >= 3 {
            add(
                coords(&wall.boundary)?,
                r##"fill="#90adca" fill-opacity=".55" stroke="#466584""##,
            )?;
        }
    }
    for e in &model.elements {
        match e.kind {
            ElementKind::Beam => add(
                coords(e.nodes.get(..2)?)?,
                r##"stroke="#1b4058" stroke-width="4""##,
            )?,
            ElementKind::Brace => add(
                coords(e.nodes.get(..2)?)?,
                r##"stroke="#ad602e" stroke-width="3""##,
            )?,
            _ => {}
        }
    }
    let center: [f64; 3] = std::array::from_fn(|i| min[i].midpoint(max[i]));
    let span = (0..3).map(|i| max[i] - min[i]).fold(0., f64::max);
    if !span.is_finite() || span <= 0. {
        return None;
    }
    let mut left = f64::INFINITY;
    let mut right = f64::NEG_INFINITY;
    let mut top = f64::INFINITY;
    let mut bottom = f64::NEG_INFINITY;
    let (sin_elevation, cos_elevation) = 26_f64.to_radians().sin_cos();
    for (points, _) in &mut shapes {
        for p in points {
            let [x, y, z] = std::array::from_fn(|i| (p[i] - center[i]) / span);
            let forward = 0.6 * x - 0.8 * y;
            let depth = cos_elevation * forward + sin_elevation * z;
            let scale = 1. / (1. - depth / 5.);
            *p = [
                scale * (0.8 * x + 0.6 * y),
                scale * (sin_elevation * forward - cos_elevation * z),
                depth,
            ];
            left = left.min(p[0]);
            right = right.max(p[0]);
            top = top.min(p[1]);
            bottom = bottom.max(p[1]);
        }
    }
    let fit = (378. / (right - left)).min(292. / (bottom - top));
    if !fit.is_finite() {
        return None;
    }
    let depth =
        |points: &[[f64; 3]]| points.iter().map(|p| p[2]).sum::<f64>() / points.len() as f64;
    shapes.sort_by(|a, b| depth(&a.0).total_cmp(&depth(&b.0)));
    let mut svg = String::from(
        r#"<svg role="img" aria-label="架構パース" viewBox="0 0 440 340" stroke-linejoin="round" stroke-linecap="round">"#,
    );
    for (points, style) in shapes {
        let tag = if points.len() == 2 {
            "polyline"
        } else {
            "polygon"
        };
        write!(svg, r#"<{tag} {style} points=""#).unwrap();
        for [x, y, _] in points {
            write!(
                svg,
                "{:.2},{:.2} ",
                220. + fit * (x - left.midpoint(right)),
                170. + fit * (y - top.midpoint(bottom))
            )
            .unwrap();
        }
        svg.push_str("\"/>");
    }
    svg.push_str(r##"<g fill="#006961" font-size="13"><path d="M35 307v-32m-21 20 21 12 29 10" stroke="#006961" stroke-width="2" fill="none"/><text x="31" y="269">Z</text><text x="66" y="323">X</text><text x="6" y="291">Y</text></g></svg>"##);
    Some(svg)
}
