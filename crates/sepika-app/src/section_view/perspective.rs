use super::{section_inner_outline, section_outline};
use sepika_core::{
    geom::vec3,
    ids::NodeId,
    model::{ElementKind, Model, Section, SupportMemberId},
};
use std::fmt::Write;

type Point = [f64; 3];

struct Shape {
    points: Vec<Point>,
    style: String,
}

fn member(
    shapes: &mut Vec<Shape>,
    model: &Model,
    id: SupportMemberId,
    section: Option<&Section>,
    ends: [Point; 2],
    brace: bool,
) {
    let color = match id {
        _ if brace => "#bb5a26",
        SupportMemberId::Secondary(_) => "#00776c",
        _ => "#1b4058",
    };
    let solid = section.and_then(|s| {
        let placement = model.beam_placement(id).ok()?;
        extrude(shapes, s, placement, brace)
    });
    let class = if solid.is_some() {
        r#"class="member-axis" display="none""#
    } else {
        r#"class="unresolved""#
    };
    shapes.push(Shape {
        points: ends.to_vec(),
        style: format!(r#"{class} stroke="{color}" stroke-width="1.6""#),
    });
}

fn extrude(
    shapes: &mut Vec<Shape>,
    s: &Section,
    placement: sepika_core::model::BeamPlacement,
    brace: bool,
) -> Option<()> {
    let id = placement.member;
    let outline = section_outline(s)?;
    let [_, ey, ez] = placement.axes;
    let [a, b] = placement.actual_ends;
    let palette = if brace {
        ["#ffb35b", "#da692c", "#9b4221"]
    } else if matches!(id, SupportMemberId::Secondary(_)) {
        ["#66c9b6", "#138779", "#085e5e"]
    } else if placement.section_shape.is_steel() {
        ["#80b0cf", "#376d93", "#1d4162"]
    } else {
        ["#e2e9ea", "#a6b8c1", "#728998"]
    };
    let ring = |p, points: &[[f64; 2]]| {
        points
            .iter()
            .map(|&[y, z]| vec3::add(p, vec3::add(vec3::scale(ey, y), vec3::scale(ez, z))))
            .collect::<Vec<_>>()
    };
    let left = ring(a, &outline);
    let right = ring(b, &outline);
    let face = |points, fill: &str| Shape {
        points,
        style: format!(
            r##"class="profile" fill="{fill}" stroke="#243c51" stroke-width=".19" stroke-opacity=".65""##
        ),
    };
    for i in 0..outline.len() {
        let j = (i + 1) % outline.len();
        let n = vec3::cross(vec3::sub(left[j], left[i]), vec3::sub(b, a)).map(f64::abs);
        let tint = if n[2] > n[0].max(n[1]) {
            0
        } else if n[1] > n[0] {
            1
        } else {
            2
        };
        shapes.push(face(
            vec![left[i], left[j], right[j], right[i]],
            palette[tint],
        ));
    }
    let inner = section_inner_outline(s);
    for (p, mut cap) in [(a, left), (b, right)] {
        if let Some(inner) = &inner {
            cap.push(cap[0]);
            let hole = ring(p, inner);
            cap.extend(hole.iter().rev());
            cap.push(*hole.last()?);
        }
        shapes.push(face(cap, palette[1]));
    }
    Some(())
}

/// 生成時の入力を断面付きの架構パースにする。描画範囲が定まらないモデルでは None。
pub fn svg(model: &Model) -> Option<String> {
    let mut shapes = Vec::new();
    let coords = |nodes: &[NodeId]| {
        nodes
            .iter()
            .map(|&id| model.node(id).map(|n| n.coord))
            .collect::<Option<Vec<_>>>()
    };
    for floor in &model.floor_regions {
        for &id in &floor.slab_ids {
            let Ok(slab) = model.resolved_slab_placement(id) else {
                continue;
            };
            shapes.push(Shape {
                points: slab.top_boundary,
                style: r##"fill="#8ccfbe" fill-opacity=".29" stroke="#53877d" stroke-width=".3""##
                    .into(),
            });
        }
        for beam in &floor.secondary_beams {
            if let Some((a, b)) = model.secondary_member_end_points(beam) {
                member(
                    &mut shapes,
                    model,
                    SupportMemberId::Secondary(beam.id),
                    beam.section.and_then(|id| model.section(id)),
                    [a, b],
                    false,
                );
            }
        }
    }
    for wall in &model.wall_regions {
        if !wall.wall_plate_ids.is_empty() && wall.boundary.len() >= 3 {
            shapes.push(Shape {
                points: coords(&wall.boundary)?,
                style: r##"fill="#7996a8" fill-opacity=".9" stroke="#506c81" stroke-width=".5""##
                    .into(),
            });
        }
    }
    for e in &model.elements {
        if matches!(e.kind, ElementKind::Beam | ElementKind::Brace) {
            let ends = [
                model.node(*e.nodes.first()?)?.coord,
                model.node(*e.nodes.get(1)?)?.coord,
            ];
            member(
                &mut shapes,
                model,
                SupportMemberId::Primary(e.id),
                model.element_section(e),
                ends,
                e.kind == ElementKind::Brace,
            );
        }
    }
    project(shapes)
}

fn project(mut shapes: Vec<Shape>) -> Option<String> {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in shapes.iter().flat_map(|s| &s.points) {
        for i in 0..3 {
            if !p[i].is_finite() {
                return None;
            }
            min[i] = min[i].min(p[i]);
            max[i] = max[i].max(p[i]);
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
    let (sin_elevation, cos_elevation) = 23_f64.to_radians().sin_cos();
    for Shape { points, .. } in &mut shapes {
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
    let fit = (406. / (right - left)).min(270. / (bottom - top));
    if !fit.is_finite() {
        return None;
    }
    let depth =
        |points: &[[f64; 3]]| points.iter().map(|p| p[2]).sum::<f64>() / points.len() as f64;
    shapes.sort_by(|a, b| depth(&a.points).total_cmp(&depth(&b.points)));
    let mut svg = String::from(
        r#"<svg xmlns="http://www.w3.org/2000/svg" role="img" aria-label="架構パース" viewBox="0 0 440 318" fill-rule="evenodd" stroke-linejoin="round" stroke-linecap="round">"#,
    );
    for Shape { points, style } in shapes {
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
                154. + fit * (y - top.midpoint(bottom))
            )
            .unwrap();
        }
        svg.push_str("\"/>");
    }
    svg.push_str(r##"<g fill="#006961" font-size="13"><path d="M35 291v-32m-21 20 21 12 29 10" stroke="#006961" stroke-width="2" fill="none"/><text x="31" y="253">Z</text><text x="66" y="307">X</text><text x="6" y="275">Y</text></g></svg>"##);
    Some(svg)
}
