//! 断面表示: 線材（梁・柱・ブレース）を断面形状の押し出しソリッドで描画する。
//!
//! 各部材の断面輪郭（局所 y-z 平面の多角形）を材軸に沿って押し出し、
//! 側面を四角形フェイスに分解してカメラ空間の奥行きでソートし（画家の
//! アルゴリズム）、面法線に応じた簡易シェーディングで塗る。egui の
//! ペインタには Z バッファがないため、フェイス単位の奥行きソートで
//! 前後関係を近似する（凹型断面同士の貫入など厳密でないケースは許容）。
//!
//! 断面の向きは解析と同じ局所座標系（[`LocalFrame`]: ex=材軸,
//! ey=ref_vector 直交化, ez=ex×ey）を用い、輪郭の y がせい方向（ey）、
//! z が幅方向（ez）に対応する。

use crate::theme;
use sepika_app::analysis::LocalFrame;
use sepika_app::model::SectionShape;
use sepika_app::model::{ElementKind, Model, Section};

use super::Projector;

pub(super) use sepika_app::section_view::{section_inner_outline, section_outline};

/// 奥行きソート対象の描画要素。
enum SolidPrim {
    /// 側面の四角形フェイス（塗り＋縁線）
    Quad {
        pts: [egui::Pos2; 4],
        fill: egui::Color32,
        stroke: egui::Color32,
    },
    /// 端面の輪郭線（凹型断面があるため塗らずに線のみ）
    Outline {
        pts: Vec<egui::Pos2>,
        color: egui::Color32,
    },
}

/// RGB を `shade`（0–1）倍して明度を落とす（アルファは保持）。
fn shaded(c: egui::Color32, shade: f32) -> egui::Color32 {
    let s = shade.clamp(0.0, 1.0);
    egui::Color32::from_rgb(
        (c.r() as f32 * s) as u8,
        (c.g() as f32 * s) as u8,
        (c.b() as f32 * s) as u8,
    )
}

/// フェイス（カメラ空間の四角形）の簡易シェーディング係数。
/// 法線の視線方向成分が大きい（正面向き）ほど明るくする。
fn face_shade(quad: &[[f32; 3]; 4]) -> f32 {
    let e1 = [
        quad[1][0] - quad[0][0],
        quad[1][1] - quad[0][1],
        quad[1][2] - quad[0][2],
    ];
    let e2 = [
        quad[3][0] - quad[0][0],
        quad[3][1] - quad[0][1],
        quad[3][2] - quad[0][2],
    ];
    let n = [
        e1[1] * e2[2] - e1[2] * e2[1],
        e1[2] * e2[0] - e1[0] * e2[2],
        e1[0] * e2[1] - e1[1] * e2[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len < 1e-9 {
        return 1.0;
    }
    0.45 + 0.55 * (n[2].abs() / len)
}

/// 断面の基本色。RC 系はコンクリートのグレー、鋼はスチールブルー。
fn base_color(shape: Option<&SectionShape>) -> egui::Color32 {
    match shape {
        Some(
            SectionShape::RcBeamRect { .. }
            | SectionShape::RcColumnRect { .. }
            | SectionShape::RcColumnCircle { .. }
            | SectionShape::RcWall { .. }
            | SectionShape::RcSlab { .. },
        ) => theme::GRAY_300,
        Some(_) => theme::BLUE_300,
        None => theme::GRAY_300,
    }
}

/// `coords` はモデル節点順の表示座標 [mm]。二次部材は `show_secondary` が真の場合だけ描く。
/// 戻り値は（表示対象のうち断面を描けなかった本数、描画順の通常部材本体）。
#[cfg(test)]
pub(super) fn draw_section_solids(
    painter: &egui::Painter,
    model: &Model,
    coords: &[[f64; 3]],
    proj: &Projector,
    show_secondary: bool,
    frame_filter: super::FrameFilter,
    actual_placement: bool,
) -> (usize, super::pick::MemberBodies) {
    draw_section_solids_with_displacements(
        painter,
        model,
        coords,
        proj,
        show_secondary,
        frame_filter,
        actual_placement,
        None,
        0.0,
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn draw_section_solids_with_displacements(
    painter: &egui::Painter,
    model: &Model,
    coords: &[[f64; 3]],
    proj: &Projector,
    show_secondary: bool,
    frame_filter: super::FrameFilter,
    actual_placement: bool,
    disp: Option<&[[f64; 6]]>,
    deform_scale: f64,
) -> (usize, super::pick::MemberBodies) {
    let mut bodies = super::pick::MemberBodies::default();
    let mut prims: Vec<(f32, Option<sepika_app::model::SupportMemberId>, SolidPrim)> = Vec::new();
    let mut skipped = 0usize;

    let mut extrude = |id: Option<sepika_app::model::SupportMemberId>,
                       p_i: [f64; 3],
                       p_j: [f64; 3],
                       ref_vector: [f64; 3],
                       reverse_width: bool,
                       sec: &Section,
                       base: egui::Color32|
     -> bool {
        let Some(outline) = section_outline(sec) else {
            return false;
        };
        let d = sepika_app::geometry::vec3::sub(p_j, p_i);
        if sepika_app::geometry::vec3::dot(d, d) < 1e-6 {
            return true;
        }
        let Ok(frame) = LocalFrame::from_nodes(p_i, p_j, ref_vector) else {
            return false;
        };
        let ey = frame.rot[1];
        let ez = frame.rot[2].map(|value| if reverse_width { -value } else { value });
        let ring = |p: [f64; 3]| -> Vec<[f32; 3]> {
            outline
                .iter()
                .map(|&[y, z]| {
                    let w = [
                        p[0] + ey[0] * y + ez[0] * z,
                        p[1] + ey[1] * y + ez[1] * z,
                        p[2] + ey[2] * y + ez[2] * z,
                    ];
                    proj.cam_space(w)
                })
                .collect()
        };
        let ring_i = ring(p_i);
        let ring_j = ring(p_j);

        let n = outline.len();
        for k in 0..n {
            let k1 = (k + 1) % n;
            let quad = [ring_i[k], ring_i[k1], ring_j[k1], ring_j[k]];
            let depth = (quad[0][2] + quad[1][2] + quad[2][2] + quad[3][2]) * 0.25;
            let shade = face_shade(&quad);
            let fill = shaded(base, shade);
            prims.push((
                depth,
                id,
                SolidPrim::Quad {
                    pts: [
                        proj.cam_to_screen(quad[0]),
                        proj.cam_to_screen(quad[1]),
                        proj.cam_to_screen(quad[2]),
                        proj.cam_to_screen(quad[3]),
                    ],
                    fill,
                    stroke: shaded(base, shade * 0.6),
                },
            ));
        }
        for ring in [&ring_i, &ring_j] {
            let depth = ring.iter().map(|r| r[2]).sum::<f32>() / n as f32;
            prims.push((
                depth,
                id,
                SolidPrim::Outline {
                    pts: ring.iter().map(|&r| proj.cam_to_screen(r)).collect(),
                    color: shaded(base, 0.5),
                },
            ));
        }
        true
    };

    for elem in &model.elements {
        if !frame_filter.shows(elem.id) {
            continue;
        }
        let is_line_member = matches!(elem.kind, ElementKind::Beam | ElementKind::Brace);
        if !is_line_member || elem.nodes.len() < 2 {
            continue;
        }
        let n0 = elem.nodes[0].index();
        let n1 = elem.nodes[1].index();
        if n0 >= coords.len() || n1 >= coords.len() {
            continue;
        }
        let Some(sec) = model.element_section(elem) else {
            skipped += 1;
            continue;
        };
        let base = base_color(sec.shape.as_ref());
        let Some(ends) = super::primary_display_ends(model, elem, disp, deform_scale) else {
            skipped += 1;
            continue;
        };
        if !extrude(
            Some(sepika_app::model::SupportMemberId::Primary(elem.id)),
            ends[0],
            ends[1],
            elem.local_axis.ref_vector,
            false,
            sec,
            base,
        ) {
            skipped += 1;
        }
    }

    if show_secondary {
        for sm in model.beams().chain(model.posts()) {
            if actual_placement {
                if !super::secondary_shape_visible(model, sm, frame_filter) {
                    continue;
                }
                let Ok(placement) =
                    model.beam_placement(sepika_app::model::SupportMemberId::Secondary(sm.id))
                else {
                    skipped += 1;
                    continue;
                };
                let Some(sec) = sm.section.and_then(|sid| model.section(sid)) else {
                    skipped += 1;
                    continue;
                };
                if !extrude(
                    Some(sepika_app::model::SupportMemberId::Secondary(sm.id)),
                    placement.actual_ends[0],
                    placement.actual_ends[1],
                    placement.axes[1],
                    sm.display_local_axis.is_some_and(|axis| axis.reverse_width),
                    sec,
                    theme::BEST_YELLOW,
                ) {
                    skipped += 1;
                }
                continue;
            }
            let Some([n0, n1]) = super::secondary_end_node_indices(model, sm) else {
                continue;
            };
            if n0 >= coords.len() || n1 >= coords.len() {
                continue;
            }
            let Some(sec) = sm.section.and_then(|sid| model.section(sid)) else {
                skipped += 1;
                continue;
            };
            let (p_i, p_j) = (coords[n0], coords[n1]);
            let dxy = ((p_j[0] - p_i[0]).powi(2) + (p_j[1] - p_i[1]).powi(2)).sqrt();
            let ref_vector = if dxy < 1.0 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            };
            if !extrude(None, p_i, p_j, ref_vector, false, sec, theme::BEST_YELLOW) {
                skipped += 1;
            }
        }
    }

    prims.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    for (_, id, prim) in prims {
        match prim {
            SolidPrim::Quad { pts, fill, stroke } => {
                if let Some(id) = id {
                    bodies.push_target(id, pts.to_vec(), true, true, 0.5);
                }
                painter.add(egui::Shape::convex_polygon(
                    pts.to_vec(),
                    fill,
                    egui::Stroke::new(0.5_f32, stroke),
                ));
            }
            SolidPrim::Outline { pts, color } => {
                if let Some(id) = id {
                    bodies.push_target(id, pts.clone(), true, false, 1.0);
                }
                painter.add(egui::Shape::closed_line(
                    pts,
                    egui::Stroke::new(1.0_f32, color),
                ));
            }
        }
    }
    (skipped, bodies)
}

#[cfg(test)]
#[path = "../../../sepika-app/tests/support/h_column_model.rs"]
mod h_column_fixture;

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::ElemId;

    fn beam_model() -> Model {
        let mut model = crate::sample::portal_frame();
        model.elements = vec![model.elements[2].clone()];
        model.elements[0].id = ElemId(0);
        model
    }

    #[test]
    fn h_column_direction_turns_the_drawn_flange_outline() {
        let mut camera = super::super::CameraState::default();
        camera.snap_to_direction([0.0, 0.0, 1.0]);
        let projector = Projector::new([0.0; 3], &camera, 1.0, [400.0, 400.0]);
        for (direction, (width_px, height_px)) in [
            ([1.0, 0.0, 0.0], (600.0, 300.0)),
            ([0.0, 1.0, 0.0], (300.0, 600.0)),
        ] {
            let model = h_column_fixture::cantilever(crate::sample::portal_frame(), direction);
            let coords: Vec<_> = model.nodes.iter().map(|node| node.coord).collect();
            let context = egui::Context::default();
            let output = context.run_ui(egui::RawInput::default(), |ui| {
                let (skipped, _) = draw_section_solids(
                    ui.painter(),
                    &model,
                    &coords,
                    &projector,
                    false,
                    super::super::FrameFilter::default(),
                    true,
                );
                assert_eq!(skipped, 0);
            });
            let outlines: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|clipped| match &clipped.shape {
                    egui::Shape::Path(path) if path.closed && path.points.len() > 4 => Some(path),
                    _ => None,
                })
                .collect();
            assert_eq!(outlines.len(), 2);
            for path in outlines {
                let bounds = egui::Rect::from_points(&path.points);
                assert!(
                    (bounds.width() - width_px).abs() < 0.01,
                    "{direction:?}: {bounds:?}"
                );
                assert!(
                    (bounds.height() - height_px).abs() < 0.01,
                    "{direction:?}: {bounds:?}"
                );
            }
        }
    }

    #[test]
    fn rendered_h_section_keeps_empty_space_and_contour_neighborhood_distinct() {
        let model = beam_model();
        let coords = model.nodes.iter().map(|n| n.coord).collect::<Vec<_>>();
        let mut cam = super::super::CameraState::default();
        cam.snap_to_direction([1.0, 0.0, 0.0]);
        let proj = Projector::new([3000.0, 0.0, 3500.0], &cam, 1.0, [400.0, 400.0]);
        let ctx = egui::Context::default();
        let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
            let (_, bodies) = draw_section_solids(
                ui.painter(),
                &model,
                &coords,
                &proj,
                false,
                super::super::FrameFilter::default(),
                false,
            );
            assert_eq!(bodies.pick(proj.project([3000.0, -50.0, 3500.0])), None);
            assert_eq!(
                bodies.pick(proj.project([3000.0, -10.0, 3500.0])),
                Some(ElemId(0))
            );
            assert_eq!(
                bodies.pick(proj.project([3000.0, -100.0, 3700.0])),
                Some(ElemId(0))
            );
        });
    }

    #[test]
    fn rendered_solid_faces_use_actual_depth_sorted_paint_order() {
        let mut model = beam_model();
        let mut other = model.elements[0].clone();
        other.id = ElemId(1);
        model.elements.push(other);
        let coords = model.nodes.iter().map(|n| n.coord).collect::<Vec<_>>();
        let cam = super::super::CameraState::default();
        let proj = Projector::new([3000.0, 0.0, 3500.0], &cam, 0.4, [400.0, 400.0]);
        let ctx = egui::Context::default();
        let mut bodies = None;
        let output = ctx.run_ui(egui::RawInput::default(), |ui| {
            bodies = Some(
                draw_section_solids(
                    ui.painter(),
                    &model,
                    &coords,
                    &proj,
                    false,
                    super::super::FrameFilter::default(),
                    false,
                )
                .1,
            );
        });
        let face = output
            .shapes
            .iter()
            .filter_map(|clipped| match &clipped.shape {
                egui::Shape::Path(path) if path.fill != egui::Color32::TRANSPARENT => Some(path),
                _ => None,
            })
            .find(|path| {
                let a = path.points[1] - path.points[0];
                let b = path.points[3] - path.points[0];
                (a.x * b.y - a.y * b.x).abs() > 100.0
            })
            .expect("面積を持つ描画面");
        let center = face
            .points
            .iter()
            .map(|p| p.to_vec2())
            .fold(egui::Vec2::ZERO, |a, b| a + b)
            / face.points.len() as f32;
        assert_eq!(bodies.unwrap().pick(center.to_pos2()), Some(ElemId(1)));
    }
}
