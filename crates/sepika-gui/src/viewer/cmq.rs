//! 節点変位0の梁CMQ図（端部固定値・荷重込み曲げ・せん断）。
//!
//! 描画ソースは表示中荷重ケース（`nav.focus_load_case`。応力図と異なり解析実行を
//! 要しない）の `member`（部材荷重）そのもの。床分配・自重・取り付く壁版の線
//! アンカー・手入力荷重のいずれも同じ図に重ねて描く。

use crate::app::App;
use crate::theme;

use super::{
    diagram, scene::in_plane_offset_dir, CmqAxes, CmqComponent, DiagramPlane, FrameFilter,
    Projector,
};
use sepika_core::model::{DL_CASE_NAME, LL_FRAME_CASE_NAME, LL_SEISMIC_CASE_NAME};
#[cfg(test)]
use sepika_core::{ids::ElemId, model::MemberLoadKind};
use sepika_job::cmq::cmq_traces;

/// 名前が「準備計算で `member` が埋まる自動ケース」（DL・LL(架構用)・LL(地震用)）と
/// 一致するか。**EX・EY は含まない**: これらは水平力を節点（`NodalLoad`）でしか
/// 表現しない設計（`build_seismic_load_case_from_model`）のため、準備計算を実行しても
/// `member` は常に空のままであり、「準備計算を実行すると更新される」という案内が
/// 当てはまらない。
///
/// DL・LL(架構用)・LL(地震用) の `member` は準備計算（`sync_gravity_load_cases_action`。
/// 解析実行の入口 `ensure_preparation` からしか呼ばれない）が書き込む。モデル読込直後・
/// スラブ編集直後など、準備計算を一度も実行していない状態では中身が空のままになりうる
/// ため、CMQ図の空表示メッセージでこの可能性を案内する（`draw_cmq_diagram`）。
fn is_gravity_auto_case_name(name: &str) -> bool {
    matches!(
        name,
        DL_CASE_NAME | LL_FRAME_CASE_NAME | LL_SEISMIC_CASE_NAME
    )
}

/// 選択中の軸（`app.ui.view.cmq_axes`）を表す表示ラベル。凡例と空表示メッセージの
/// 双方で使う（`axes.is_empty()` は呼び出し前に早期 return 済みの前提。
/// 両方 false のまま呼ぶと該当なしでパニックする）。
fn selected_axis_label(axes: CmqAxes) -> &'static str {
    match (axes.ey, axes.ez) {
        (true, true) => "強軸+弱軸",
        (true, false) => "強軸(ey)",
        (false, true) => "弱軸(ez)",
        (false, false) => unreachable!("axes.is_empty() で早期 return 済み"),
    }
}

/// ポリゴンを塗り（`convex_polygon`, `Stroke::NONE`）と輪郭（閉じない折れ線
/// `Shape::line`）に分けて描画する。塗り+輪郭を1シェイプ（閉路）にすると、
/// p0/p1 で軸線と曲線が浅い角度で接する折り返し点の epaint マイター結合が発散し、
/// 部材軸方向に画面外まで伸びるスパイク描画になるため、輪郭は閉じない折れ線にする。
pub(super) fn paint_diagram_polygon(
    painter: &egui::Painter,
    points: Vec<egui::Pos2>,
    fill: egui::Color32,
    stroke_color: egui::Color32,
) {
    painter.add(egui::Shape::convex_polygon(
        points.clone(),
        fill,
        egui::Stroke::NONE,
    ));
    painter.add(egui::Shape::line(
        points,
        egui::Stroke::new(1.5_f32, stroke_color),
    ));
}

/// 表示面に応じた塗り・輪郭の不透明度倍率（0.0〜1.0）。
/// 2D 構面表示で強軸・弱軸のトレースが同一直線上に重なっても判別できるよう、
/// 弱軸(ez)を半透明にする（3D 表示では方向自体が分かれるため実害はないが、
/// 軸ごとに描き分けを変えると挙動が複雑になるため 3D でも同じ規則で統一する）。
fn plane_alpha_scale(plane: DiagramPlane) -> f32 {
    match plane {
        DiagramPlane::Ey => 1.0,
        DiagramPlane::Ez => 0.5,
    }
}

/// 部材ローカルに沿って CMQ 図（両端固定端モーメント C・荷重込み曲げモーメント M・
/// せん断 Q）を描く。
///
/// 両軸を同時表示するときは同一スケールで重ねて描く。
pub(super) fn draw_cmq_diagram_with_view(
    view: &crate::viewer::ViewportState,
    painter: &egui::Painter,
    app: &App,
    _coords3: &[[f64; 3]],
    proj: &Projector,
    filter: FrameFilter,
    frame_normal: Option<[f64; 3]>,
) {
    let scale = proj.scale();

    fn info_text(painter: &egui::Painter, msg: &str) {
        painter.text(
            egui::pos2(
                painter.clip_rect().min.x + 10.0,
                painter.clip_rect().min.y + 30.0,
            ),
            egui::Align2::LEFT_TOP,
            msg,
            egui::FontId::proportional(13.0),
            theme::GRAY_600,
        );
    }

    let Some(case) = view.cmq_load_case(app) else {
        info_text(
            painter,
            "荷重ケースがありません。荷重タブで作成するか、「準備計算」タブで準備計算を\
             実行してください（スラブ等が定義されていれば DL 等のケースが自動生成されます）",
        );
        return;
    };

    let axes: Vec<DiagramPlane> = [
        (view.cmq_axes.ey, DiagramPlane::Ey),
        (view.cmq_axes.ez, DiagramPlane::Ez),
    ]
    .into_iter()
    .filter_map(|(on, plane)| on.then_some(plane))
    .collect();
    if axes.is_empty() {
        info_text(painter, "「軸:」で強軸・弱軸のどちらかを選んでください");
        return;
    }

    let traces = match cmq_traces(&app.session.core.model, case, &axes, |elem| {
        filter.shows(elem)
    }) {
        Ok(traces) => traces,
        Err(reason) => {
            info_text(painter, &format!("CMQを計算できません: {reason}"));
            return;
        }
    };
    if traces.is_empty() {
        let sync_hint = if is_gravity_auto_case_name(&case.name) {
            "。モデル読込直後やスラブ編集直後で「準備計算」タブをまだ実行していない場合、\
             実行すると内容が更新されます"
        } else {
            ""
        };
        info_text(
            painter,
            &format!(
                "荷重ケース「{}」に大梁への部材荷重がありません。\
                 荷重タブで荷重を追加するか、ナビゲータで他のケースを選択してください{sync_hint}",
                case.name
            ),
        );
        return;
    }

    let max_c = traces
        .iter()
        .map(|t| {
            let (c_i, c_j) = t.c;
            c_i.abs().max(c_j.abs())
        })
        .fold(0.0_f64, f64::max);
    let max_q = traces.iter().map(|t| t.max_q).fold(0.0_f64, f64::max);
    let max_m = traces.iter().map(|t| t.max_m).fold(0.0_f64, f64::max);
    if max_c < 1e-12 && max_q < 1e-12 && max_m < 1e-12 {
        info_text(
            painter,
            &format!(
                "選択中の軸（{}）には有意な荷重成分がありません。\
                 「軸:」で他の軸も試すか、他の成分・荷重ケースを確認してください",
                selected_axis_label(view.cmq_axes)
            ),
        );
        return;
    }
    let c_amp = 60.0 / max_c.max(1e-12) / scale as f64;
    let q_amp = 60.0 / max_q.max(1e-12) / scale as f64;
    let m_amp = 60.0 / max_m.max(1e-12) / scale as f64;

    for t in &traces {
        let [p_i, p_j] = t.ends;
        let p0 = proj.project(p_i);
        let p1 = proj.project(p_j);
        let ey = frame_normal.map_or(t.axis, |n| in_plane_offset_dir(t.axis, p_i, p_j, n));
        let alpha = plane_alpha_scale(t.plane);
        let fill_alpha = (60.0 * alpha).round() as u8;
        let stroke_alpha = (255.0 * alpha).round() as u8;

        match view.cmq_component {
            CmqComponent::C => {
                let (c_i, c_j) = t.c;
                let peak_px = (60.0 * c_i.abs().max(c_j.abs()) / max_c.max(1e-12)) as f32;
                if peak_px < diagram::MIN_DIAGRAM_PX {
                    continue;
                }
                let c_poly = vec![
                    p0,
                    proj.project_offset(p_i, ey, c_i * c_amp),
                    proj.project_offset(p_j, ey, -c_j * c_amp),
                    p1,
                ];
                paint_diagram_polygon(
                    painter,
                    c_poly,
                    theme::translucent(theme::DATA_BLUE, fill_alpha),
                    theme::translucent(theme::DATA_BLUE, stroke_alpha),
                );
            }
            CmqComponent::M => {
                let samples = &t.moments;
                let peak_px = (60.0 * t.max_m / max_m.max(1e-12)) as f32;
                if peak_px < diagram::MIN_DIAGRAM_PX
                    || samples
                        .iter()
                        .any(|&(xi, val)| !xi.is_finite() || !val.is_finite())
                {
                    continue;
                }
                let project_sample = |(xi, val): (f64, f64)| {
                    let base3 = [
                        p_i[0] + (p_j[0] - p_i[0]) * xi,
                        p_i[1] + (p_j[1] - p_i[1]) * xi,
                        p_i[2] + (p_j[2] - p_i[2]) * xi,
                    ];
                    proj.project_offset(base3, ey, -val * m_amp)
                };
                let projected: Vec<_> = samples.iter().copied().map(project_sample).collect();
                if !p0.is_finite() || !p1.is_finite() || projected.iter().any(|pt| !pt.is_finite())
                {
                    continue;
                }
                for poly in diagram::diagram_fill_polygons(samples, 1) {
                    let points: Vec<_> = poly.into_iter().map(project_sample).collect();
                    if points.iter().any(|pt| !pt.is_finite()) {
                        continue;
                    }
                    let origin = points[0];
                    let area_twice: f64 = points[1..]
                        .windows(2)
                        .map(|edge| {
                            let a = edge[0] - origin;
                            let b = edge[1] - origin;
                            a.x as f64 * b.y as f64 - a.y as f64 * b.x as f64
                        })
                        .sum();
                    if area_twice == 0.0 || !area_twice.is_finite() {
                        continue;
                    }
                    painter.add(egui::Shape::convex_polygon(
                        points,
                        theme::translucent(theme::HILITE_PURPLE, fill_alpha),
                        egui::Stroke::NONE,
                    ));
                }
                let mut m_poly = Vec::with_capacity(samples.len() + 2);
                m_poly.push(p0);
                let mut last = p0;
                for pt in projected {
                    if (pt.x - last.x).hypot(pt.y - last.y) < diagram::MIN_SEGMENT_PX {
                        continue;
                    }
                    last = pt;
                    m_poly.push(pt);
                }
                m_poly.push(p1);
                painter.add(egui::Shape::line(
                    m_poly,
                    egui::Stroke::new(
                        1.5_f32,
                        theme::translucent(theme::HILITE_PURPLE, stroke_alpha),
                    ),
                ));
            }
            CmqComponent::Q => {
                let peak_px = (60.0 * t.max_q / max_q.max(1e-12)) as f32;
                if peak_px < diagram::MIN_DIAGRAM_PX {
                    continue;
                }
                let samples = &t.shears;
                let project_sample = |(xi, value): (f64, f64)| {
                    let base = std::array::from_fn(|d| p_i[d] + (p_j[d] - p_i[d]) * xi);
                    proj.project_offset(base, ey, value * q_amp)
                };
                let projected: Vec<_> = samples.iter().copied().map(project_sample).collect();
                if !p0.is_finite()
                    || !p1.is_finite()
                    || projected.iter().any(|point| !point.is_finite())
                {
                    continue;
                }
                for polygon in diagram::diagram_fill_polygons(samples, 1) {
                    let points: Vec<_> = polygon.into_iter().map(project_sample).collect();
                    let origin = points[0];
                    let area_twice: f64 = points[1..]
                        .windows(2)
                        .map(|edge| {
                            let a = edge[0] - origin;
                            let b = edge[1] - origin;
                            a.x as f64 * b.y as f64 - a.y as f64 * b.x as f64
                        })
                        .sum();
                    if points.iter().all(|point| point.is_finite())
                        && area_twice.is_finite()
                        && area_twice != 0.0
                    {
                        painter.add(egui::Shape::convex_polygon(
                            points,
                            theme::translucent(theme::GOOD_GREEN, fill_alpha),
                            egui::Stroke::NONE,
                        ));
                    }
                }
                let mut outline = vec![p0];
                outline.extend(projected);
                outline.push(p1);
                painter.add(egui::Shape::line(
                    outline,
                    egui::Stroke::new(1.5_f32, theme::translucent(theme::GOOD_GREEN, stroke_alpha)),
                ));
            }
        }
    }

    let axis_label = selected_axis_label(view.cmq_axes);
    let both_axes_note = if view.cmq_axes.ey && view.cmq_axes.ez {
        "・弱軸は半透明"
    } else {
        ""
    };
    let legend = match view.cmq_component {
        CmqComponent::C => format!(
            "解析梁CMQ C（節点変位0）(max={:.2}, {}{}) 青",
            max_c, axis_label, both_axes_note
        ),
        CmqComponent::M => format!(
            "解析梁CMQ M（荷重込み・節点変位0）(max={:.2}, {}{}) 紫",
            max_m, axis_label, both_axes_note
        ),
        CmqComponent::Q => format!(
            "解析梁CMQ Q（荷重込み・節点変位0）(max={:.2}, {}{}) 緑",
            max_q, axis_label, both_axes_note
        ),
    };
    painter.text(
        egui::pos2(
            painter.clip_rect().min.x + 10.0,
            painter.clip_rect().min.y + 10.0,
        ),
        egui::Align2::LEFT_TOP,
        legend,
        egui::FontId::proportional(14.0),
        theme::GRAY_700,
    );
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(super) fn draw_cmq_diagram(
    painter: &egui::Painter,
    app: &App,
    _coords3: &[[f64; 3]],
    proj: &Projector,
    filter: FrameFilter,
    frame_normal: Option<[f64; 3]>,
) {
    draw_cmq_diagram_with_view(
        &app.ui.view.viewport,
        painter,
        app,
        _coords3,
        proj,
        filter,
        frame_normal,
    )
}

#[cfg(test)]
#[path = "../../../sepika-job/tests/fixtures/cmq_model.rs"]
mod fixture;

#[cfg(test)]
mod tests {
    use super::*;
    fn drawing_app(loads: Vec<MemberLoadKind>, reverse: bool, plane: DiagramPlane) -> App {
        let mut app = App::default();
        app.ui.view.cmq_component = CmqComponent::M;
        app.ui.view.cmq_axes = CmqAxes {
            ey: plane == DiagramPlane::Ey,
            ez: plane == DiagramPlane::Ez,
        };
        let ref_vec = if plane == DiagramPlane::Ey {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        app.session.core.model = fixture::cmq_model(loads, reverse, ref_vec);
        app
    }

    fn draw_paths(app: &App, scale: f32) -> Vec<egui::epaint::PathShape> {
        let coords: Vec<_> = app
            .session
            .core
            .model
            .nodes
            .iter()
            .map(|node| node.coord)
            .collect();
        draw_paths_from_coords(app, scale, &coords)
    }

    fn draw_paths_from_coords(
        app: &App,
        scale: f32,
        coords: &[[f64; 3]],
    ) -> Vec<egui::epaint::PathShape> {
        let ctx = egui::Context::default();
        let camera = super::super::CameraState {
            rot: [1.0, 0.0, 0.0, 0.0],
            ..Default::default()
        };
        let proj = Projector::new([0.0; 3], &camera, scale, [100.0, 100.0]);
        ctx.run_ui(egui::RawInput::default(), |ui| {
            draw_cmq_diagram(
                &ui.ctx().layer_painter(egui::LayerId::background()),
                app,
                coords,
                &proj,
                FrameFilter::default(),
                None,
            );
        })
        .shapes
        .into_iter()
        .filter_map(|shape| match shape.shape {
            egui::Shape::Path(path) => Some(path),
            _ => None,
        })
        .collect()
    }

    fn assert_fill_inside_sampled_outline(paths: &[egui::epaint::PathShape]) {
        let outlines: Vec<_> = paths.iter().filter(|path| !path.closed).collect();
        assert_eq!(outlines.len(), 1);
        let outline = outlines[0];
        let mut filled_area = 0.0_f64;
        for fill in paths.iter().filter(|path| path.closed) {
            assert_eq!(fill.stroke, egui::epaint::PathStroke::NONE);
            assert!(fill.points.iter().all(|p| p.is_finite()));
            let mut signed_sides = Vec::new();
            for edge in fill
                .points
                .iter()
                .zip(fill.points.iter().cycle().skip(1))
                .take(fill.points.len())
            {
                let a = edge.0;
                let b = edge.1;
                for fraction in [0.0, 0.25, 0.5, 0.75, 1.0] {
                    let p = *a + (*b - *a) * fraction;
                    let ordinates: Vec<_> = outline
                        .points
                        .windows(2)
                        .filter_map(|segment| {
                            let [u, v] = [segment[0], segment[1]];
                            if (u.x - v.x).abs() < 1e-5
                                || p.x < u.x.min(v.x) - 1e-4
                                || p.x > u.x.max(v.x) + 1e-4
                            {
                                return None;
                            }
                            Some(u.y + (v.y - u.y) * (p.x - u.x) / (v.x - u.x))
                        })
                        .collect();
                    assert!(!ordinates.is_empty(), "塗りの点は輪郭の材軸区間内");
                    let low = ordinates.iter().copied().fold(100.0_f32, f32::min);
                    let high = ordinates.iter().copied().fold(100.0_f32, f32::max);
                    assert!(
                        p.y >= low - 2e-4 && p.y <= high + 2e-4,
                        "輪郭外の塗り: {p:?}, range={low}..{high}"
                    );
                }
                if (a.y - 100.0).abs() > 1e-4 {
                    signed_sides.push(a.y > 100.0);
                }
            }
            assert!(signed_sides.iter().all(|side| *side == signed_sides[0]));
            let area = fill
                .points
                .iter()
                .zip(fill.points.iter().cycle().skip(1))
                .take(fill.points.len())
                .map(|(a, b)| a.x as f64 * b.y as f64 - a.y as f64 * b.x as f64)
                .sum::<f64>()
                .abs()
                / 2.0;
            assert!(area > 0.0);
            filled_area += area;
        }
        let curve_area = outline
            .points
            .windows(2)
            .map(|edge| {
                let a = (edge[0].y - 100.0).abs() as f64;
                let b = (edge[1].y - 100.0).abs() as f64;
                let dx = (edge[1].x - edge[0].x).abs() as f64;
                if (edge[0].y - 100.0) * (edge[1].y - 100.0) < 0.0 {
                    dx * (a * a + b * b) / (2.0 * (a + b))
                } else {
                    dx * (a + b) / 2.0
                }
            })
            .sum::<f64>();
        assert!(
            (filled_area - curve_area).abs() < 0.01,
            "fill={filled_area} outline={curve_area}"
        );
    }

    #[test]
    fn cmq_m_drawing_keeps_fill_inside_positive_signed_nonconvex_and_reversed_outlines() {
        let udl = MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 0.01,
            w2: 0.01,
        };
        let signed = MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 0.01,
            w2: -0.01,
        };
        let fixtures = [
            vec![udl.clone()],
            vec![signed],
            vec![udl, MemberLoadKind::Point { a: 370.0, p: -10.0 }],
            vec![
                MemberLoadKind::Point { a: 200.0, p: 10.0 },
                MemberLoadKind::Point { a: 400.0, p: -20.0 },
                MemberLoadKind::Point { a: 600.0, p: 20.0 },
                MemberLoadKind::Point { a: 800.0, p: -10.0 },
            ],
        ];
        for loads in fixtures {
            for reverse in [false, true] {
                for plane in [DiagramPlane::Ey, DiagramPlane::Ez] {
                    let app = drawing_app(loads.clone(), reverse, plane);
                    let paths = draw_paths(&app, 0.5);
                    assert!(paths.iter().filter(|path| path.closed).count() >= 32);
                    assert_fill_inside_sampled_outline(&paths);
                    let alpha = if plane == DiagramPlane::Ey {
                        (60, 255)
                    } else {
                        (30, 128)
                    };
                    for path in &paths {
                        if path.closed {
                            assert_eq!(
                                path.fill,
                                theme::translucent(theme::HILITE_PURPLE, alpha.0)
                            );
                        } else {
                            assert_eq!(
                                path.stroke.color,
                                egui::epaint::ColorMode::Solid(theme::translucent(
                                    theme::HILITE_PURPLE,
                                    alpha.1
                                ))
                            );
                            assert_eq!(path.stroke.width, 1.5);
                        }
                    }
                    if loads
                        .iter()
                        .any(|load| matches!(load, MemberLoadKind::Point { a: 370.0, .. }))
                    {
                        let point_x = if reverse { 415.0 } else { 285.0 };
                        assert!(paths
                            .iter()
                            .find(|path| !path.closed)
                            .unwrap()
                            .points
                            .iter()
                            .any(|p| (p.x - point_x).abs() < 1e-4));
                    }
                    if loads.len() == 4 {
                        let outline = paths.iter().find(|path| !path.closed).unwrap();
                        for (x_mm, y_px) in
                            [(200.0, 120.0), (400.0, 40.0), (600.0, 160.0), (800.0, 80.0)]
                        {
                            let x_px = 100.0 + 0.5 * if reverse { 1000.0 - x_mm } else { x_mm };
                            assert!(outline
                                .points
                                .iter()
                                .any(|p| (p.x - x_px).abs() < 1e-4 && (p.y - y_px).abs() < 1e-4));
                        }
                        for x_px in [225.0, 350.0, 475.0] {
                            assert!(paths.iter().filter(|path| path.closed).any(|path| path
                                .points
                                .iter()
                                .any(|p| (p.x - x_px).abs() < 1e-4 && p.y == 100.0)));
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn cmq_m_drawing_preserves_closed_form_ordinates_and_single_outline() {
        let app = drawing_app(
            vec![MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 0.01,
                w2: 0.01,
            }],
            false,
            DiagramPlane::Ey,
        );
        let paths = draw_paths(&app, 0.5);
        let outline = paths.iter().find(|path| !path.closed).unwrap();
        let mut expected = vec![egui::pos2(100.0, 100.0)];
        for k in 0..=32 {
            let xi = k as f32 / 32.0;
            expected.push(egui::pos2(
                100.0 + 500.0 * xi,
                100.0 + 360.0 * xi * (1.0 - xi) - 60.0,
            ));
        }
        expected.push(egui::pos2(600.0, 100.0));
        assert_eq!(outline.points.len(), expected.len());
        for (actual, expected) in outline.points.iter().zip(expected) {
            assert!((*actual - expected).length() < 1e-4);
        }
        assert_eq!(paths.iter().filter(|path| path.closed).count(), 34);
    }

    #[test]
    fn cmq_m_drawing_rejects_zero_nonfinite_and_collapsed_fill() {
        let load = MemberLoadKind::Point { a: 370.0, p: 10.0 };
        for p in [0.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let app = drawing_app(
                vec![MemberLoadKind::Point { a: 370.0, p }],
                false,
                DiagramPlane::Ey,
            );
            assert!(draw_paths(&app, 0.5).is_empty());
        }
        for a in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let app = drawing_app(
                vec![MemberLoadKind::Point { a, p: 10.0 }],
                false,
                DiagramPlane::Ey,
            );
            assert!(draw_paths(&app, 0.5).iter().all(|p| !p.closed));
        }
        let app = drawing_app(vec![load.clone()], false, DiagramPlane::Ey);
        for scale in [f32::NAN, f32::INFINITY, 0.0] {
            assert!(draw_paths(&app, scale).is_empty());
        }
        let mut zero_length = drawing_app(vec![load.clone()], false, DiagramPlane::Ey);
        zero_length.session.core.model.nodes[1].coord = [0.0; 3];
        assert!(draw_paths(&zero_length, 0.5).is_empty());
        let mut edge_on = drawing_app(vec![load], false, DiagramPlane::Ey);
        edge_on.session.core.model.elements[0].local_axis.ref_vector = [0.0, 0.0, 1.0];
        edge_on.session.core.model.load_cases[0].member[0].dir = [0.0, 0.0, -1.0];
        assert!(draw_paths(&edge_on, 0.5).iter().all(|p| !p.closed));
    }

    #[test]
    fn cmq_drawing_preserves_model_loads_saved_results_and_undo_history() {
        let loads = vec![
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 0.01,
                w2: -0.01,
            },
            MemberLoadKind::Point { a: 370.0, p: -10.0 },
        ];
        let mut app = drawing_app(loads, false, DiagramPlane::Ey);
        for coord in [[2000.0, 0.0, 0.0], [3000.0, 0.0, 0.0]] {
            assert!(app.session.core.scoped.undo.run(
                &mut app.session.core.model,
                Box::new(sepika_edit::AddNode {
                    coord,
                    restraint: Default::default()
                })
            ));
        }
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(app.session.core.scoped.undo.can_undo());
        assert!(app.session.core.scoped.undo.can_redo());
        let mut result = serde_json::to_value(crate::app::ResultsBundle::default()).unwrap();
        result["input_records"] = serde_json::json!([["Modal", [5, 0, 0]]]);
        app.session.core.scoped.results = Some(serde_json::from_value(result).unwrap());
        app.session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .member_forces = vec![(
            ElemId(0),
            sepika_element::frame::beam::MemberForces {
                at: vec![(0.0, [1.0; 6]), (1.0, [2.0; 6])],
            },
        )];
        let before_model = bincode::serialize(&app.session.core.model).unwrap();
        let before_results = bincode::serialize(&app.session.core.scoped.results).unwrap();
        let before_undo = (
            app.session.core.scoped.undo.revision(),
            app.session.core.scoped.undo.undo_label().map(str::to_owned),
            app.session.core.scoped.undo.redo_label().map(str::to_owned),
        );
        for (component, color) in [
            (CmqComponent::C, theme::DATA_BLUE),
            (CmqComponent::M, theme::HILITE_PURPLE),
            (CmqComponent::Q, theme::GOOD_GREEN),
        ] {
            app.ui.view.cmq_component = component;
            let paths = draw_paths(&app, 0.5);
            assert!(!paths.is_empty());
            assert_eq!(paths.iter().filter(|p| !p.closed).count(), 1);
            for path in &paths {
                if path.closed {
                    assert_eq!(path.fill, theme::translucent(color, 60));
                } else {
                    assert_eq!(path.stroke.color, egui::epaint::ColorMode::Solid(color));
                }
            }
        }
        assert_eq!(
            bincode::serialize(&app.session.core.model).unwrap(),
            before_model
        );
        assert_eq!(
            bincode::serialize(&app.session.core.scoped.results).unwrap(),
            before_results
        );
        assert_eq!(
            (
                app.session.core.scoped.undo.revision(),
                app.session.core.scoped.undo.undo_label().map(str::to_owned),
                app.session.core.scoped.undo.redo_label().map(str::to_owned)
            ),
            before_undo
        );
    }

    /// 準備計算で `member` が埋まる自動ケース名（DL・LL(架構用)・LL(地震用)）だけを
    /// `is_gravity_auto_case_name` が拾うこと。EX・EY は水平力が常に `NodalLoad`
    /// のみで `member` を持たないため対象外、手入力ケース名も対象外。
    #[test]
    fn is_gravity_auto_case_name_matches_only_member_bearing_auto_cases() {
        for name in [DL_CASE_NAME, LL_FRAME_CASE_NAME, LL_SEISMIC_CASE_NAME] {
            assert!(is_gravity_auto_case_name(name), "{name} は自動ケースのはず");
        }
        assert!(
            !is_gravity_auto_case_name(sepika_core::model::EX_CASE_NAME),
            "EXは常にmemberが空のため対象外のはず"
        );
        assert!(
            !is_gravity_auto_case_name(sepika_core::model::EY_CASE_NAME),
            "EYは常にmemberが空のため対象外のはず"
        );
        assert!(!is_gravity_auto_case_name("手入力ケース1"));
        assert!(!is_gravity_auto_case_name(""));
    }

    /// `selected_axis_label` は選択中の軸の組をそのまま表す（凡例・空表示メッセージ
    /// 双方が「今まさに選択している軸」を指すこと。片方だけ選択中に「その軸を
    /// 追加してください」という矛盾した案内を出さないための前提となる）。
    #[test]
    fn selected_axis_label_reflects_current_selection() {
        assert_eq!(
            selected_axis_label(CmqAxes {
                ey: true,
                ez: false
            }),
            "強軸(ey)"
        );
        assert_eq!(
            selected_axis_label(CmqAxes {
                ey: false,
                ez: true
            }),
            "弱軸(ez)"
        );
        assert_eq!(
            selected_axis_label(CmqAxes { ey: true, ez: true }),
            "強軸+弱軸"
        );
    }

    /// 弱軸(ez)は強軸(ey)より不透明度が低い（2D構面表示で強軸・弱軸のトレースが
    /// 同一直線上に重なっても判別できるようにするため。`plane_alpha_scale`）。
    #[test]
    fn plane_alpha_scale_dims_weak_axis_relative_to_strong_axis() {
        let ey_alpha = plane_alpha_scale(DiagramPlane::Ey);
        let ez_alpha = plane_alpha_scale(DiagramPlane::Ez);
        assert_eq!(ey_alpha, 1.0, "強軸は不透明のはず");
        assert!(
            ez_alpha > 0.0 && ez_alpha < ey_alpha,
            "弱軸は強軸より薄いが完全透明ではないはず: ez_alpha={ez_alpha}"
        );
    }
    #[test]
    fn building_rigid_zone_setting_changes_all_rendered_cmq_components() {
        let mut app = drawing_app(
            vec![MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 2.0,
                w2: 2.0,
            }],
            false,
            DiagramPlane::Ey,
        );
        app.session.core.model.elements[0].rigid_zone.length_i = 200.0;
        app.session.core.model.elements[0].rigid_zone.length_j = 100.0;
        for component in [CmqComponent::C, CmqComponent::M, CmqComponent::Q] {
            app.ui.view.cmq_component = component;
            app.session.core.model.stress_cfg.consider_rigid_zones = true;
            let on = draw_paths(&app, 0.5);
            app.session.core.model.stress_cfg.consider_rigid_zones = false;
            let off = draw_paths(&app, 0.5);
            assert!(!on.is_empty() && !off.is_empty());
            assert_ne!(on, off, "{component:?}");
        }
    }
    #[test]
    fn cmq_q_fill_stays_inside_signed_curve_and_point_load_jump() {
        for loads in [
            vec![MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 2.0,
                w2: 2.0,
            }],
            vec![MemberLoadKind::Distributed {
                a: 100.0,
                b: 800.0,
                w1: 1.0,
                w2: 3.0,
            }],
            vec![MemberLoadKind::Point {
                a: 370.0,
                p: 1000.0,
            }],
        ] {
            for reverse in [false, true] {
                let mut app = drawing_app(loads.clone(), reverse, DiagramPlane::Ey);
                app.ui.view.cmq_component = CmqComponent::Q;
                app.session.core.model.elements[0].rigid_zone.length_i = 200.0;
                app.session.core.model.elements[0].rigid_zone.length_j = 100.0;
                for enabled in [true, false] {
                    app.session.core.model.stress_cfg.consider_rigid_zones = enabled;
                    let paths = draw_paths(&app, 0.5);
                    assert_fill_inside_sampled_outline(&paths);
                    if matches!(loads[0], MemberLoadKind::Point { .. }) {
                        let outline = paths.iter().find(|path| !path.closed).unwrap();
                        let x = if reverse { 415.0 } else { 285.0 };
                        let at_point: Vec<_> = outline
                            .points
                            .iter()
                            .filter(|point| (point.x - x).abs() < 1e-4)
                            .collect();
                        assert_eq!(at_point.len(), 2);
                        assert!((at_point[0].y - at_point[1].y).abs() > 1.0);
                    }
                }
            }
        }
    }
    #[test]
    fn eccentric_cmq_uses_actual_axis_for_point_jump_length_and_local_components() {
        for plane in [DiagramPlane::Ey, DiagramPlane::Ez] {
            let mut app = drawing_app(
                vec![MemberLoadKind::Point {
                    a: 370.0,
                    p: 1000.0,
                }],
                false,
                plane,
            );
            app.ui.view.cmq_component = CmqComponent::Q;
            app.session.core.model.sections[0].frame_use =
                Some(sepika_core::model::FrameSectionUse::Girder);
            app.session.core.model.elements[0].end_offsets_mm = [[0.0, 0.0, 200.0]; 2];
            app.session.core.model.elements[0].local_axis.ref_vector = [0.0, 1.0, 0.0];
            app.session.core.model.nodes[1].coord = [1000.0, 0.0, 300.0];
            app.session.core.model.load_cases[0].member[0].dir = [0.0, -1.0, -1.0];
            let expected = draw_paths(&app, 0.5);
            assert!(!expected.is_empty());
            let display_coords = [[0.0, 0.0, 0.0], [900.0, 100.0, 0.0]];
            assert_eq!(draw_paths_from_coords(&app, 0.5, &display_coords), expected);
            if plane == DiagramPlane::Ey {
                let outline = expected.iter().find(|path| !path.closed).unwrap();
                let point_x = 100.0 + 500.0 * 370.0 / 1090000.0_f64.sqrt();
                let jump: Vec<_> = outline
                    .points
                    .iter()
                    .filter(|point| (point.x as f64 - point_x).abs() < 1e-4)
                    .collect();
                assert_eq!(jump.len(), 2);
                assert!((jump[0].y - jump[1].y).abs() > 1.0);
            }
        }
    }
}
