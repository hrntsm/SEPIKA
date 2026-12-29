//! 自重（線材・壁・ダンパー）の列挙と算定。
//!
//! - [`SelfWeightItem`] — 自重 1 件分の設計重量・物理質量相当と帰属の中間表現
//! - [`enumerate_self_weight`] — モデル全要素の自重を列挙する
//! - [`finish_perimeter`] — 仕上げ周長 φ

use std::collections::HashMap;

use sepika_core::model::{GirderProfileSpan, MemberLoadKind};
use sepika_core::section_shape::SectionShape;

use super::geom::{dist3, is_vertical_pair};
use super::*;

/// 節点 → その節点に取り付く線材（Beam/Brace、2 節点以上）の `model.elements`
/// 添字一覧。`has_column_below`/`max_depth`（柱脚に接続する部材の探索）を
/// O(柱数×要素数) から O(1) 参照へ落とすための事前索引（`enumerate_self_weight`
/// の主ループ前に 1 回だけ構築する）。
fn node_adjacency(model: &Model) -> HashMap<NodeId, Vec<usize>> {
    let mut adj: HashMap<NodeId, Vec<usize>> = HashMap::new();
    for (idx, e) in model.elements.iter().enumerate() {
        if (e.kind.is_weight_frame() || matches!(e.kind, ElementKind::Brace)) && e.nodes.len() >= 2
        {
            for &n in &e.nodes {
                adj.entry(n).or_default().push(idx);
            }
        }
    }
    adj
}

/// 解析の質量行列が線材へ与える単位長さ当たり質量 [t/mm]。
/// 質量行列の組み立てと同じ [`Model::analysis_element_mass_properties`] から求める。
/// 鉄骨重量割増率はここで一度だけ掛かっており、呼び出し側で再度掛けない。
fn analysis_mass_per_length(model: &Model, elem: &ElementData) -> Result<f64, String> {
    model
        .analysis_element_mass_properties(elem)
        .map(|properties| properties.mass_per_length)
}

/// 仕上げ周長 φ（柱梁自重の仕上げ荷重）。
/// 鉛直材（柱）は四周仕上げ `2(b+D)`、それ以外（梁）は三面仕上げ `b+2D`。
/// 断面の `width`/`depth` のいずれかが 0 以下の場合は 0（換算対象外）とする。
pub(crate) fn finish_perimeter(width: f64, depth: f64, is_vertical: bool) -> f64 {
    if width <= 0.0 || depth <= 0.0 {
        return 0.0;
    }
    if is_vertical {
        2.0 * (width + depth)
    } else {
        width + 2.0 * depth
    }
}

/// 自重 1 件分の重量とその帰属。
///
/// 地震用重量の節点集計（[`generate_stories_multi`]）と、長期応力解析用の
/// 自重(自動)荷重ケース（[`crate::self_weight`]）が同じ算定を共有するための
/// 中間表現。重量の算定規則（自重算定長・スラブ厚控除・仕上げ・ダンパー置換等）は
/// [`enumerate_self_weight`] に一元化する。
pub(crate) enum SelfWeightItem {
    Node {
        node: usize,
        weight_n: f64,
    },
    Girder {
        elem_idx: usize,
        design: MemberLoadKind,
        physical: MemberLoadKind,
        body: MemberLoadKind,
    },
    Upstand {
        elem_idx: usize,
        segments: Vec<crate::self_weight::BeamUpstandSegment>,
    },
    /// 線材（柱・梁・ブレース）の自重。`elem_idx` は `model.elements` の添字。
    ///
    /// - `load` は通常部の設計重量 [N]（DL・地震用重量）。鉄骨重量割増 `factor`・
    ///   付加線重量・仕上げを含む。
    /// - `extra_bottom_load` は下端節点だけへ加算する設計重量 [N]（通常部の外側。
    ///   柱以外・S 柱・下階柱ありは 0）。
    /// - `mass_equiv` は通常部の物理質量相当の重量 [N]。躯体分は解析の質量行列と同じ
    ///   幾何（総断面・節点間長）・同じ有効質量特性（鉄骨重量割増を一度だけ適用）で
    ///   算定する。付加重量（仕上げ・付加線重量）はそのまま残す。
    /// - `extra_bottom_mass_equiv` は `extra_bottom_load` に対応する物理質量相当 [N]。
    /// - `matrix_mass_equiv` は通常部のうち解析の質量行列が受け持つ躯体分 [N]。
    ///   付加重量・下端付加分は質量行列に対応物がないため含めない。躯体分は
    ///   `mass_equiv` と同じ有効質量特性から求めるため、両者の差は付加重量だけになる。
    /// - `is_column` は 2 節点の鉛直 Beam（ブレースは false）。
    Line {
        elem_idx: usize,
        load: f64,
        mass_equiv: f64,
        matrix_mass_equiv: f64,
        extra_bottom_load: f64,
        extra_bottom_mass_equiv: f64,
        is_column: bool,
    },
    /// ダンパー総重量。両端節点（`model.nodes` 添字）へ 1/2 ずつ。
    /// `load` と `mass_equiv` は入力総重量 [N]。
    Damper {
        elem_idx: usize,
        ni: usize,
        nj: usize,
        load: f64,
        mass_equiv: f64,
    },
}

/// モデル全要素の自重を列挙する（§柱梁自重・§壁自重・§ダンパー自重）。
///
/// - 線材（柱・梁・ブレース, Beam/Brace）: 設計重量（設計単位体積
///   重量×A×L。付加線重量・仕上げを含む）と物理質量相当（質量行列と同じ総断面・
///   節点間長で物理密度×g を算定し、鉄骨重量割増を掛けて付加重量を足したもの）を
///   別々に持つ。
///   鉛直柱の設計長さは上下の SL に一致する場合は FL 間、それ以外は実材軸長。
///   最下部の RC 柱は基礎梁下面までの追加重量を下端だけに載せる。
///   RC 大梁は柱面間で床板との実重複を控除する。
///   ギャップ対応: 鋼材のみ `load_cfg.effective_steel_factor()`（鉄骨重量割増率）を
///   設計重量と物理質量の両方の躯体分に乗じ（物理質量では増分も物理密度ベース）、
///   階共通耐火被覆・`load_cfg.extra_line_weight`（例外的な付加線重量 [N/mm]）・
///   `load_cfg.finish_area_weight`（仕上げ面重量 w_f、周長 φ から自動換算）が
///   あれば自重算定長を掛けて加算する。
/// - 壁版: 本列挙から除外する。物理壁版IDの共通実領域からDL支持と階帯を別々に生成する。
/// - ダンパー: 入力総重量を使い、断面・付加重量は加算しない。
///
/// 壁展開モデルは周辺線材の列挙に使うが、生成Wall自体の重量を再列挙しない。
pub(crate) fn enumerate_self_weight(
    model: &Model,
    load_cfg: &LoadCfg,
) -> Result<Vec<SelfWeightItem>, String> {
    load_cfg
        .validate_member_weight_refs(model)
        .map_err(|error| error.to_string())?;
    load_cfg.validate_damper_weights(model)?;
    if let Some(wall) = model
        .elements
        .iter()
        .find(|e| e.kind == ElementKind::Wall && !model.generated_wall_origins.contains_key(&e.id))
    {
        return Err(format!(
            "解析壁要素 {}: 物理壁版IDが未定義です。壁版入力へ変換して重量を再生成してください",
            wall.id.0
        ));
    }
    let mut expanded = sepika_core::wall_expand::with_wall_elements(model).into_owned();
    expanded.load_cfg = Some(load_cfg.clone());
    let profiles = expanded.prepare_girder_profiles()?;
    let model = &expanded;
    let mut items = Vec::new();
    model.weight_settings.validate(model)?;
    for a in &model.weight_settings.assignments {
        use sepika_core::model::{WeightScope, WeightValue};
        if let (WeightScope::Node(id), WeightValue::Point { weight_n }) = (&a.scope, a.value) {
            items.push(SelfWeightItem::Node {
                node: id.index(),
                weight_n,
            });
        }
    }
    let node_adj = node_adjacency(model);
    let story_spans = model.story_spans();
    for (elem_idx, elem) in model.elements.iter().enumerate() {
        if let Some(damper) = load_cfg.dampers.iter().find(|d| d.elem == elem.id) {
            let ni = elem.nodes[0].index();
            let nj = elem.nodes[1].index();
            items.push(SelfWeightItem::Damper {
                elem_idx,
                ni,
                nj,
                load: damper.total_weight,
                mass_equiv: damper.total_weight,
            });
            continue;
        }
        if elem.kind.is_weight_frame() || matches!(elem.kind, ElementKind::Brace) {
            model
                .validate_element_section_usage(elem)
                .map_err(|e| e.to_string())?;
        }
        let coating_per_length = crate::fireproof::primary_line_weight(model, elem)?;
        let girder_weight = crate::self_weight::girder_self_weight_breakdown(model, elem)?;

        let (Some(sec), Some(mat)) = (model.element_section(elem), model.element_material(elem))
        else {
            if elem.kind.is_weight_frame() || matches!(elem.kind, ElementKind::Brace) {
                return Err(format!(
                    "線材 {}: 自重の断面または材料が未割当または参照切れです",
                    elem.id.0
                ));
            }
            continue;
        };
        let area_mm2 = sec.resolved_area()?;

        match elem.kind {
            ElementKind::Beam | ElementKind::Brace if elem.nodes.len() >= 2 => {
                let ni = elem.nodes[0].index();
                let nj = elem.nodes[1].index();
                let [ci, cj] = model
                    .primary_frame_axis_ends(elem)?
                    .unwrap_or([model.nodes[ni].coord, model.nodes[nj].coord]);
                let len = dist3(ci, cj);
                let is_vertical = is_vertical_pair(ci, cj);
                let is_column = elem.kind.is_weight_frame()
                    && elem.nodes.len() == 2
                    && sec.frame_use == Some(sepika_core::model::FrameSectionUse::Column)
                    && is_vertical;
                let is_concrete = mat.fc.is_some();
                if is_vertical && profiles.contains_key(&elem.id) {
                    return Err(format!(
                        "大梁 #{} の変断面は鉛直材に指定できません",
                        elem.id.0
                    ));
                }
                let eff_len = if is_concrete
                    && mat.category == sepika_core::model::MaterialCategory::Concrete
                    && sec.frame_use == Some(sepika_core::model::FrameSectionUse::Girder)
                {
                    let [a, b] =
                        sepika_core::face_distance::girder_self_weight_interval(model, elem)?;
                    b - a
                } else {
                    len
                };

                let floor_limits_mm = if is_column {
                    let fl_at = |z: f64| {
                        model
                            .stories
                            .iter()
                            .find(|s| {
                                s.sl_mm()
                                    .is_some_and(|sl| (sl - z).abs() <= DIAPHRAGM_LEVEL_TOL_MM)
                            })
                            .and_then(Story::fl_mm)
                    };
                    fl_at(ci[2].min(cj[2]))
                        .zip(fl_at(ci[2].max(cj[2])))
                        .filter(|(lo, hi)| lo < hi)
                } else {
                    None
                };
                let design_length_mm = floor_limits_mm.map_or(eff_len, |(lo, hi)| hi - lo);
                let mut max_depth_mm: f64 = 0.0;
                let mut base_extension_mm: f64 = 0.0;
                if is_column && is_concrete {
                    let bottom_local = if ci[2] <= cj[2] { 0 } else { 1 };
                    let bottom_id = elem.nodes[bottom_local];
                    let bottom_z = model.nodes[bottom_id.index()].coord[2];
                    let adj_at_bottom = node_adj
                        .get(&bottom_id)
                        .map(|v| v.as_slice())
                        .unwrap_or(&[]);
                    let has_column_below = adj_at_bottom.iter().any(|&idx| {
                        let e2 = &model.elements[idx];
                        e2.id != elem.id
                            && e2.kind.is_weight_frame()
                            && e2.nodes.len() == 2
                            && model.element_section(e2).is_some_and(|s| {
                                s.frame_use == Some(sepika_core::model::FrameSectionUse::Column)
                            })
                            && {
                                let (a, b) = (
                                    model.nodes[e2.nodes[0].index()].coord,
                                    model.nodes[e2.nodes[1].index()].coord,
                                );
                                is_vertical_pair(a, b) && {
                                    let other = if e2.nodes[0] == bottom_id { b } else { a };
                                    other[2] < bottom_z - LEVEL_TOL_MM
                                }
                            }
                    });
                    if !has_column_below {
                        for &idx in adj_at_bottom {
                            let beam = &model.elements[idx];
                            if !beam.kind.is_weight_frame()
                                || beam.nodes.len() != 2
                                || beam.id == elem.id
                                || !model.is_girder(beam.id)
                            {
                                continue;
                            }
                            let [a, b] = [beam.nodes[0], beam.nodes[1]]
                                .map(|n| model.nodes[n.index()].coord);
                            if is_vertical_pair(a, b) {
                                continue;
                            }
                            let sec =
                                model
                                    .member_section_at_node(beam, bottom_id)
                                    .ok_or_else(|| {
                                        format!("柱脚大梁 {} の端部断面が未設定です", beam.id.0)
                                    })?;
                            max_depth_mm = max_depth_mm.max(sec.depth);
                            let extension_mm = if let Some((fl_mm, _)) = floor_limits_mm {
                                let end = usize::from(beam.nodes[1] == bottom_id);
                                let below_axis_mm = if sec.shape.is_some() {
                                    sepika_core::face_distance::girder_bottom_distance_mm(
                                        model, beam, end,
                                    )?
                                } else {
                                    sec.depth / 2.
                                };
                                fl_mm - bottom_z - beam.end_offsets_mm[end][2] + below_axis_mm
                            } else {
                                sec.depth
                            };
                            base_extension_mm = base_extension_mm.max(extension_mm);
                        }
                    }
                }

                let mut extras_per_length =
                    surface_weights(model, elem, load_cfg, is_vertical, coating_per_length)?;
                if model.is_rc_column(elem) {
                    let top_z = ci[2].max(cj[2]);
                    let story = model
                        .story_at(&story_spans, top_z)
                        .and_then(|id| model.stories.get(id.index()))
                        .ok_or_else(|| {
                            format!("RC柱 {} の最上端節点の所属階を解決できません", elem.id.0)
                        })?;
                    let wf = model.member_finish_n_mm2(
                        sepika_core::model::SupportMemberId::Primary(elem.id),
                        Some(story.column_finish_area_weight),
                    )?;
                    if !wf.is_finite() || wf < 0.0 {
                        return Err(format!("階 {} の柱仕上げ面重量が不正です", story.name));
                    }
                    let phi = if wf == 0.0 {
                        0.0
                    } else {
                        match sec.shape.as_ref() {
                            Some(SectionShape::RcColumnRect { b, d, .. })
                                if *b > 0.0 && *d > 0.0 =>
                            {
                                2.0 * (b + d)
                            }
                            Some(SectionShape::RcColumnCircle { d, .. }) if *d > 0.0 => {
                                std::f64::consts::PI * d
                            }
                            _ => {
                                return Err(format!(
                                    "RC柱 {} の仕上げ周長を解決できません",
                                    elem.id.0
                                ))
                            }
                        }
                    };
                    if !phi.is_finite() || (wf > 0.0 && phi <= 0.0) {
                        return Err(format!("RC柱 {} の仕上げ周長が不正です", elem.id.0));
                    }
                    extras_per_length += wf * phi;
                }
                let center = intensity(model, elem, area_mm2, extras_per_length)?;
                let design_per_length = center.design_n_mm;
                let span = (!is_concrete
                    && !profiles.is_empty()
                    && (profiles.contains_key(&elem.id) || model.girder_run(elem.id).is_some()))
                .then(|| model.girder_profile_span(elem.id, &profiles));
                if let Some(span) = span.filter(|s| s.ends != [None; 2]) {
                    girder_weights(model, elem_idx, span, load_cfg, center, &mut items)?;
                } else {
                    let load = if let Some(weight) = girder_weight {
                        weight.body_weight_n - weight.slab_overlap_weight_n
                            + extras_per_length * eff_len
                    } else {
                        design_per_length * design_length_mm
                    };
                    let matrix_mass_equiv =
                        sepika_core::units::to_internal::mass_to_weight_n(center.mass_t_mm * len);
                    let mass_equiv = matrix_mass_equiv + extras_per_length * eff_len;
                    let physical_per_length = center.physical_n_mm;
                    let extra_bottom_load = design_per_length * base_extension_mm;
                    let extra_bottom_mass_equiv = physical_per_length * max_depth_mm;
                    items.push(SelfWeightItem::Line {
                        elem_idx,
                        load,
                        mass_equiv,
                        matrix_mass_equiv,
                        extra_bottom_load,
                        extra_bottom_mass_equiv,
                        is_column,
                    });
                }
                let segments = crate::self_weight::beam_upstand_segments(
                    model,
                    sepika_core::model::SupportMemberId::Primary(elem.id),
                )?;
                if !segments.is_empty() {
                    items.push(SelfWeightItem::Upstand { elem_idx, segments });
                }
            }
            _ => {}
        }
    }

    Ok(items)
}

#[derive(Clone, Copy)]
struct Intensity {
    mass_t_mm: f64,
    design_n_mm: f64,
    physical_n_mm: f64,
    body_n_mm: f64,
}

fn surface_weights(
    model: &Model,
    elem: &ElementData,
    cfg: &LoadCfg,
    vertical: bool,
    coating_n_mm: f64,
) -> Result<f64, String> {
    let lookup = |values: &[(sepika_core::ids::ElemId, f64)]| {
        values.iter().find(|p| p.0 == elem.id).map_or(0., |p| p.1)
    };
    let sec = model
        .element_section(elem)
        .ok_or("線材の断面が未設定です")?;
    let target = sepika_core::model::SupportMemberId::Primary(elem.id);
    let mut extras = coating_n_mm
        + lookup(&cfg.extra_line_weight)
        + model.weight_settings.extra_line_n_mm(target)?;
    if !model.is_rc_column(elem) {
        let finish = model.member_finish_n_mm2(
            target,
            cfg.finish_area_weight
                .iter()
                .find(|(id, _)| *id == elem.id)
                .map(|(_, v)| *v),
        )?;
        let perimeter_mm = finish_perimeter(sec.width, sec.depth, vertical);
        if finish > 0.
            && perimeter_mm <= 0.
            && model
                .weight_assignment(target, sepika_core::model::WeightComponent::Finish)?
                .is_some()
        {
            return Err(format!("部材 #{} の仕上げ周長を算定できません", elem.id.0));
        }
        extras += finish * perimeter_mm;
    }
    Ok(extras)
}

fn intensity(
    model: &Model,
    elem: &ElementData,
    area_mm2: f64,
    extras_n_mm: f64,
) -> Result<Intensity, String> {
    let mat = model
        .element_material(elem)
        .ok_or("線材の材料が未設定です")?;
    mat.validate_design_self_weight(&format!("要素 {}", elem.id.0), "主架構のDL・地震用重量")?;
    let factor = if mat.fc.is_none() {
        model.member_steel_factor(sepika_core::model::SupportMemberId::Primary(elem.id))?
    } else {
        1.
    };
    let mass_t_mm = analysis_mass_per_length(model, elem)?;
    let body_n_mm = sepika_core::units::to_internal::mass_to_weight_n(mass_t_mm);
    let design_n_mm = mat.design_unit_weight_n_per_mm3() * area_mm2 * factor + extras_n_mm;
    Ok(Intensity {
        design_n_mm,
        physical_n_mm: body_n_mm + extras_n_mm,
        body_n_mm,
        mass_t_mm,
    })
}

fn girder_weights(
    model: &Model,
    elem_idx: usize,
    span: GirderProfileSpan,
    cfg: &LoadCfg,
    center: Intensity,
    items: &mut Vec<SelfWeightItem>,
) -> Result<(), String> {
    let elem = &model.elements[elem_idx];
    let ends = span.ends;
    let length_mm = span.length_mm;
    let local_mm = model.member_length(elem);
    let end_intensity = |side: usize| -> Result<Intensity, String> {
        let mut at = elem.clone();
        at.section = model.member_end_sections(span.outer[side])[side].or(elem.section);
        let area_mm2 = model
            .element_section(&at)
            .ok_or("端部断面がありません")?
            .resolved_area()?;
        let coating = crate::fireproof::primary_line_weight(model, &at)?;
        let extras = surface_weights(model, &at, cfg, false, coating)?;
        intensity(model, &at, area_mm2, extras)
    };
    let mut push = |a: f64, b: f64, i: Intensity, j: Intensity| {
        if let Some(item) = girder_load_segment(elem_idx, [span.start_mm, local_mm], [a, b], i, j) {
            items.push(item)
        }
    };
    let mut lo = 0.;
    if let Some(e) = ends[0] {
        let i = end_intensity(0)?;
        let knee = e.origin_mm + e.constant_mm;
        lo = e.extent_mm();
        push(0., knee, i, i);
        push(knee, lo, i, center);
    }
    if let Some(e) = ends[1] {
        let j = end_intensity(1)?;
        let hi = length_mm - e.extent_mm();
        let knee = length_mm - (e.origin_mm + e.constant_mm);
        push(lo, hi, center, center);
        push(hi, knee, center, j);
        push(knee, length_mm, j, j);
    } else {
        push(lo, length_mm, center, center);
    }
    Ok(())
}

fn girder_load_segment(
    elem_idx: usize,
    [start_mm, local_mm]: [f64; 2],
    [a, b]: [f64; 2],
    i: Intensity,
    j: Intensity,
) -> Option<SelfWeightItem> {
    let lo = a.max(start_mm);
    let hi = b.min(start_mm + local_mm);
    if hi <= lo {
        return None;
    }
    let line = |w1: f64, w2: f64| {
        let value = |x| {
            if x == a {
                w1
            } else if x == b {
                w2
            } else {
                w1 + (w2 - w1) * ((x - a) / (b - a))
            }
        };
        MemberLoadKind::Distributed {
            a: lo - start_mm,
            b: (hi - start_mm).min(local_mm),
            w1: value(lo),
            w2: value(hi),
        }
    };
    Some(SelfWeightItem::Girder {
        elem_idx,
        design: line(i.design_n_mm, j.design_n_mm),
        physical: line(i.physical_n_mm, j.physical_n_mm),
        body: line(i.body_n_mm, j.body_n_mm),
    })
}

#[test]
fn 一本材のハンチ自重を分割点で切り両側に同じ線重量を渡す() {
    let intensity = |v| Intensity {
        design_n_mm: v,
        physical_n_mm: v,
        body_n_mm: v,
        mass_t_mm: 0.,
    };
    let clip = |start| {
        girder_load_segment(
            0,
            [start, 4000.],
            [1000., 5000.],
            intensity(6.),
            intensity(2.),
        )
    };
    for (start, expected) in [(0., [1000., 4000., 6., 3.]), (4000., [0., 1000., 3., 2.])] {
        let Some(SelfWeightItem::Girder {
            design,
            physical,
            body,
            ..
        }) = clip(start)
        else {
            panic!()
        };
        for load in [design, physical, body] {
            let MemberLoadKind::Distributed { a, b, w1, w2 } = load else {
                panic!()
            };
            assert_eq!([a, b, w1, w2], expected);
        }
    }
    assert!(clip(5000.).is_none());
}
