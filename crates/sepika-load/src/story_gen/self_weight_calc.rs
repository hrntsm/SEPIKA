//! 自重（線材・壁・ダンパー）の列挙と算定。
//!
//! - [`SelfWeightItem`] — 自重 1 件分の設計重量・物理質量相当と帰属の中間表現
//! - [`enumerate_self_weight`] — モデル全要素の自重を列挙する
//! - [`finish_perimeter`] — 仕上げ周長 φ

use std::collections::HashMap;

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
        if (e.kind.is_weight_frame() || matches!(e.kind, ElementKind::Brace { .. }))
            && e.nodes.len() >= 2
        {
            for &n in &e.nodes {
                adj.entry(n).or_default().push(idx);
            }
        }
    }
    adj
}

/// 解析の質量行列が線材へ与える単位長さ当たり質量 [t/mm]。
/// 質量行列の組み立てと同じ [`Model::element_mass_properties`] から求める。
fn analysis_mass_per_length(model: &Model, elem: &ElementData) -> Result<f64, String> {
    model
        .element_mass_properties(elem)
        .map(|properties| properties.mass_per_length)
}

/// 仕上げ周長 φ（柱梁自重の仕上げ荷重）。
/// 鉛直材（柱）は四周仕上げ `2(b+D)`、それ以外（梁）は三面仕上げ `b+2D`。
/// 断面の `width`/`depth` のいずれかが 0 以下の場合は 0（換算対象外）とする。
fn finish_perimeter(width: f64, depth: f64, is_vertical: bool) -> f64 {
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
    ///   幾何（総断面・節点間長）で物理密度（×g）により算定し、鉄骨重量割増 `factor` を
    ///   乗じる。CFT は鋼管部に `factor` を乗じ、充填コンクリート部（γC）には乗じない。
    ///   付加重量（仕上げ・付加線重量）はそのまま残す。
    /// - `extra_bottom_mass_equiv` は `extra_bottom_load` に対応する物理質量相当 [N]。
    /// - `matrix_mass_equiv` は通常部のうち解析の質量行列（部材密度質量）が受け持つ分 [N]。
    ///   付加重量・下端付加分は質量行列に対応物がないため含めない。躯体分（CFT は鋼管部）
    ///   の割増増分と付加重量が `mass_equiv − matrix_mass_equiv` に残る。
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
///   §1.8: 自重算定長 L は、Concrete 材料で `mat.fc` のある RC/SRC の Girder 用途は
///   柱面間距離（非正の控除後長さはエラー）、鉛直材（柱）は
///   床上面から床上面まで（＝節点間距離。フェイス控除しない）、鋼材（S 梁・柱）は
///   節点間距離（RC/SRC 大梁は柱面間距離、
///   RC/SRC 柱は床上面から床上面、S 梁・柱は節点間距離）。
///   矩形RC/SRC大梁は、支持する囲まれた床板との実重複を設計重量から控除する。
///   §柱の長さ: コンクリート柱（2 節点の鉛直 Beam）で下端へ別の柱
///   （同じく 2 節点の鉛直 Beam）が接続しない場合、下端節点に取り付く
///   非鉛直 Beam の最大せい [mm] に相当する重量を
///   追加自重として下端節点だけへ加算する（通常自重は上下へ 1/2 ずつ。柱以外・S 柱・
///   下階柱ありは 0。ブレースは柱とみなさない）。総重量は `w·(L+Dmax)` で保存する。
///   ギャップ対応: 鋼材のみ `load_cfg.effective_steel_factor()`（鉄骨重量割増率）を
///   設計重量と物理質量の両方の躯体分に乗じ（物理質量では増分も物理密度ベース）、
///   CFT は鋼管部を鋼材と同じ扱いとして `factor` を乗じ、充填コンクリート部は γC で
///   `factor` を乗じない。階共通耐火被覆・`load_cfg.extra_line_weight`（例外的な付加線重量 [N/mm]）・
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
    let (mut expanded, _wall_index, _wall_expand_report) =
        sepika_core::wall_expand::expand_wall_elements(model);
    expanded.load_cfg = Some(load_cfg.clone());
    let model = &expanded;
    validate_cft_steel_materials(model)?;
    let mut items = Vec::new();
    let node_adj = node_adjacency(model);
    let story_spans = model.story_spans();
    for (elem_idx, elem) in model.elements.iter().enumerate() {
        if let Some(damper) = load_cfg.dampers.iter().find(|d| d.elem == elem.id) {
            let ni = elem.nodes[0].index();
            let nj = elem.nodes[1].index();
            items.push(SelfWeightItem::Damper {
                ni,
                nj,
                load: damper.total_weight,
                mass_equiv: damper.total_weight,
            });
            continue;
        }
        if elem.kind.is_weight_frame() || matches!(elem.kind, ElementKind::Brace { .. }) {
            model
                .validate_element_section_usage(elem)
                .map_err(|e| e.to_string())?;
        }
        let coating_per_length = crate::fireproof::primary_line_weight(model, elem)?;
        let girder_weight = crate::self_weight::girder_self_weight_breakdown(model, elem)?;

        let (Some(sec), Some(mat)) = (model.element_section(elem), model.element_material(elem))
        else {
            if elem.kind.is_weight_frame() || matches!(elem.kind, ElementKind::Brace { .. }) {
                return Err(format!(
                    "線材 {}: 自重の断面または材料が未割当または参照切れです",
                    elem.id.0
                ));
            }
            continue;
        };
        let area_mm2 = sec.resolved_area()?;

        match elem.kind {
            ElementKind::Beam | ElementKind::Brace { .. } if elem.nodes.len() >= 2 => {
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
                let is_cft = matches!(
                    sec.shape.as_ref(),
                    Some(SectionShape::CftBox { .. } | SectionShape::CftPipe { .. })
                );
                let steel_mat = if is_cft {
                    Some(model.element_steel_material(elem).ok_or_else(|| {
                        format!("CFT要素 {} の鋼管材料を解決できません", elem.id.0)
                    })?)
                } else {
                    None
                };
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

                let mut max_depth = 0.0;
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
                        max_depth = adj_at_bottom
                            .iter()
                            .filter_map(|&idx| {
                                let e2 = &model.elements[idx];
                                if !e2.kind.is_weight_frame()
                                    || e2.nodes.len() != 2
                                    || e2.id == elem.id
                                {
                                    return None;
                                }
                                let s = model.element_section(e2)?;
                                if s.frame_use != Some(sepika_core::model::FrameSectionUse::Girder)
                                {
                                    return None;
                                }
                                let (a, b) = (
                                    model.nodes[e2.nodes[0].index()].coord,
                                    model.nodes[e2.nodes[1].index()].coord,
                                );
                                if is_vertical_pair(a, b) {
                                    None
                                } else {
                                    Some(s.depth)
                                }
                            })
                            .fold(0.0_f64, f64::max);
                    }
                }

                let factor = if is_cft || !is_concrete {
                    load_cfg.effective_steel_factor()
                } else {
                    1.0
                };
                let core_area = sec
                    .shape
                    .as_ref()
                    .map(|s| s.try_cft_core_props())
                    .transpose()?
                    .flatten()
                    .map_or(0.0, |c| c.area);
                let mut extras_per_length = coating_per_length;
                if let Some(&(_, lw)) = load_cfg
                    .extra_line_weight
                    .iter()
                    .find(|(id, _)| *id == elem.id)
                {
                    extras_per_length += lw;
                }
                if model.is_rc_src_column(elem) {
                    let top_z = ci[2].max(cj[2]);
                    let story = model
                        .story_at(&story_spans, top_z)
                        .and_then(|id| model.stories.get(id.index()))
                        .ok_or_else(|| {
                            format!(
                                "RC/SRC柱 {} の最上端節点の所属階を解決できません",
                                elem.id.0
                            )
                        })?;
                    let wf = story.column_finish_area_weight;
                    if !wf.is_finite() || wf < 0.0 {
                        return Err(format!("階 {} の柱仕上げ面重量が不正です", story.name));
                    }
                    let phi = if wf == 0.0 {
                        0.0
                    } else {
                        match sec.shape.as_ref() {
                            Some(
                                SectionShape::RcColumnRect { b, d, .. }
                                | SectionShape::SrcColumnRect { b, d, .. },
                            ) if *b > 0.0 && *d > 0.0 => 2.0 * (b + d),
                            Some(SectionShape::RcColumnCircle { d, .. }) if *d > 0.0 => {
                                std::f64::consts::PI * d
                            }
                            _ => {
                                return Err(format!(
                                    "RC/SRC柱 {} の仕上げ周長を解決できません",
                                    elem.id.0
                                ))
                            }
                        }
                    };
                    if !phi.is_finite() || (wf > 0.0 && phi <= 0.0) {
                        return Err(format!("RC/SRC柱 {} の仕上げ周長が不正です", elem.id.0));
                    }
                    extras_per_length += wf * phi;
                } else if let Some(&(_, wf)) = load_cfg
                    .finish_area_weight
                    .iter()
                    .find(|(id, _)| *id == elem.id)
                {
                    let phi = finish_perimeter(sec.width, sec.depth, is_vertical);
                    extras_per_length += wf * phi;
                }
                steel_mat.unwrap_or(mat).validate_design_self_weight(
                    &format!("要素 {}", elem.id.0),
                    "主架構のDL・地震用重量",
                )?;
                let design_per_length = steel_mat.map_or(mat.design_unit_weight_n_per_mm3(), |m| {
                    m.design_unit_weight_n_per_mm3()
                }) * area_mm2
                    * factor
                    + mat.cft_core_design_unit_weight_n_per_mm3() * core_area
                    + extras_per_length;
                let load = if let Some(weight) = girder_weight {
                    weight.body_weight_n - weight.slab_overlap_weight_n
                        + extras_per_length * eff_len
                } else {
                    design_per_length * eff_len
                };
                let matrix_mass_per_length = analysis_mass_per_length(model, elem)?;
                let matrix_mass_equiv = matrix_mass_per_length * len * GRAVITY_MM_S2;
                let factored_mass_per_length = if is_cft {
                    let core_mass_per_length = mat.cft_core_mass_density() * core_area;
                    matrix_mass_per_length
                        + (factor - 1.0) * (matrix_mass_per_length - core_mass_per_length)
                } else {
                    matrix_mass_per_length * factor
                };
                let mass_equiv =
                    factored_mass_per_length * len * GRAVITY_MM_S2 + extras_per_length * eff_len;
                let physical_per_length =
                    factored_mass_per_length * GRAVITY_MM_S2 + extras_per_length;

                let extra_bottom_load = design_per_length * max_depth;
                let extra_bottom_mass_equiv = physical_per_length * max_depth;
                items.push(SelfWeightItem::Line {
                    elem_idx,
                    load,
                    mass_equiv,
                    matrix_mass_equiv,
                    extra_bottom_load,
                    extra_bottom_mass_equiv,
                    is_column,
                });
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

pub fn validate_cft_steel_materials(model: &Model) -> Result<(), String> {
    model.validate_damper_weights()?;
    for elem in &model.elements {
        if model.uses_damper_total_weight(elem) {
            continue;
        }
        let Some(section) = model.element_section(elem) else {
            continue;
        };
        let Some(shape) = section.shape.as_ref() else {
            continue;
        };
        let thickness = match shape {
            SectionShape::CftBox {
                thick,
                horizontal_thick,
                ..
            } => thick.max(*horizontal_thick),
            SectionShape::CftPipe { thick, .. } => *thick,
            _ => continue,
        };
        let Some(material) = model.element_steel_material(elem) else {
            return Err(format!(
                "CFT要素 {} の鋼管材料（Section.steel_material）が未設定です",
                elem.id.0
            ));
        };
        if let Some(reason) =
            sepika_core::material_grade::steel_f_value_issue(&material.name, thickness)
        {
            return Err(format!("CFT要素 {}: {reason}", elem.id.0));
        }
        if sepika_core::material_grade::cft_steel_f_value(material, thickness).is_none() {
            return Err(format!(
                "CFT要素 {} の鋼管材料から F 値を解決できません",
                elem.id.0
            ));
        }
    }
    Ok(())
}
