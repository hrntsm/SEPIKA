//! 要素データから振る舞い（[`ElementBehavior`]）を生成するディスパッチャ。
//!
//! 責務ごとにサブモジュールへ分割している:
//!
//! - `regime` —       柱・大梁の解析方式
//! - `wall_opening` — 壁開口低減率
//! - `springs` —      バネ / 履歴則パラメータ算定
//! - `hinge_view` —   解析で使用した非線形特性の読み取り専用ビュー
//! - `input_check` —  非線形解析の入力チェック（耐力を算定できない設定不備の検出）
//!
//! 本モジュールは要素種別ごとのディスパッチ（[`build_behavior`] /
//! [`build_nonlinear_behavior`]）と再エクスポートを担う。

use crate::behavior::ElementBehavior;
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementData, ElementKind, Model, WallSideColumnIndex};
use std::collections::HashSet;

pub mod beam_reference;
mod diagnostics;
mod hinge_view;
mod input_check;
mod regime;
pub use diagnostics::{beam_reference_diagnostics, modeling_diagnostics};
mod springs;
mod wall_opening;

pub use hinge_view::{
    build_hinge_view, build_hinge_view_at_end, hinge_history_label, hinge_section_positions,
    hinge_view_dependencies, resolves_to_concentrated_spring, AnalysisHingeModel, HingeView,
    HingeViewDependencies,
};
pub(crate) use input_check::member_rebar_material_strength_issue;
pub use input_check::{
    elastic_stiffness_input_issue, ensure_nonlinear_input, ensure_nonlinear_input_for_kind,
    ensure_nonlinear_input_with_basis, ensure_rc_beam_reference_loads,
    ensure_wall_side_column_analysis, nonlinear_frame_analysis_decision, nonlinear_input_issues,
    nonlinear_input_issues_for_kind, prepare_nonlinear_elements, rc_beam_reference_input_issue,
    rc_beam_reference_load_issues, time_history_long_term_cases, wall_side_column_input_issue,
    wall_side_column_input_issue_with_index, wall_side_column_issue_message,
    MissingMemberAssignment,
};
pub use regime::FrameAnalysisMethod;
pub use sepika_core::model::AnalysisKind;
pub use springs::{
    adopted_fiber_concrete_hysteresis, directional_limits, plastic_zone_length,
    rc_beam_reference_ratios, resolve_fiber_concrete_hysteresis, resolve_member_hysteresis,
    resolve_wall_concrete_hysteresis, resolve_wall_shear_hysteresis, BeamReferenceRatios,
    DirectionalLimits,
};
pub(crate) use wall_opening::wall_opening_reduction;

use springs::{build_fiber, build_flexural_springs};

#[cfg(test)]
use sepika_core::model::ForceRegime;
#[cfg(test)]
use springs::{flexural_alpha_y, is_rc_like_section};

/// 線形弾性解析用の要素生成。
/// 柱・大梁は非線形解析方式の指定に依らず常に弾性
/// [`crate::frame::beam::BeamElement`] を組む。非線形要素の振り分けは
/// [`build_nonlinear_behavior`] だけが行う。
/// RC置換壁の側柱は、壁法線まわりの回転を解放する。
/// 壁のせん断断面が不正・未対応ならpanicする。呼び出し前に入力診断を行うこと。
/// `model` は `Model::validate_local_frames` 済みを前提とする。
pub fn build_behavior(data: &ElementData, model: &Model) -> Box<dyn ElementBehavior> {
    build_behavior_with_axial_factor(data, model, 1.0).unwrap_or_else(|reason| panic!("{reason}"))
}

/// Beam・Brace の軸剛性だけに有限な正の係数を乗じる。
/// 他種別の係数は1。形状・質量・曲げ・せん断剛性は保持する。
/// 入力診断済みのモデルで、係数適用後のブレースを生成できない場合は理由付きエラー。
pub fn build_behavior_with_axial_factor(
    data: &ElementData,
    model: &Model,
    axial_factor: f64,
) -> Result<Box<dyn ElementBehavior>, String> {
    assert!(axial_factor.is_finite() && axial_factor > 0.0);
    assert!(matches!(data.kind, ElementKind::Beam | ElementKind::Brace) || axial_factor == 1.0);
    let index = WallSideColumnIndex::build(model);
    let wall_normal = input_check::wall_side_column_normal_with_index(data, model, None, &index)
        .unwrap_or_else(|issue| panic!("{issue}"));
    Ok(match data.kind {
        ElementKind::Beam => build_elastic_beam(data, model, axial_factor, wall_normal),
        ElementKind::PanelZone => Box::new(crate::springs::panel::PanelZone::new(data, model)),
        ElementKind::Wall => {
            use crate::wall::wall_element::{WallElement, NON_SEISMIC_WALL_STIFFNESS_SCALE};

            crate::wall::shear_section::wall_shear_rigidity(data, model)
                .unwrap_or_else(|reason| panic!("壁 ID {}: {reason}", data.id.0));
            let is_seismic = crate::wall::misc_wall::wall_is_seismic(data, model);
            match WallElement::try_new_classified(data, model, is_seismic) {
                Some(panel) => Box::new(panel),
                None => {
                    let mut elem = crate::frame::beam::BeamElement::new(data, model);
                    let r = wall_opening_reduction(data, model).max(1e-6);
                    elem.as_y *= r;
                    elem.as_z *= r;
                    if !is_seismic {
                        elem.a *= NON_SEISMIC_WALL_STIFFNESS_SCALE;
                        elem.iy *= NON_SEISMIC_WALL_STIFFNESS_SCALE;
                        elem.iz *= NON_SEISMIC_WALL_STIFFNESS_SCALE;
                        elem.j *= NON_SEISMIC_WALL_STIFFNESS_SCALE;
                    }
                    Box::new(elem)
                }
            }
        }
        ElementKind::Brace => {
            let elem = crate::frame::truss::TrussElement::try_new_with_axial_factor(
                data,
                model,
                axial_factor,
            )?;
            crate::frame::eccentric::connect(Box::new(elem), data, model)
        }
        ElementKind::NodalSpring => {
            Box::new(crate::springs::spring::NodalSpringElement::new(data, model))
        }
        ElementKind::Damper => {
            use sepika_core::model::DamperKind;
            let kind = model.damper_props(data.id).unwrap_or_default().kind;
            let beh: Box<dyn ElementBehavior> = match kind {
                DamperKind::Maxwell => Box::new(crate::springs::damper::MaxwellDamperElement::new(
                    data, model,
                )),
                DamperKind::HystereticBilinear => Box::new(
                    crate::springs::damper::HystereticDamperElement::new(data, model),
                ),
            };
            beh
        }
    })
}

fn build_elastic_beam(
    data: &ElementData,
    model: &Model,
    axial_factor: f64,
    wall_normal: Option<[f64; 3]>,
) -> Box<dyn ElementBehavior> {
    let beam = crate::frame::beam::BeamElement::new(data, model);
    connect_elastic_beam(beam, data, model, axial_factor, wall_normal)
}

/// 元材で解決した弾性特性を保持する。壁側柱・偏心材を除く直線材の解析区間用。
pub fn build_elastic_segment(
    parent: &crate::frame::beam::BeamElement,
    data: &ElementData,
    model: &Model,
    axial_factor: f64,
) -> Box<dyn ElementBehavior> {
    let beam = elastic_segment_beam(parent, data, model);
    connect_elastic_beam(beam, data, model, axial_factor, None)
}

/// 元材の外端だけに材端条件を引き継いだ弾性区間。長期軸剛性倍率の適用前。
pub fn elastic_segment_beam(
    parent: &crate::frame::beam::BeamElement,
    data: &ElementData,
    model: &Model,
) -> crate::frame::beam::BeamElement {
    let length = model.member_length(data);
    let start_mm = sepika_core::geom::vec3::dist(
        model.nodes[parent.nodes[0].index()].coord,
        model.nodes[data.nodes[0].index()].coord,
    );
    let mut eval_sections = crate::frame::beam::eval_sections_of(data, length);
    eval_sections.extend(
        parent
            .eval_sections
            .iter()
            .map(|xi| (xi * parent.length - start_mm) / length)
            .filter(|xi| *xi > 0. && *xi < 1.),
    );
    eval_sections.sort_by(f64::total_cmp);
    eval_sections.dedup();
    crate::frame::beam::BeamElement {
        id: data.id,
        nodes: [data.nodes[0], data.nodes[1]],
        length,
        end_cond: data.end_cond,
        rigid: model.analysis_rigid_zone(data),
        rotations: std::array::from_fn(|side| {
            if data.nodes[side] == parent.nodes[side] {
                parent.rotations[side]
            } else {
                [None; 3]
            }
        }),
        column_base: parent
            .column_base
            .filter(|(side, _)| data.nodes[*side] == parent.nodes[*side]),
        post_restraints: parent.post_restraints.map(|ends| {
            std::array::from_fn(|k| {
                if data.nodes[k] == parent.nodes[k] {
                    ends[k]
                } else {
                    [true; 6]
                }
            })
        }),
        torsion_release: [
            parent.torsion_release[0] && data.nodes[0] == parent.nodes[0],
            false,
        ],
        eval_sections,
        local_stiffness_cache: Default::default(),
        ..parent.clone()
    }
}

fn connect_elastic_beam(
    mut beam: crate::frame::beam::BeamElement,
    data: &ElementData,
    model: &Model,
    axial_factor: f64,
    wall_normal: Option<[f64; 3]>,
) -> Box<dyn ElementBehavior> {
    use crate::wall::side_column::{release_axis_for_normal, InPlaneReleasedColumn};
    beam.a *= axial_factor;
    let inner: Box<dyn ElementBehavior> = if let Some(axis) =
        wall_normal.and_then(|normal| release_axis_for_normal(data, model, normal))
    {
        Box::new(InPlaneReleasedColumn::new(beam, axis))
    } else {
        Box::new(beam)
    };
    with_panel_offset(inner, data, model)
}

fn with_panel_offset(
    inner: Box<dyn ElementBehavior>,
    data: &ElementData,
    model: &Model,
) -> Box<dyn ElementBehavior> {
    let inner = crate::frame::eccentric::connect(inner, data, model);
    match crate::frame::panel_offset::resolve(data, model) {
        Some(ends) => Box::new(crate::frame::panel_offset::PanelOffsetMember::new(
            inner, ends,
        )),
        None => inner,
    }
}

/// 部材耐力算定に用いる材料強度の基準。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum StrengthBasis {
    /// 公称値。時刻歴のRC梁主筋には材料強度を用いる。
    #[default]
    Nominal,
    /// 材種と用途に応じた材料強度。
    MaterialStrength,
}

impl StrengthBasis {
    pub(crate) fn for_member_bending(
        self,
        data: &ElementData,
        model: &Model,
        kind: AnalysisKind,
    ) -> Self {
        if kind == AnalysisKind::TimeHistory && springs::uses_rc_alpha_reference(data, model) {
            Self::MaterialStrength
        } else {
            self
        }
    }

    /// 鋼材の採用降伏応力度 [N/mm²]。保有水平耐力計算では断面の実板厚を使う。
    pub(crate) fn steel_yield_mpa(
        self,
        data: &ElementData,
        model: &Model,
    ) -> Result<Option<f64>, String> {
        let material = model.element_material(data);
        if let (Self::MaterialStrength, Some(mat)) = (self, material) {
            if mat.category == sepika_core::model::MaterialCategory::Steel {
                let section = model.element_section(data).ok_or("断面が未割当です")?;
                return sepika_core::material_grade::resolve_incremental_steel_strength(
                    section, mat,
                )
                .map(Some);
            }
        }
        Ok(material.and_then(|mat| mat.fy))
    }

    /// RC 主筋文脈の材料強度割増係数。
    pub(crate) fn main_rebar_factor(self, rebar: Option<&sepika_core::model::Material>) -> f64 {
        match self {
            StrengthBasis::Nominal => 1.0,
            StrengthBasis::MaterialStrength => rebar
                .map(sepika_core::material_grade::material_strength_factor_main_rebar)
                .unwrap_or(1.0),
        }
    }
}

/// 非線形解析用の要素生成。`ForceRegime` に基づき非線形要素を構築する。
/// 壁上下の剛梁は要素表現と `ForceRegime` によらず弾性梁とする。
/// 線形弾性解析は [`build_behavior`]（弾性 `BeamElement`）を使う。
/// 部材耐力算定に用いる材料強度の基準は `basis` で指定する。
/// 時刻歴応答解析は [`StrengthBasis::Nominal`]、
/// 保有水平耐力計算は [`StrengthBasis::MaterialStrength`] を渡す。
/// 線材の方式が共通診断で適用外なら、診断文付きでpanicする。
/// RC耐震壁の `wall_capacity` には事前解決した局所正負の順のQu `[N]` の有限正値を渡す。
/// RC耐震壁で値が欠落・不正の場合や要素の入力が適用外の場合は、診断文付きでpanicする。
/// `model` は `Model::validate_local_frames` 済みを前提とする。
pub fn build_nonlinear_behavior(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
    wall_capacity: Option<[f64; 2]>,
) -> Box<dyn ElementBehavior> {
    let index = WallSideColumnIndex::build(model);
    let decision = input_check::frame_decision(data, model, kind, basis, &index)
        .map(|decision| decision.unwrap_or_else(|issue| panic!("{issue}")));
    if decision.is_none() {
        if let Some(issue) =
            wall_side_column_input_issue_with_index(data, model, Some(kind), &index)
                .or_else(|| input_check::rc_reference_target_diagnostic(data, model, false))
                .or_else(|| {
                    if data.kind == ElementKind::PanelZone {
                        crate::springs::panel::PanelZone::nonlinear_issue(data, model, basis)
                    } else {
                        None
                    }
                })
        {
            panic!("{issue}");
        }
    }
    build_nonlinear_element(
        data,
        model,
        basis,
        kind,
        wall_capacity,
        decision,
        false,
        None,
    )
}

/// 同一モデルで非線形の事前診断を通過した要素生成入力。
pub struct PreparedNonlinearElements<'a> {
    model: &'a Model,
    kind: AnalysisKind,
    basis: StrengthBasis,
    decisions: Vec<Option<input_check::FrameDecision>>,
}

impl<'a> PreparedNonlinearElements<'a> {
    pub fn model(&self) -> &'a Model {
        self.model
    }

    pub fn kind(&self) -> AnalysisKind {
        self.kind
    }

    pub fn basis(&self) -> StrengthBasis {
        self.basis
    }

    /// モデルと同じ部材順で生成する。RC耐震壁の Qu は ID ごとに局所正負順 \[N\] で渡す。
    pub fn build(&self, wall_capacities: &[(ElemId, [f64; 2])]) -> Vec<Box<dyn ElementBehavior>> {
        self.build_with_frame_reference(wall_capacities, &HashSet::new(), &[])
    }

    /// 部材順の長期可撓端力 [N, N·mm] を曲げの基準とする。空なら長期曲げを考慮する。
    /// 軸力ゼロを確認したRC梁のIDはせん断耐力の評価に使う。
    pub fn build_with_frame_reference(
        &self,
        wall_capacities: &[(ElemId, [f64; 2])],
        zero_axial_beams: &HashSet<ElemId>,
        reference: &[Option<[f64; 12]>],
    ) -> Vec<Box<dyn ElementBehavior>> {
        assert!(reference.is_empty() || reference.len() == self.model.elements.len());
        self.model
            .elements
            .iter()
            .zip(&self.decisions)
            .enumerate()
            .map(|(index, (data, decision))| {
                let qu = wall_capacities
                    .iter()
                    .find(|(id, _)| *id == data.id)
                    .map(|(_, q)| *q);
                build_nonlinear_element(
                    data,
                    self.model,
                    self.basis,
                    self.kind,
                    qu,
                    decision.clone(),
                    zero_axial_beams.contains(&data.id),
                    reference.get(index).copied().flatten(),
                )
            })
            .collect()
    }
}

#[allow(clippy::too_many_arguments)]
fn build_nonlinear_element(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
    wall_capacity: Option<[f64; 2]>,
    decision: Option<input_check::FrameDecision>,
    zero_axial_for_shear: bool,
    gravity_face_force: Option<[f64; 12]>,
) -> Box<dyn ElementBehavior> {
    if decision
        .as_ref()
        .is_some_and(|d| d.method == FrameAnalysisMethod::Elastic)
    {
        return build_behavior(data, model);
    }
    match data.kind {
        ElementKind::Beam => {
            let decision = decision.expect("線材の方式判定");
            let inner: Box<dyn ElementBehavior> = match decision.method {
                FrameAnalysisMethod::ConcentratedSpring if decision.column.is_some() => {
                    let mut col = decision.column.unwrap();
                    col.gravity_face_force = gravity_face_force;
                    col
                }
                FrameAnalysisMethod::ConcentratedSpring
                    if model.uses_steel_nm_end_springs(data) =>
                {
                    let mut beam = crate::frame::steel_concentrated::SteelConcentratedBeam::new(
                        data, model, basis,
                    )
                    .unwrap_or_else(|reason| {
                        panic!("部材 ID {} の鋼材端集中ばね: {reason}", data.id.0)
                    });
                    beam.gravity_face_force = gravity_face_force;
                    Box::new(beam)
                }
                FrameAnalysisMethod::ConcentratedSpring => {
                    let elem = crate::frame::beam::BeamElement::new(data, model);
                    let rule = resolve_member_hysteresis(data, model, kind);
                    let bending_basis = basis.for_member_bending(data, model, kind);
                    let [(spring_i, i), (spring_j, j)] =
                        build_flexural_springs(data, model, rule, bending_basis);
                    let mut beam = crate::frame::concentrated::ConcentratedSpringBeam::new(
                        elem, spring_i, spring_j,
                    );
                    beam.mn = [i.mn, j.mn];
                    beam.gravity_face_force = gravity_face_force;
                    Box::new(beam.with_end_references([i.k_rot, j.k_rot]))
                }
                FrameAnalysisMethod::Fiber => {
                    let mut beam = build_fiber(data, model, basis, kind);
                    beam.gravity_face_force = gravity_face_force;
                    if let Some(normal) = decision.wall_normal {
                        beam.configure_wall_release(normal)
                            .unwrap_or_else(|reason| {
                                panic!("部材 ID {} の壁側柱接続: {reason}", data.id.0)
                            });
                    }
                    Box::new(beam)
                }
                _ => unreachable!(),
            };
            let inner = if decision.wall_normal.is_some() {
                inner
            } else {
                crate::frame::shear::connect(inner, data, model, basis, zero_axial_for_shear)
            };
            with_panel_offset(inner, data, model)
        }
        ElementKind::Brace => {
            let brace: Box<dyn ElementBehavior> =
                match crate::frame::steel_brace::SteelBrace::try_new(data, model, basis, kind)
                    .unwrap_or_else(|issue| panic!("{issue}"))
                {
                    Some(brace) => Box::new(brace),
                    None => Box::new(crate::frame::truss::TrussElement::new(data, model)),
                };
            crate::frame::eccentric::connect(brace, data, model)
        }
        ElementKind::Wall => {
            use crate::wall::wall_element::WallElement;

            if !crate::wall::misc_wall::wall_is_seismic(data, model) {
                return build_behavior(data, model);
            }
            assert!(
                crate::wall::misc_wall::is_rc_wall(data, model),
                "壁 ID {} のせん断耐力: RC系の壁が必要です",
                data.id.0
            );
            let qu = wall_capacity
                .unwrap_or_else(|| panic!("壁 ID {}: runの静的一次参照Quが未解決です", data.id.0));
            assert!(
                qu.iter().all(|v| v.is_finite() && *v > 0.0),
                "壁 ID {}: runのQuは有限正値が必要です",
                data.id.0
            );
            let panel = WallElement::try_new(data, model)
                .unwrap_or_else(|| panic!("壁要素ID {}を生成できません", data.id.0))
                .with_fiber_flexure(data, model, basis, kind)
                .unwrap_or_else(|reason| panic!("{reason}"))
                .with_shear_capacity(qu)
                .with_shear_hysteresis(resolve_wall_shear_hysteresis(data, model, kind));
            Box::new(panel)
        }
        ElementKind::PanelZone => {
            use crate::springs::panel::PanelZone;

            Box::new(PanelZone::new_nonlinear(data, model, basis))
        }
        _ => build_behavior(data, model),
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
pub(crate) use tests::wall_side_column_factory_model;
