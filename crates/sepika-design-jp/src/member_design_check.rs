//! 部材断面検定の共通オーケストレーション。
//!
//! 線形静的解析の部材内力を使って許容応力度検定を行う。検定式そのものは [`crate::DesignCheck`]
//! 各実装が担い、本モジュールは次の**配線**を一箇所に集約する。
//!
//! - 部材単位の [`crate::DesignCtx`] 組み立て（部材長・座屈長さ・せん断スパン比代表値等）
//! - 構造種別に応じた [`crate::checker_for`] による検定器選択
//! - 危険断面位置（[`crate::design_position`]）での断面検定ループ
//! - 節点単位検定（[`crate::joint_wiring`]）
//!
//! 呼び出し側は解析結果（部材内力・パネルモーメント）と
//! [`MemberDesignCheckOptions`] を渡す。地震時短期 QD 割増・
//! 床設計など app 固有の前処理は呼び出し側で行い、本関数は与えられた
//! オプションをそのまま検定文脈へ反映する。

use std::collections::{HashMap, HashSet};

use crate::design_load::MemberLoadSource;
use crate::rc::beam_short_shear::{self, GravityResponse};
use crate::steel::circular_tube::{self, ShearBucklingSpans};
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{ElementData, ElementKind, LoadCaseKind, Model};
use sepika_core::section_shape::SectionShape;
use sepika_core::structure_kind::{structure_kind_of, StructureKind};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::common::member_response::{GirderMoments, StaticMemberLoads};
use sepika_solver::statics::analysis::ConfirmedStaticResult;
use sepika_solver::statics::linear::{
    GirderColumnFaceEnds, GirderColumnFaceForces, RcColumnFaceEnds, SteelPanelColumnFaceForce,
    SupportReactions,
};

mod rc_beam_provisions;
mod section_response;
use section_response::SectionResponse;
mod column_minimum;
mod column_reference;
mod rc_amplification;
mod rc_column_ductility;
mod rc_column_faces;
mod rc_column_qd1;
mod steel_beam_span;
mod steel_column_span;
pub use rc_column_ductility::{
    RcColumnDuctilityAdvisory, RcColumnDuctilityApplicability, RcColumnDuctilityComparison,
};

use crate::design_position::{
    is_near_design_position, nominal_design_positions, normal_design_positions,
};
use crate::{
    beam_has_slab, girder_deflection, CheckOutcome, CheckResult, DesignCtx, LoadTerm,
    MemberForcesAt, MemberKind, QdMethod, SeismicQd, SteelCompressionMethod,
};

fn beam_envelope(
    id: ElemId,
    length_mm: f64,
    stations: [f64; 3],
    selected: &MemberForces,
    gravity: Option<&MemberForces>,
    seismic: Option<bool>,
    options: &MemberDesignCheckOptions<'_>,
) -> Result<(f64, f64), &'static str> {
    let earthquake = seismic.ok_or("3点略算の荷重状態が未確認です")?;
    let row = |mf: &MemberForces, xi: f64, k: usize| {
        let mut rows = mf
            .at
            .iter()
            .filter(|(x, _)| crate::design_position::same_qd1_station(xi, *x));
        let value = rows.next()?.1[k];
        (rows.next().is_none() && value.is_finite()).then_some(value)
    };
    let base = if earthquake {
        gravity.ok_or("3点略算の重力参照が未確認です")?
    } else {
        selected
    };
    let mut max_m = 0_f64;
    let mut max_q = 0_f64;
    for (index, xi) in stations.into_iter().enumerate() {
        let node = [0., xi, 1.][index];
        let ml = row(base, node, 5).ok_or("3点略算の鉛直時曲げが未確認です")?;
        let increment = if earthquake {
            let face = |mf: &MemberForces, faces: &[(ElemId, GirderColumnFaceEnds)]| {
                row(mf, xi, 5).or_else(|| {
                    if index == 1 {
                        return None;
                    }
                    saved_girder_cut(faces, id, index / 2, xi, length_mm)?
                        .forces
                        .as_ref()
                        .ok()
                        .map(|v| v[5])
                        .filter(|m| m.is_finite())
                })
            };
            face(selected, options.rc_beam_qd1_face_forces)
                .ok_or("3点略算の組合せ曲げが未確認です")?
                - face(base, options.rc_beam_qd1_gravity_faces)
                    .ok_or("3点略算の同位置の重力曲げが未確認です")?
        } else {
            0.
        };
        max_m = max_m.max(ml.abs() + increment.abs());
        if index != 1 {
            let ql = row(base, node, 1).ok_or("3点略算の鉛直時せん断力が未確認です")?;
            let q = row(selected, node, 1).ok_or("3点略算のせん断力が未確認です")?;
            max_q = max_q.max(ql.abs() + (q - ql).abs());
        }
    }
    (max_m.is_finite() && max_q.is_finite())
        .then_some((max_m, max_q))
        .ok_or("3点略算の断面力が非有限です")
}

fn full_span_end_moment(
    side: usize,
    face: &MemberForcesAt,
    selected: &MemberForces,
    gravity: Option<&MemberForces>,
    saved: Option<&GirderColumnFaceForces>,
    seismic: Option<bool>,
) -> Result<f64, &'static str> {
    let moment = |mf: &MemberForces, xi: f64| {
        let mut rows = mf.at.iter().filter(|(x, _)| *x == xi);
        let value = rows.next()?.1[5];
        (rows.next().is_none() && value.is_finite()).then_some(value)
    };
    let node = side as f64;
    if !seismic.ok_or("全長換算の梁端曲げの荷重状態が未確認です")? {
        return moment(selected, node).ok_or("全長換算の梁端節点曲げが未確認です");
    }
    let gravity = gravity.ok_or("全長換算の梁端曲げに必要な重力参照がありません")?;
    let ml = moment(gravity, node).ok_or("全長換算の節点の重力曲げが未確認です")?;
    let ml_face = moment(gravity, face.pos)
        .or_else(|| saved?.forces.as_ref().ok().map(|v| v[5]))
        .ok_or("全長換算の柱面の重力曲げが未確認です")?;
    let value = ml + (face.mz.ok_or("柱面の組合せ曲げが未確認です")? - ml_face);
    value
        .is_finite()
        .then_some(value)
        .ok_or("全長換算の梁端曲げが非有限です")
}

fn with_qd1_column_faces(
    id: ElemId,
    rows: &MemberForces,
    geometry: crate::rc::BeamQd1Geometry,
    saved_faces: &[(ElemId, GirderColumnFaceEnds)],
) -> MemberForces {
    use crate::design_position::same_qd1_station;
    let mut at = rows.at.clone();
    for (side, xi) in geometry.end_positions.into_iter().enumerate() {
        if geometry.uses_material_end[side] || at.iter().any(|(p, _)| same_qd1_station(xi, *p)) {
            continue;
        }
        if let Some(forces) = saved_girder_cut(saved_faces, id, side, xi, geometry.axis_length_mm)
            .and_then(|face| face.forces.as_ref().ok())
            .filter(|forces| forces.iter().all(|value| value.is_finite()))
        {
            at.push((xi, *forces));
        }
    }
    at.sort_by(|a, b| a.0.total_cmp(&b.0));
    MemberForces { at }
}

fn saved_girder_cut(
    faces: &[(ElemId, GirderColumnFaceEnds)],
    id: ElemId,
    side: usize,
    pos: f64,
    length_mm: f64,
) -> Option<&GirderColumnFaceForces> {
    let mut matching = faces.iter().filter(|(elem, _)| *elem == id);
    let face = matching.next()?.1[side].as_ref().ok()?;
    (matching.next().is_none()
        && (face.face.length_mm - length_mm).abs() <= 32.0 * f64::EPSILON * length_mm
        && crate::design_position::same_qd1_station(
            pos,
            face.face.position_mm / face.face.length_mm,
        ))
    .then_some(face)
}

/// 部材断面検定オーケストレーションの実行オプション。
#[derive(Clone, Debug, Default)]
pub struct MemberDesignCheckOptions<'a> {
    pub load: MemberLoadSource<'a>,
    /// 検定条件（長期/短期）。
    pub term: LoadTerm,
    /// 同じ保存応答の実柱面内力。RC梁の実材端検定に使う。
    pub rc_beam_qd1_face_forces: &'a [(ElemId, GirderColumnFaceEnds)],
    /// 上記と同じ実柱面の重力参照内力。保存位置を推定して補わない。
    pub rc_beam_qd1_gravity_faces: &'a [(ElemId, GirderColumnFaceEnds)],
    /// 同じ解析結果のS造仕口フランジ位置における切断側別の柱断面力。
    pub steel_panel_column_face_forces: &'a [SteelPanelColumnFaceForce],
    /// 同じ荷重状態の支点反力。下柱のない鉛直支点で仕口パネルの軸力に使う。
    pub support_reactions: Option<&'a SupportReactions>,
    /// 接合部パネル用に、鉛直化した下柱の側面で求めた梁端力。
    pub steel_panel_girder_face_forces: &'a [(ElemId, GirderColumnFaceEnds)],
    /// 壁展開時の元壁版と生成要素の対応。壁版のない要素fixtureではNoneを許す。
    pub wall_index: Option<&'a sepika_core::wall_expand::WallExpansionIndex>,
    /// 検定する荷重ケース・組合せの既存キー。
    pub wall_case: &'a str,
    /// RC大梁の長期たわみを照査する、選択済みの保存荷重組合せID。単独ケースはNone。
    pub rc_deflection_combination: Option<sepika_core::ids::LoadCombinationId>,
    /// 鋼梁の断面力の照合に失敗した部材と理由。ケース全体の失敗は `Err`。
    pub steel_beam_span_source_error: Option<Result<&'a HashMap<ElemId, &'static str>, &'a str>>,
    /// 選択した長期解析結果と検定断面力が一致しない場合の理由。
    pub rc_long_term_source_error: Option<&'a str>,
    /// 通常RC柱検定と同じ荷重ケース・組合せの実材端面断面力。欠損端を節点・剛域の断面力で補わない。
    pub rc_column_face_forces: &'a [(ElemId, RcColumnFaceEnds)],
    /// RC柱実材端面の短期地震時せん断検定に対応する重力参照断面力。
    pub rc_column_gravity_face_forces: &'a [(ElemId, RcColumnFaceEnds)],
    /// 確認済み短期地震組合せで、検定用の重力応答全体が得られない理由。
    /// RC梁・柱の短期安全確保に適用する。RC柱実材端のQD2は確認済みの専用参照から判定できる。
    pub rc_column_gravity_error: Option<&'a str>,
    /// 設計者が判断したRC柱ごとの短期圧縮靱性推奨の適用。未指定の柱は判別不能とする。
    pub rc_column_ductility_applicability:
        Option<&'a HashMap<ElemId, RcColumnDuctilityApplicability>>,
    /// RC短期せん断を損傷制御で検定する場合はtrue。断面力には長期・水平荷重を同じ位置で合算して渡す。
    pub rc_damage_control: bool,
    /// 地震時短期 QD の決定方法。
    pub qd_method: QdMethod,
    /// RC柱・梁の安全性確保の地震時せん断力割増（X、Y）。
    pub rc_shear_amplification: [crate::RcShearAmplification; 2],
    pub rc_beam_checks: crate::RcBeamChecks,
    pub rc_column_checks: crate::RcColumnChecks,
    /// 組合せ前の標準地震ケースの階別負担と層せん断力。
    pub rc_wall_shares: &'a [sepika_solver::statics::linear::StoryWallShare],
    pub heavy_snow_zone: bool,
    /// 一体の壁のある方向は第19条で許容せん断力を算定する。
    pub rc_attached_shear: bool,
    /// 鋼部材の許容圧縮応力度の算定方式。
    pub steel_compression_method: SteelCompressionMethod,
    /// 呼出側が解析対象の組合せ・部材・局所加力の向きとの一致を確認する。
    /// Some は当該組合せのルート2-1検定を指定し、該当部材の入力がなければ未算定とする。
    /// 地震時短期QD用の長期（DL+LL等）内力。NoneならQDを用いない。
    /// `Some(&[])` は汎用の参照がない短期地震QDを指定し、RC柱実材端のQD2単独では専用参照を用いる。
    /// RC柱のQD1は内法の両境界と一致する断面・切断側の軸力を要する。
    pub long_member_forces: Option<&'a [(ElemId, MemberForces)]>,
    /// 重力参照断面力と同じ荷重ケースID・係数。集中荷重点のj端側と短期RC梁の部材内断面力の照合に用いる。
    pub gravity_load_terms: Option<&'a [(sepika_core::ids::LoadCaseId, f64)]>,
    /// 荷重項を渡さない低水準のRC梁QD1試算で使う、内法基準のQ0 `[N]`。
    pub q_simple_by_elem: Option<&'a HashMap<ElemId, f64>>,
}

/// 部材断面検定オーケストレーションの結果。
#[derive(Clone, Debug, Default)]
pub struct MemberDesignCheckReport<Members = Vec<(ElemId, f64, CheckOutcome)>> {
    /// 部材断面検定（危険断面位置を含む）。
    /// 材軸ねじりとそれを含む組合せを含まない。
    pub member_checks: Members,
    pub route_two_stories: Vec<crate::steel_route_two::SteelRouteTwoStory>,
    pub column_beam_ratios: Vec<crate::steel::column_beam::ColumnBeamRatio>,
    pub diagnostics: Vec<sepika_core::diagnostic::Diagnostic>,
    /// 一部未算定のRC断面で確定した曲げ・せん断。総合判定には含めない。
    pub rc_section_references: Vec<(ElemId, f64, CheckResult)>,
    /// RC柱の短期圧縮靱性推奨の付記。長期は空で、許容応力度の検定比・合否に含めない。
    pub rc_column_ductility_advisories: Vec<RcColumnDuctilityAdvisory>,
    /// 必要横補剛箇所数の参考結果。検定比・合否には含めない。
    pub lateral_bracing_references: Vec<(
        ElemId,
        crate::steel::lateral_bracing::LateralBracingReference,
    )>,
    /// 鋼大梁の長期たわみの参考値または理由。検定比・合否には含めない。
    pub steel_deflection_references: Vec<(ElemId, String)>,
    /// 節点単位検定（柱梁接合部・仕口パネル）。
    pub joint_checks: Vec<crate::joint_wiring::JointCheck>,
    /// 元壁版・生成要素・荷重キー・検定種別ごとの壁検定。
    pub wall_checks: Vec<crate::wall_check::WallCheck>,
}

impl MemberDesignCheckReport {
    /// 荷重状態・必要応力が不足する場合の理由を表示し、モデルだけで確定する不適合を保持する。
    pub fn skip_missing_frame_gravity(&mut self, design_model: &Model, reason: &str) {
        let saved_wall_damage = std::mem::take(&mut self.wall_checks);
        let affected: std::collections::HashSet<_> = design_model
            .elements
            .iter()
            .filter(|elem| {
                design_model.element_section(elem).is_some_and(|sec| {
                    matches!(
                        sec.shape,
                        Some(
                            sepika_core::section_shape::SectionShape::RcBeamRect { .. }
                                | sepika_core::section_shape::SectionShape::RcColumnRect { .. }
                                | sepika_core::section_shape::SectionShape::RcColumnCircle { .. }
                        )
                    ) && sepika_core::structure_kind::structure_kind_of(
                        Some(sec),
                        design_model.element_material(elem).map(|mat| mat.category),
                    ) == sepika_core::structure_kind::StructureKind::Rc
                })
            })
            .map(|elem| elem.id)
            .collect();
        self.skip_except_members(reason, |id| affected.contains(&id), true);
        self.wall_checks = saved_wall_damage;
    }

    pub fn skip_for_load_state(&mut self, reason: &str) {
        self.skip_except_members(reason, |_| false, false);
    }

    /// 指定部材の断面検定と、モデルだけで確定する不適合を保持する。
    pub fn skip_except_members(
        &mut self,
        reason: &str,
        mut preserve: impl FnMut(ElemId) -> bool,
        preserve_ductility: bool,
    ) {
        let skipped = || CheckOutcome::Skipped {
            reason: reason.into(),
        };
        self.rc_section_references
            .retain(|(elem, _, _)| preserve(*elem));
        for advisory in &mut self.rc_column_ductility_advisories {
            if preserve_ductility && preserve(advisory.elem) {
                continue;
            }
            for (_, comparison) in &mut advisory.positions {
                *comparison = RcColumnDuctilityComparison::Unavailable;
            }
        }
        for (_, detail) in &mut self.steel_deflection_references {
            *detail = format!("たわみ参考 未算定（{reason}）");
        }
        let mut model_provision_failures = Vec::new();
        for (elem, pos, outcome) in &mut self.member_checks {
            if preserve(*elem) {
                continue;
            }
            match outcome {
                CheckOutcome::Checked(result) => {
                    let steel_tube = result
                        .basis
                        .starts_with(circular_tube::DIAMETER_THICKNESS_BASIS);
                    let components: Vec<_> = result
                        .components
                        .iter()
                        .filter(|component| {
                            crate::rc::ProvisionCheck::is_load_independent_failure(component)
                                || (steel_tube && component.ratio > 1.0)
                        })
                        .cloned()
                        .collect();
                    if !components.is_empty() {
                        model_provision_failures.push((
                            *elem,
                            *pos,
                            CheckOutcome::Checked(CheckResult {
                                basis: if steel_tube {
                                    result.basis.clone()
                                } else {
                                    "RC部材の構造規定".into()
                                },
                                detail: String::new(),
                                components,
                            }),
                        ));
                    }
                    *outcome = skipped();
                }
                CheckOutcome::Skipped { reason: prior } => prior.push_str(&format!("。{reason}")),
            }
        }
        self.member_checks.extend(model_provision_failures);
        for check in &mut self.joint_checks {
            let outcome = &mut check.outcome;
            if matches!(outcome, CheckOutcome::Checked(_)) {
                *outcome = skipped();
            }
        }
        for row in &mut self.wall_checks {
            if matches!(row.outcome, CheckOutcome::Checked(_)) {
                row.reference_skeleton = None;
                row.outcome = skipped();
                row.skip_kind = Some(crate::wall_check::WallSkipKind::MissingInput);
            }
        }
    }
}

pub(crate) fn is_steel_input_target(
    sec: Option<&sepika_core::model::Section>,
    mat: Option<&sepika_core::model::Material>,
) -> bool {
    use sepika_core::model::MaterialCategory;
    use sepika_core::structure_kind::{shape_default_kind, StructureKind};
    let shape = sec.and_then(|s| s.shape.as_ref());
    shape.is_some_and(|s| shape_default_kind(s) == StructureKind::S)
        || mat.is_some_and(|m| m.category == MaterialCategory::Steel)
        || shape.is_none() && mat.is_none()
}

fn is_rc_column_target(model: &Model, elem: &ElementData) -> bool {
    crate::rc::is_rc_column_target(model, elem)
}

fn frame_check_target(elem: &ElementData) -> bool {
    matches!(elem.kind, ElementKind::Beam | ElementKind::Brace)
}

const STEEL_SECTION_SCOPE: &str = "無欠損断面が対象。ボルト孔のある断面は別途照査";

fn add_steel_section_scope(outcome: &mut CheckOutcome) {
    let text = match outcome {
        CheckOutcome::Checked(result) => &mut result.basis,
        CheckOutcome::Skipped { reason } => reason,
    };
    if !text.is_empty() {
        text.push('。');
    }
    text.push_str(STEEL_SECTION_SCOPE);
}

#[test]
fn 純ねじりと純弱軸せん断は小さくても残す() {
    for (index, scale) in [(3, [1e10, 1e-20]), (2, [1e-20, 1e10])] {
        let mut raw = [0.; 6];
        raw[index] = 1e-20;
        let mut f = MemberForcesAt::from_local(0.5, raw).unwrap();
        remove_steel_roundoff(&mut f, scale);
        assert_eq!(f.components()[index], Some(1e-20));
        remove_steel_roundoff(&mut f, [1., 1.]);
        assert_eq!(f.components()[index], Some(0.));
    }
}

pub(crate) fn steel_roundoff(value: f64, scale: f64) -> bool {
    value.abs() <= 256. * f64::EPSILON * scale
}

fn remove_steel_roundoff(f: &mut MemberForcesAt, [force_n, moment_nmm]: [f64; 2]) {
    let negligible = |v: &mut Option<f64>, scale: f64| {
        if v.is_some_and(|v| steel_roundoff(v, scale)) {
            *v = Some(0.)
        }
    };
    negligible(&mut f.qz, force_n);
    negligible(&mut f.mx, moment_nmm);
    negligible(&mut f.my, moment_nmm);
}

pub(crate) fn member_torsion_exclusion_reason(forces: &MemberForcesAt) -> Option<&'static str> {
    if forces.mx.is_none() {
        Some("ねじりモーメントMxが欠落しています。材軸ねじりとそれを含む組合せは検定対象外です")
    } else if forces.mx.is_some_and(|mx| mx != 0.0) {
        Some("ねじりモーメントMxが作用しています。材軸ねじりとそれを含む組合せは検定対象外です")
    } else {
        None
    }
}

fn push_strength_outcome(
    checks: &mut Vec<(ElemId, f64, CheckOutcome)>,
    elem: ElemId,
    pos: f64,
    outcome: CheckOutcome,
    incomplete_reason: Option<&str>,
) {
    checks
        .extend(strength_outcomes(outcome, incomplete_reason).map(|outcome| (elem, pos, outcome)));
}

fn retain_governing_section_checks(
    rows: &mut Vec<(ElemId, f64, CheckOutcome)>,
    start: usize,
    paired_positions: &[f64],
) {
    if paired_positions.is_empty() {
        return;
    }
    let mut tail = rows.split_off(start);
    let mut keep = vec![true; tail.len()];
    for pos in paired_positions {
        let mut best = std::collections::BTreeMap::<crate::CheckKind, (usize, f64)>::new();
        let mut diagnostics: Vec<(usize, String)> = Vec::new();
        let mut invalid = None;
        for (index, (_, _, outcome)) in tail.iter().enumerate().filter(|(_, row)| row.1 == *pos) {
            match outcome {
                CheckOutcome::Skipped { reason } => diagnostics.push((index, reason.clone())),
                CheckOutcome::Checked(result) => {
                    keep[index] = false;
                    if result.components.is_empty() {
                        invalid = Some(index);
                    }
                    for part in &result.components {
                        if crate::ratio_verdict(part.ratio).is_none() {
                            invalid = Some(index);
                            continue;
                        }
                        let entry = best.entry(part.kind).or_insert((index, part.ratio));
                        if part.ratio > entry.1 {
                            *entry = (index, part.ratio);
                        }
                    }
                }
            }
        }
        if let Some(index) = invalid {
            let reason = "切断側または補剛区間の検定比が欠落または不正です".to_owned();
            diagnostics.push((tail.len(), reason.clone()));
            tail.push((tail[index].0, *pos, CheckOutcome::Skipped { reason }));
            keep.push(true);
        }
        let incomplete = !diagnostics.is_empty();
        if let Some((first, _)) = diagnostics.first() {
            let mut reasons = Vec::new();
            for (index, reason) in &diagnostics {
                keep[*index] = index == first;
                if !reasons.contains(&reason.as_str()) {
                    reasons.push(reason.as_str());
                }
            }
            fn without_cut_side(reason: &str) -> Option<&str> {
                reason
                    .strip_prefix("集中荷重の左側。")
                    .or_else(|| reason.strip_prefix("集中荷重の右側。"))
            }
            let common = (reasons.len() > 1)
                .then(|| without_cut_side(reasons[0]))
                .flatten()
                .filter(|reason| {
                    reasons
                        .iter()
                        .all(|entry| without_cut_side(entry) == Some(*reason))
                });
            tail[*first].2 = CheckOutcome::Skipped {
                reason: common.map_or_else(|| reasons.join("。"), str::to_owned),
            };
        }
        for (index, (_, _, outcome)) in tail.iter_mut().enumerate().filter(|(_, row)| row.1 == *pos)
        {
            let CheckOutcome::Checked(result) = outcome else {
                continue;
            };
            result.components.retain(|c| {
                best.get(&c.kind)
                    .is_some_and(|&(winner, _)| winner == index)
                    && (!incomplete || crate::ratio_verdict(c.ratio) == Some(false))
            });
            keep[index] = !result.components.is_empty();
            if incomplete && keep[index] {
                result
                    .detail
                    .push_str("。最大検定比は未算定（表示値は確認できた検定比の下限）");
            }
        }
    }
    rows.extend(
        tail.into_iter()
            .zip(keep)
            .filter_map(|(row, keep)| keep.then_some(row)),
    );
}

#[test]
fn cut_sides_govern_each_component_independently() {
    use crate::{CheckComponent, CheckKind, CutSide, SectionCheck, SectionComparison};
    let candidate = |side, moment, shear| {
        let part = |kind, ratio, comparison| CheckComponent {
            kind,
            ratio,
            detail: String::new(),
            section: Some(Box::new(SectionCheck {
                side,
                forces: [None, Some(shear), None, None, None, Some(moment)],
                amplified_forces: None,
                unused_limit: None,
                comparison,
            })),
        };
        (
            ElemId(1),
            0.5,
            CheckOutcome::Checked(CheckResult {
                basis: "試験".into(),
                detail: String::new(),
                components: vec![
                    part(
                        CheckKind::Bending,
                        moment / 100.,
                        SectionComparison::RcBeamBending {
                            demand_nmm: moment,
                            allowable_nmm: Some(100.),
                            reference_nmm: None,
                            lever_arm: None,
                        },
                    ),
                    part(
                        CheckKind::Shear,
                        shear / 100.,
                        SectionComparison::RcShear {
                            demand_n: [Some(shear), None],
                            allowable_n: [Some(100.), None],
                            method: [None, None],
                            gravity_n: [None, None],
                        },
                    ),
                ],
            }),
        )
    };
    let mut rows = vec![
        candidate(CutSide::I, 95., 40.),
        candidate(CutSide::J, 50., 90.),
    ];
    retain_governing_section_checks(&mut rows, 0, &[0.5]);
    let adopted = rows
        .iter()
        .flat_map(|(_, _, outcome)| match outcome {
            CheckOutcome::Checked(r) => r.components.iter(),
            _ => panic!(),
        })
        .map(|part| {
            let section = part.section.as_ref().unwrap();
            (
                part.kind,
                part.ratio,
                section.side,
                section.forces[1],
                section.forces[5],
            )
        })
        .collect::<Vec<_>>();
    assert_eq!(
        adopted,
        [
            (CheckKind::Bending, 0.95, CutSide::I, Some(40.), Some(95.)),
            (CheckKind::Shear, 0.90, CutSide::J, Some(90.), Some(50.))
        ]
    );

    let mut partial = vec![
        candidate(CutSide::I, 95., 110.),
        candidate(CutSide::J, f64::NAN, 90.),
    ];
    retain_governing_section_checks(&mut partial, 0, &[0.5]);
    assert_eq!(partial.len(), 2);
    assert!(
        matches!(&partial[0].2, CheckOutcome::Checked(result) if result.components.len()==1 && result.components[0].kind==CheckKind::Shear && result.components[0].ratio==1.1)
    );
    assert!(matches!(partial[1].2, CheckOutcome::Skipped { .. }));
}

/// 未算定理由がある位置では独立に確定した不適合と理由を返す。理由がなければ元の結果を返す。
pub fn strength_outcomes(
    outcome: CheckOutcome,
    incomplete_reason: Option<&str>,
) -> impl Iterator<Item = CheckOutcome> {
    let Some(incomplete_reason) = incomplete_reason else {
        return [Some(outcome), None].into_iter().flatten();
    };

    let (known_ng, reason) = match outcome {
        CheckOutcome::Checked(mut result) => {
            result.components.retain(|component| component.ratio > 1.0);
            (
                (!result.components.is_empty()).then_some(CheckOutcome::Checked(result)),
                incomplete_reason.into(),
            )
        }
        CheckOutcome::Skipped { reason } => (None, format!("{reason}。{incomplete_reason}")),
    };
    [known_ng, Some(CheckOutcome::Skipped { reason })]
        .into_iter()
        .flatten()
}

pub(crate) fn combine_incomplete_reasons(
    incomplete: Option<String>,
    additional: Option<&str>,
) -> Option<String> {
    match (incomplete, additional) {
        (Some(incomplete), Some(additional)) => Some(format!("{incomplete}。{additional}")),
        (Some(incomplete), None) => Some(incomplete),
        (None, additional) => additional.map(str::to_owned),
    }
}

/// 鉄骨部材の検定属性の参照と、通常鋼線材・鋼小梁・S造の仕口パネルの材料・実板厚・Fを検証する。
/// 入力不備は対象IDと理由を付けて返す。幾何未対応や検定荷重不足の判定は含めない。
pub fn validate_model_steel_inputs(model: &Model) -> Result<(), String> {
    model
        .validate_steel_design_attr_refs()
        .map_err(|error| error.to_string())?;
    for elem in model
        .elements
        .iter()
        .filter(|elem| frame_check_target(elem))
    {
        use sepika_core::model::MemberPosition;
        let locations = [MemberPosition::Center, MemberPosition::I, MemberPosition::J];
        for position in locations
            .into_iter()
            .take(if model.has_member_end_sections(elem) {
                3
            } else {
                1
            })
        {
            let selected = model.member_at_position(elem, position);
            let elem = selected.as_ref();
            let sec = model.element_section(elem);
            let mat = model.element_material(elem);
            if !is_steel_input_target(sec, mat) {
                continue;
            }
            let sec = sec
                .ok_or_else(|| format!("部材 {}: 断面が未割当または参照先が不明です", elem.id.0))?;
            if mat
                .and_then(|mat| crate::steel::scope::steel_design_scope_issue(sec, mat))
                .is_some()
            {
                continue;
            }
            crate::material_strength::section_steel_f(sec, mat)
                .map_err(|reason| format!("部材 {}: {reason}", elem.id.0))?;
        }
    }
    for beam in model.beams() {
        crate::floor::secondary_beam_steel_e_and_ft(model, beam)?;
    }
    crate::joint_wiring::validate_steel_panel_inputs(model)
}

/// 呼出側が指定した断面力を使う低水準の許容応力度検定。解析結果の由来は認定しない。
/// 荷重項を渡さずにRC梁の断面算定を呼ぶ場合は、断面力を試算の入力として用いる。
///
/// 部材ループ（DesignCtx 組み立て → 危険断面位置での検定）のほか、
/// 大梁の長期たわみと節点単位検定も含む。大梁・柱の通常断面検定は部材全長の適否を示さない。
/// 床の小梁・スラブ設計は
/// 呼び出し側（`sepika-app`）の責務とする。断面力の非有限値と鋼材入力不備は対象ID付きの入力エラー。
pub fn run_member_design_checks(
    model: &Model,
    member_forces: &[(ElemId, MemberForces)],
    panel_moments: &[(NodeId, [f64; 2])],
    options: &MemberDesignCheckOptions<'_>,
) -> Result<MemberDesignCheckReport, String> {
    for (id, forces) in member_forces
        .iter()
        .chain(options.long_member_forces.into_iter().flatten())
    {
        for &(pos, local) in &forces.at {
            MemberForcesAt::from_local(pos, local)
                .map_err(|reason| format!("部材 ID {}: {reason}", id.0))?;
        }
    }
    let validate_faces = |id: ElemId, local| {
        MemberForcesAt::from_components(0.0, local)
            .map_err(|reason| format!("部材 ID {}: {reason}", id.0))
    };
    for (id, ends) in options
        .rc_column_face_forces
        .iter()
        .chain(options.rc_column_gravity_face_forces)
    {
        for face in ends.iter().flatten().filter_map(|face| face.as_ref().ok()) {
            for values in std::iter::once(&face.forces)
                .chain(face.opposite.as_ref())
                .filter_map(|side| side.as_ref().ok())
            {
                let local = values.each_ref().map(|value| value.as_ref().ok().copied());
                validate_faces(*id, local)?;
            }
        }
    }
    for (id, ends) in options.rc_beam_qd1_face_forces {
        for face in ends.iter().filter_map(|face| face.as_ref().ok()) {
            for values in std::iter::once(&face.forces)
                .chain(face.opposite.as_ref())
                .filter_map(|side| side.as_ref().ok())
            {
                validate_faces(*id, values.map(Some))?;
            }
        }
    }
    run_member_design_checks_impl(
        &PreparedMemberDesign::new(model)?,
        member_forces,
        panel_moments,
        options,
        None,
        options.load.response_terms().is_some(),
        None,
    )
}

/// 保存した解析応答から許容応力度検定を実行する。取得できない断面力成分は欠落として扱う。
pub fn run_member_design_checks_from_saved_response(
    model: &Model,
    member_forces: &[(ElemId, MemberForces)],
    panel_moments: &[(NodeId, [f64; 2])],
    options: &MemberDesignCheckOptions<'_>,
) -> Result<MemberDesignCheckReport, String> {
    PreparedMemberDesign::new(model)?.check_saved(member_forces, panel_moments, options)
}

/// 計算モデルと一体の線形静的結果から許容応力度検定を実行する。
/// 大梁・柱の通常断面検定は、準備済みモデルの検定断面の局所断面力を使う。結果は部材全長の適否を示さない。
/// すべての検定に結果の実効係数を使い、呼出側の係数では上書きしない。
pub fn run_confirmed_static_member_design_checks(
    solved: &ConfirmedStaticResult<'_>,
    options: &MemberDesignCheckOptions<'_>,
) -> Result<MemberDesignCheckReport, String> {
    let result = solved.result();
    let options = MemberDesignCheckOptions {
        rc_column_face_forces: &result.rc_column_face_forces,
        rc_beam_qd1_face_forces: &result.girder_column_face_forces,
        steel_panel_column_face_forces: &result.steel_panel_column_face_forces,
        support_reactions: result.support_reactions.as_ref(),
        steel_panel_girder_face_forces: &result.steel_panel_girder_face_forces,
        rc_deflection_combination: match solved.source() {
            sepika_solver::statics::analysis::ConfirmedStaticSource::Combination(id) => Some(*id),
            sepika_solver::statics::analysis::ConfirmedStaticSource::Case(_) => None,
        },
        load: MemberLoadSource::Saved(solved.effective_terms()),
        steel_beam_span_source_error: None,
        ..options.clone()
    };
    run_member_design_checks_impl(
        &PreparedMemberDesign::new(solved.model())?,
        &result.member_forces,
        &result.panel_moments,
        &options,
        Some(solved),
        true,
        None,
    )
}

pub(crate) fn check_route_two_members(
    prepared: &PreparedMemberDesign<'_>,
    member_forces: &[(ElemId, MemberForces)],
    options: &MemberDesignCheckOptions<'_>,
    targets: &HashMap<ElemId, f64>,
) -> Result<MemberDesignCheckReport, String> {
    run_member_design_checks_impl(
        prepared,
        member_forces,
        &[],
        options,
        None,
        true,
        Some(targets),
    )
}

/// 同じ準備済みモデルで複数の荷重状態を検定するための部材・隣接・フェイス情報。
pub struct PreparedMemberDesign<'a> {
    moments: Option<&'a GirderMoments>,
    pub(crate) model: &'a Model,
    elem_by_id: HashMap<ElemId, &'a ElementData>,
    frame_adjacency: sepika_core::adjacency::NodeAdjacency,
    girder_bracing: HashMap<ElemId, Vec<f64>>,
    attachments: HashMap<ElemId, Vec<f64>>,
    rc_column_geometry: HashMap<ElemId, sepika_core::face_distance::RcColumnGirderFaces>,
}

impl<'a> PreparedMemberDesign<'a> {
    pub fn new(model: &'a Model) -> Result<Self, String> {
        let mut elem_by_id = HashMap::with_capacity(model.elements.len());
        for e in &model.elements {
            elem_by_id.entry(e.id).or_insert(e);
        }
        model.validate_local_frames()?;
        validate_model_steel_inputs(model)?;

        let frame_adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
        let girder_bracing = steel_beam_span::bracing_positions(model);
        let rc_column_geometry: HashMap<_, _> = model
            .elements
            .iter()
            .filter_map(|elem| {
                let geometry = sepika_core::face_distance::rc_column_check_faces(
                    model,
                    elem,
                    &frame_adjacency,
                )?;
                geometry
                    .ends
                    .iter()
                    .any(Option::is_some)
                    .then_some((elem.id, geometry))
            })
            .collect();

        Ok(Self {
            model,
            elem_by_id,
            frame_adjacency,
            girder_bracing,
            attachments: HashMap::new(),
            moments: None,
            rc_column_geometry,
        })
    }

    /// 取付断面を含む応答の検定用。横補剛の採否や区間長は変えない。
    pub fn with_attachments(
        mut self,
        positions: HashMap<ElemId, Vec<f64>>,
        moments: &'a GirderMoments,
    ) -> Self {
        self.attachments = positions;
        self.moments = Some(moments);
        self
    }

    pub(crate) fn member_loads<'b>(
        &'b self,
        terms: Option<&'b [(sepika_core::ids::LoadCaseId, f64)]>,
        seismic_factors: Option<&HashMap<ElemId, f64>>,
    ) -> Result<StaticMemberLoads<'b>, &'static str> {
        let Some(cases) = self.moments else {
            return StaticMemberLoads::from_terms(self.model, terms);
        };
        let multiplier = |case, elem| {
            seismic_factors
                .and_then(|f| f.get(&elem))
                .filter(|_| {
                    self.model
                        .load_case(case)
                        .is_some_and(|lc| lc.kind == LoadCaseKind::Seismic)
                })
                .copied()
                .unwrap_or(1.)
        };
        StaticMemberLoads::for_girders(self.model, terms, cases, multiplier)
            .map(|loads| loads.with_attachment_cuts(&self.attachments))
    }

    pub fn check_saved(
        &self,
        member_forces: &[(ElemId, MemberForces)],
        panel_moments: &[(NodeId, [f64; 2])],
        options: &MemberDesignCheckOptions<'_>,
    ) -> Result<MemberDesignCheckReport, String> {
        run_member_design_checks_impl(
            self,
            member_forces,
            panel_moments,
            options,
            None,
            true,
            None,
        )
    }
}

fn run_member_design_checks_impl(
    prepared: &PreparedMemberDesign<'_>,
    member_forces: &[(ElemId, MemberForces)],
    panel_moments: &[(NodeId, [f64; 2])],
    options: &MemberDesignCheckOptions<'_>,
    solved: Option<&ConfirmedStaticResult<'_>>,
    recover_rc_beam_response: bool,
    route_targets: Option<&HashMap<ElemId, f64>>,
) -> Result<MemberDesignCheckReport, String> {
    let model = prepared.model;
    let verified = match options.load {
        MemberLoadSource::Verified(load) => Some(load),
        _ => None,
    };
    let response_terms = options.load.response_terms();
    let selected_terms = options.load.selected_terms();
    let steel_beam_only = match options.load {
        MemberLoadSource::RecordedSteelBeam(terms) => Some(terms),
        _ => None,
    };
    let recorded_terms = match options.load {
        MemberLoadSource::Saved(_) | MemberLoadSource::Verified(_) => response_terms,
        _ => None,
    };
    let term = verified.map_or(options.term, |load| load.term);
    let rc_combination = verified.map_or(options.rc_deflection_combination, |load| {
        load.combination().map(|combo| combo.id)
    });
    if verified.is_some_and(|load| !std::ptr::eq(load.model(), model)) {
        return Err("荷重状態を照合したモデルが検定対象のモデルと異なります".into());
    }
    let elem_by_id = &prepared.elem_by_id;
    let frame_adjacency = &prepared.frame_adjacency;
    let check_positions = crate::design_position::CheckPositions::new(model);
    let girder_bracing = &prepared.girder_bracing;
    let rc_column_geometry = &prepared.rc_column_geometry;
    let mut duplicate_long_ids = HashSet::new();
    let long_mf_by_id: Option<HashMap<ElemId, &MemberForces>> =
        options.long_member_forces.map(|list| {
            let mut m = HashMap::with_capacity(list.len());
            for (id, mf) in list {
                m.entry(*id)
                    .and_modify(|_| {
                        duplicate_long_ids.insert(*id);
                    })
                    .or_insert(mf);
            }
            m
        });

    let member_loads = |terms| prepared.member_loads(terms, None);
    let steel_column_loads = prepared.member_loads(response_terms, route_targets);
    use crate::design_load::LoadAction;
    let action = verified
        .and_then(|load| load.state().ok())
        .map(|s| s.action);
    let short_wind_or_seismic = term == LoadTerm::Short
        && steel_column_loads.is_ok()
        && action.map_or_else(
            || {
                response_terms.is_some_and(|terms| {
                    let mut factors = HashMap::<_, f64>::new();
                    for &(id, factor) in terms {
                        if model.load_case(id).is_some_and(|case| {
                            matches!(case.kind, LoadCaseKind::Wind | LoadCaseKind::Seismic)
                        }) {
                            *factors.entry(id).or_default() += factor;
                        }
                    }
                    factors
                        .values()
                        .any(|&factor| factor.is_finite() && factor != 0.0)
                })
            },
            |a| matches!(a, LoadAction::Seismic | LoadAction::Wind),
        );
    let wind = action.map_or_else(
        || {
            recorded_terms.is_some_and(|terms| {
                terms.iter().any(|&(id, k)| {
                    k != 0.
                        && model
                            .load_case(id)
                            .is_some_and(|c| c.kind == LoadCaseKind::Wind)
                })
            })
        },
        |a| a == LoadAction::Wind,
    );
    let rc_beam_seismic_bending = if term == LoadTerm::Long {
        Some(false)
    } else if let Some(action) = action {
        Some(action == LoadAction::Seismic)
    } else {
        recorded_terms.and_then(|terms| {
            let mut factors = HashMap::<_, f64>::new();
            for &(id, factor) in terms {
                if !factor.is_finite() {
                    return None;
                }
                if model.load_case(id)?.kind == LoadCaseKind::Seismic {
                    *factors.entry(id).or_default() += factor;
                }
            }
            factors
                .values()
                .all(|factor| factor.is_finite())
                .then(|| factors.values().any(|factor| *factor != 0.0))
        })
    };
    let seismic_safety_state = term == LoadTerm::Short
        && !options.rc_damage_control
        && action.map_or_else(
            || {
                // 鋼梁だけで確認した地震作用でもRC柱の照査は必要。柱の断面力の裏付けには使えない。
                selected_terms.or(steel_beam_only).is_some_and(|terms| {
                    terms.iter().any(|&(id, factor)| {
                        factor != 0.0
                            && model
                                .load_case(id)
                                .is_some_and(|case| case.kind == LoadCaseKind::Seismic)
                    })
                })
            },
            |a| a == LoadAction::Seismic,
        );
    let gravity_loads = member_loads(options.gravity_load_terms);
    let confirmed_without_gravity = solved.is_some_and(|response| {
        response.effective_terms().iter().all(|&(id, factor)| {
            factor == 0.0
                || model
                    .load_case(id)
                    .is_some_and(|case| case.kind == LoadCaseKind::Seismic)
        })
    }) && options
        .gravity_load_terms
        .is_none_or(|terms| terms.iter().all(|(_, factor)| *factor == 0.0));
    let short_safety_qd_requested = term == LoadTerm::Short
        && !options.rc_damage_control
        && (seismic_safety_state
            || options.long_member_forces.is_some()
            || options.rc_column_gravity_error.is_some());
    let settings = if short_safety_qd_requested && options.qd_method != QdMethod::Qd1 {
        options.rc_shear_amplification
    } else {
        Default::default()
    };
    let amplification = rc_amplification::Factors::resolve(model, response_terms, settings);
    let amplified_terms = amplification
        .as_ref()
        .map_err(|&reason| reason)
        .and_then(|f| {
            beam_short_shear::qd2_terms(model, response_terms, options.gravity_load_terms, f.base)
        });
    let amplified_loads = amplified_terms
        .as_deref()
        .map_err(|&reason| reason)
        .and_then(|terms| member_loads(Some(terms)));
    let saved_beam_loads = steel_beam_only.map(|terms| member_loads(Some(terms)));
    let beam_span_loads = saved_beam_loads.as_ref().unwrap_or(&steel_column_loads);
    let confirmed_responses = solved.map(ConfirmedStaticResult::member_responses);
    let prepared_sections =
        action.is_some() || solved.is_some() || options.steel_beam_span_source_error.is_some();
    let mut column_mechanism_topology = None;
    let mut member_checks: Vec<(ElemId, f64, CheckOutcome)> = Vec::new();
    let minimum = column_minimum::targets(model, options);
    let mut rc_section_references = Vec::new();
    let mut diagnostics = Vec::new();
    let mut lateral_bracing_references = Vec::new();
    let mut steel_deflection_references = Vec::new();
    let mut standalone_deflection_checks = Vec::new();
    let mut circular_tube_checks = Vec::new();
    let is_long_rc_column = |elem: &ElementData| {
        term == LoadTerm::Long && frame_check_target(elem) && is_rc_column_target(model, elem)
    };
    let mut seen_duplicate_columns = HashSet::new();
    let mut force_rows = HashMap::<ElemId, usize>::with_capacity(member_forces.len());
    for (id, _) in member_forces {
        *force_rows.entry(*id).or_default() += 1;
    }

    let rc_deflection = rc_combination
        .filter(|_| term == LoadTerm::Long)
        .filter(|_| {
            model
                .sections
                .iter()
                .any(|section| matches!(section.shape, Some(SectionShape::RcBeamRect { .. })))
        })
        .map(|id| {
            let terms = match options.steel_beam_span_source_error {
                Some(Err(reason)) => Err(reason),
                _ if response_terms.is_none() => {
                    Err("保存した断面力と選択した長期荷重組合せを照合できません")
                }
                _ => recorded_terms.ok_or("保存した荷重組合せの生成入力を一意に確認できません"),
            };
            girder_deflection::rc::RcDeflectionLoads::new(
                model,
                id,
                terms,
                verified,
                beam_span_loads,
            )
        });
    let rc_column_responses = rc_column_faces::response_index(options.rc_column_face_forces);
    let rc_column_gravity = rc_column_faces::response_index(options.rc_column_gravity_face_forces);
    let column_qd1_requested = short_safety_qd_requested && options.qd_method != QdMethod::Qd2;
    let column_requires_ordinary_response = |elem: &ElementData| {
        rc_column_geometry.contains_key(&elem.id)
            || is_long_rc_column(elem)
            || short_safety_qd_requested && is_rc_column_target(model, elem)
    };
    let column_wall_holds = column_qd1_requested.then(|| rc_column_qd1::wall_holds(model));
    let included = |id: &ElemId| route_targets.is_none_or(|targets| targets.contains_key(id));
    let missing_column_rows: Vec<_> = model
        .elements
        .iter()
        .filter(|elem| {
            included(&elem.id)
                && column_requires_ordinary_response(elem)
                && !force_rows.contains_key(&elem.id)
        })
        .map(|elem| (elem.id, MemberForces { at: Vec::new() }))
        .collect();
    use steel_beam_span::BendingInput;
    let mut unavailable_beam_ids = HashSet::new();
    let mut unavailable_steel_column_ids = HashSet::new();
    let mut unavailable_frame_ids = HashSet::new();
    let mut shear_method_reported = false;
    for elem in model
        .elements
        .iter()
        .filter(|elem| included(&elem.id) && frame_check_target(elem))
    {
        let sec = model.element_section(elem);
        let mat = model.element_material(elem);
        let structure = structure_kind_of(sec, mat.map(|material| material.category));
        let kind = MemberKind::try_of_element(elem, model);
        if !shear_method_reported
            && structure == StructureKind::S
            && matches!(kind, Ok(MemberKind::Column | MemberKind::Girder))
            && sec.is_some_and(|s| {
                crate::steel::is_general_steel_section(s)
                    || matches!(
                        s.shape,
                        Some(SectionShape::SteelBox { .. } | SectionShape::SteelH { .. })
                    )
            })
        {
            use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
            let method = model.stress_cfg.steel_shear_combination;
            diagnostics.push(Diagnostic::new("D07045", DiagSeverity::Info,
                format!("鋼柱・鋼梁と正方形等厚の接合部パネルの二方向せん断には{}を使用します。既定のベクトル和は絶対値和に変更できます。ベクトル和では局部のせん断応力度を過小評価する場合があります。対称H形鋼の弱軸は上下フランジ総面積を1.5で除し、軸力・曲げとの組合せは外縁の最大垂直応力度と合成せん断応力度で包絡します。一般断面は検定用面積の指定がない方向に剛性用面積を用います。", method.label())));
            shear_method_reported = true;
        }
        if let Some(reason) = sec.zip(mat).and_then(|(sec, mat)| {
            (structure == StructureKind::S)
                .then(|| crate::steel::scope::steel_design_scope_issue(sec, mat))
                .flatten()
        }) {
            unavailable_frame_ids.insert(elem.id);
            member_checks.push((elem.id, 0.5, CheckOutcome::Skipped { reason }));
            continue;
        }
        if let Some(outcome) = sec
            .filter(|_| structure == StructureKind::S)
            .filter(|_| kind.is_ok())
            .and_then(|sec| circular_tube::diameter_thickness(sec, mat))
        {
            circular_tube_checks.push((elem.id, 0.5, outcome));
        }
        if structure == StructureKind::S && kind.is_ok() && model.has_member_end_sections(elem) {
            let ends = if kind == Ok(MemberKind::Girder) {
                [0., 1.]
            } else {
                crate::design_position::prepared_end_positions(elem, model.member_length(elem))
            };
            for (side, pos) in ends.into_iter().enumerate() {
                let selected =
                    model.member_at_position(elem, sepika_core::model::MemberPosition::end(side));
                let Some(end_section) = model.element_section(&selected) else {
                    continue;
                };
                let material = model.element_material(&selected);
                if let Some(reason) = material
                    .and_then(|m| crate::steel::scope::steel_design_scope_issue(end_section, m))
                {
                    unavailable_frame_ids.insert(elem.id);
                    member_checks.push((elem.id, pos, CheckOutcome::Skipped { reason }));
                } else if let Some(outcome) =
                    circular_tube::diameter_thickness(end_section, material)
                {
                    circular_tube_checks.push((elem.id, pos, outcome));
                }
            }
        }
        let row_count = force_rows.get(&elem.id).copied().unwrap_or_default();
        let beam_source_error = options
            .steel_beam_span_source_error
            .and_then(|verification| match verification {
                Ok(errors) => errors.get(&elem.id).copied(),
                Err(reason) => Some(reason),
            });
        if row_count == 1 && beam_source_error.is_none() {
            continue;
        }
        let (Some(sec), Some(_)) = (sec, mat) else {
            continue;
        };
        let rc_beam_shape = sec.shape.as_ref().filter(|shape| {
            structure == StructureKind::Rc
                && kind == Ok(MemberKind::Girder)
                && matches!(shape, SectionShape::RcBeamRect { .. })
        });
        if structure != StructureKind::S || !crate::steel::requires_h_section_verification(sec) {
            if row_count != 1
                && matches!(kind, Ok(MemberKind::Girder | MemberKind::Column))
                && !column_requires_ordinary_response(elem)
                && (prepared_sections || rc_beam_shape.is_some())
                && unavailable_frame_ids.insert(elem.id)
            {
                let reason = if row_count == 0 {
                    "部材の解析断面力がありません"
                } else {
                    "部材の解析断面力が重複し、一意の解析応答を確認できません"
                };
                let first_row = member_checks.len();
                for pos in normal_design_positions(
                    model,
                    elem,
                    model.member_length(elem),
                    structure == StructureKind::S && kind == Ok(MemberKind::Girder),
                ) {
                    member_checks.push((
                        elem.id,
                        pos,
                        CheckOutcome::Skipped {
                            reason: reason.into(),
                        },
                    ));
                }
                if let Some(shape) = rc_beam_shape {
                    rc_beam_provisions::include_member_provisions(
                        &mut diagnostics,
                        &mut member_checks,
                        first_row,
                        elem.id,
                        shape,
                        0.5,
                    );
                    if term == LoadTerm::Long {
                        rc_beam_provisions::skip_minimum_tension(
                            &mut member_checks,
                            elem.id,
                            0.5,
                            reason,
                        );
                    }
                }
            }
            continue;
        }
        if row_count != 1
            && kind == Ok(MemberKind::Column)
            && unavailable_steel_column_ids.insert(elem.id)
        {
            let reason = if row_count == 0 {
                "鋼柱の解析断面力がありません"
            } else {
                "鋼柱の解析断面力が重複し、一意の解析応答を確認できません"
            };
            member_checks.push((
                elem.id,
                0.5,
                CheckOutcome::Skipped {
                    reason: reason.into(),
                },
            ));
            continue;
        }
        if kind != Ok(MemberKind::Girder) {
            continue;
        }
        if (beam_source_error.is_some() || row_count != 1) && unavailable_beam_ids.insert(elem.id) {
            let reason = beam_source_error.unwrap_or(if row_count == 0 {
                "鋼梁の解析断面力がありません"
            } else {
                "鋼梁の解析断面力が重複し、一意の解析応答を確認できません"
            });
            member_checks.push((
                elem.id,
                0.5,
                CheckOutcome::Skipped {
                    reason: reason.into(),
                },
            ));
        }
    }

    let empty_member_forces = MemberForces { at: Vec::new() };
    let duplicate_column_reason = "RC柱の解析内力が重複し、一意の断面力を確認できません";
    let mut run_spans = HashMap::new();
    let mut run_forces = HashMap::new();
    if !model.girder_runs.is_empty() {
        run_forces.extend(member_forces.iter().map(|(id, mf)| (*id, mf)));
    }
    for run in &model.girder_runs {
        let result = (|| -> Result<_, String> {
            let mut parts = Vec::new();
            let mut braced_nodes = Vec::new();
            let mut braced_end = false;
            for &id in &run.members {
                let elem = model.element(id).ok_or("一本材の大梁がありません")?;
                let mf = run_forces
                    .get(&id)
                    .copied()
                    .ok_or("一本材の断面力が不足しています")?;
                let mut stations = HashSet::new();
                if force_rows.get(&id) != Some(&1)
                    || mf
                        .at
                        .iter()
                        .any(|(x, _)| !stations.insert(if *x == 0. { 0 } else { x.to_bits() }))
                {
                    return Err("一本材の断面力が重複しています".into());
                }
                let input = match &confirmed_responses {
                    Some(Ok(responses)) => BendingInput::Confirmed(responses.member(id)?),
                    Some(Err(reason)) => return Err((*reason).into()),
                    None => {
                        BendingInput::Saved(beam_span_loads.as_ref().map_err(|&reason| reason)?, mf)
                    }
                };
                let positions = girder_bracing.get(&id).map_or(&[][..], Vec::as_slice);
                if !parts.is_empty() {
                    braced_nodes.push(braced_end || positions.contains(&0.));
                }
                braced_end = positions.contains(&1.);
                parts.push(steel_beam_span::bending_span(
                    input,
                    model,
                    frame_adjacency,
                    elem,
                    positions,
                    model.member_length(elem),
                )?);
            }
            steel_beam_span::join_intervals(&mut parts, &braced_nodes)?;
            Ok(parts)
        })();
        match result {
            Ok(parts) => {
                for (&id, part) in run.members.iter().zip(parts) {
                    run_spans.insert(id, Ok(part));
                }
            }
            Err(reason) => {
                for &id in &run.members {
                    run_spans.insert(id, Err(reason.clone()));
                }
            }
        }
    }
    for (elem_id, mf) in member_forces
        .iter()
        .chain(&missing_column_rows)
        .filter(|(id, _)| included(id))
    {
        let member_first_row = member_checks.len();
        if unavailable_beam_ids.contains(elem_id)
            || unavailable_steel_column_ids.contains(elem_id)
            || unavailable_frame_ids.contains(elem_id)
        {
            continue;
        }
        let Some(elem) = elem_by_id.get(elem_id).copied() else {
            continue;
        };
        if !frame_check_target(elem) {
            continue;
        }
        let column_geometry = rc_column_geometry.get(elem_id);
        let long_rc_column = is_long_rc_column(elem);
        let duplicate_generic_forces = column_requires_ordinary_response(elem)
            && force_rows.get(elem_id).is_some_and(|&n| n > 1);
        if duplicate_generic_forces && !seen_duplicate_columns.insert(*elem_id) {
            continue;
        }
        let mf = if duplicate_generic_forces {
            &empty_member_forces
        } else {
            mf
        };
        let sec = elem
            .section
            .and_then(|sid| model.sections.get(sid.index()))
            .filter(|s| s.id == elem.section.unwrap());
        let mat = model.element_material(elem);
        let (Some(sec), Some(mat)) = (sec, mat) else {
            continue;
        };
        let structure = structure_kind_of(Some(sec), Some(mat.category));
        let rc_torsion_reason = |forces: &MemberForcesAt| {
            (structure == StructureKind::Rc)
                .then(|| member_torsion_exclusion_reason(forces))
                .flatten()
        };
        let length = model.member_length(elem);
        let kind = MemberKind::try_of_element(elem, model);
        let normal_frame = matches!(kind, Ok(MemberKind::Girder | MemberKind::Column));
        let steel_girder = structure == StructureKind::S && kind == Ok(MemberKind::Girder);
        let default_positions = || normal_design_positions(model, elem, length, steel_girder);
        if let Err(reason) = sec.ensure_properties_resolved() {
            if structure == StructureKind::S
                && kind == Ok(MemberKind::Column)
                && crate::steel::requires_h_section_verification(sec)
            {
                let kind = MemberKind::Column;
                let steel_attr = model
                    .steel_design_attrs
                    .iter()
                    .find(|attr| attr.elem == *elem_id);
                let (lk_y, lk_z) =
                    crate::steel::frame_buckling_lengths(model, elem, kind, steel_attr);
                let ctx = DesignCtx {
                    box_shear_area: model.stress_cfg.box_shear_area,
                    steel_shear_combination: model.stress_cfg.steel_shear_combination,
                    kind,
                    length,
                    term,
                    lk_y: Some(lk_y),
                    lk_z: Some(lk_z),
                    node_span_mm: Some(crate::steel::frame_node_span_mm(model, elem)),
                    column_lateral_buckling_length: Some(
                        crate::steel::column_lateral_buckling_length(model, elem, steel_attr),
                    ),
                    steel_attr: steel_attr.cloned(),
                    ..Default::default()
                };
                if steel_column_span::check(
                    model,
                    elem,
                    mf,
                    &ctx,
                    steel_column_loads.as_ref(),
                    Some(&reason),
                    &mut member_checks,
                ) {
                    continue;
                }
            }
            let positions = default_positions();
            for (pos, forces) in &mf.at {
                if normal_frame && !positions.contains(pos) {
                    continue;
                }
                push_strength_outcome(
                    &mut member_checks,
                    *elem_id,
                    *pos,
                    crate::CheckOutcome::Skipped {
                        reason: reason.clone(),
                    },
                    member_torsion_exclusion_reason(&MemberForcesAt::from_recovered(*pos, *forces)),
                );
            }
            if structure == StructureKind::Rc && kind == Ok(MemberKind::Girder) {
                if let Some(shape @ SectionShape::RcBeamRect { .. }) = sec.shape.as_ref() {
                    rc_beam_provisions::include_member_provisions(
                        &mut diagnostics,
                        &mut member_checks,
                        member_first_row,
                        *elem_id,
                        shape,
                        0.5,
                    );
                    if term == LoadTerm::Long {
                        rc_beam_provisions::skip_minimum_tension(
                            &mut member_checks,
                            *elem_id,
                            0.5,
                            &reason,
                        );
                    }
                }
            }
            continue;
        }

        let reference = (mat.category == sepika_core::model::MaterialCategory::Steel
            && sec.frame_use != Some(sepika_core::model::FrameSectionUse::Column)
            && sec.frame_use != Some(sepika_core::model::FrameSectionUse::Brace))
        .then(|| crate::steel::lateral_bracing::resolve_lateral_bracing_reference(model, *elem_id));
        if let Some(reference) = &reference {
            lateral_bracing_references.push((*elem_id, reference.clone()));
        }
        let kind = kind?;
        let rc_damage_control =
            structure == StructureKind::Rc && term == LoadTerm::Short && options.rc_damage_control;
        let rc_column_damage_control = rc_damage_control && kind == MemberKind::Column;
        let shear_span = |moment: usize, shear: usize| {
            mf.at
                .iter()
                .map(|(_, f)| (f[moment].abs(), f[shear].abs()))
                .max_by(|a, b| {
                    if rc_column_damage_control {
                        // 最大曲げを確定できない方向では、有限の試料を採用できない。
                        b.0.is_finite()
                            .cmp(&a.0.is_finite())
                            .then_with(|| a.0.total_cmp(&b.0))
                    } else {
                        a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal)
                    }
                })
        };
        let shear_span_y = shear_span(4, 2);
        let shear_span = shear_span(5, 1);
        let m_at = |target: f64| {
            mf.at
                .iter()
                .find(|(p, _)| (p - target).abs() < 1e-9)
                .map(|(_, f)| f[5])
        };
        let end_moments_z = match (m_at(0.0), m_at(1.0)) {
            (Some(a), Some(b)) => Some((a, b)),
            _ => None,
        };
        let steel_attr = model
            .steel_design_attrs
            .iter()
            .find(|a| a.elem == *elem_id)
            .cloned();
        let frame_buckling = structure == StructureKind::S;
        let buckling_lengths = frame_buckling
            .then(|| crate::steel::frame_buckling_lengths(model, elem, kind, steel_attr.as_ref()));
        let (lk_y, lk_z) = match buckling_lengths {
            Some((strong, weak)) => (Some(strong), Some(weak)),
            None => steel_attr
                .as_ref()
                .map(|attr| (attr.lk_y_direct, attr.lk_z_direct))
                .unwrap_or_default(),
        };
        let rc_stations = check_positions.rc_stations(elem);
        let center_xi = rc_stations.map_or(0.5, |stations| stations[1]);
        let mid_moment_z = m_at(center_xi);
        let face_sum = elem.rigid_zone.face_i_or_zero() + elem.rigid_zone.face_j_or_zero();
        let clear_span = if length - face_sum > 0.0 {
            length - face_sum
        } else {
            length
        };

        let mut single_qd1_geometry = None;
        let rc_beam_qd1 = (!rc_damage_control
            && structure == StructureKind::Rc
            && matches!(sec.shape, Some(SectionShape::RcBeamRect { .. }))
            && term == LoadTerm::Short
            && options.long_member_forces.is_some()
            && options.qd_method != QdMethod::Qd2)
            .then(|| {
                crate::rc::beam_qd1_geometry(model, frame_adjacency, elem).and_then(|geometry| {
                    single_qd1_geometry = Some(geometry);
                    geometry.demand_clear_span_mm()
                })
            });
        let qd1_positions =
            single_qd1_geometry.and_then(crate::design_position::rc_beam_qd1_positions);
        let station_issue = crate::design_position::qd1_saved_station_issue;
        let mf_long = long_mf_by_id
            .as_ref()
            .filter(|_| !rc_damage_control)
            .and_then(|map| map.get(elem_id).copied());
        let verified_geometry = single_qd1_geometry.filter(|_| qd1_positions.is_some());
        let response_with_faces = verified_geometry.map(|geometry| {
            with_qd1_column_faces(*elem_id, mf, geometry, options.rc_beam_qd1_face_forces)
        });
        let gravity_with_faces = verified_geometry.zip(mf_long).map(|(geometry, long)| {
            with_qd1_column_faces(*elem_id, long, geometry, options.rc_beam_qd1_gravity_faces)
        });
        let recorded_mf = mf;
        let mf = response_with_faces.as_ref().unwrap_or(mf);
        let mf_long = gravity_with_faces.as_ref().or(mf_long);
        let is_rc_column = structure == StructureKind::Rc
            && matches!(
                sec.shape,
                Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
            )
            && kind == MemberKind::Column;
        let factor = amplification
            .as_ref()
            .map_err(|&reason| reason)
            .and_then(|factors| {
                if is_rc_column {
                    factors.for_column(&elem.nodes)
                } else {
                    Ok(factors.base)
                }
            });
        let n_factor = factor.unwrap_or(f64::NAN);
        let column_qd2_requested =
            is_rc_column && short_safety_qd_requested && options.qd_method == QdMethod::Qd2;
        let column_qd1 = (is_rc_column && column_qd1_requested).then(|| {
            rc_column_qd1::input(
                model,
                elem,
                length,
                column_geometry,
                column_wall_holds
                    .as_ref()
                    .and_then(|holds| holds.get(elem_id).copied()),
                (force_rows.get(elem_id) == Some(&1)).then_some(mf),
                mf_long.filter(|_| !duplicate_long_ids.contains(elem_id)),
                &rc_column_responses,
                &rc_column_gravity,
            )
        });
        let seismic_qd =
            (mf_long.is_some() || column_qd1.is_some() || column_qd2_requested).then(|| {
                SeismicQd {
                    long_at: mf_long
                        .filter(|_| !is_rc_column || !duplicate_long_ids.contains(elem_id))
                        .map_or_else(Vec::new, |mf| match &qd1_positions {
                            Some(positions) => mf
                                .at
                                .iter()
                                .filter(|(pos, _)| {
                                    positions.iter().any(|expected| {
                                        crate::design_position::same_qd1_station(*expected, *pos)
                                            && station_issue(*expected, &mf.at).is_none()
                                    })
                                })
                                .map(|&(p, f)| (p, crate::available_components(f)))
                                .collect(),
                            None => mf
                                .at
                                .iter()
                                .map(|&(p, f)| (p, crate::available_components(f)))
                                .collect(),
                        }),
                    n_factor,
                    n_mechanism: 1.0,
                    q_simple: options
                        .q_simple_by_elem
                        .and_then(|m| m.get(elem_id).copied()),
                    clear_length: match &rc_beam_qd1 {
                        Some(Ok(span_mm)) => *span_mm,
                        Some(Err(_)) => f64::NAN,
                        None => match column_qd1 {
                            Some(rc_column_qd1::Input::Ready { height_mm, .. }) => height_mm,
                            Some(rc_column_qd1::Input::Held { .. }) => f64::NAN,
                            None => clear_span,
                        },
                    },
                    method: options.qd_method,
                }
            });

        let rebar_material = model.element_rebar_material(elem);
        let wrong_main_rebar = rebar_material.is_some_and(|material| {
            material.category != sepika_core::model::MaterialCategory::Rebar
        });
        let shear_rebar_material = model.element_shear_rebar_material(elem);
        let wrong_shear_rebar = shear_rebar_material.is_some_and(|material| {
            material.category != sepika_core::model::MaterialCategory::Rebar
        });
        let column_sum_my = match &column_qd1 {
            Some(rc_column_qd1::Input::Ready { end_axials, .. }) if !wrong_main_rebar => {
                crate::rc::compute_column_mechanism(
                    model,
                    column_mechanism_topology
                        .get_or_insert_with(|| crate::rc::ColumnMechanismTopology::new(model)),
                    elem,
                    Some(*end_axials),
                    1.0,
                    true,
                    &mut diagnostics,
                )
                .map(|mut mechanism| {
                    for demand in [&mut mechanism.qy, &mut mechanism.qz] {
                        if matches!(demand, Ok(moment) if !moment.is_some_and(|my| my.is_finite() && my > 0.0)) {
                            *demand = Err("両実材端の降伏曲げを確認できないため、QD1は未算定です".into());
                        }
                    }
                    mechanism
                })
            }
            _ => None,
        };

        let attached = crate::rc::AttachedSection::resolve(model, elem, sec);
        let has_wall = attached.active();
        let slab_contribution = (matches!(rc_beam_qd1, Some(Ok(_))) && !has_wall)
            .then(|| crate::rc::beam_qd1_slab_contribution(model, frame_adjacency, elem))
            .flatten();
        let slab_moments_nmm = slab_contribution.map(|slab| slab.end_moments_nmm);
        let is_rc_beam = structure == StructureKind::Rc
            && kind == MemberKind::Girder
            && matches!(sec.shape, Some(SectionShape::RcBeamRect { .. }));
        let rc_beam_long_shear = (recover_rc_beam_response && is_rc_beam && term == LoadTerm::Long)
            .then(|| {
                if force_rows.get(elem_id) != Some(&1) {
                    return Err("同じ部材の一意の長期断面力がありません".into());
                }
                beam_short_shear::recover_long(
                    model,
                    elem,
                    frame_adjacency,
                    steel_column_loads.as_ref().map_err(|&reason| reason),
                    recorded_mf,
                )
            });
        let rc_beam_short_shear =
            (recover_rc_beam_response && term == LoadTerm::Short && is_rc_beam).then(|| {
                let gravity =
                    (!rc_damage_control && options.long_member_forces.is_some()).then(|| {
                        GravityResponse {
                            factor: n_factor,
                            loads: gravity_loads.as_ref().map_err(|&reason| reason),
                            forces: long_mf_by_id
                                .as_ref()
                                .and_then(|members| members.get(elem_id).copied())
                                .filter(|_| !duplicate_long_ids.contains(elem_id)),
                            amplified_loads: amplified_loads.as_ref().map_err(|&reason| reason),
                        }
                    });
                beam_short_shear::recover(
                    model,
                    elem,
                    frame_adjacency,
                    (
                        steel_column_loads.as_ref().map_err(|&reason| reason),
                        recorded_mf,
                    ),
                    gravity,
                    single_qd1_geometry
                        .filter(|_| matches!(rc_beam_qd1, Some(Ok(_))))
                        .map(|geometry| (geometry.end_positions_mm, slab_contribution)),
                )
            });
        let mut ctx = DesignCtx {
            box_shear_area: model.stress_cfg.box_shear_area,
            steel_shear_combination: model.stress_cfg.steel_shear_combination,
            rebar_material: rebar_material.cloned(),
            shear_rebar_material: shear_rebar_material.cloned(),
            term,
            kind,
            steel_compression_method: options.steel_compression_method,
            length,
            node_span_mm: (structure == StructureKind::S)
                .then(|| crate::steel::frame_node_span_mm(model, elem)),
            column_lateral_buckling_length: (structure == StructureKind::S
                && kind == MemberKind::Column
                && crate::steel::requires_h_section_verification(sec))
            .then(|| {
                crate::steel::column_lateral_buckling_length(model, elem, steel_attr.as_ref())
            }),
            clear_length: Some(clear_span),
            lb: None,
            lk_y,
            lk_z,
            shear_span,
            rc_beam_short_shear,
            rc_beam_long_shear,
            rc_beam_bond: is_rc_beam.then(|| {
                let loads = if force_rows.get(elem_id) != Some(&1) {
                    Err("同じ部材の一意の解析断面力がありません")
                } else {
                    steel_column_loads.as_ref().map_err(|&reason| reason)
                };
                crate::rc::bond::recover(model, elem, loads, recorded_mf, verified_geometry)
            }),
            rc_beam_allows_long_shear_cracking: is_rc_beam
                && model.rc_beam_allows_long_shear_cracking(*elem_id),
            rc_beam_missing_seismic_gravity: is_rc_beam
                && seismic_safety_state
                && mf_long.is_none(),
            shear_span_y,
            rc_damage_control: options.rc_damage_control,
            end_moments_z,
            mid_moment_z,
            steel_beam_moment_diagram: crate::steel::SteelBeamMomentDiagram::Unverified,
            seismic_qd,
            column_sum_my,
            beam_has_slab: kind == MemberKind::Girder && beam_has_slab(model, elem),
            rc_beam_bending: if is_rc_beam {
                sec.shape.as_ref().and_then(|shape| {
                    let stations = rc_stations.unwrap_or_else(|| {
                        let [i, j] = verified_geometry.map_or_else(
                            || crate::design_position::prepared_end_positions(elem, length),
                            |geometry| geometry.end_positions,
                        );
                        [i, 0.5, j]
                    });
                    crate::rc::beam_bending_slab::resolve(
                        model,
                        frame_adjacency,
                        elem,
                        (shape, mat),
                        stations,
                        if term == LoadTerm::Short
                            && solved.is_none()
                            && options.steel_beam_span_source_error.is_some_and(|issues| {
                                match issues {
                                    Ok(issues) => issues.contains_key(elem_id),
                                    Err(_) => true,
                                }
                            })
                        {
                            None
                        } else {
                            rc_beam_seismic_bending
                        },
                    )
                })
            } else {
                None
            },
            rc_beam_qd1_slab_end_moments_nmm: slab_moments_nmm,
            rc_beam_end_mz_nmm: None,
            rc_beam_checks: options.rc_beam_checks,
            rc_attached_shear: options.rc_attached_shear,
            rc_attached: attached,
            rc_beam_envelope: (is_rc_beam && options.rc_beam_checks.three_point_shear).then(|| {
                if force_rows.get(elem_id) != Some(&1) {
                    return Err("3点略算の部材断面力が一意でありません");
                }
                let [i, j] = verified_geometry.map_or_else(
                    || crate::design_position::prepared_end_positions(elem, length),
                    |g| g.end_positions,
                );
                let gravity = long_mf_by_id
                    .as_ref()
                    .and_then(|map| map.get(elem_id).copied())
                    .filter(|_| !duplicate_long_ids.contains(elem_id));
                beam_envelope(
                    *elem_id,
                    length,
                    rc_stations.unwrap_or([i, 0.5, j]),
                    mf,
                    gravity,
                    rc_beam_seismic_bending,
                    options,
                )
            }),
            rc_beam_end_yield_nmm: (is_rc_beam
                && rc_beam_qd1.is_some()
                && (has_wall || model.has_member_end_sections(elem)))
            .then(|| crate::rc::beam_end_yield_nmm(model, elem)),
            has_member_end_sections: model.has_member_end_sections(elem)
                || model.girder_run_checks.contains_key(elem_id),
            steel_buckling_section: (structure == StructureKind::S
                && (model.has_member_end_sections(elem)
                    || model.girder_run_checks.contains_key(elem_id)))
            .then(|| Box::new((sec.clone(), mat.clone()))),
            rc_beam_qd1_slab_unverified: !has_wall
                && slab_moments_nmm.is_none()
                && matches!(rc_beam_qd1, Some(Ok(_))),
            rc_beam_qd1_issue: rc_beam_qd1.and_then(Result::err),
            steel_attr,
        };
        if ctx.column_lateral_buckling_length.is_some()
            && steel_column_span::check(
                model,
                elem,
                mf,
                &ctx,
                steel_column_loads.as_ref(),
                None,
                &mut member_checks,
            )
        {
            continue;
        }

        let steel_beam = steel_beam_span::requires_bending_span(sec, structure, kind);
        let tube_local_buckling = structure == StructureKind::S
            && (circular_tube::is_candidate(sec, mat)
                || model
                    .member_end_sections(elem.id)
                    .into_iter()
                    .flatten()
                    .any(|id| {
                        model.section(id).is_some_and(|section| {
                            section
                                .material
                                .and_then(|id| model.materials.get(id.index()))
                                .is_some_and(|mat| circular_tube::is_candidate(section, mat))
                        })
                    }));
        let tube_spans = tube_local_buckling.then(|| {
            let loads = steel_column_loads.as_ref().map_err(|&reason| reason)?;
            let terms =
                response_terms.ok_or("解析応答と同じ荷重ケース・荷重組合せの由来が未確認です")?;
            ShearBucklingSpans::resolve(model, elem, loads, terms)
        });
        let station_key = |xi: f64| if xi == 0.0 { 0 } else { xi.to_bits() };
        let repeated_stations: HashSet<_> = if steel_beam {
            let mut observed = HashSet::new();
            mf.at
                .iter()
                .map(|(pos, _)| station_key(*pos))
                .filter(|key| !observed.insert(*key))
                .collect()
        } else {
            HashSet::new()
        };
        let beam_span = steel_beam.then(|| {
            if model.girder_run(*elem_id).is_some() {
                return run_spans
                    .remove(elem_id)
                    .unwrap_or_else(|| Err("一本材の補剛区間が取得できません".into()));
            }
            if !repeated_stations.is_empty() {
                return Err(
                    "同一の評価位置で解析断面力が重複し、強軸曲げ分布を確認できません".into(),
                );
            }
            let input = match &confirmed_responses {
                Some(Ok(responses)) => BendingInput::Confirmed(responses.member(*elem_id)?),
                Some(Err(reason)) => return Err((*reason).into()),
                None => {
                    BendingInput::Saved(beam_span_loads.as_ref().map_err(|&reason| reason)?, mf)
                }
            };
            steel_beam_span::bending_span(
                input,
                model,
                frame_adjacency,
                elem,
                girder_bracing.get(elem_id).map_or(&[], Vec::as_slice),
                length,
            )
        });
        let intervals = beam_span
            .as_ref()
            .and_then(|span| span.as_ref().ok())
            .map_or(&[][..], Vec::as_slice);

        let length_mm = model.member_length(elem);
        let column_support_span =
            rc_column_faces::support_span(column_geometry, model, frame_adjacency, elem, length_mm);
        let require_prepared_faces = prepared_sections
            && kind == MemberKind::Girder
            && !steel_girder
            && qd1_positions.is_none()
            && rc_stations.is_none();
        let nominal_faces = elem.rigid_zone.face_stations(length_mm);
        let unconfirmed_beam_face = nominal_faces
            .iter()
            .zip([elem.rigid_zone.face_i, elem.rigid_zone.face_j])
            .any(|(face, assigned)| {
                face.is_none() && (require_prepared_faces || assigned.is_some())
            });
        let special_column_faces = column_geometry.filter(|geometry| {
            !geometry.has_positive_span || geometry.ends.iter().any(Option::is_some)
        });
        let mut positions = if let Some(stations) = rc_stations {
            stations.to_vec()
        } else {
            match (special_column_faces, &qd1_positions) {
                _ if ctx.has_member_end_sections && model.is_general_rc_girder(elem) => {
                    member_checks.push((
                        *elem_id,
                        0.5,
                        CheckOutcome::Skipped {
                            reason: "一般RC大梁の実柱面間の内法と配筋切替位置を確認できません"
                                .into(),
                        },
                    ));
                    continue;
                }
                (Some(geometry), _) => {
                    let mut positions =
                        rc_column_faces::regular_positions(geometry, elem, length_mm);
                    geometry.add_outer_stations(length_mm, &mut positions);
                    positions
                }
                (None, Some(positions)) => positions.clone(),
                _ if normal_frame && !steel_girder => {
                    let (positions, issue) =
                        nominal_design_positions(elem, length_mm, require_prepared_faces);
                    if let Some(reason) = issue {
                        member_checks.push((
                            *elem_id,
                            0.5,
                            CheckOutcome::Skipped {
                                reason: reason.into(),
                            },
                        ));
                    }
                    positions
                }
                _ => default_positions(),
            }
        };
        if let Some(points) = prepared.attachments.get(elem_id) {
            positions.extend(points);
            positions.sort_by(f64::total_cmp);
            positions.dedup();
        }
        if require_prepared_faces {
            for (side, face) in nominal_faces.into_iter().enumerate() {
                if face.is_some() {
                    continue;
                }
                let (xi, name) = if side == 0 {
                    (0.0, "i端")
                } else {
                    (1.0, "j端")
                };
                let reason = format!("大梁の{name}の材端フェース位置を確認できません");
                member_checks.push((*elem_id, xi, CheckOutcome::Skipped { reason }));
            }
        }
        if qd1_positions.is_some() {
            for &pos in &positions {
                if let Some(reason) = station_issue(pos, &mf.at) {
                    member_checks.push((
                        *elem_id,
                        pos,
                        CheckOutcome::Skipped {
                            reason: reason.into(),
                        },
                    ));
                }
            }
        }
        let regular_column_matches = (column_geometry.is_some()
            || long_rc_column
            || column_requires_ordinary_response(elem) && force_rows.get(elem_id) != Some(&1))
        .then(|| {
            positions
                .iter()
                .map(|&expected| mf.at.iter().filter(|(pos, _)| *pos == expected).count())
                .collect::<Vec<_>>()
        });
        let first_row = member_checks.len();
        let mut confirmed_sections = Vec::new();
        let mut paired_positions = Vec::new();
        let mut column_face_gravity = Vec::new();
        let mut column_face_issues = Vec::new();
        let mut end_forces = [None; 2];
        let qd2_alternative = (options.qd_method == QdMethod::Min && !wrong_main_rebar)
            .then(|| column_qd1.as_ref()?.qd2_reason())
            .flatten();
        let alternative_mechanism = qd2_alternative.and_then(|_| {
            crate::rc::compute_column_mechanism(
                model,
                column_mechanism_topology
                    .get_or_insert_with(|| crate::rc::ColumnMechanismTopology::new(model)),
                elem,
                None,
                1.0,
                false,
                &mut diagnostics,
            )
        });
        let face_qd2 = term == LoadTerm::Short
            && !rc_damage_control
            && (options.qd_method == QdMethod::Qd2 || qd2_alternative.is_some())
            && (options.long_member_forces.is_some() || options.rc_column_gravity_error.is_some());
        if let Some(geometry) = column_geometry {
            let legacy = crate::design_position::prepared_end_positions(elem, length);
            for (side, end) in geometry.ends.iter().enumerate() {
                let Some(end) = end else { continue };
                let name = ["i端", "j端"][side];
                let (pos, saved, gravity) = match end {
                    Ok(face) => {
                        let pos = face.position_mm / face.length_mm;
                        (
                            pos,
                            rc_column_faces::face_response(
                                &rc_column_responses,
                                *elem_id,
                                side,
                                *face,
                            ),
                            rc_column_faces::face_response(
                                &rc_column_gravity,
                                *elem_id,
                                side,
                                *face,
                            )
                            .ok(),
                        )
                    }
                    Err(reason) => (legacy[side], Err(reason.clone()), None),
                };
                if ctx.seismic_qd.is_some()
                    || face_qd2
                    || minimum.contains_key(elem_id)
                    || options.rc_column_checks.uniaxial_sum
                {
                    let inward = gravity.map(|g| &g.forces);
                    let opposite = gravity.and_then(|g| g.opposite.as_ref()).or(inward);
                    let numeric = |forces: Option<&Result<_, _>>| {
                        forces
                            .and_then(|f| f.as_ref().ok())
                            .map(rc_column_faces::available_face_components)
                    };
                    let mut sides = [numeric(inward), numeric(opposite)];
                    if side == 0 {
                        sides.swap(0, 1);
                    }
                    column_face_gravity.push((pos, sides, side == 0));
                }
                let add_side = |forces: &Result<_, _>,
                                label,
                                confirmed_sections: &mut Vec<_>,
                                issues: &mut Vec<_>,
                                checks: &mut Vec<_>| {
                    match forces {
                        Ok(forces) => {
                            if let Some(reason) = rc_column_faces::component_issues(forces) {
                                issues.push((pos, label, reason));
                            }
                            confirmed_sections.push((
                                pos,
                                rc_column_faces::available_face_components(forces),
                                label,
                                None,
                            ));
                        }
                        Err(reason) => checks.push((
                            *elem_id,
                            pos,
                            CheckOutcome::Skipped {
                                reason: format!(
                                    "RC柱の{name}の実材端面検定は未算定です（{reason}）"
                                ),
                            },
                        )),
                    }
                };
                match saved {
                    Ok(saved) => {
                        end_forces[side] = saved
                            .forces
                            .as_ref()
                            .ok()
                            .map(rc_column_faces::available_face_components);
                        let gravity_jump = gravity.is_some_and(|g| {
                            g.opposite.as_ref().is_some_and(|other| other != &g.forces)
                        });
                        let paired = saved
                            .opposite
                            .as_ref()
                            .filter(|&other| gravity_jump || other != &saved.forces)
                            .or_else(|| gravity_jump.then_some(&saved.forces));
                        let labels = [crate::CutSide::I, crate::CutSide::J];
                        add_side(
                            &saved.forces,
                            paired.map(|_| labels[1 - side]),
                            &mut confirmed_sections,
                            &mut column_face_issues,
                            &mut member_checks,
                        );
                        if let Some(other) = paired {
                            paired_positions.push(pos);
                            add_side(
                                other,
                                Some(labels[side]),
                                &mut confirmed_sections,
                                &mut column_face_issues,
                                &mut member_checks,
                            );
                        }
                    }
                    Err(reason) => add_side(
                        &Err(reason),
                        None,
                        &mut confirmed_sections,
                        &mut column_face_issues,
                        &mut member_checks,
                    ),
                }
            }
        }
        let long_shear_ends = long_rc_column.then(|| {
            let mut ends =
                rc_column_faces::long_shear_ends(column_geometry, elem, length_mm, mf, end_forces);
            if column_geometry.is_none_or(|geometry| geometry.ends[0].is_none()) {
                if let (Some(left), Some((xi, _)), Ok(loads)) = (
                    ends[0],
                    elem.rigid_zone.face_stations(length_mm)[0],
                    &steel_column_loads,
                ) {
                    ends[0] = loads
                        .point_load_right_forces(elem, xi, left)
                        .ok()
                        .map(|right| right.unwrap_or(left));
                }
            }
            ends
        });
        let interval_at = |pos| {
            let x_mm = pos * length_mm;
            intervals.get(intervals.partition_point(|interval| interval.bounds_mm[1] < x_mm))
        };
        let ordinary_sections =
            normal_frame && qd1_positions.is_none() && regular_column_matches.is_none();
        let verify_sections = ordinary_sections
            && (confirmed_responses.is_some()
                || steel_beam && saved_beam_loads.is_some()
                || steel_column_loads.is_ok());
        let mut verified_sections = Vec::new();
        if verify_sections {
            let confirmed = confirmed_responses.as_ref().map(|responses| {
                responses
                    .as_ref()
                    .map_err(|&reason| reason)
                    .and_then(|responses| responses.member(*elem_id))
            });
            for &pos in &positions {
                let local = match &confirmed {
                    Some(response) => response
                        .as_ref()
                        .map_err(|&reason| reason)
                        .and_then(|response| response.recorded_section_components(pos)),
                    None => (if steel_beam {
                        beam_span_loads
                    } else {
                        &steel_column_loads
                    })
                    .as_ref()
                    .map_err(|&reason| reason)
                    .and_then(|loads| loads.recorded_section_components(elem, mf, pos)),
                };
                match local {
                    Ok(forces) => verified_sections.push((pos, forces, None, interval_at(pos))),
                    Err(reason) => member_checks.push((
                        *elem_id,
                        pos,
                        CheckOutcome::Skipped {
                            reason: reason.into(),
                        },
                    )),
                }
            }
        }
        if ordinary_sections && !verify_sections && (prepared_sections || steel_beam) {
            for &pos in &positions {
                let reason = match mf.at.iter().filter(|(xi, _)| *xi == pos).count() {
                    0 => "検定位置の解析断面力がありません",
                    1 => continue,
                    _ => "検定位置の解析断面力が重複し、一意の応答を確認できません",
                };
                member_checks.push((
                    *elem_id,
                    pos,
                    CheckOutcome::Skipped {
                        reason: reason.into(),
                    },
                ));
            }
        }
        let section_forces = mf
            .at
            .iter()
            .filter(|(pos, _)| {
                if verify_sections {
                    return false;
                }
                let selected_position = if qd1_positions.is_some() {
                    positions.iter().any(|expected| {
                        crate::design_position::same_qd1_station(*expected, *pos)
                            && station_issue(*expected, &mf.at).is_none()
                    })
                } else {
                    match &regular_column_matches {
                        Some(counts) => positions
                            .iter()
                            .zip(counts)
                            .any(|(target, count)| target == pos && *count == 1),
                        None if ordinary_sections => {
                            positions.contains(pos)
                                && mf.at.iter().filter(|(xi, _)| xi == pos).count() == 1
                        }
                        None => is_near_design_position(*pos, &positions),
                    }
                };
                selected_position && !repeated_stations.contains(&station_key(*pos))
            })
            .map(|&(pos, forces)| {
                (
                    pos,
                    crate::available_components(forces),
                    None,
                    interval_at(pos),
                )
            })
            .chain(verified_sections)
            .chain(confirmed_sections);
        let mut selected_sections = Vec::new();
        let mut unconfirmed_beam_cut = false;
        let point_loads = if steel_girder && !tube_local_buckling {
            beam_span_loads
        } else {
            &steel_column_loads
        };
        for (pos, left, cut_side, interval) in section_forces {
            let saved_column_face = column_geometry.is_some_and(|geometry| {
                geometry
                    .ends
                    .iter()
                    .flatten()
                    .filter_map(|face| face.as_ref().ok())
                    .any(|face| face.position_mm / face.length_mm == pos)
            });
            let saved_girder_side = verified_geometry.and_then(|geometry| {
                geometry
                    .end_positions
                    .into_iter()
                    .enumerate()
                    .find_map(|(side, xi)| {
                        (!geometry.uses_material_end[side]
                            && crate::design_position::same_qd1_station(xi, pos)
                            && !recorded_mf
                                .at
                                .iter()
                                .any(|(x, _)| crate::design_position::same_qd1_station(xi, *x)))
                        .then_some((side, geometry.axis_length_mm))
                    })
            });
            if let Some((side, length_mm)) = saved_girder_side {
                let saved = saved_girder_cut(
                    options.rc_beam_qd1_face_forces,
                    *elem_id,
                    side,
                    pos,
                    length_mm,
                );
                let gravity = saved_girder_cut(
                    options.rc_beam_qd1_gravity_faces,
                    *elem_id,
                    side,
                    pos,
                    length_mm,
                );
                let gravity_jump =
                    gravity.is_some_and(|g| g.opposite.as_ref().is_some_and(|f| f != &g.forces));
                if let Some(other) = saved.and_then(|f| {
                    f.opposite
                        .as_ref()
                        .filter(|&other| gravity_jump || other != &f.forces)
                        .or_else(|| gravity_jump.then_some(&f.forces))
                }) {
                    let inward_right = side == 0;
                    if ctx.seismic_qd.is_some() {
                        let mut sides = gravity.map_or([None; 2], |g| {
                            [
                                g.forces
                                    .as_ref()
                                    .ok()
                                    .copied()
                                    .map(crate::available_components),
                                g.opposite
                                    .as_ref()
                                    .unwrap_or(&g.forces)
                                    .as_ref()
                                    .ok()
                                    .copied()
                                    .map(crate::available_components),
                            ]
                        });
                        if inward_right {
                            sides.swap(0, 1);
                        }
                        column_face_gravity.push((pos, sides, inward_right));
                    }
                    let labels = [crate::CutSide::I, crate::CutSide::J];
                    paired_positions.push(pos);
                    selected_sections.push(SectionResponse::new(
                        pos,
                        left,
                        Some(labels[1 - side]),
                        interval,
                        inward_right,
                    ));
                    match other {
                        Ok(forces) => selected_sections.push(SectionResponse::new(
                            pos,
                            crate::available_components(*forces),
                            Some(labels[side]),
                            interval,
                            !inward_right,
                        )),
                        Err(reason) => {
                            unconfirmed_beam_cut = true;
                            member_checks.push((
                                *elem_id,
                                pos,
                                CheckOutcome::Skipped {
                                    reason: format!("{}。{reason}", labels[side].label()),
                                },
                            ));
                        }
                    }
                    continue;
                }
            }
            let i_boundary = pos == 0.0;
            let j_boundary = pos == 1.0;
            let inside_brace = interval
                .filter(|span| pos > 0.0 && pos < 1.0 && span.bounds_mm[1] == pos * length_mm)
                .and_then(|span| {
                    let index = intervals
                        .partition_point(|interval| interval.bounds_mm[1] <= span.bounds_mm[1]);
                    intervals.get(index)
                });
            let can_select = (normal_frame
                || kind == MemberKind::Brace && prepared.attachments.contains_key(elem_id))
                && !j_boundary
                && cut_side.is_none()
                && !saved_column_face
                && saved_girder_side.is_none();
            let gravity_left = ctx.seismic_qd.as_ref().and_then(|qd| {
                let mut rows = qd.long_at.iter().filter(|(xi, _)| *xi == pos);
                let (_, value) = rows.next()?;
                rows.next().is_none().then_some(*value)
            });
            let gravity_right = if can_select {
                gravity_left.and_then(|forces| {
                    gravity_loads
                        .as_ref()
                        .ok()?
                        .point_load_right_forces(elem, pos, forces)
                        .transpose()
                })
            } else {
                None
            };
            let right = if can_select {
                match point_loads {
                    Ok(loads) => loads.point_load_right_forces(elem, pos, left),
                    Err(_)
                        if is_rc_column
                            && gravity_right.is_some()
                            && ctx
                                .seismic_qd
                                .as_ref()
                                .is_some_and(|qd| qd.method != QdMethod::Qd1) =>
                    {
                        Err("集中荷重の右側のQD2に必要な地震組合せの断面力を確認できません")
                    }
                    Err(_) => Ok(None),
                }
            } else {
                Ok(None)
            };
            match right {
                Ok(None) if gravity_right.is_none() => {
                    selected_sections.push(SectionResponse::new(
                        pos,
                        left,
                        cut_side,
                        interval,
                        cut_side == Some(crate::CutSide::J),
                    ));
                    if let Some(next) = inside_brace {
                        selected_sections.push(SectionResponse::new(
                            pos,
                            left,
                            None,
                            Some(next),
                            true,
                        ));
                    }
                }
                result => {
                    if !i_boundary {
                        if !paired_positions.contains(&pos) {
                            paired_positions.push(pos);
                        }
                        selected_sections.push(SectionResponse::new(
                            pos,
                            left,
                            Some(crate::CutSide::I),
                            interval,
                            false,
                        ));
                    }
                    match result {
                        Ok(right) => selected_sections.push(SectionResponse::new(
                            pos,
                            right.unwrap_or(left),
                            Some(crate::CutSide::J),
                            inside_brace.or(interval),
                            true,
                        )),
                        Err(reason) => {
                            unconfirmed_beam_cut = true;
                            member_checks.push((
                                *elem_id,
                                pos,
                                CheckOutcome::Skipped {
                                    reason: reason.into(),
                                },
                            ));
                        }
                    }
                }
            }
        }
        let beam_tension_stations = (is_rc_beam
            && kind == MemberKind::Girder
            && term == LoadTerm::Long)
            .then(|| -> Result<_, &str> {
                if let Some(reason) = options.rc_long_term_source_error.or_else(|| {
                    options
                        .steel_beam_span_source_error
                        .and_then(|source| match source {
                            Ok(reasons) => reasons.get(elem_id).copied(),
                            Err(reason) => Some(reason),
                        })
                }) {
                    return Err(reason);
                }
                if unconfirmed_beam_face {
                    return Err("材端フェース位置を確認できず、最大曲げ位置は未確定です");
                }
                if unconfirmed_beam_cut {
                    return Err("集中荷重点の必要な切断側を確認できず、最大曲げ位置は未確定です");
                }
                if point_loads.is_err()
                    && (response_terms.is_some()
                        || rc_beam_provisions::may_need_point_cut(
                            model, *elem_id, length_mm, &positions,
                        ))
                {
                    return Err("同じ解析の荷重項を照合できず、指定断面の切断側は未確認です");
                }
                let stations: Vec<_> = selected_sections
                    .iter()
                    .map(|section| section.forces.clone())
                    .collect();
                rc_beam_provisions::minimum_tension_stations(&positions, &stations)
            });
        if structure == StructureKind::S {
            let mut scale = [0_f64; 2];
            for section in &selected_sections {
                for (i, value) in section.forces.components().into_iter().enumerate() {
                    scale[i / 3] = scale[i / 3].max(value.unwrap_or(0.).abs());
                }
            }
            for section in &mut selected_sections {
                remove_steel_roundoff(&mut section.forces, scale);
            }
        }
        let mut qd1_used = false;
        let member_qd = ctx.seismic_qd.take();
        for section in selected_sections {
            let pos = section.forces.pos;
            let Some((sec, mat)) = check_positions
                .section_at(*elem_id, pos)
                .and_then(|sec| Some((sec, model.materials.get(sec.material?.index())?)))
            else {
                member_checks.push((
                    *elem_id,
                    pos,
                    CheckOutcome::Skipped {
                        reason: "検定位置の断面または材料を確認できません".into(),
                    },
                ));
                continue;
            };
            if ctx.has_member_end_sections {
                ctx.rc_attached = crate::rc::AttachedSection::resolve(model, elem, sec);
                if let Err(reason) = sec.ensure_properties_resolved() {
                    member_checks.push((*elem_id, pos, CheckOutcome::Skipped { reason }));
                    continue;
                }
                ctx.rebar_material = sec
                    .rebar_material
                    .and_then(|id| model.materials.get(id.index()))
                    .cloned();
                ctx.shear_rebar_material = sec
                    .shear_rebar_material
                    .and_then(|id| model.materials.get(id.index()))
                    .cloned();
            }
            let wrong_main_rebar =
                crate::material_strength::main_rebar_category_issue(ctx.rebar_material.as_ref())
                    .is_some();
            let wrong_shear_rebar = crate::material_strength::shear_rebar_category_issue(
                sec,
                ctx.shear_rebar_material.as_ref(),
            )
            .is_some();
            let cut_side = section.cut_side;
            let uses_right = section.uses_right;
            let interval = section.interval;

            let at_rc_column_face = column_geometry.is_some_and(|geometry| {
                geometry
                    .ends
                    .iter()
                    .flatten()
                    .filter_map(|end| end.as_ref().ok())
                    .any(|face| face.position_mm / face.length_mm == pos)
            });
            let ordinary_qd2_cut_issue = if is_rc_column
                && short_safety_qd_requested
                && options.qd_method != QdMethod::Qd1
                && !at_rc_column_face
            {
                let ql = [1, 2].map(|index| {
                    member_qd
                        .as_ref()
                        .and_then(|qd| crate::rc::gravity_component(qd, pos, index))
                });
                let gravity_proven_zero =
                    confirmed_without_gravity && ql.iter().flatten().all(|&q| q == 0.0);
                let source_issue = if seismic_safety_state && ql.iter().any(Option::is_some) {
                    steel_column_loads
                        .as_ref()
                        .err()
                        .map(|_| "地震組合せの解析に用いた荷重項が未確認です")
                        .or_else(|| {
                            if gravity_proven_zero {
                                None
                            } else {
                                amplified_terms
                                    .as_ref()
                                    .err()
                                    .copied()
                                    .or(gravity_loads.as_ref().err().copied())
                            }
                        })
                } else {
                    None
                };
                steel_column_loads
                    .as_ref()
                    .ok()
                    .and_then(|loads| loads.confirm_recorded_section_cut(elem, pos).err())
                    .or_else(|| {
                        gravity_loads
                            .as_ref()
                            .ok()?
                            .confirm_recorded_section_cut(elem, pos)
                            .err()
                            .map(|_| "集中部材荷重と評価位置の位置関係から、重力参照の切断側を確定できません")
                    })
                    .or(source_issue)
            } else {
                None
            };
            let face_gravity = section.face_gravity(&column_face_gravity);
            ctx.seismic_qd = section.design_shear_input(
                member_qd.as_ref(),
                face_gravity,
                elem,
                ctx.length,
                gravity_loads.as_ref().ok(),
                n_factor,
            );
            let qd2_alternative = qd2_alternative.filter(|_| {
                let is_confirmed_section = at_rc_column_face
                    || positions.contains(&pos)
                        && (pos == 0.5
                            || pos == 0.0 && elem.rigid_zone.face_i == Some(0.0)
                            || pos == 1.0 && elem.rigid_zone.face_j == Some(0.0))
                        && force_rows.get(elem_id) == Some(&1)
                        && mf.at.iter().filter(|(xi, _)| *xi == pos).count() == 1
                        && !duplicate_long_ids.contains(elem_id);
                is_confirmed_section
                    && ctx.seismic_qd.as_ref().is_some_and(|qd| {
                        qd.long_at.iter().filter(|(xi, _)| *xi == pos).count() == 1
                    })
                    && (options.rc_column_gravity_error.is_none()
                        || at_rc_column_face && face_gravity.flatten().is_some())
            });
            if qd2_alternative.is_some() {
                ctx.seismic_qd.as_mut().expect("確認済みの重力参照").method = QdMethod::Qd2;
            }
            if let Some(interval) = interval {
                ctx.lb = Some(
                    (interval.bracing_mm[1] - interval.bracing_mm[0])
                        * if interval.cantilever { 2. } else { 1. },
                );
                ctx.steel_beam_moment_diagram = interval.diagram;
            }
            let mfa = section.forces;
            if is_rc_beam
                && model.stress_cfg.full_span_girder_loads
                && model.is_girder(elem.id)
                && !wind
            {
                let ends = rc_stations
                    .map(|[i, _, j]| [i, j])
                    .or_else(|| verified_geometry.map(|g| g.end_positions))
                    .unwrap_or_else(|| {
                        crate::design_position::prepared_end_positions(elem, length_mm)
                    });
                ctx.rc_beam_end_mz_nmm = ends
                    .iter()
                    .position(|&x| crate::design_position::same_qd1_station(x, pos))
                    .map(|side| {
                        let gravity = long_mf_by_id
                            .as_ref()
                            .and_then(|m| m.get(elem_id).copied())
                            .filter(|_| !duplicate_long_ids.contains(elem_id));
                        let saved = saved_girder_cut(
                            options.rc_beam_qd1_gravity_faces,
                            *elem_id,
                            side,
                            pos,
                            length_mm,
                        );
                        full_span_end_moment(
                            side,
                            &mfa,
                            recorded_mf,
                            gravity,
                            saved,
                            rc_beam_seismic_bending,
                        )
                    });
            }
            if let Some(spans) = &tube_spans {
                let shear_length = spans
                    .as_ref()
                    .map_err(|&reason| reason)
                    .and_then(|spans| spans.length_at(&mfa, uses_right));
                circular_tube_checks.extend(
                    circular_tube::local_buckling_checks(
                        sec,
                        mat,
                        &mfa,
                        term,
                        short_wind_or_seismic,
                        shear_length,
                    )
                    .into_iter()
                    .map(|mut outcome| {
                        if let Some(cut) = cut_side {
                            let side = cut.label();
                            match &mut outcome {
                                CheckOutcome::Checked(result) => {
                                    result.set_cut_side(cut);
                                    if !result.detail.is_empty() {
                                        result.detail.push('。');
                                    }
                                    result.detail.push_str(side);
                                }
                                CheckOutcome::Skipped { reason } => {
                                    reason.insert_str(0, &format!("{side}。"));
                                }
                            }
                        }
                        (*elem_id, pos, outcome)
                    }),
                );
            }
            let missing_gravity = !rc_damage_control
                && (options.long_member_forces.is_some()
                    || options.rc_column_gravity_error.is_some())
                && ctx.seismic_qd.is_none()
                && term == LoadTerm::Short
                && matches!(sec.shape, Some(SectionShape::RcBeamRect { .. }))
                && structure == StructureKind::Rc;
            let eccentric_brace_compression = structure != StructureKind::S
                && kind == MemberKind::Brace
                && mfa.n.is_some_and(|n| n < 0.0)
                && elem.end_offsets_mm != [[0.0; 3]; 2]
                && !ctx
                    .steel_attr
                    .as_ref()
                    .is_some_and(|a| a.lk_y_direct.is_some() && a.lk_z_direct.is_some());
            let mut check_incomplete;
            let mut outcome = if eccentric_brace_compression {
                check_incomplete = None;
                CheckOutcome::Skipped { reason: "非0XYZ偏心ブレースの圧縮検定には強軸・弱軸の座屈長さの直接指定が必要です。実材軸長・剛体接続長からは自動算定しません".into() }
            } else if structure == StructureKind::Rc {
                let column_without_gravity = !rc_damage_control
                    && kind == MemberKind::Column
                    && options.long_member_forces.is_some()
                    && ctx.seismic_qd.is_none();
                let missing_column_reference =
                    (wrong_main_rebar || wrong_shear_rebar) && column_without_gravity;
                let missing_shear_reference = if let Err(reason) = factor {
                    Some(reason)
                } else if missing_gravity || missing_column_reference {
                    Some("設計用せん断力に必要な重力参照内力が不足しています")
                } else {
                    None
                };
                let boundary_shear_issue = (term == LoadTerm::Short && column_without_gravity)
                    .then_some("設計用せん断力に必要な重力参照内力が不足しています");
                let qd1_hold = column_qd1.as_ref().and_then(|input| {
                    if qd2_alternative.is_some() {
                        None
                    } else {
                        input.hold().or_else(|| {
                            (ctx.column_sum_my.is_none() && !wrong_main_rebar).then_some(
                                "両実材端の降伏曲げの算定条件を確認できないため、QD1は未算定です",
                            )
                        })
                    }
                });
                let check = |demand: &MemberForcesAt| {
                    crate::RcDesign.check_with_gravity_mode(
                        demand,
                        sec,
                        mat,
                        &ctx,
                        missing_shear_reference,
                        crate::rc::ColumnGravityMode::Ordinary {
                            boundary_shear_issue,
                            qd1_hold,
                            qd2_alternative_holds: if qd2_alternative.is_some() {
                                alternative_mechanism.as_ref().map_or([None; 2], |m| {
                                    [&m.qy, &m.qz]
                                        .map(|demand| demand.as_ref().err().map(String::as_str))
                                })
                            } else {
                                [None; 2]
                            },
                            long_shear_ends: long_shear_ends.as_ref(),
                            require_same_position_gravity: face_gravity.is_some()
                                || uses_right && member_qd.is_some()
                                || column_qd1.is_some()
                                || column_qd2_requested,
                            shear_response_error: if long_rc_column {
                                options.rc_long_term_source_error
                            } else if (column_geometry.is_some()
                                || column_qd1.is_some()
                                || column_qd2_requested)
                                && term == LoadTerm::Short
                                && !rc_damage_control
                                && !(face_qd2 && face_gravity.flatten().is_some())
                            {
                                options.rc_column_gravity_error.or(ordinary_qd2_cut_issue)
                            } else {
                                ordinary_qd2_cut_issue
                            },
                            separate_provisions: column_geometry.is_some(),
                            support_span: column_support_span,
                        },
                    )
                };
                let (mut outcome, mut incomplete, warnings) = check(&mfa);
                diagnostics.extend(
                    warnings
                        .into_iter()
                        .map(|d| d.member(*elem_id).at(format!("ξ={pos}"))),
                );
                if is_rc_column {
                    let long = long_mf_by_id
                        .as_ref()
                        .and_then(|m| m.get(elem_id).copied())
                        .filter(|_| !duplicate_long_ids.contains(elem_id));
                    let gravity = face_gravity.unwrap_or_else(|| column_minimum::saved(long, pos));
                    let reference = options.rc_column_checks.uniaxial_sum.then(|| {
                        let x = if pos == 0.5 { pos } else { pos.round() };
                        column_reference::Reference {
                            shape: sec.shape.as_ref().unwrap(),
                            mat,
                            ctx: &ctx,
                            gravity,
                            node: column_minimum::saved(
                                if term == LoadTerm::Long {
                                    Some(mf)
                                } else {
                                    long
                                },
                                x,
                            ),
                        }
                    });
                    if let Some(r) = &reference {
                        r.append(&mfa, &mut outcome);
                    }
                    let extra = match minimum.get(elem_id) {
                        Some(Ok(Some(target))) => target.additional(
                            &mfa,
                            gravity,
                            length_mm,
                            options.rc_column_checks.proportional,
                        ),
                        Some(Err(reason)) => Err(reason.to_string()),
                        _ => Ok(None),
                    };
                    match extra {
                        Ok(Some((demand, label))) => {
                            let (mut additional, issue, _) = check(&demand);
                            if let Some(r) = &reference {
                                r.append(&demand, &mut additional);
                            }
                            if let Some(reason) = issue {
                                incomplete = combine_incomplete_reasons(
                                    incomplete,
                                    Some(&format!("{label}。{reason}")),
                                );
                            }
                            match additional {
                                CheckOutcome::Checked(mut result) => {
                                    for c in &mut result.components {
                                        c.detail = format!("{label}。{}", c.detail);
                                    }
                                    match &mut outcome {
                                        CheckOutcome::Checked(base) => {
                                            base.components.extend(result.components)
                                        }
                                        CheckOutcome::Skipped { reason } => {
                                            incomplete = combine_incomplete_reasons(
                                                incomplete,
                                                Some(reason),
                                            );
                                            outcome = CheckOutcome::Checked(result);
                                        }
                                    }
                                }
                                CheckOutcome::Skipped { reason } => {
                                    incomplete = combine_incomplete_reasons(
                                        incomplete,
                                        Some(&format!("{label}。{reason}")),
                                    )
                                }
                            }
                        }
                        Err(reason) => {
                            incomplete = combine_incomplete_reasons(incomplete, Some(&reason))
                        }
                        Ok(None) => {}
                    }
                }
                if let Some(reason) = qd2_alternative {
                    let label = format!("式(15.9)によるQD2へ切替。{reason}");
                    let shear = match &mut outcome {
                        CheckOutcome::Checked(result) => result
                            .components
                            .iter_mut()
                            .find(|component| component.kind == crate::CheckKind::Shear),
                        _ => None,
                    };
                    if let Some(shear) = shear {
                        shear.detail.push_str(&format!("。{label}"));
                        if incomplete.is_some() && column_geometry.is_none() && shear.ratio <= 1.0 {
                            incomplete = combine_incomplete_reasons(incomplete, Some(&label));
                        }
                    } else {
                        incomplete = combine_incomplete_reasons(incomplete, Some(reason));
                    }
                } else if let (
                    Some(rc_column_qd1::Input::Ready { height_mm, .. }),
                    CheckOutcome::Checked(result),
                ) = (&column_qd1, &mut outcome)
                {
                    if let Some(shear) = result
                        .components
                        .iter_mut()
                        .find(|c| c.kind == crate::CheckKind::Shear)
                    {
                        if has_wall {
                            shear.detail.push_str(&format!(
                                "。梁面間 {height_mm:.3} mm（各構面の開口内法で制限）"
                            ));
                        } else {
                            shear
                                .detail
                                .push_str(&format!("。QD1用の内法高さ {height_mm:.3} mm"));
                        }
                    }
                }
                if let CheckOutcome::Checked(result) = &outcome {
                    qd1_used |= result.uses_qd1();
                }
                check_incomplete = incomplete;
                outcome
            } else {
                let (outcome, incomplete) =
                    crate::SteelDesign.check_with_incomplete(&mfa, sec, mat, &ctx);
                check_incomplete = incomplete;
                outcome
            };
            if let (Some(reference), CheckOutcome::Checked(result)) = (&reference, &mut outcome) {
                let unconfirmed = crate::steel::lateral_bracing::UNCONFIRMED_DETAIL;
                if result.detail.starts_with(unconfirmed) {
                    result
                        .detail
                        .replace_range(..unconfirmed.len(), &reference.detail());
                } else {
                    result.detail.push_str(&format!(", {}", reference.detail()));
                }
            }
            if frame_buckling {
                if let (Some((strong, weak)), CheckOutcome::Checked(result)) = (
                    lk_y.zip(lk_z)
                        .filter(|(y, z)| [*y, *z].into_iter().all(|v| v.is_finite() && v > 0.0)),
                    &mut outcome,
                ) {
                    if !result.detail.is_empty() {
                        result.detail.push_str(", ");
                    }
                    result
                        .detail
                        .push_str(&format!("採用座屈長さ [mm]　強軸 {strong} ／ 弱軸 {weak}"));
                }
            }
            if wrong_shear_rebar && matches!(structure, StructureKind::Rc) {
                check_incomplete =
                    check_incomplete.map(|reason| format!("部材 ID {}: {reason}", elem.id.0));
            }
            let mut incomplete =
                combine_incomplete_reasons(check_incomplete, rc_torsion_reason(&mfa));
            if incomplete.is_some() || matches!(outcome, CheckOutcome::Skipped { .. }) {
                if let Some((_, _, reason)) = column_face_issues
                    .iter()
                    .find(|(xi, label, _)| *xi == pos && *label == cut_side)
                {
                    incomplete = combine_incomplete_reasons(incomplete, Some(reason));
                }
            }
            if model.girder_run_checks.contains_key(elem_id) {
                if let (Some(shape), CheckOutcome::Checked(result)) = (&sec.shape, &mut outcome) {
                    let label = format!(", 照査断面 {}", shape.dimension_label());
                    result.detail.push_str(&label);
                    for component in &mut result.components {
                        component.detail.push_str(&label);
                    }
                }
            }
            if let Some(interval) = interval {
                let [lo, hi] = interval.bracing_mm;
                let label = if interval.cantilever {
                    format!("片持ち梁の根元で横移動・ねじれ拘束を仮定、全長 {hi:.3} mm の2倍・区間内最大の係数を準用")
                } else {
                    format!("補剛区間 [{lo:.3}, {hi:.3}] mm")
                };
                match &mut outcome {
                    CheckOutcome::Checked(result) => {
                        let suffix = format!(", {label}");
                        result.detail.push_str(&suffix);
                        if model.girder_run(*elem_id).is_some() {
                            for component in &mut result.components {
                                component.detail.push_str(&suffix);
                            }
                        }
                    }
                    CheckOutcome::Skipped { reason } => {
                        reason.insert_str(0, &format!("{label}。"));
                    }
                }
                if let Some(reason) = &mut incomplete {
                    reason.insert_str(0, &format!("{label}。"));
                }
            }
            if let Some(cut) = cut_side {
                let side = cut.label();
                match &mut outcome {
                    CheckOutcome::Checked(result) => {
                        result.set_cut_side(cut);
                        result.detail.push_str(&format!(", {side}"));
                    }
                    CheckOutcome::Skipped { reason } => reason.insert_str(0, &format!("{side}。")),
                }
                if let Some(reason) = &mut incomplete {
                    reason.insert_str(0, &format!("{side}。"));
                }
            }
            if let (StructureKind::Rc, Some(reason), CheckOutcome::Checked(result)) =
                (structure, &mut incomplete, &outcome)
            {
                let mut reference = result.clone();
                reference.components.retain(|c| {
                    matches!(
                        c.kind,
                        crate::CheckKind::Bending
                            | crate::CheckKind::AxialBending
                            | crate::CheckKind::Shear
                            | crate::CheckKind::FlexuralBond
                            | crate::CheckKind::Bond
                    ) && c.ratio.is_finite()
                });
                if !reference.components.is_empty() {
                    reason.push_str("。個別の参考検定比（総合判定には使用しません）");
                    for c in &reference.components {
                        reason.push_str(&format!(" {} {:.4}", c.kind.label(), c.ratio));
                    }
                    rc_section_references.push((*elem_id, pos, reference));
                }
            }
            push_strength_outcome(
                &mut member_checks,
                *elem_id,
                pos,
                outcome,
                incomplete.as_deref(),
            );
        }
        if qd1_used {
            let mut previous = None;
            for side in 0..2 {
                let Some(end) =
                    model.member_section_at(elem, sepika_core::model::MemberPosition::end(side))
                else {
                    continue;
                };
                if previous == Some(end.id) {
                    continue;
                }
                previous = Some(end.id);
                let main = end
                    .rebar_material
                    .and_then(|id| model.materials.get(id.index()));
                diagnostics.extend(
                    crate::material_strength::approved_rebar_warning(main, &end.name, None)
                        .map(|warning| warning.member(*elem_id)),
                );
            }
        }
        ctx.seismic_qd = member_qd;
        if ctx.has_member_end_sections {
            ctx.rebar_material = rebar_material.cloned();
            ctx.shear_rebar_material = shear_rebar_material.cloned();
        }

        retain_governing_section_checks(&mut member_checks, first_row, &paired_positions);
        if is_rc_column {
            // 接続大梁の実材端面は専用の断面力から検定するため、通常の記録位置には含まれない。
            let face_positions = column_geometry
                .into_iter()
                .flat_map(|geometry| geometry.ends.iter())
                .flatten()
                .filter_map(|end| end.as_ref().ok())
                .map(|face| face.position_mm / face.length_mm);
            let stations = if ctx.has_member_end_sections {
                positions
                    .iter()
                    .copied()
                    .chain(face_positions)
                    .collect::<Vec<_>>()
            } else {
                vec![0.5]
            };
            for pos in stations {
                let Some((shape, material)) =
                    check_positions.section_at(*elem_id, pos).and_then(|sec| {
                        Some((
                            sec.shape.as_ref()?,
                            model.materials.get(sec.material?.index())?,
                        ))
                    })
                else {
                    continue;
                };
                let mut issue =
                    crate::rc::column_slenderness_issue(shape, material, column_support_span);
                issue = combine_incomplete_reasons(
                    issue,
                    crate::rc::column_bond_scope(shape, material).err(),
                );
                if let (
                    Some(SectionShape::RcColumnRect { rebar: a, .. }),
                    SectionShape::RcColumnRect { rebar: b, .. },
                ) = (&sec.shape, shape)
                {
                    if a.x != b.x || a.y != b.y || a.main_dia != b.main_dia {
                        issue=combine_incomplete_reasons(issue,Some("柱の配筋が途中で変わるため、打切り位置の付着と必要延長は別途照査してください"));
                    }
                }
                if let Some(reason) = issue {
                    member_checks.push((*elem_id, pos, CheckOutcome::Skipped { reason }));
                }
                if column_geometry.is_some() {
                    if let Some(provisions) =
                        crate::rc::column_member_provisions(shape, material, &ctx)
                    {
                        diagnostics.extend(
                            provisions
                                .warnings
                                .iter()
                                .cloned()
                                .map(|d| d.member(*elem_id).at(format!("ξ={pos}"))),
                        );
                        rc_column_faces::add_provisions(
                            &mut member_checks,
                            member_first_row,
                            *elem_id,
                            pos,
                            provisions,
                        );
                    }
                }
            }
        }
        if is_rc_beam && kind == MemberKind::Girder {
            if let Some(shape) = &sec.shape {
                if ctx.has_member_end_sections {
                    for &pos in &positions {
                        if let Some(shape) = check_positions
                            .section_at(*elem_id, pos)
                            .and_then(|sec| sec.shape.as_ref())
                        {
                            rc_beam_provisions::include_member_provisions(
                                &mut diagnostics,
                                &mut member_checks,
                                member_first_row,
                                *elem_id,
                                shape,
                                pos,
                            );
                        }
                    }
                } else {
                    rc_beam_provisions::include_member_provisions(
                        &mut diagnostics,
                        &mut member_checks,
                        member_first_row,
                        *elem_id,
                        shape,
                        center_xi,
                    );
                }
                if let Some(stations) = beam_tension_stations {
                    rc_beam_provisions::include_minimum_tension(
                        &mut member_checks,
                        member_first_row,
                        *elem_id,
                        &check_positions,
                        model,
                        &ctx,
                        stations,
                    );
                }
            }
        }
        if let Some(span) = &ctx.rc_beam_bond {
            let outside_detail = span.outside_detail();
            for (_, _, outcome) in &mut member_checks[member_first_row..] {
                if let CheckOutcome::Skipped { reason } = outcome {
                    reason.push_str(&outside_detail);
                }
            }
        }

        if let Some(span) = beam_span {
            let issue = match span {
                Err(reason) => Some(reason),
                Ok(spans) => spans.iter().find_map(|interval| {
                    let [lo, hi] = interval.bounds_mm;
                    if interval.diagram != crate::steel::SteelBeamMomentDiagram::Unverified
                        || !positions.iter().any(|&pos| (lo..=hi).contains(&(pos * length_mm)))
                    {
                        return None;
                    }
                    Some(interval.issue.unwrap_or(
                        "符号付き強軸曲げの単調性または区間内部の絶対値最大を確認できない補剛区間があります",
                    ).into())
                }),
            };
            if let Some(reason) = issue {
                member_checks.push((
                    *elem_id,
                    0.5,
                    CheckOutcome::Skipped {
                        reason: format!("補剛区間の強軸曲げ・横座屈は未算定です。{reason}"),
                    },
                ));
            }
        }
        if let Some(counts) = regular_column_matches {
            for (pos, count) in positions.iter().copied().zip(counts) {
                let reason = match count {
                    0 if duplicate_generic_forces => duplicate_column_reason,
                    0 if !force_rows.contains_key(elem_id) => {
                        "RC柱の対象部材の解析内力がありません"
                    }
                    0 => "RC柱の検定位置の解析断面力がありません",
                    1 => continue,
                    _ => "RC柱の検定位置の解析断面力が重複し、一意の応答を確認できません",
                };
                member_checks.push((
                    *elem_id,
                    pos,
                    CheckOutcome::Skipped {
                        reason: reason.into(),
                    },
                ));
            }
            member_checks[member_first_row..].sort_by(|(_, a, _), (_, b, _)| a.total_cmp(b));
        }
        let rc_girder = structure == StructureKind::Rc
            && matches!(sec.shape, Some(SectionShape::RcBeamRect { .. }));
        if term != LoadTerm::Long
            || kind != MemberKind::Girder
            || !(structure == StructureKind::S || rc_girder)
        {
            continue;
        }
        if structure == StructureKind::S {
            let deflection = if steel_column_loads.as_ref().is_ok_and(|loads| {
                loads
                    .moment_jumps(*elem_id)
                    .iter()
                    .any(|p| p.delta_nmm[2] != 0.)
            }) {
                Err("集中曲げを含む大梁のたわみは対象外です".into())
            } else {
                girder_deflection::maximum(model, elem, sec, mat, mf, selected_terms)
            };
            let detail = match deflection {
                Ok(value) => value.steel_detail(),
                Err(reason) => format!("たわみ参考 未算定（{reason}）"),
            };
            let nearest = member_checks[first_row..]
                .iter_mut()
                .filter(|(_, pos, _)| mf.at.iter().any(|(xi, _)| xi == pos))
                .min_by(|(_, a, _), (_, b, _)| (a - 0.5).abs().total_cmp(&(b - 0.5).abs()))
                .map(|(_, _, outcome)| outcome);
            match nearest {
                Some(CheckOutcome::Checked(result)) => {
                    result.detail.push_str(&format!(", {detail}"))
                }
                Some(CheckOutcome::Skipped { reason }) => reason.push_str(&format!("。{detail}")),
                None => {}
            }
            steel_deflection_references.push((*elem_id, detail));
        } else {
            use girder_deflection::rc::{RcDeflection, RcDeflectionError};
            let Some(deflection) = &rc_deflection else {
                continue;
            };
            let Some(shape) = &sec.shape else {
                continue;
            };
            let center_rows = &mut member_checks[first_row..];
            let component = match deflection.check(model, frame_adjacency, elem, shape, mf) {
                Ok(RcDeflection::NotRequired(detail)) => {
                    if let Some((_, _, outcome)) = center_rows
                        .iter_mut()
                        .min_by(|(_, a, _), (_, b, _)| (a - 0.5).abs().total_cmp(&(b - 0.5).abs()))
                    {
                        match outcome {
                            CheckOutcome::Checked(result) => {
                                result.detail.push_str(&format!(", {detail}"))
                            }
                            CheckOutcome::Skipped { reason } => {
                                reason.push_str(&format!("。{detail}"))
                            }
                        }
                    }
                    continue;
                }
                Ok(RcDeflection::Calculated(value, reference)) => {
                    value.rc_component(reference).ok_or_else(|| {
                        RcDeflectionError::Calculation("検定比を有限な数値で算定できません".into())
                    })
                }
                Err(error) => Err(error),
            };
            let unchecked_center = center_rows.iter().position(|(_, pos, outcome)| {
                *pos == center_xi && matches!(outcome, CheckOutcome::Skipped { .. })
            });
            let center = if let Some(index) = unchecked_center.filter(|_| component.is_err()) {
                Some(&mut center_rows[index])
            } else {
                center_rows.iter_mut().find(|(_, pos, _)| *pos == center_xi)
            }
            .map(|(_, _, outcome)| outcome);
            match (component, center) {
                (Ok(component), _) if wrong_shear_rebar && component.ratio <= 1.0 => {}
                (Ok(component), Some(CheckOutcome::Checked(result))) => {
                    result.components.push(component)
                }
                (Ok(component), _) => standalone_deflection_checks.push((
                    *elem_id,
                    0.5,
                    CheckOutcome::Checked(CheckResult {
                        basis: "RC大梁の長期たわみ".into(),
                        detail: String::new(),
                        components: vec![component],
                    }),
                )),
                (
                    Err(error),
                    Some(CheckOutcome::Skipped {
                        reason: strength_reason,
                    }),
                ) => {
                    strength_reason.push_str(&format!("。{}", error.detail()));
                }
                (Err(error), _) => standalone_deflection_checks.push((
                    *elem_id,
                    0.5,
                    CheckOutcome::Skipped {
                        reason: error.detail(),
                    },
                )),
            }
        }
    }

    member_checks.extend(standalone_deflection_checks);
    member_checks.extend(circular_tube_checks);
    for (elem, _, outcome) in &mut member_checks {
        if elem_by_id.get(elem).is_some_and(|elem| {
            sepika_core::structure_kind::member_structure_kind(model, elem) == StructureKind::S
        }) {
            add_steel_section_scope(outcome);
        }
    }

    if route_targets.is_some() {
        return Ok(MemberDesignCheckReport {
            diagnostics,
            member_checks,
            rc_section_references,
            ..Default::default()
        });
    }
    let mf_slices: Vec<(ElemId, crate::joint_wiring::ForcesAt)> = member_forces
        .iter()
        .filter(|(id, _)| {
            !seen_duplicate_columns.contains(id) && !unavailable_beam_ids.contains(id)
        })
        .map(|(id, mf)| (*id, mf.at.as_slice()))
        .collect();
    let joint_checks = crate::joint_wiring::collect_joint_checks_impl(
        model,
        &mf_slices,
        panel_moments,
        crate::joint_wiring::PanelFaceInputs {
            columns: Some(options.steel_panel_column_face_forces),
            reactions: options.support_reactions,
            girders: Some(options.steel_panel_girder_face_forces),
            terms: response_terms,
        },
        term,
        &mut diagnostics,
    );

    let wall_checks = crate::joint_wiring::collect_wall_design_checks_for_case(
        model,
        &mf_slices,
        crate::joint_wiring::WallDesignInputs {
            term,
            index: options.wall_index,
            case: options.wall_case,
            load_terms: selected_terms,
            safety: None,
        },
    );
    let rc_column_ductility_advisories = if term == LoadTerm::Short {
        rc_column_ductility::collect(
            model,
            member_forces,
            options.rc_column_ductility_applicability,
            rc_column_geometry,
            &rc_column_responses,
        )
    } else {
        Vec::new()
    };
    Ok(MemberDesignCheckReport {
        route_two_stories: Vec::new(),
        column_beam_ratios: Vec::new(),
        diagnostics,
        member_checks,
        rc_section_references,
        rc_column_ductility_advisories,
        lateral_bracing_references,
        steel_deflection_references,
        joint_checks,
        wall_checks,
    })
}

impl<'a> MemberDesignCheckOptions<'a> {
    /// 全構成ケースの保存応答と係数を照合した検定に用いる。検定には照合時と同じモデルを渡す。
    pub fn verified(load: &'a crate::design_load::MemberDesignLoad<'a>) -> Self {
        Self {
            term: load.term,
            load: MemberLoadSource::Verified(load),
            ..Self::default()
        }
    }
}
