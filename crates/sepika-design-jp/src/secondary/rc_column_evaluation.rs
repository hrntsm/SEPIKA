mod biaxial;
use super::adoption::{MemberReview, ReviewKind};
use super::rc_column_confirmation::{
    confirmation, ColumnInputs, RcColumnConfirmation, RcColumnHinges, RcColumnLocalDirection,
};
use crate::secondary::holding_capacity::MemberRank;
use crate::secondary::holding_members::{holding_rank_members, rc_rank_clear_span};
use crate::secondary::rc_column_cutoff::{rc_column_cutoff_layout, RcColumnCutoffLayout};
use crate::secondary::rc_column_ds::{
    bond_rank, check_column_compression, evaluate_rc_column_direction, ColumnAdoption, ColumnRanks,
    ColumnShearBasis, ColumnShearConditions, PrimaryColumnFace, RcColumnDsInput,
    RcColumnDsShearActions, RcColumnDsShearInterval, RcColumnDsShearSection,
};
use crate::secondary::rc_column_ds_bond::{
    check_rc_column_ds_bond, RcColumnDsBondResult, RcColumnDsBondSection, RcColumnDsBondStatus,
};
use crate::secondary::rc_column_shape::{ColumnRankWalls, ColumnShearSection};
use crate::ultimate::{RcBondAdoption, RcUltimateBondAxis};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::ElemId;
use sepika_core::material_grade::{
    arakawa_shear_rebar_strength_mpa, rc_standard_deformed_rebar_fy,
};
use sepika_core::model::{ElementData, MaterialCategory, MemberPosition, Model};
use sepika_core::rc_rebar_geom::RectEdge;
use sepika_core::section_shape::{CircleColumnHoopKind, SectionShape};
use sepika_element::frame::member_load::FrameForceProfile;
use sepika_solver::nonlinear::pushover::story_response::{
    ConfirmedStepResponse, EvaluationPoint, EvaluationPurpose,
};
use sepika_solver::nonlinear::pushover::{PushoverMemberResponse, RcColumnForceIssue};

use std::collections::HashMap;

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ThroughBarCheck {
    pub member: ElemId,
    pub side: String,
    pub result: Result<ThroughBarResult, String>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ThroughBarResult {
    pub span_mm: f64,
    pub stress: crate::ultimate::RcUltimateBondStress,
    pub ratio: f64,
    pub ok: bool,
}

impl ThroughBarResult {
    pub(super) fn new((span_mm, stress): (f64, crate::ultimate::RcUltimateBondStress)) -> Self {
        let ratio = stress.ratio();
        Self {
            span_mm,
            stress,
            ratio,
            ok: ratio <= 1.,
        }
    }
}

fn column_through_bars<'a>(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
    walls: &ColumnRankWalls<'_>,
    layout: &Result<Option<RcColumnCutoffLayout>, String>,
    mut responses: impl Iterator<Item = Option<&'a PushoverMemberResponse>>,
) -> [ThroughBarCheck; 2] {
    let member = elem.id;
    let height = responses.try_fold(f64::INFINITY, |h, response| {
        let r = response?;
        let span = r
            .rc_column_actions
            .map(|a| a.face_positions_mm[1] - a.face_positions_mm[0])
            .or_else(|| rc_rank_clear_span(model, elem, model.element_section(elem)?).ok())?;
        (span.is_finite() && span > 0.).then_some(h.min(span))
    });
    std::array::from_fn(|axis| {
        let result = (|| {
            if !uniform_rect(model, elem) || !matches!(layout, Ok(None)) {
                return Err("全長同一の外周一段配筋を確認できません".into());
            }
            let span_mm = match walls.independent_column(model, elem, adjacency, axis)? {
                Some(rank) => column_bond_span(height, Some(&rank), layout),
                None => height,
            }
            .ok_or("評価点の柱内法を確認できません")?;
            let check =
                rectangular_detailed_bond(model, elem, layout, axis == 0, Some(span_mm), None)
                    .ok_or("柱付着条件を確認できません")?;
            let layer = check
                .controlling_layer
                .ok_or(check.reason.unwrap_or("付着応力度を確認できません"))?;
            Ok((span_mm, layer.stress))
        })();
        ThroughBarCheck {
            member,
            side: ["柱 局所Y", "柱 局所Z"][axis].into(),
            result: result.map(ThroughBarResult::new),
        }
    })
}

/// 両端降伏を仮定し、Ds・Qu両点で確認できる短い方の内法 [mm] を使う。
pub fn through_bar_checks(
    model: &Model,
    layers: &[sepika_core::model::Layer],
    records: [&ConfirmedStepResponse; 2],
) -> Vec<ThroughBarCheck> {
    let adjacency = NodeAdjacency::primary_frame(model);
    let walls = crate::secondary::rc_column_shape::ColumnRankWalls::new(model);
    let mut checks = Vec::new();
    let mut members = holding_rank_members(model, layers)
        .map(|(member, _)| member)
        .collect::<Vec<_>>();
    let mut ids = members
        .iter()
        .map(|e| e.id)
        .collect::<std::collections::HashSet<_>>();
    for (column, _) in holding_rank_members(model, layers) {
        if crate::MemberKind::try_of_element(column, model) != Ok(crate::MemberKind::Column) {
            continue;
        }
        for &node in &column.nodes {
            for beam in adjacency.elements_at(model, node) {
                if !ids.contains(&beam.id)
                    && super::holding_ds::foundation_beam(model, column, beam)
                {
                    ids.insert(beam.id);
                    members.push(beam);
                }
            }
        }
    }
    for elem in members {
        let Some(section) = model.element_section(elem) else {
            continue;
        };
        let member = elem.id;
        match section.shape.as_ref() {
            Some(SectionShape::RcBeamRect { .. }) => {
                for top in [true, false] {
                    let result =
                        crate::ultimate::beam_bond_input::through_bar_stress(model, member, top)
                            .map_err(String::from);
                    checks.push(ThroughBarCheck {
                        member,
                        side: if top { "梁上端" } else { "梁下端" }.into(),
                        result: result.map(ThroughBarResult::new),
                    });
                }
            }
            Some(SectionShape::RcColumnRect { .. }) => {
                let layout = rc_column_cutoff_layout(model, elem, &adjacency);
                checks.extend(column_through_bars(
                    model,
                    elem,
                    &adjacency,
                    &walls,
                    &layout,
                    records
                        .iter()
                        .map(|r| r.members.iter().find(|r| r.elem == member)),
                ));
            }
            _ => {}
        }
    }
    checks
}

pub(super) fn through_bar_adoption(
    checks: &[ThroughBarCheck],
    member: ElemId,
    prior: RcBondAdoption,
) -> RcBondAdoption {
    if matches!(prior, RcBondAdoption::Failed(_)) {
        return prior;
    }
    let mut passed = 0;
    for check in checks.iter().filter(|c| c.member == member) {
        if let Ok(result) = &check.result {
            if !result.ok {
                let ratio = result.ratio;
                return RcBondAdoption::Failed(format!("{} 付着検定比 {ratio:.4}", check.side));
            }
            passed += 1;
        }
    }
    if passed == 2 {
        RcBondAdoption::Confirmed
    } else {
        prior
    }
}

#[derive(Default)]
pub struct ColumnChecks {
    pub candidates: HashMap<ElemId, MemberRank>,
    pub details: Vec<String>,
    pub unavailable: Vec<String>,
    pub member_reviews: Vec<MemberReview>,
}

/// DsとQuの確認済み応答で両方向の付着を照査する。
pub fn rc_column_bond_checks(
    model: &Model,
    sources: [Option<(&ConfirmedStepResponse, &EvaluationPoint, &ColumnInputs)>; 2],
) -> HashMap<ElemId, RcBondAdoption> {
    let mut checks = HashMap::new();
    let adjacency = NodeAdjacency::primary_frame(model);

    let walls = crate::secondary::rc_column_shape::ColumnRankWalls::new(model);
    let mut passed = std::collections::HashSet::new();
    for (record, point, inputs) in sources.into_iter().flatten() {
        for response in &record.members {
            let Some(elem) = model.element(response.elem) else {
                continue;
            };
            let Some(section) = model.element_section(elem) else {
                continue;
            };
            let Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }) =
                section.shape.as_ref()
            else {
                continue;
            };
            let height_mm = response
                .rc_column_actions
                .map(|a| a.face_positions_mm[1] - a.face_positions_mm[0])
                .or_else(|| rc_rank_clear_span(model, elem, section).ok());
            let mut all_passed = true;
            let layout = rc_column_cutoff_layout(model, elem, &adjacency);
            for (axis, local) in [RcColumnLocalDirection::Y, RcColumnLocalDirection::Z]
                .into_iter()
                .enumerate()
            {
                let input = confirmation(inputs, elem.id, local);
                let rank = walls.evaluate(model, elem, &adjacency, axis);
                let span = column_bond_span(height_mm, rank.as_ref().ok(), &layout);
                let check = rectangular_detailed_bond(model, elem, &layout, axis == 0, span, input);
                let failed = check.filter(|c| c.status == RcColumnDsBondStatus::Unsatisfied);
                if let Some(reason) = failed
                    .and_then(|c| c.reason)
                    .or_else(|| input.and_then(RcColumnConfirmation::detailed_bond_failure_basis))
                {
                    checks.insert(
                        elem.id,
                        RcBondAdoption::Failed(format!(
                            "柱の付着割裂（{:?} step {} 局所{local:?}方向）{reason}",
                            point.purpose, point.step,
                        )),
                    );
                }
                all_passed &=
                    check.is_some_and(|c| c.status == RcColumnDsBondStatus::DetailedSatisfied);
            }
            if all_passed && point.purpose == EvaluationPurpose::Ds {
                passed.insert(elem.id);
            } else if all_passed && passed.contains(&elem.id) {
                checks.entry(elem.id).or_insert(RcBondAdoption::Confirmed);
            }
        }
    }
    checks
}

pub struct ColumnResponses<'a> {
    pub record: &'a ConfirmedStepResponse,
    pub gravity_record: Option<&'a ConfirmedStepResponse>,
    pub primary: Option<&'a sepika_solver::statics::linear::StaticOnce>,
    pub sign: f64,
    pub long_term_applied: bool,
}

/// 壁展開後のモデルと評価点に対応する柱を照査する。採用前の評価点では候補を返す。
pub fn evaluate_columns(
    model: &Model,
    point: &EvaluationPoint,
    adopted: Option<&ColumnInputs>,
    responses: ColumnResponses<'_>,
    bond_for: &dyn Fn(ElemId) -> RcBondAdoption,
) -> Result<ColumnChecks, String> {
    let ColumnResponses {
        record,
        gravity_record,
        primary,
        sign,
        long_term_applied,
    } = responses;
    let primary_faces: HashMap<_, _> = primary
        .into_iter()
        .flat_map(|r| &r.rc_column_face_forces)
        .map(|(id, f)| (*id, f))
        .collect();
    let by_member: HashMap<_, _> = record.members.iter().map(|r| (r.elem, r)).collect();
    let gravity_by_member: HashMap<_, _> = gravity_record
        .into_iter()
        .flat_map(|r| &r.members)
        .map(|r| (r.elem, r))
        .collect();
    let profiles: HashMap<_, _> = record
        .rc_column_force_profiles
        .iter()
        .map(|(id, profile)| (*id, profile))
        .collect();
    let gravity_profiles: HashMap<_, _> = gravity_record
        .into_iter()
        .flat_map(|record| &record.rc_column_force_profiles)
        .map(|(id, profile)| (*id, profile))
        .collect();
    let mut checks = ColumnChecks::default();
    let push_sign = if sign > 0. {
        sepika_solver::nonlinear::pushover::PushoverSign::Positive
    } else {
        sepika_solver::nonlinear::pushover::PushoverSign::Negative
    };
    let adjacency = NodeAdjacency::primary_frame(model);
    let walls = crate::secondary::rc_column_shape::ColumnRankWalls::new(model);
    let purpose = match point.purpose {
        EvaluationPurpose::Ds => "Ds部材種別",
        EvaluationPurpose::HoldingCapacity => "保有水平耐力の保証設計",
    };
    for (member, layer) in holding_rank_members(model, &model.layers()) {
        let rectangular = match model.element_section(member).and_then(|s| s.shape.as_ref()) {
            Some(SectionShape::RcColumnRect { .. }) => true,
            Some(SectionShape::RcColumnCircle { .. }) => false,
            _ => continue,
        };
        let layout = rc_column_cutoff_layout(model, member, &adjacency);
        match &layout {
            Err(reason) => checks.details.push(format!(
                "柱 ID {} の配筋の連続性は別途照査（{reason}）",
                member.id.0
            )),
            Ok(Some(layout)) => {
                let prefix = format!("{purpose} step {} 柱 ID {}", point.step, member.id.0);
                append_cutoff_details(&mut checks.details, &prefix, layout, member.id, adopted);
            }
            Ok(None) => {}
        }
        let mut ranks = ColumnRanks::default();
        let mut unavailable = Vec::new();
        let mut bond = bond_for(member.id);
        if point.through_bar_bond && rectangular {
            let bars = column_through_bars(
                model,
                member,
                &adjacency,
                &walls,
                &layout,
                std::iter::once(by_member.get(&member.id).copied()),
            );
            bond = through_bar_adoption(&bars, member.id, bond);
        }
        let mut detailed_bonds = [None; 2];
        let uniform = matches!(&layout, Ok(None)) && uniform_rect(model, member);
        let positions = crate::secondary::rc_column_shape::rank_positions(model, member);
        for &(position, label) in positions {
            let local = model.member_at_position(member, position);
            let elem = local.as_ref();
            let Some((section, shape)) = model
                .element_section(elem)
                .and_then(|s| Some((s, s.shape.as_ref()?)))
            else {
                ranks.missing();
                let reason = format!(
                    "{purpose} step {} 柱 ID {}{label}の断面形状が未設定です",
                    point.step, elem.id.0
                );
                checks.details.push(reason.clone());
                unavailable.push(reason);
                continue;
            };
            let mut prefix = format!(
                "{purpose} step {} 柱 ID {}{label}・断面 {}",
                point.step, elem.id.0, section.name
            );
            if adopted.is_none() {
                prefix.push_str(" 候補（採用未確定）");
            }
            if let Some(rank) = bond_rank(&bond) {
                checks.candidates.insert(elem.id, rank);
            }
            match &bond {
                RcBondAdoption::Confirmed => {}
                RcBondAdoption::Failed(reason) => {
                    checks.details.push(format!(
                        "{prefix} 付着不適合・設計上FD、Qu採用保留（{reason}）"
                    ));
                }
                RcBondAdoption::Pending(reason) => {
                    checks.details.push(format!(
                        "{prefix} 付着未確認・部材種別とQuの採用保留（{reason}）"
                    ));
                }
            }
            let input = (|| {
                if crate::MemberKind::of_element(elem, model) != crate::MemberKind::Column {
                    return Err("RC柱断面の用途が柱ではありません".to_owned());
                }
                let resp = by_member
                    .get(&elem.id)
                    .ok_or_else(|| "同じ確定ステップの部材応答がありません".to_owned())?;
                let clear_height = rc_rank_clear_span(model, elem, section);
                let material = model
                    .element_material(elem)
                    .filter(|m| m.category == MaterialCategory::Concrete)
                    .ok_or_else(|| "コンクリート材料を確認できません".to_owned())?;
                let fc_mpa = material
                    .fc
                    .ok_or_else(|| "コンクリートの設計基準強度がありません".to_owned())?;
                Ok((resp, clear_height, fc_mpa, material.is_standard_concrete()))
            })();
            let (resp, clear_height, fc_mpa, normal_concrete) = match input {
                Ok(input) => input,
                Err(reason) => {
                    let line = format!("{prefix} {reason}");
                    checks.details.push(line.clone());
                    ranks.missing();
                    unavailable.push(line);
                    continue;
                }
            };
            let current = resp.rc_column_actions;
            let table_shear_n = resp.rc_column_table_shear_n.unwrap_or([None; 2]);
            let clear_height_mm = current
                .map(|actions| actions.face_positions_mm[1] - actions.face_positions_mm[0])
                .or_else(|| clear_height.as_ref().ok().copied());

            let gravity_response = gravity_by_member.get(&elem.id);
            let force_issue = resp
                .rc_column_force_issue
                .or_else(|| gravity_response.and_then(|response| response.rc_column_force_issue));
            let gravity = gravity_response
                .and_then(|r| r.rc_column_actions)
                .filter(|gravity| {
                    current.is_some_and(|current| {
                        gravity.face_positions_mm == current.face_positions_mm
                    })
                });
            let paired_profiles = current.and_then(|current| {
                if !long_term_applied {
                    return None;
                }
                let total = profiles.get(&elem.id)?;
                if current.gravity_absent {
                    Some((*total, None))
                } else {
                    gravity?;
                    Some((*total, Some(*gravity_profiles.get(&elem.id)?)))
                }
            });
            let hoop_yield_mpa = model
                .element_shear_rebar_material(elem)
                .and_then(|material| arakawa_shear_rebar_strength_mpa(material).ok());
            let circular = matches!(shape, SectionShape::RcColumnCircle { .. });
            let hoop_text = match shape {
                SectionShape::RcColumnCircle { rebar, .. } => match rebar.hoop.kind {
                    CircleColumnHoopKind::SingleSpiral => "。帯筋の前提は一重円形スパイラル筋",
                    CircleColumnHoopKind::WeldedClosed => "。溶接閉鎖型円形帯筋は別途照査",
                    CircleColumnHoopKind::Other => {
                        "。円形帯筋の形式が対象外または未特定のため別途照査"
                    }
                },
                _ => "",
            };
            let path_directions = current.and_then(|actions| actions.path_directions);
            let zero_demand =
                |axis: usize| path_directions.is_some_and(|path| !path.bending_or_shear[axis]);
            let simultaneous_actions = path_directions.is_none();
            let both = path_directions.is_some_and(|path| path.bending_or_shear == [true, true]);
            let mut axes = [None, None];
            let mut side = false;
            let mut tensile_reference = false;
            let resultant = if circular && both {
                paired_profiles.and_then(|(p, _)| biaxial::resultant(p))
            } else {
                None
            };
            if path_directions.is_some_and(|path| path.torsion) {
                checks
                    .details
                    .push(format!("{prefix} 材軸ねじりが発生。ねじり耐力は照査範囲外"));
            }
            for axis in 0..2 {
                let direction = if axis == 0 {
                    RcColumnLocalDirection::Y
                } else {
                    RcColumnLocalDirection::Z
                };
                let prefix = format!("{prefix} 局所{}方向", if axis == 0 { "y" } else { "z" });
                let confirmation =
                    adopted.and_then(|input| confirmation(input, elem.id, direction));
                let compression_failure =
                    confirmation.and_then(RcColumnConfirmation::compression_failure_basis);
                let bond_failure =
                    confirmation.and_then(RcColumnConfirmation::detailed_bond_failure_basis);
                let brittle_confirmed = compression_failure.is_some()
                    || bond_failure.is_some()
                    || matches!(bond, RcBondAdoption::Failed(_));
                if circular && zero_demand(axis) && !zero_demand(1 - axis) && !brittle_confirmed {
                    continue;
                }
                let through_main_bars = uniform
                    || (matches!(&layout, Ok(None))
                        && confirmation.is_some_and(|input| input.through_main_bars_confirmed()));
                let anchored = confirmation.is_some_and(|input| input.spiral_anchorage_confirmed());
                let hinges = confirmation.map_or(RcColumnHinges::Unconfirmed, |input| {
                    input.confirmed_hinges()
                });
                let compression_confirmed =
                    confirmation.is_some_and(|input| input.compression_confirmed());
                let mut detailed_bond_confirmed =
                    confirmation.is_some_and(|input| input.detailed_bond_confirmed());
                let mut guarantee_exclusion = if !long_term_applied {
                    Some("長期載荷を無効にした解析のため、同じ解析の長期せん断力は未確認")
                } else if let Some(issue) = force_issue {
                    Some(match issue {
                    RcColumnForceIssue::PointLoadSideUnconfirmed => {
                        "実梁面に近接する集中部材荷重の内外を回復精度内で特定できないため別途照査"
                    }
                    RcColumnForceIssue::GirderFaceUnconfirmed => {
                        "接続する実梁面を一意に確認できないため別途照査"
                    }
                })
                } else if current.is_some() && path_directions.is_none() {
                    Some("長期載荷直後から採用点までの局所方向別の応力履歴を未確認")
                } else if !normal_concrete || !(18.0..=60.0).contains(&fc_mpa) {
                    Some("普通コンクリートの適用範囲外のため別途照査")
                } else if let SectionShape::RcColumnRect { rebar, .. } = shape {
                    if rebar.x.len() != 1 || rebar.y.len() != 1 {
                        Some("多段配筋の矩形柱はせん断破壊防止を別途照査")
                    } else if model
                        .element_rebar_material(elem)
                        .and_then(|material| {
                            rc_standard_deformed_rebar_fy(material, rebar.main_dia)
                        })
                        .is_none()
                    {
                        Some("対応するJIS主筋の材種と強度を未確認")
                    } else if !through_main_bars {
                        Some("全主筋の通し配筋を未確認")
                    } else {
                        None
                    }
                } else {
                    None
                };
                let section_actions = current.and_then(|current| {
                    if !current
                        .path_min_axial_n
                        .is_some_and(|axial_n| axial_n.is_finite())
                    {
                        return None;
                    }
                    let (total, gravity) = paired_profiles?;
                    ColumnShearSections::new(total, gravity, axis)
                });
                let mut conditions = ColumnShearConditions {
                    tension_in_history: current
                        .and_then(|a| a.path_min_axial_n)
                        .is_some_and(|n| n < 0.),
                    slit_wing_anchorage: confirmation.is_some_and(|c| c.slit_wing_anchorage),
                    ..Default::default()
                };
                let compare = !circular
                    && model.stress_cfg.rc_column_shear_method
                        == sepika_core::model::RcColumnShearMethod::PrimaryYield;
                if compare && guarantee_exclusion.is_none() {
                    let primary_input = (|| {
                        let (_, gravity) = paired_profiles?;
                        let positions = current?.face_positions_mm;
                        let axial = if let Some(profile) = gravity {
                            if profile_extent(profile)? != positions {
                                return None;
                            }
                            [
                                -polynomial_at(profile.intervals.first()?.coefficients_n[0], 0.),
                                -polynomial_at(profile.intervals.last()?.coefficients_n[0], 1.),
                            ]
                        } else {
                            [0.; 2]
                        };
                        let faces = primary_column_faces(
                            primary_faces.get(&elem.id)?,
                            positions,
                            axial,
                            axis,
                            sign,
                        )?;
                        let material = model.element_rebar_material(elem)?;
                        let main_strength_mpa = rc_standard_deformed_rebar_fy(
                            material,
                            shape.rect_column_rebar()?.main_dia,
                        )?
                            * sepika_core::material_grade::material_strength_factor_main_rebar(
                                material,
                            );
                        Some(ColumnShearBasis::PrimaryYield {
                            faces,
                            main_strength_mpa,
                        })
                    })();
                    if let Some(basis) = primary_input {
                        conditions.basis = basis;
                    } else {
                        guarantee_exclusion = Some(
                            "一次地震時の両梁面応力・長期軸力または主筋強度が未確認（照合用）",
                        );
                    }
                }
                let actions = current
                    .zip(section_actions.as_ref())
                    .filter(|_| guarantee_exclusion.is_none())
                    .map(|(actions, sections)| RcColumnDsShearActions {
                        max_moment_nmm: resultant.map_or(actions.max_moment_nmm[axis], |r| r[0]),
                        max_shear_n: resultant.map_or_else(
                            || table_shear_n[axis].map_or(actions.max_shear_n[axis], f64::abs),
                            |r| r[1],
                        ),
                        sections: &[],
                        intervals: &sections.intervals,
                        both_ends_hinged: hinges == RcColumnHinges::BothEnds,
                        circular_spiral_applicable: through_main_bars
                            && anchored
                            && (!both || resultant.is_some()),
                    });
                let detailed_bond_basis =
                    confirmation.and_then(|input| input.detailed_bond_basis());
                let compression_basis = confirmation.and_then(|input| input.compression_basis());
                let shape_check = {
                    match walls.independent_column(model, elem, &adjacency, axis) {
                        Ok(None) => {
                            side = true;
                            checks.details.push(format!(
                                "{prefix} 耐震壁の面内側柱は壁に含め、柱単独の種別判定を行いません"
                            ));
                            continue;
                        }
                        Ok(Some(shape)) => Ok(shape),
                        Err(reason) => Err(reason),
                    }
                };
                let ratio = shape_check
                    .as_ref()
                    .map_err(String::as_str)
                    .and_then(|s| s.ratio());
                let clear_height_reason = ratio.err().map(str::to_owned);
                let span_mm = column_bond_span(clear_height_mm, shape_check.as_ref().ok(), &layout);
                let compression =
                    if uniform && !compression_confirmed && compression_failure.is_none() {
                        current
                            .and_then(|a| a.path_max_axial_n)
                            .zip(shape_check.as_ref().ok())
                            .map(|(max_n, rank)| {
                                let mat = model
                                    .element_material(elem)
                                    .ok_or("柱コンクリートが未設定")?;
                                let main = model
                                    .element_rebar_material(elem)
                                    .ok_or("柱主筋材料が未設定")?;
                                let span = clear_height_mm.ok_or("梁面間の高さが未設定")?;
                                let nb = check_column_compression(
                                    shape,
                                    mat,
                                    main,
                                    axis == 0,
                                    rank,
                                    span.max(rank.envelope_mm),
                                    max_n,
                                )?;
                                Ok::<_, String>((max_n, nb))
                            })
                    } else {
                        None
                    };
                let compression_fd = matches!(compression, Some(Err(_)));
                let compression_verified =
                    compression_confirmed || matches!(compression, Some(Ok(_)));
                match compression {
                    Some(Ok((max_n,nb))) => checks.details.push(format!(
                        "{prefix} 圧縮自動判定、経路最大N={:.1} kN、Nb={:.1} kN、柱の構造規定を確認。面内袖壁がある場合は柱主筋の降伏先行も確認",
                        max_n/1000.,nb/1000.
                    )),
                    Some(Err(reason)) => checks.details.push(format!(
                        "{prefix} 圧縮破壊防止を確認できないため設計用FD（{reason}）。実破壊とは別"
                    )),
                    None=>{}
                }
                let mut check = RcColumnDsInput {
                    strong_axis: axis == 0,
                    height_ratio: ratio.ok(),
                    shear_section: shape_check
                        .as_ref()
                        .map_or_else(|_| walls.unresolved_section(elem.id), |s| s.shear_section()),
                    wing_shear_method: model.stress_cfg.rc_wing_shear_method,
                    shear_conditions: conditions,
                    fc_mpa,
                    hoop_yield_mpa: hoop_yield_mpa.filter(|_| normal_concrete),
                    max_compression_n: resp.rc_column_table_compression_n,
                    table_shear_n: table_shear_n[axis].map(f64::abs),
                    shear_actions: actions,
                    bond_confirmed: detailed_bond_confirmed || bond == RcBondAdoption::Confirmed,
                    continuous_main_bars_without_hinges: through_main_bars
                        && hinges == RcColumnHinges::NeitherEnd,
                    detailed_bond_confirmed: false,
                    compression_confirmed: compression_verified,
                    brittle_confirmed,
                };
                if let Some(bond) = *detailed_bonds[axis].get_or_insert_with(|| {
                    rectangular_detailed_bond(
                        model,
                        member,
                        &layout,
                        axis == 0,
                        span_mm,
                        confirmation,
                    )
                }) {
                    let automatic = uniform && !manual_layers(confirmation);
                    if let (true, Some(r), Some(length)) =
                        (automatic, shape.rect_column_rebar(), span_mm)
                    {
                        let state = if hinges == RcColumnHinges::OneEndWithOtherElastic {
                            "片端降伏・他端弾性"
                        } else {
                            "両端降伏で照査"
                        };
                        checks.details.push(format!(
                            "{prefix} 外周4辺の通し筋を仮定、X辺{}本・Y辺{}本、隅筋を重複しない全{}本、側面中間筋は内段。L={length:.1} mm、{state}",
                            r.x[0], r.y[0], r.main_count()
                        ));
                    }
                    let ok = bond.status == RcColumnDsBondStatus::DetailedSatisfied;
                    detailed_bond_confirmed |= ok;
                    if ok {
                        checks.details.push(format!(
                            "{prefix} 段別詳細付着照査は全段適合、pt条件はFA相当"
                        ));
                    }
                    if let Some(reason) = bond.reason {
                        checks.details.push(format!("{prefix} {reason}"));
                    }
                    if let Some(layer) = bond
                        .controlling_layer
                        .filter(|_| bond.status != RcColumnDsBondStatus::RequiresSeparateCheck)
                    {
                        let edge = match layer.edge {
                            RectEdge::Top => "上側",
                            RectEdge::Bottom => "下側",
                            RectEdge::Left => "左側",
                            RectEdge::Right => "右側",
                        };
                        let label = if automatic && layer.layer_index == 1 {
                            "側面中間筋（内段扱い）".to_owned()
                        } else {
                            format!("第{}段", layer.layer_index + 1)
                        };
                        checks.details.push(format!(
                            "{prefix} 詳細付着照査の支配段 {edge}{label}、τD={:.3} N/mm²、Kfb={:.3} N/mm²",
                            layer.stress.demand_mpa, layer.stress.capacity_mpa,
                        ));
                    }
                    if bond.status == RcColumnDsBondStatus::Unsatisfied {
                        detailed_bond_confirmed = false;
                        check.brittle_confirmed = true;
                        check.bond_confirmed = false;
                        check.continuous_main_bars_without_hinges = false;
                    }
                }
                check.detailed_bond_confirmed = detailed_bond_confirmed && !circular;
                let result = match super::rc_column_ds::evaluate_with_amplification(
                    shape,
                    check,
                    !point.maximum_ds_layers.contains(&layer),
                ) {
                    Ok(result) => result,
                    Err(reason) => {
                        ranks.missing();
                        let line = format!("{prefix} {reason}{hoop_text}");
                        checks.details.push(line.clone());
                        unavailable.push(line);
                        continue;
                    }
                };
                let tension = result.shear_reference.filter(|_| {
                    !matches!(
                        check.shear_conditions.basis,
                        ColumnShearBasis::CommonActions
                    )
                });
                if let (Some(shear), Some(sections)) =
                    (result.shear.ok().or(tension), section_actions.as_ref())
                {
                    tensile_reference |= tension.is_some();
                    axes[axis] = Some(biaxial::Axis {
                        resistance: shear.resistance,
                        factor: shear.factor,
                        sections: sections.clone(),
                        primary: compare,
                    });
                }
                let mut shear = match result
                    .shear
                    .or_else(|reason| result.shear_reference.ok_or(reason))
                {
                    Ok(shear) => format!(
                        "QD={:.1} kN、Qsu={:.1} kN（{}）、n={:.2}、耐力式用M/(Qd)={:.3}、{}",
                        shear.required_n / 1000.0,
                        shear.capacity_n / 1000.0,
                        if circular {
                            "修正荒川min式"
                        } else if compare {
                            "一次M/Q・降伏時軸力、n|Q|、照合用"
                        } else if shear.wing_capacities_n.is_some() {
                            "袖壁付き・付1.3-42"
                        } else {
                            "荒川mean式"
                        },
                        shear.factor,
                        shear.shear_span_ratio,
                        if !shear.raw.passes() {
                            "実せん断力が算定耐力超過"
                        } else if shear.passes()
                            && (adopted.is_none() || simultaneous_actions || brittle_confirmed)
                        {
                            "方向別の照査比は1.00以下"
                        } else if shear.passes() {
                            "せん断照査適合"
                        } else {
                            "せん断余裕不足"
                        }
                    ),
                    Err(_) if result.shear_demand_absent => "同方向のせん断需要なし".to_owned(),
                    Err(_) if guarantee_exclusion.is_some() => {
                        guarantee_exclusion.unwrap().to_owned()
                    }
                    Err(_)
                        if current.is_some_and(|actions| {
                            actions
                                .path_min_axial_n
                                .is_some_and(|axial_n| axial_n < 0.0)
                        }) =>
                    {
                        "引張軸力を含む載荷経路のため設計用FD（参考耐力未算定）".to_owned()
                    }
                    Err(reason) => reason.to_owned(),
                };
                if let Some(check) = result.shear.ok().or(result.shear_reference) {
                    if let Some([ni, nj]) = check.yield_axial_n {
                        shear.push_str(&format!(
                            "。両梁面の降伏時軸力 i={:.1}、j={:.1} kN",
                            ni / 1000.,
                            nj / 1000.
                        ));
                    }
                    if let Some([neg, pos]) = check.wing_capacities_n {
                        shear.push_str(&format!(
                            "。袖壁込みの負側圧縮 {:.1}、正側圧縮 {:.1} kN。",
                            neg / 1000.,
                            pos / 1000.
                        ));
                        shear.push_str(if conditions.slit_wing_anchorage {
                            "袖壁の定着・一体性と偏心の影響を確認"
                        } else {
                            "一体・定着を仮定。偏心による低下は別途確認"
                        });
                    }
                    if result.shear_reference.is_some() {
                        shear = format!(
                            "載荷履歴または降伏時軸力に引張があるため設計用FD（実破壊とは別）。参考種別 {}、参考値 {shear}",
                            result.tension_reference_rank.map_or_else(||"未算定".to_owned(),|rank|format!("{rank:?}"))
                        );
                    }
                }
                if let (Some(sections), Some(check)) = (
                    section_actions.as_ref(),
                    result.shear.ok().or(result.shear_reference),
                ) {
                    if let Some((position_mm, section)) =
                        sections.section_at(check.interval_section)
                    {
                        shear.push_str(&format!(
                        "。割増後の支配断面は実材軸i端から {:.1} mm、QG={:.1} kN、ΔQ={:.1} kN、N={:.1} kN",
                        position_mm,
                        section.gravity_shear_n / 1000.0,
                        (section.total_shear_n - section.gravity_shear_n) / 1000.0,
                        section.axial_n / 1000.0,
                    ));
                    }
                    let raw = check.raw;
                    if let Some((position_mm, _)) = sections.section_at(raw.interval_section) {
                        shear.push_str(&format!(
                        "。実せん断の支配断面は実材軸i端から {:.1} mm、|Q|={:.1} kN、Qsu={:.1} kN、比={:.3}",
                        position_mm, raw.demand_n / 1000.0, raw.capacity_n / 1000.0, raw.ratio(),
                    ));
                    }
                }
                if compare && check.shear_actions.is_some() {
                    let mut common = check;
                    common.shear_conditions.basis = ColumnShearBasis::CommonActions;
                    if let Ok(sample) = evaluate_rc_column_direction(shape, common) {
                        if let Some(s) = sample.shear_reference {
                            shear.push_str(&format!("。評価時のM/Q・断面軸力を照合式に代入した参考値 Qsu={:.1} kN、n|Q|={:.1} kN（{}）",s.capacity_n/1000.,s.required_n/1000.,if s.passes(){"充足"}else{"不足"}));
                        }
                    }
                }
                let adoption = ColumnAdoption {
                    adopted: adopted.is_some(),
                    compression_fd,
                    simultaneous_actions,
                    bond: &bond,
                };
                let confirmed = result.confirmed_rank(&check, &adoption);
                if simultaneous_actions {
                    shear.push_str("。載荷経路の方向が未確認");
                }
                let confirmation_notes = [
                    confirmation
                        .and_then(RcColumnConfirmation::hinge_basis)
                        .map(|basis| format!("ヒンジ根拠 {basis}")),
                    detailed_bond_basis.map(|basis| {
                        if check.detailed_bond_confirmed {
                            format!("詳細付着照査の根拠 {basis}、pt条件はFA相当")
                        } else {
                            format!("付着割裂根拠 {basis}")
                        }
                    }),
                    compression_basis.map(|basis| format!("圧縮破壊根拠 {basis}")),
                    compression_failure.map(|basis| format!("圧縮破壊のおそれを確認（{basis}）")),
                    bond_failure.map(|basis| format!("付着割裂のおそれを確認（{basis}）")),
                ];
                if point.purpose == EvaluationPurpose::Ds {
                    let bond_uses_shear_check = !circular
                        && check.continuous_main_bars_without_hinges
                        && result.shear.is_ok_and(|shear| shear.passes())
                        && !simultaneous_actions;
                    let rank_label = |value: Option<MemberRank>| {
                        value.map_or_else(|| "なし".to_owned(), |v| format!("{v:?}"))
                    };
                    let rank = if uniform && confirmed.is_none() && result.confirmed.is_some() {
                        format!(
                            "方向別 {}（部材全体の採用条件は別途確認）",
                            rank_label(result.confirmed)
                        )
                    } else {
                        confirmed.map_or("確定保留".into(), |v| format!("{v:?}"))
                    };
                    let table = rank_label(result.candidate);
                    let failure = result.failure_note(&check, brittle_confirmed, confirmed);
                    let notes = confirmation_notes
                        .into_iter()
                        .chain([
                            (confirmed.is_none()
                                && !compression_verified
                                && compression_failure.is_none())
                            .then(|| "圧縮破壊は別途照査".to_owned()),
                            (confirmed.is_none()
                                && !detailed_bond_confirmed
                                && bond != RcBondAdoption::Confirmed
                                && bond_failure.is_none()
                                && !bond_uses_shear_check)
                                .then(|| "付着割裂は別途照査".to_owned()),
                            (bond_uses_shear_check
                                && !detailed_bond_confirmed
                                && bond != RcBondAdoption::Confirmed)
                                .then(|| "せん断照査に加え大地震時の付着確認が必要".to_owned()),
                            (result.tau_over_fc.is_none()
                                && resp.rc_column_table_shear_n.is_some()
                                && table_shear_n[axis].is_none())
                            .then(|| {
                                "部材種別用のせん断力は材内で一定と確認できないため別途照査"
                                    .to_owned()
                            }),
                            clear_height_reason
                                .as_ref()
                                .filter(|_| confirmed.is_none())
                                .cloned(),
                        ])
                        .flatten()
                        .collect::<Vec<_>>()
                        .join("、");
                    let suffix = if notes.is_empty() {
                        notes
                    } else {
                        format!("。{notes}")
                    };
                    let tau = result
                        .tau_over_fc
                        .map_or_else(|| "未算定".to_owned(), |value| format!("{value:.5}"));
                    let stress = result
                        .tau_mpa
                        .map_or("未算定".into(), |t| format!("{t:.5} N/mm²"));
                    let formula = match check.shear_section {
                        ColumnShearSection::Body => "Q/(bj)".into(),
                        ColumnShearSection::Unknown => "面積未確認".into(),
                        ColumnShearSection::WithWings {
                            gross_mm2,
                            elastic_mm2,
                            ..
                        } => {
                            let reference = match (elastic_mm2, result.elastic_reference) {
                                (Some(area),Some(r)) => format!("参考 As={area:.1} mm²、Q/As={:.5} N/mm²、対Fc比={:.5}、参考表候補 {}", r.tau_mpa, r.tau_over_fc, rank_label(r.candidate)),
                                _ => "参考 Q/Asは未算定".into(),
                            };
                            let note = shape_check
                                .as_ref()
                                .ok()
                                .and_then(|s| s.wing_note())
                                .unwrap_or_default();
                            format!(
                                "{}、ΣA={gross_mm2:.1} mm²。{reference}。{note}",
                                check.wing_shear_method.label()
                            )
                        }
                    };
                    let pt = result
                        .pt_percent
                        .map_or_else(|| "未算定".to_owned(), |value| format!("{value:.3} %"));
                    let sigma = result
                        .sigma_over_fc
                        .map_or_else(|| "未算定".to_owned(), |value| format!("{value:.5}"));
                    let shape_text = match (&shape_check, ratio) {
                        (Ok(s), Ok(value)) => format!(
                            "{:?}（{}、h₀={:.1} mm、D={:.1} mm、h₀/D={value:.3}）",
                            s.shape_rank().expect("有効な内法比"),
                            s.method.label(),
                            s.height_mm().expect("有効な内法比"),
                            s.depth_mm()
                        ),
                        _ => "未算定".into(),
                    };
                    checks.details.push(format!(
                        "{prefix} {rank}、σ0/Fc={sigma}、τu/Fc={tau}、τu={stress}、pt={pt}。破壊形式反映前の表候補 {table}{failure}。形状条件 {shape_text}。{formula}。{shear}{hoop_text}{suffix}",
                    ));
                    ranks.record(&result, confirmed, uniform);
                    if confirmed.is_none() {
                        unavailable.push(format!("{prefix} 部材種別の確定保留、{shear}{suffix}"));
                    }
                } else {
                    for note in confirmation_notes.into_iter().flatten() {
                        shear.push_str(&format!("。{note}"));
                    }
                    checks.details.push(format!("{prefix} {shear}{hoop_text}"));
                    if result.holds_qu(&check, &adoption)
                        && !(adopted.is_some()
                            && !compression_fd
                            && !check.brittle_confirmed
                            && !simultaneous_actions
                            && tension.is_some_and(|s| s.passes() && s.raw.passes()))
                    {
                        unavailable.push(format!("{prefix} {shear}"));
                    }
                }
            }
            if tensile_reference {
                checks.member_reviews.push(MemberReview::required(
                    point,
                    push_sign,
                    elem.id,
                    ReviewKind::TensionShear,
                    format!(
                        "{prefix} 引張軸力を含む載荷経路でのせん断破壊防止・抵抗維持を別途確認"
                    ),
                ));
            }
            if !both {
                continue;
            }
            if side {
                checks.member_reviews.push(MemberReview::required(
                    point,
                    push_sign,
                    elem.id,
                    ReviewKind::SideColumnInteraction,
                    format!("{prefix} 耐震壁面内と側柱面外の同時作用による耐力低下は別途確認"),
                ));
                continue;
            }
            let bending = (|| {
                let dia = match shape {
                    SectionShape::RcColumnRect { rebar, .. } => rebar.main_dia,
                    SectionShape::RcColumnCircle { rebar, .. } => rebar.main_dia,
                    _ => return None,
                };
                let fy = rc_standard_deformed_rebar_fy(model.element_rebar_material(elem)?, dia)?;
                let column =
                    sepika_section::rc_column_ultimate::UltimateColumn::new(shape, fc_mpa, fy)?;
                biaxial::bending(profiles.get(&elem.id)?, &column)
            })();
            let shear = match &axes {
                [Some(y), Some(z)] => biaxial::shear([y, z]),
                _ => None,
            };
            for (name, ratio, is_shear) in [
                ("二軸曲げ（終局ファイバー断面）", bending, false),
                ("二軸せん断", shear, true),
            ] {
                let Some(ratio) = ratio else {
                    checks.unavailable.push(format!(
                        "{prefix} {name}の同一断面の応力・耐力を確定できません"
                    ));
                    continue;
                };
                let line = format!(
                    "{prefix} {name} 検定比 {ratio:.5}（{}）",
                    if ratio > 1. {
                        "超過"
                    } else if is_shear && tensile_reference {
                        "引張を含むため参考"
                    } else {
                        "適合"
                    }
                );
                checks.details.push(line.clone());
                if ratio > 1. {
                    if is_shear && point.purpose == EvaluationPurpose::Ds && adopted.is_some() {
                        ranks.shear_failure();
                    } else {
                        checks.unavailable.push(line)
                    }
                }
            }
        }
        let (candidate, reasons) = ranks.finish(unavailable);
        checks.unavailable.extend(reasons);
        if let Some(rank) = candidate {
            checks.candidates.insert(member.id, rank);
        }
    }
    Ok(checks)
}

fn append_cutoff_details(
    details: &mut Vec<String>,
    prefix: &str,
    layout: &RcColumnCutoffLayout,
    id: ElemId,
    adopted: Option<&ColumnInputs>,
) {
    details.push(format!(
        "{prefix} 最大内法高さ H₀={:.1} mm、通し筋 {} 本、実材軸i端からの測定起点 i={:.1} mm、j={:.1} mm",
        layout.maximum_height_mm,layout.through_count,layout.origins_mm[0],layout.origins_mm[1]
    ));
    for (side, position) in layout.positions_mm().into_iter().enumerate() {
        let name = ["i", "j"][side];
        let position = match position {
            Ok(Some(position)) => position,
            Ok(None) => continue,
            Err(reason) => {
                details.push(format!("{prefix} {name}端 {reason}"));
                continue;
            }
        };
        let basis = if layout.specified_length_mm[side].is_some() {
            "指定"
        } else {
            "標準図"
        };
        details.push(format!(
            "{prefix} {name}端の追加筋 {} 本、打切り位置 {position:.1} mm（{basis}）",
            layout.extra_count[side]
        ));
        for direction in [RcColumnLocalDirection::Y, RcColumnLocalDirection::Z] {
            let Some(input) = adopted.and_then(|inputs| confirmation(inputs, id, direction)) else {
                continue;
            };
            if let Some((length, distance)) = layout.distances_mm(side, &input.cutoffs[side]) {
                details.push(format!("{prefix} {name}端 局所{direction:?}方向 検定面から打切り位置まで {length:.1} mm、不要断面まで {distance:.1} mm"));
            }
        }
    }
}

fn uniform_rect(model: &Model, member: &ElementData) -> bool {
    let Some(center) = model.element_section(member).and_then(|s| s.shape.as_ref()) else {
        return false;
    };
    center
        .rect_column_rebar()
        .is_some_and(|r| r.x.len() == 1 && r.y.len() == 1)
        && [MemberPosition::I, MemberPosition::J]
            .into_iter()
            .all(|at| {
                model
                    .member_section_at(member, at)
                    .and_then(|s| s.shape.as_ref())
                    == Some(center)
            })
}

fn manual_layers(confirmation: Option<&RcColumnConfirmation>) -> bool {
    confirmation.is_some_and(|c| c.bond_layer_inputs.iter().flatten().any(|l| l.confirmed))
}

fn column_bond_span(
    span: Option<f64>,
    rank: Option<&crate::secondary::rc_column_shape::ColumnRankShape>,
    layout: &Result<Option<RcColumnCutoffLayout>, String>,
) -> Option<f64> {
    if matches!(layout, Ok(None)) {
        Some(span?.min(*rank?.column_side_mm.as_ref().ok()?))
    } else {
        span
    }
}

fn rectangular_detailed_bond(
    model: &Model,
    elem: &ElementData,
    layout: &Result<Option<RcColumnCutoffLayout>, String>,
    strong_axis: bool,
    clear_height_mm: Option<f64>,
    confirmation: Option<&RcColumnConfirmation>,
) -> Option<RcColumnDsBondResult> {
    let SectionShape::RcColumnRect { rebar: center, .. } =
        model.element_section(elem)?.shape.as_ref()?
    else {
        return None;
    };
    let auto = !manual_layers(confirmation) && uniform_rect(model, elem);
    let empty = RcColumnConfirmation::default();
    let confirmation = confirmation.unwrap_or(&empty);
    let placement = layout.as_ref().ok()?.as_ref();
    let check = |side: usize| {
        let local = model.member_at_position(elem, MemberPosition::end(side));
        let SectionShape::RcColumnRect { b, d, rebar } =
            model.element_section(&local)?.shape.as_ref()?
        else {
            return None;
        };
        let material = model.element_material(&local)?;
        let section = RcColumnDsBondSection {
            clear_span_mm: placement
                .map(RcColumnCutoffLayout::span_mm)
                .or(clear_height_mm)?,
            width_mm: *b,
            depth_mm: *d,
            axis: if strong_axis {
                RcUltimateBondAxis::Strong
            } else {
                RcUltimateBondAxis::Weak
            },
            fc_mpa: material.fc.unwrap_or_default(),
            concrete_class: material.concrete_class,
            main_rebar_material: model.element_rebar_material(&local),
            rebar,
        };
        if placement.is_none() && auto {
            return Some(
                crate::secondary::rc_column_ds_bond::automatic_column_bond(
                    section,
                    confirmation.confirmed_hinges() == RcColumnHinges::OneEndWithOtherElastic,
                )
                .unwrap_or_else(|reason| RcColumnDsBondResult {
                    status: RcColumnDsBondStatus::RequiresSeparateCheck,
                    reason: Some(reason),
                    controlling_layer: None,
                }),
            );
        }
        let layers = if let Some(placement) = placement {
            let extra = match section.axis {
                RcUltimateBondAxis::Strong => rebar.x != center.x,
                RcUltimateBondAxis::Weak => rebar.y != center.y,
            };
            let cutoff_mm = if extra {
                let input = &confirmation.cutoffs[side];
                let (length_mm, distance_mm) = placement.distances_mm(side, input)?;
                if length_mm < 0. {
                    return Some(RcColumnDsBondResult {
                        status: RcColumnDsBondStatus::Unsatisfied,
                        reason: Some("打切り筋が付着検定断面まで届いていません"),
                        controlling_layer: None,
                    });
                }
                Some((length_mm, distance_mm))
            } else {
                None
            };
            confirmation.cutoff_bond_layers(section, center, cutoff_mm)
        } else {
            confirmation.detailed_bond_layers(section)
        };
        if layers.is_empty() {
            return None;
        }
        Some(check_rc_column_ds_bond(section, &layers))
    };
    let first = check(0);
    if !model.has_member_end_sections(elem) {
        return first;
    }
    let ends = [first, check(1)];
    let mut controlling = ends
        .iter()
        .flatten()
        .max_by(|a, b| {
            let ratio = |result: &RcColumnDsBondResult| {
                result
                    .controlling_layer
                    .map_or(0., |layer| layer.stress.ratio())
            };
            ratio(a).total_cmp(&ratio(b))
        })
        .copied()?;
    for status in [
        RcColumnDsBondStatus::Unsatisfied,
        RcColumnDsBondStatus::RequiresSeparateCheck,
    ] {
        if let Some(result) = ends.iter().flatten().find(|check| check.status == status) {
            controlling.status = status;
            controlling.reason = result.reason;
            return Some(controlling);
        }
    }
    if ends.iter().any(Option::is_none) || placement.is_some() && confirmation.through_main_bars {
        controlling.status = RcColumnDsBondStatus::RequiresSeparateCheck;
        controlling.reason = Some("柱の両端で配筋と付着照査の条件を確認してください");
    }
    Some(controlling)
}

/// 両梁面の一次応力を増分解析の向きに揃える。長期軸力は圧縮正 [N]、位置はi端から [mm]。
pub fn primary_column_faces(
    faces: &sepika_solver::statics::linear::RcColumnFaceEnds,
    positions_mm: [f64; 2],
    gravity_axial_n: [f64; 2],
    axis: usize,
    sign: f64,
) -> Option<[PrimaryColumnFace; 2]> {
    if axis > 1 || sign.abs() != 1. {
        return None;
    }
    let mut result = [PrimaryColumnFace::default(); 2];
    for (end, face) in faces.iter().enumerate() {
        let face = face.as_ref()?.as_ref().ok()?;
        if face.face.position_mm != positions_mm[end] || face.opposite.is_some() {
            return None;
        }
        let f = face.forces.as_ref().ok()?;

        result[end] = PrimaryColumnFace {
            gravity_axial_n: gravity_axial_n[end],
            seismic_axial_n: -sign * f[0].as_ref().ok()?,
            moment_nmm: sign * f[5 - axis].as_ref().ok()?,
            shear_n: sign * f[1 + axis].as_ref().ok()?,
        };
    }
    Some(result)
}

#[derive(Clone)]
struct ColumnShearSections {
    positions_mm: Vec<f64>,
    intervals: Vec<RcColumnDsShearInterval>,
}

impl ColumnShearSections {
    fn new(
        total: &FrameForceProfile,
        gravity: Option<&FrameForceProfile>,
        axis: usize,
    ) -> Option<Self> {
        let extent = profile_extent(total)?;
        if let Some(gravity) = gravity {
            if profile_extent(gravity)? != extent {
                return None;
            }
        }
        let component = axis + 1;
        let mut total_intervals = total.intervals.iter().peekable();
        let mut gravity_intervals = gravity
            .into_iter()
            .flat_map(|profile| &profile.intervals)
            .peekable();
        let mut intervals = Vec::new();
        let mut positions_mm = vec![extent[0]];
        while let Some(total) = total_intervals.peek() {
            let gravity = gravity_intervals.peek();
            let start_mm = *positions_mm.last()?;
            let end_mm = gravity.map_or(total.range_mm[1], |gravity| {
                total.range_mm[1].min(gravity.range_mm[1])
            });
            intervals.push(RcColumnDsShearInterval {
                axial_n: restricted_coefficients(
                    total.coefficients_n[0],
                    total.range_mm,
                    [start_mm, end_mm],
                )?
                .map(|n| -n),
                gravity_shear_n: match gravity {
                    Some(gravity) => restricted_coefficients(
                        gravity.coefficients_n[component],
                        gravity.range_mm,
                        [start_mm, end_mm],
                    )?,
                    None => [0.0; 3],
                },
                total_shear_n: restricted_coefficients(
                    total.coefficients_n[component],
                    total.range_mm,
                    [start_mm, end_mm],
                )?,
            });
            positions_mm.push(end_mm);
            if gravity.is_some_and(|interval| interval.range_mm[1] == end_mm) {
                gravity_intervals.next();
            }
            if total.range_mm[1] == end_mm {
                total_intervals.next();
            }
        }
        Some(Self {
            positions_mm,
            intervals,
        })
    }

    fn section_at(
        &self,
        interval_section: Option<(usize, f64)>,
    ) -> Option<(f64, RcColumnDsShearSection)> {
        let (index, t) = interval_section?;
        let interval = self.intervals.get(index)?;
        let lo_mm = self.positions_mm[index];
        let hi_mm = self.positions_mm[index + 1];
        Some((
            t.mul_add(hi_mm - lo_mm, lo_mm),
            RcColumnDsShearSection {
                axial_n: polynomial_at(interval.axial_n, t),
                gravity_shear_n: polynomial_at(interval.gravity_shear_n, t),
                total_shear_n: polynomial_at(interval.total_shear_n, t),
            },
        ))
    }
}

fn profile_extent(profile: &FrameForceProfile) -> Option<[f64; 2]> {
    let start_mm = profile.intervals.first()?.range_mm[0];
    let end_mm = profile
        .intervals
        .iter()
        .try_fold(start_mm, |last_mm, interval| {
            let [lo, hi] = interval.range_mm;
            (last_mm == lo && lo < hi && hi.is_finite()).then_some(hi)
        })?;
    start_mm.is_finite().then_some([start_mm, end_mm])
}

fn restricted_coefficients(
    coefficients: [f64; 3],
    [lo, hi]: [f64; 2],
    [start, end]: [f64; 2],
) -> Option<[f64; 3]> {
    if !(lo <= start && start < end && end <= hi) {
        return None;
    }
    let t0 = (start - lo) / (hi - lo);
    let scale = (end - start) / (hi - lo);
    let [_, linear, quadratic] = coefficients;
    let result = [
        polynomial_at(coefficients, t0),
        scale * (2.0 * quadratic).mul_add(t0, linear),
        scale * scale * quadratic,
    ];
    result.into_iter().all(f64::is_finite).then_some(result)
}

fn polynomial_at([constant, linear, quadratic]: [f64; 3], t: f64) -> f64 {
    quadratic.mul_add(t, linear).mul_add(t, constant)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_element::frame::member_load::FrameForceInterval;

    #[test]
    fn 通し筋両側が許容値以内でも別途確認済みの付着超過を残す() {
        let bars = ["梁上端", "梁下端"].map(|side| ThroughBarCheck {
            member: ElemId(1),
            side: side.into(),
            result: Ok(ThroughBarResult::new((
                3000.,
                crate::ultimate::RcUltimateBondStress {
                    demand_mpa: 2.,
                    capacity_mpa: 2.,
                },
            ))),
        });
        let pending = || RcBondAdoption::Pending("未確認".into());
        assert!(matches!(
            through_bar_adoption(&bars[..1], ElemId(1), pending()),
            RcBondAdoption::Pending(_)
        ));
        assert!(matches!(
            through_bar_adoption(&bars, ElemId(1), pending()),
            RcBondAdoption::Confirmed
        ));
        let failed = RcBondAdoption::Failed("別途照査で超過".into());
        assert!(
            matches!(through_bar_adoption(&bars, ElemId(1), failed), RcBondAdoption::Failed(reason) if reason == "別途照査で超過")
        );
    }

    #[test]
    fn rc_column_pairs_gravity_and_adopted_forces_at_each_side_of_both_runs_breaks() {
        let force_profile = |split_mm, first_q, second_q| FrameForceProfile {
            intervals: vec![
                FrameForceInterval {
                    start_moment_nmm: None,
                    range_mm: [100.0, split_mm],
                    coefficients_n: [[-100.0, -20.0, 0.0], first_q, [0.0; 3]],
                },
                FrameForceInterval {
                    start_moment_nmm: None,
                    range_mm: [split_mm, 300.0],
                    coefficients_n: [[-120.0, -10.0, 0.0], second_q, [0.0; 3]],
                },
            ],
        };
        let total = force_profile(200.0, [20.0, 0.0, 40.0], [15.0, 0.0, 0.0]);
        let gravity = force_profile(150.0, [-15.0, 5.0, 0.0], [-25.0, 0.0, 0.0]);
        let sections = ColumnShearSections::new(&total, Some(&gravity), 0).unwrap();
        assert_eq!(sections.positions_mm, [100.0, 150.0, 200.0, 300.0]);
        let left_of_first = sections.intervals[0];
        let right_of_first = sections.intervals[1];
        assert_eq!(polynomial_at(left_of_first.gravity_shear_n, 1.0), -10.0);
        assert_eq!(polynomial_at(right_of_first.gravity_shear_n, 0.0), -25.0);
        assert_eq!(polynomial_at(left_of_first.total_shear_n, 1.0), 30.0);
        assert_eq!(polynomial_at(right_of_first.total_shear_n, 0.0), 30.0);
        assert_eq!(polynomial_at(right_of_first.total_shear_n, 0.5), 42.5);
        assert_eq!(polynomial_at(right_of_first.axial_n, 0.5), 115.0);
        assert_eq!(polynomial_at(right_of_first.total_shear_n, 1.0), 60.0);
        assert_eq!(
            polynomial_at(sections.intervals[2].total_shear_n, 0.0),
            15.0
        );
    }
}
