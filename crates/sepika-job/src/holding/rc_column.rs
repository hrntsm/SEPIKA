use super::confirmation::{
    confirmation, ColumnInputs, RcColumnConfirmation, RcColumnHinges, RcColumnLocalDirection,
};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::ElemId;
use sepika_core::material_grade::{
    arakawa_shear_rebar_strength_mpa, rc_standard_deformed_rebar_fy,
};
use sepika_core::model::{ElementData, MaterialCategory, MemberPosition, Model};
use sepika_core::rc_rebar_geom::RectEdge;
use sepika_core::section_shape::{CircleColumnHoopKind, SectionShape};
use sepika_design_jp::secondary::holding_capacity::MemberRank;
use sepika_design_jp::secondary::holding_members::{holding_rank_members, rc_rank_clear_span};
use sepika_design_jp::secondary::member_rank::worst_rank;
use sepika_design_jp::secondary::rc_column_cutoff::{
    rc_column_cutoff_layout, RcColumnCutoffLayout,
};
use sepika_design_jp::secondary::rc_column_ds::{
    evaluate_rc_column_direction, RcColumnDsInput, RcColumnDsShearActions, RcColumnDsShearInterval,
    RcColumnDsShearSection,
};
use sepika_design_jp::secondary::rc_column_ds_bond::{
    check_rc_column_ds_bond, RcColumnDsBondResult, RcColumnDsBondSection, RcColumnDsBondStatus,
};
use sepika_design_jp::secondary::rc_column_shape::ColumnShearSection;
use sepika_design_jp::ultimate::{RcBondAdoption, RcUltimateBondAxis};
use sepika_element::frame::member_load::FrameForceProfile;
use sepika_solver::nonlinear::pushover::story_response::{
    ConfirmedStepResponse, EvaluationPoint, EvaluationPurpose,
};
use sepika_solver::nonlinear::pushover::{PushoverResult, RcColumnForceIssue};

use std::collections::HashMap;

#[derive(Default)]
pub struct ColumnChecks {
    pub candidates: HashMap<ElemId, MemberRank>,
    pub details: Vec<String>,
    pub unavailable: Vec<String>,
}

/// Ds、Qu の順で、各採用点の確定応答と柱の確認入力を与える。
pub fn rc_column_bond_checks(
    model: &Model,
    sources: [Option<(&PushoverResult, &EvaluationPoint, &ColumnInputs)>; 2],
) -> HashMap<ElemId, RcBondAdoption> {
    let mut checks = HashMap::new();
    let adjacency = NodeAdjacency::primary_frame(model);

    let mut passed = std::collections::HashSet::new();
    for (source, purpose) in sources
        .into_iter()
        .zip([EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity])
    {
        let Some((run, point, inputs)) = source else {
            continue;
        };
        let Ok(record) = run.confirmed_response(point, purpose) else {
            continue;
        };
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
                let Some(input) = confirmation(inputs, elem.id, local) else {
                    all_passed = false;
                    continue;
                };
                let check = rectangular_detailed_bond(
                    model,
                    elem,
                    &layout,
                    axis == 0,
                    height_mm,
                    Some(input),
                );
                let failed = check.filter(|c| c.status == RcColumnDsBondStatus::Unsatisfied);
                if let Some(reason) = failed
                    .and_then(|c| c.reason)
                    .or_else(|| input.detailed_bond_failure_basis())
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

/// 壁展開後のモデルと評価点に対応する柱を照査する。採用前の評価点では候補を返す。
pub fn evaluate_columns(
    model: &Model,
    run: &PushoverResult,
    point: &EvaluationPoint,
    adopted: Option<&ColumnInputs>,
    long_term_applied: bool,
    bond_for: &dyn Fn(ElemId) -> RcBondAdoption,
) -> Result<ColumnChecks, String> {
    let record = run.confirmed_response(point, point.purpose)?;
    let gravity_record = long_term_applied
        .then(|| gravity_record(run, point))
        .flatten();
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
    let adjacency = NodeAdjacency::primary_frame(model);
    let walls = sepika_design_jp::secondary::rc_column_shape::ColumnRankWalls::new(model);
    let purpose = match point.purpose {
        EvaluationPurpose::Ds => "Ds部材種別",
        EvaluationPurpose::HoldingCapacity => "保有水平耐力の保証設計",
    };
    for (member, _) in holding_rank_members(model, &model.layers()) {
        if !matches!(
            model.element_section(member).and_then(|s| s.shape.as_ref()),
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
        ) {
            continue;
        }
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
        let mut candidates = Vec::new();
        let mut rank_available = true;
        let mut independently_fd = false;
        let mut unavailable = Vec::new();
        let bond = bond_for(member.id);
        let mut detailed_bonds = [None; 2];
        let positions = sepika_design_jp::secondary::rc_column_shape::rank_positions(model, member);
        for &(position, label) in positions {
            let local = model.member_at_position(member, position);
            let elem = local.as_ref();
            let Some((section, shape)) = model
                .element_section(elem)
                .and_then(|s| Some((s, s.shape.as_ref()?)))
            else {
                rank_available = false;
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
            match &bond {
                RcBondAdoption::Confirmed => {}
                RcBondAdoption::Failed(reason) => {
                    checks.details.push(format!(
                        "{prefix} 付着不適合・設計上FD、Qu採用保留（{reason}）"
                    ));
                    checks.candidates.insert(elem.id, MemberRank::FD);
                }
                RcBondAdoption::Pending(reason) => {
                    checks.details.push(format!(
                        "{prefix} 付着未確認・部材種別とQuの採用保留（{reason}）"
                    ));
                }
            }
            let input = (|| {
                if sepika_design_jp::MemberKind::of_element(elem, model)
                    != sepika_design_jp::MemberKind::Column
                {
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
                    rank_available = false;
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
            let simultaneous_actions = path_directions
                .is_some_and(|path| path.torsion || path.bending_or_shear == [true, true]);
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
                let through_main_bars = matches!(&layout, Ok(None))
                    && confirmation.is_some_and(|input| input.through_main_bars_confirmed());
                let anchored = confirmation.is_some_and(|input| input.spiral_anchorage_confirmed());
                let hinges = confirmation.map_or(RcColumnHinges::Unconfirmed, |input| {
                    input.confirmed_hinges()
                });
                let compression_confirmed =
                    confirmation.is_some_and(|input| input.compression_confirmed());
                let mut detailed_bond_confirmed =
                    confirmation.is_some_and(|input| input.detailed_bond_confirmed());
                let guarantee_exclusion = if !long_term_applied {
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
                        .is_some_and(|axial_n| axial_n.is_finite() && axial_n >= 0.0)
                    {
                        return None;
                    }
                    let (total, gravity) = paired_profiles?;
                    ColumnShearSections::new(total, gravity, axis)
                });
                let actions = current
                    .zip(section_actions.as_ref())
                    .filter(|_| guarantee_exclusion.is_none())
                    .map(|(actions, sections)| RcColumnDsShearActions {
                        max_moment_nmm: actions.max_moment_nmm[axis],
                        max_shear_n: table_shear_n[axis]
                            .map_or(actions.max_shear_n[axis], f64::abs),
                        sections: &[],
                        intervals: &sections.intervals,
                        both_ends_hinged: hinges == RcColumnHinges::BothEnds,
                        circular_spiral_applicable: through_main_bars
                            && anchored
                            && zero_demand(1 - axis)
                            && !simultaneous_actions,
                    });
                let detailed_bond_basis =
                    confirmation.and_then(|input| input.detailed_bond_basis());
                let compression_basis = confirmation.and_then(|input| input.compression_basis());
                let shape_check = walls.evaluate(model, elem, &adjacency, axis);
                let ratio = shape_check
                    .as_ref()
                    .map_err(String::as_str)
                    .and_then(|s| s.ratio());
                let clear_height_reason = ratio.err().map(str::to_owned);
                let mut check = RcColumnDsInput {
                    strong_axis: axis == 0,
                    height_ratio: ratio.ok(),
                    shear_section: shape_check
                        .as_ref()
                        .map_or_else(|_| walls.unresolved_section(elem.id), |s| s.shear_section()),
                    wing_shear_method: model.stress_cfg.rc_wing_shear_method,
                    fc_mpa,
                    hoop_yield_mpa: hoop_yield_mpa.filter(|_| normal_concrete),
                    max_compression_n: resp.rc_column_table_compression_n,
                    table_shear_n: table_shear_n[axis].map(f64::abs),
                    shear_actions: actions,
                    bond_confirmed: detailed_bond_confirmed || bond == RcBondAdoption::Confirmed,
                    continuous_main_bars_without_hinges: through_main_bars
                        && hinges == RcColumnHinges::NeitherEnd,
                    detailed_bond_confirmed: false,
                    compression_confirmed,
                    brittle_confirmed,
                };
                if let Some(bond) = *detailed_bonds[axis].get_or_insert_with(|| {
                    rectangular_detailed_bond(
                        model,
                        member,
                        &layout,
                        axis == 0,
                        clear_height_mm,
                        confirmation,
                    )
                }) {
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
                        checks.details.push(format!(
                        "{prefix} 詳細付着照査の支配段 {edge}第{}段、τD={:.3} N/mm²、Kfb={:.3} N/mm²",
                        layer.layer_index + 1, layer.stress.demand_mpa, layer.stress.capacity_mpa,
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
                let result = match evaluate_rc_column_direction(shape, check) {
                    Ok(result) => result,
                    Err(reason) => {
                        rank_available = false;
                        let line = format!("{prefix} {reason}{hoop_text}");
                        checks.details.push(line.clone());
                        unavailable.push(line);
                        continue;
                    }
                };
                let mut shear = match result.shear {
                    Ok(shear) => format!(
                        "QD={:.1} kN、Qsu={:.1} kN（{}）、n={:.2}、耐力式用M/(Qd)={:.3}、{}",
                        shear.required_n / 1000.0,
                        shear.capacity_n / 1000.0,
                        if circular {
                            "修正荒川min式"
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
                        "引張軸力を含む載荷経路のせん断破壊防止は別途照査".to_owned()
                    }
                    Err(reason) => reason.to_owned(),
                };
                if let (Some(sections), Ok(check)) = (section_actions.as_ref(), result.shear) {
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
                let confirmed = result.confirmed.filter(|&rank| {
                    (adopted.is_some() || matches!(bond, RcBondAdoption::Failed(_)))
                        && (rank == MemberRank::FD
                            || bond == RcBondAdoption::Confirmed
                                && !simultaneous_actions
                                && !result.shear.is_ok_and(|shear| !shear.raw.passes()))
                });
                if simultaneous_actions {
                    shear.push_str("。二方向の曲げ・せん断やねじりを含む載荷経路は別途照査");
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
                    let rank = confirmed.map_or("確定保留".into(), |v| format!("{v:?}"));
                    let table = rank_label(result.candidate);
                    let failure = if check.brittle_confirmed {
                        "、破壊形式によるFD"
                    } else {
                        ""
                    };
                    let notes = confirmation_notes
                        .into_iter()
                        .chain([
                            (confirmed.is_none()
                                && !compression_confirmed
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
                    if let Some(rank) = confirmed.or(result.candidate) {
                        candidates.push(rank);
                    } else {
                        rank_available = false;
                    }
                    independently_fd |= confirmed == Some(MemberRank::FD);
                    if confirmed.is_none() {
                        unavailable.push(format!("{prefix} 部材種別の確定保留、{shear}{suffix}"));
                    }
                } else {
                    for note in confirmation_notes.into_iter().flatten() {
                        shear.push_str(&format!("。{note}"));
                    }
                    checks.details.push(format!("{prefix} {shear}{hoop_text}"));
                    if adopted.is_none()
                        || simultaneous_actions
                        || brittle_confirmed
                        || !result.shear_demand_absent
                            && !result
                                .shear
                                .is_ok_and(|check| check.passes() && check.raw.passes())
                    {
                        unavailable.push(format!("{prefix} {shear}"));
                    }
                }
            }
        }
        if independently_fd {
            checks.candidates.insert(member.id, MemberRank::FD);
        } else {
            checks.unavailable.extend(unavailable);
            if let Some(candidate) = rank_available.then(|| worst_rank(&candidates)).flatten() {
                checks.candidates.insert(member.id, candidate);
            }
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
    let confirmation = confirmation?;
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
                result.controlling_layer.map_or(0., |layer| {
                    layer.stress.demand_mpa / layer.stress.capacity_mpa
                })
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

fn gravity_record<'a>(
    run: &'a PushoverResult,
    point: &EvaluationPoint,
) -> Option<&'a ConfirmedStepResponse> {
    if run.steps.first()?.load_factor != 0.0 {
        return None;
    }
    let mut gravity = point.clone();
    gravity.step = 0;
    run.confirmed_response(&gravity, point.purpose).ok()
}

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
    fn rc_column_pairs_gravity_and_adopted_forces_at_each_side_of_both_runs_breaks() {
        let force_profile = |split_mm, first_q, second_q| FrameForceProfile {
            intervals: vec![
                FrameForceInterval {
                    range_mm: [100.0, split_mm],
                    coefficients_n: [[-100.0, -20.0, 0.0], first_q, [0.0; 3]],
                },
                FrameForceInterval {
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
