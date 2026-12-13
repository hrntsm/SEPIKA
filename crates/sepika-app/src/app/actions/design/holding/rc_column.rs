use super::{holding_rank_members, rc_rank_clear_span};
use crate::app::result_validity::{
    holding_point_at_wall_failure, holding_run_sign, HoldingEvaluationInput, RcColumnConfirmation,
    RcColumnHinges, RcColumnLocalDirection, ResultInputKey,
};
use crate::app::App;
use sepika_core::ids::ElemId;
use sepika_core::material_grade::{
    is_supported_shear_rebar_grade, rc_standard_deformed_rebar_fy, rebar_f_value,
    shear_rebar_yield_strength,
};
use sepika_core::model::{ElementData, MaterialCategory, Model};
use sepika_core::rc_rebar_geom::RectEdge;
use sepika_core::section_shape::{CircleColumnHoopKind, SectionShape};
use sepika_design_jp::secondary::holding_capacity::MemberRank;
use sepika_design_jp::secondary::member_rank::worst_rank;
use sepika_design_jp::secondary::rc_column_ds::{
    evaluate_rc_column_direction, RcColumnDsInput, RcColumnDsShearActions, RcColumnDsShearInterval,
    RcColumnDsShearSection,
};
use sepika_design_jp::secondary::rc_column_ds_bond::{
    check_rc_column_ds_bond, RcColumnDsBondResult, RcColumnDsBondSection, RcColumnDsBondStatus,
};
use sepika_design_jp::ultimate::{RcBondAdoption, RcUltimateBondAxis};
use sepika_element::frame::member_load::FrameForceProfile;
use sepika_solver::nonlinear::pushover::story_response::{
    ConfirmedStepResponse, EvaluationPoint, EvaluationPurpose,
};
use sepika_solver::nonlinear::pushover::{PushoverResult, PushoverSign, RcColumnForceIssue};
use sepika_solver::statics::analysis::SeismicDir;
use std::collections::HashMap;

#[derive(Default)]
pub(super) struct ColumnChecks {
    pub(super) candidates: HashMap<ElemId, MemberRank>,
    pub(super) details: Vec<String>,
    pub(super) unavailable: Vec<String>,
}

impl App {
    pub(crate) fn rc_column_bond_checks(
        &self,
        direction: SeismicDir,
        sign: PushoverSign,
    ) -> HashMap<ElemId, RcBondAdoption> {
        let mut checks = HashMap::new();
        let Some(bundle) = &self.core.scoped.results else {
            return checks;
        };
        let model = &self.core.model;
        let saved_for = |purpose| {
            bundle
                .holding_evaluations
                .iter()
                .find(|saved| {
                    saved.point.direction == direction
                        && saved.point.purpose == purpose
                        && holding_run_sign(&saved.run) == sign
                })
                .filter(|saved| self.holding_evaluation_is_current(saved))
        };
        let ds = saved_for(EvaluationPurpose::Ds);
        let same_point = ds
            .filter(|saved| {
                saved.run.has_brittle_break() || saved.run.rc_wall_shear_break().is_some()
            })
            .map(|saved| {
                saved
                    .other_collapse
                    .as_ref()
                    .map_or(&saved.point, |other| &other.point)
            });
        let qu = saved_for(EvaluationPurpose::HoldingCapacity)
            .filter(|saved| same_point.is_none_or(|point| same_column_point(&saved.point, point)));
        let mut passed = std::collections::HashSet::new();
        for saved in [ds, qu].into_iter().flatten() {
            let point = if saved.other_collapse.is_some() {
                let Ok(Some(other)) = self.earlier_other_collapse_for_run(&saved.run) else {
                    continue;
                };
                &other.point
            } else {
                &saved.point
            };
            let Ok(record) = saved.run.confirmed_response(point, saved.point.purpose) else {
                continue;
            };
            for response in &record.members {
                let Some(elem) = model.element(response.elem) else {
                    continue;
                };
                let Some(section) = model.element_section(elem) else {
                    continue;
                };
                let Some(
                    shape @ (SectionShape::RcColumnRect { .. }
                    | SectionShape::RcColumnCircle { .. }),
                ) = section.shape.as_ref()
                else {
                    continue;
                };
                let height_mm = response
                    .rc_column_actions
                    .map(|a| a.face_positions_mm[1] - a.face_positions_mm[0])
                    .or_else(|| rc_rank_clear_span(model, elem, section).ok());
                let mut all_passed = true;
                for (axis, local) in [RcColumnLocalDirection::Y, RcColumnLocalDirection::Z]
                    .into_iter()
                    .enumerate()
                {
                    let Some(input) = saved.rc_column_confirmation(elem.id, local) else {
                        all_passed = false;
                        continue;
                    };
                    let check = rectangular_detailed_bond(
                        model,
                        elem,
                        shape,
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
}

fn same_column_point(a: &EvaluationPoint, b: &EvaluationPoint) -> bool {
    a.step == b.step && a.run_id == b.run_id && a.input_generation == b.input_generation
}

pub(super) fn evaluate_columns_for_direction(
    app: &App,
    view_dir: SeismicDir,
    adopted_only: bool,
    bond_for: &dyn Fn(ElemId) -> RcBondAdoption,
) -> [ColumnChecks; 2] {
    let model = &app.core.model;
    if !model.sections.iter().any(|section| {
        matches!(
            section.shape,
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
        )
    }) {
        return std::array::from_fn(|_| ColumnChecks::default());
    }
    let storage;
    let evaluation_model = if sepika_core::wall_expand::model_has_wall_plates_to_expand(model) {
        storage = sepika_core::wall_expand::expand_wall_elements(model).0;
        &storage
    } else {
        model
    };
    let source_for = |purpose| {
        let bundle = app.core.scoped.results.as_ref();
        let sign = app.core.analysis_cfg.push_sign;
        let saved = bundle.and_then(|bundle| {
            bundle.holding_evaluations.iter().find(|input| {
                input.point.direction == view_dir
                    && input.point.purpose == purpose
                    && holding_run_sign(&input.run) == sign
            })
        });
        let source = if let Some(saved) = saved {
            app.holding_evaluation_is_current(saved)
                .then_some((&saved.run, &saved.point))
        } else if !adopted_only {
            let key = ResultInputKey::Pushover(view_dir);
            app.require_result_input(key.clone()).ok().and_then(|_| {
                let run = bundle?.pushover_for_dir(view_dir)?;
                if holding_run_sign(run) != sign {
                    return None;
                }
                let point = match purpose {
                    EvaluationPurpose::Ds => run.ds_evaluation.as_ref()?,
                    EvaluationPurpose::HoldingCapacity => run.capacity_evaluation.as_ref()?,
                };
                (point.direction == view_dir
                    && point.input_generation
                        == app.result_input_with_settings(&key, app.core.analysis_cfg))
                .then_some((run, point))
            })
        } else {
            None
        };
        source.map(|(run, point)| (run, point, saved))
    };
    let wall_failure = source_for(EvaluationPurpose::Ds).filter(|(run, _, _)| {
        crate::app::result_validity::validated_shear_step(evaluation_model, run, view_dir)
            .is_ok_and(|failure| failure.is_some())
    });
    [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity].map(|purpose| {
        let source = wall_failure.or_else(|| source_for(purpose));
        source
            .and_then(|(run, selected, saved)| {
                let earlier = app.earlier_other_collapse_for_run(run).ok()?;
                let mut point = if let Some(other) = earlier {
                    std::borrow::Cow::Borrowed(&other.point)
                } else {
                    holding_point_at_wall_failure(evaluation_model, run, selected, selected.purpose)
                        .ok()?
                };
                if point.purpose != purpose {
                    point.to_mut().purpose = purpose;
                }
                let adopted =
                    if purpose == EvaluationPurpose::HoldingCapacity && wall_failure.is_some() {
                        source_for(purpose)
                            .and_then(|(_, _, input)| input)
                            .filter(|input| same_column_point(&input.point, &point))
                    } else {
                        saved.filter(|input| {
                            input.point.purpose == purpose
                                && earlier.map_or(input.point.step, |other| other.point.step)
                                    == point.step
                        })
                    };
                let record = run.confirmed_response(&point, purpose).ok()?;
                let mut checks = evaluate_columns(
                    evaluation_model,
                    run,
                    &point,
                    record,
                    adopted,
                    saved
                        .map_or(app.core.analysis_cfg, |input| input.conditions)
                        .push_apply_long_term,
                    bond_for,
                );
                if adopted_only {
                    for line in &mut checks.details {
                        *line = format!(
                            "全体{:?}方向 run ID {} {line}",
                            point.direction, point.run_id
                        );
                    }
                }
                Some(checks)
            })
            .unwrap_or_default()
    })
}

fn evaluate_columns(
    model: &Model,
    run: &PushoverResult,
    point: &EvaluationPoint,
    record: &ConfirmedStepResponse,
    adopted: Option<&HoldingEvaluationInput>,
    long_term_applied: bool,
    bond_for: &dyn Fn(ElemId) -> RcBondAdoption,
) -> ColumnChecks {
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
    let purpose = match point.purpose {
        EvaluationPurpose::Ds => "Ds部材種別",
        EvaluationPurpose::HoldingCapacity => "保有水平耐力の保証設計",
    };
    for (elem, _) in holding_rank_members(model, &model.layers()) {
        let Some(section) = model.element_section(elem) else {
            continue;
        };
        let Some(shape @ (SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })) =
            section.shape.as_ref()
        else {
            continue;
        };
        let mut prefix = format!(
            "{purpose} step {} 柱 ID {}・断面 {}",
            point.step, elem.id.0, section.name
        );
        if adopted.is_none() {
            prefix.push_str(" 候補（採用未確定）");
        }
        let bond = bond_for(elem.id);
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
                checks.unavailable.push(line);
                continue;
            }
        };
        let current = resp.rc_column_actions;
        let table_shear_n = resp.rc_column_table_shear_n.unwrap_or([None; 2]);
        let clear_height_mm = current
            .map(|actions| actions.face_positions_mm[1] - actions.face_positions_mm[0])
            .or_else(|| clear_height.as_ref().ok().copied());
        let clear_height_reason = clear_height.err().filter(|_| clear_height_mm.is_none());
        let gravity_response = gravity_by_member.get(&elem.id);
        let force_issue = resp
            .rc_column_force_issue
            .or_else(|| gravity_response.and_then(|response| response.rc_column_force_issue));
        let gravity = gravity_response
            .and_then(|r| r.rc_column_actions)
            .filter(|gravity| {
                current
                    .is_some_and(|current| gravity.face_positions_mm == current.face_positions_mm)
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
            .filter(|material| {
                material.category == MaterialCategory::Rebar
                    && is_supported_shear_rebar_grade(&material.name)
            })
            .and_then(|material| {
                let yield_mpa = shear_rebar_yield_strength(Some(material))?;
                (rebar_f_value(&material.name) == Some(yield_mpa)
                    && (!material.name.trim().starts_with("SR") || yield_mpa <= 295.0))
                    .then_some(yield_mpa)
            });
        let circular = matches!(shape, SectionShape::RcColumnCircle { .. });
        let hoop_text = match shape {
            SectionShape::RcColumnCircle { rebar, .. } => match rebar.hoop.kind {
                CircleColumnHoopKind::SingleSpiral => "。帯筋の前提は一重円形スパイラル筋",
                CircleColumnHoopKind::WeldedClosed => "。溶接閉鎖型円形帯筋は別途照査",
                CircleColumnHoopKind::Other => "。円形帯筋の形式が対象外または未特定のため別途照査",
            },
            _ => "",
        };
        let path_directions = current.and_then(|actions| actions.path_directions);
        let zero_demand =
            |axis: usize| path_directions.is_some_and(|path| !path.bending_or_shear[axis]);
        let simultaneous_actions = path_directions
            .is_some_and(|path| path.torsion || path.bending_or_shear == [true, true]);
        let mut candidates = Vec::new();
        let mut rank_available = true;
        let mut independently_fd = false;
        let mut unavailable = Vec::new();

        for axis in 0..2 {
            let direction = if axis == 0 {
                RcColumnLocalDirection::Y
            } else {
                RcColumnLocalDirection::Z
            };
            let prefix = format!("{prefix} 局所{}方向", if axis == 0 { "y" } else { "z" });
            let confirmation =
                adopted.and_then(|input| input.rc_column_confirmation(elem.id, direction));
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
            let through_main_bars =
                confirmation.is_some_and(|input| input.through_main_bars_confirmed());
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
                    .and_then(|material| rc_standard_deformed_rebar_fy(material, rebar.main_dia))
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
                    max_shear_n: table_shear_n[axis].map_or(actions.max_shear_n[axis], f64::abs),
                    sections: &[],
                    intervals: &sections.intervals,
                    both_ends_hinged: hinges == RcColumnHinges::BothEnds,
                    circular_spiral_applicable: through_main_bars
                        && anchored
                        && zero_demand(1 - axis)
                        && !simultaneous_actions,
                });
            let detailed_bond_basis = confirmation.and_then(|input| input.detailed_bond_basis());
            let compression_basis = confirmation.and_then(|input| input.compression_basis());
            let mut check = RcColumnDsInput {
                strong_axis: axis == 0,
                clear_height_mm,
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
            if let Some(bond) = rectangular_detailed_bond(
                model,
                elem,
                shape,
                axis == 0,
                clear_height_mm,
                confirmation,
            ) {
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
                Err(_) if guarantee_exclusion.is_some() => guarantee_exclusion.unwrap().to_owned(),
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
                if let Some((position_mm, section)) = sections.section_at(check.interval_section) {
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
                let rank = confirmed.map_or_else(
                    || {
                        format!(
                            "確定保留（表の候補 {}）",
                            result
                                .candidate
                                .map_or("なし".to_owned(), |rank| format!("{rank:?}"))
                        )
                    },
                    |rank| format!("{rank:?}"),
                );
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
                            "部材種別用のせん断力は材内で一定と確認できないため別途照査".to_owned()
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
                let pt = result
                    .pt_percent
                    .map_or_else(|| "未算定".to_owned(), |value| format!("{value:.3} %"));
                let sigma = result
                    .sigma_over_fc
                    .map_or_else(|| "未算定".to_owned(), |value| format!("{value:.5}"));
                checks.details.push(format!(
                    "{prefix} {rank}、σ0/Fc={sigma}、τu/Fc={tau}、pt={pt}。{shear}{hoop_text}{suffix}",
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
        if independently_fd {
            checks.candidates.insert(elem.id, MemberRank::FD);
        } else {
            checks.unavailable.extend(unavailable);
            if let Some(candidate) = rank_available.then(|| worst_rank(&candidates)).flatten() {
                checks.candidates.insert(elem.id, candidate);
            }
        }
    }
    checks
}

fn rectangular_detailed_bond(
    model: &Model,
    elem: &ElementData,
    shape: &SectionShape,
    strong_axis: bool,
    clear_height_mm: Option<f64>,
    confirmation: Option<&RcColumnConfirmation>,
) -> Option<RcColumnDsBondResult> {
    let SectionShape::RcColumnRect { b, d, rebar } = shape else {
        return None;
    };
    let material = model.element_material(elem)?;
    let confirmation = confirmation?;
    let section = RcColumnDsBondSection {
        clear_span_mm: clear_height_mm?,
        width_mm: *b,
        depth_mm: *d,
        axis: if strong_axis {
            RcUltimateBondAxis::Strong
        } else {
            RcUltimateBondAxis::Weak
        },
        fc_mpa: material.fc?,
        concrete_class: material.concrete_class,
        main_rebar_material: model.element_rebar_material(elem),
        rebar,
    };
    let layers = confirmation.detailed_bond_layers(section);
    if layers.is_empty() {
        return None;
    }
    Some(check_rc_column_ds_bond(section, &layers))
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
