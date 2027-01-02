use super::*;
use sepika_design_jp::{
    rc::RcDesign, CheckKind, CheckOutcome, DesignCheck, DesignCtx, LoadTerm, MemberForcesAt,
    MemberKind,
};
use sepika_element::frame::beam::{BeamElement, MemberForces};
use sepika_solver::statics::linear::linear_static_once;
type Forces = [(ElemId, MemberForces)];

include!("rc_data.rs");
#[path = "rc_column_shear.rs"]
mod rc_column_shear;

fn prepared_rc_check_model() -> Model {
    prepared_rc_frame(true)
}
fn rc_frame_input(comparison_stiffness: bool) -> Model {
    let mut m = super::cmq::seismic_example(false);
    m.stress_cfg.full_span_girder_loads = true;
    if comparison_stiffness {
        m.stress_cfg.rc_frame_stiffness = RcFrameStiffness {
            bending: MiscWallBending::OriginalDepth,
            shear: RcFrameShearArea::BareRectangle,
            exclude_wings_from_column_area: true,
            slit: SlitStiffness::WeightOnly,
        };
        m.stress_cfg.wall_shear_area_method = WallShearAreaMethod::RectangularPlate;
    }
    m
}
fn rc_fiber_frame(comparison_stiffness: bool) -> Model {
    let mut m = rc_frame_input(comparison_stiffness);
    for e in &mut m.elements {
        e.force_regime = ForceRegime::Fiber;
    }
    m
}

#[test]
fn rc大梁の既定は材端別で定着筋未確認をゼロにしない() {
    use sepika_core::model::RcBeamReference;
    let mut m = rc_frame_input(true);
    let id = ElemId(3);
    assert_eq!(m.member_rc_beam_reference(id), None);
    assert_eq!(
        m.resolved_rc_beam_reference(id),
        Some(RcBeamReference::DirectionalHalfSpan {
            slab_tension_area_mm2: [None; 2],
        })
    );
    m.combinations = default_combinations();
    m.ultimate_gravity_combination = Some(0);
    let settings = AnalysisSettings::default();
    prepare_model_for_analysis(&mut m, &settings, None).unwrap();
    let err = sepika_job::compute::compute_pushover(m, settings).unwrap_err();
    assert!(
        err.to_string().contains("定着したスラブ引張筋面積が未確認"),
        "{err}"
    );
}

#[test]
fn 開口雑壁に接する二層の耐震壁だけを初期耐力に採用して水平加力に進む() {
    use sepika_solver::{nonlinear::pushover::PushoverTermination, statics::analysis::SeismicDir};

    let mut m = rc_fiber_frame(true);
    m.combinations = default_combinations();
    m.ultimate_gravity_combination = Some(0);
    let settings = AnalysisSettings {
        push_dir: SeismicDir::Y,
        push_apply_long_term: true,
        push_steps: 100,
        push_use_drift_angle: false,
        push_use_max_disp: true,
        push_max_disp: 0.2,
        ..Default::default()
    };
    prepare_model_for_analysis(&mut m, &settings, None).unwrap();
    let result = sepika_job::compute::compute_pushover(m.clone(), settings).unwrap();
    let expanded = sepika_core::wall_expand::with_wall_elements(&m);
    assert_eq!(result.wall_capacities.len(), 2);
    for (id, capacity) in &result.wall_capacities {
        let wall = &expanded.elements[id.index()];
        assert!(wall.nodes.contains(&NodeId(20)) && wall.nodes.contains(&NodeId(23)));
        assert!(capacity.iter().all(|q| q.is_finite() && *q > 0.));
    }
    assert!(matches!(
        result.termination,
        PushoverTermination::TargetReached
    ));
    assert!(result.steps.last().unwrap().load_factor > 0.);
}

#[test]
fn 全柱梁の長期曲げ省略時も長期軸力と総曲げを保持して断面履歴を分ける() {
    use sepika_solver::statics::analysis::SeismicDir;
    let mut model = rc_fiber_frame(true);
    model.retain_wall_plates(|w| w.openings.is_empty());
    model.secondary_line_weights.clear();
    model.load_cases[0]
        .member
        .retain(|l| l.name != "パラペット");
    model.combinations = default_combinations();
    model.ultimate_gravity_combination = Some(0);
    let mut settings = AnalysisSettings {
        push_dir: SeismicDir::Y,
        push_steps: 50,
        push_use_drift_angle: false,
        push_use_max_disp: true,
        push_max_disp: 0.2,
        ..Default::default()
    };
    assert!(!settings.push_omit_gravity_bending);
    prepare_model_for_analysis(&mut model, &settings, None).unwrap();
    for i in [12, 25] {
        model.nodes[i]
            .restraint
            .set(sepika_core::dof::Dof::Rz, true);
    }
    let run = |cfg| sepika_job::compute::compute_pushover(model.clone(), cfg);
    let full = run(settings).unwrap();
    settings.push_omit_gravity_bending = true;
    let omitted = run(settings).unwrap();
    for (result, omit) in [(&full, false), (&omitted, true)] {
        let identity = result.wall_run.as_ref().unwrap();
        assert!(identity.gravity_applied);
        assert_eq!(identity.gravity_bending_omitted, omit);
        assert_eq!(result.steps[0].load_factor, 0.);
        assert!(result.steps.last().unwrap().load_factor > 0.);
        let initial = &result.confirmed_history.as_ref().unwrap()[0].members;
        let column = initial.iter().find(|r| r.elem == ElemId(28)).unwrap();
        let beam = initial.iter().find(|r| r.elem == ElemId(65)).unwrap();
        assert!(column.axial > 1e5);
        assert!(beam.m_strong > 8e7);
        assert!(beam.shear_strong > 1e4);
        assert_eq!(result.hinges.iter().any(|h| h.step == 0), !omit);
    }
    assert!((full.steps[0].top_disp - omitted.steps[0].top_disp).abs() > 1e-4);
    settings.push_apply_long_term = false;
    assert!(run(settings)
        .unwrap_err()
        .to_string()
        .contains("長期荷重の初期載荷"));
}

fn directional_frame(column_springs: bool) -> (Model, AnalysisSettings) {
    use sepika_solver::statics::analysis::SeismicDir;
    let mut model = rc_frame_input(true);
    model.retain_wall_plates(|wall| wall.openings.is_empty());
    model.secondary_line_weights.clear();
    model.load_cases[0]
        .member
        .retain(|load| load.name != "パラペット");
    model.combinations = default_combinations();
    model.ultimate_gravity_combination = Some(0);
    if column_springs {
        for e in &mut model.elements {
            if e.section.is_some_and(|s| {
                model.sections[s.index()].frame_use == Some(FrameSectionUse::Column)
            }) {
                e.force_regime = ForceRegime::ConcentratedSpring;
            }
        }
    }
    let expanded = sepika_core::wall_expand::with_wall_elements(&model);
    let ids: Vec<_> = model
        .elements
        .iter()
        .filter(|e| {
            model.is_girder(e.id)
                && !sepika_element::frame::beam::is_elastic_wall_girder(&expanded, e)
        })
        .map(|e| e.id)
        .collect();
    drop(expanded);
    for id in ids {
        model.set_member_rc_beam_reference(
            id,
            Some(sepika_core::model::RcBeamReference::DirectionalHalfSpan {
                slab_tension_area_mm2: [Some(0); 2],
            }),
        );
    }
    let settings = AnalysisSettings {
        push_omit_gravity_bending: true,
        push_dir: SeismicDir::Y,
        push_steps: 130,
        push_use_drift_angle: false,
        push_use_max_disp: true,
        push_max_disp: 85.8,
        ..Default::default()
    };
    let report = prepare_model_for_analysis(&mut model, &settings, None).unwrap();
    assert!(report
        .notices
        .iter()
        .any(|s| s.contains("ID 65 ") && s.contains("下端引張") && s.contains("αy用 0.0772%")));
    for i in [12, 25] {
        model.nodes[i]
            .restraint
            .set(sepika_core::dof::Dof::Rz, true);
    }
    (model, settings)
}

#[test]
fn 壁側柱を含む矩形柱の集中ばねで降伏と層せん断力の釣合いを確認する() {
    let (model, settings) = directional_frame(true);
    let result = sepika_job::compute::compute_pushover(model, settings).unwrap();
    let history = result.confirmed_history.as_ref().unwrap();
    for id in [27, 28, 29] {
        assert!(result.hinges.iter().any(|h| h.elem == ElemId(id)
            && h.level == sepika_solver::nonlinear::pushover::HingeLevel::Yield));
    }
    let (i, step) = result
        .steps
        .iter()
        .enumerate()
        .find(|(_, s)| s.base_shear >= 2e6)
        .unwrap();
    let previous = &result.steps[i - 1];
    let fraction = (2e6 - previous.base_shear) / (step.base_shear - previous.base_shear);
    // 加力面の断面を96帯、曲率を80分割した別計算の層間変位。
    for (floor, expected_mm) in [22.61, 17.24].into_iter().enumerate() {
        let dx_mm = previous.story_drifts[floor] - result.steps[0].story_drifts[floor]
            + fraction * (step.story_drifts[floor] - previous.story_drifts[floor]);
        assert!((dx_mm.abs() - expected_mm).abs() < 0.1, "{floor} {dx_mm}");
    }
    let q: f64 = history[i]
        .cuts
        .iter()
        .flat_map(|cut| &cut.forces)
        .filter(|f| matches!(f.elem.0,9..=12 | 26..=29 | 43..=46))
        .map(|f| f.force_n)
        .sum();
    assert!((q - step.base_shear).abs() < 1e-3);
}

#[test]
fn 材端別基準の鉄筋比を通知して基礎梁と大梁の長期荷重を保持する() {
    let (model, settings) = directional_frame(false);
    let result = sepika_job::compute::compute_pushover(model.clone(), settings).unwrap();
    let diagnostics = result.beam_reference_diagnostics(&model);
    for id in [51, 65] {
        let history = result
            .member_history
            .iter()
            .find(|h| h.elem == ElemId(id))
            .unwrap();
        assert_eq!(history.records.len(), result.steps.len());
        assert!(history.records.iter().all(|s| s.beam_reference.is_some()));
        assert!(diagnostics.iter().any(|(d, steps)| !steps.is_empty()
            && d.code == "D03006"
            && d.target == Some(sepika_core::diagnostic::DiagTarget::Member(ElemId(id)))
            && d.contains("確定ステップ")));
    }
    let initial = &result.confirmed_history.as_ref().unwrap()[0].members;
    for id in [51, 65] {
        let beam = initial.iter().find(|r| r.elem == ElemId(id)).unwrap();
        assert!(beam.m_strong.abs() > 1e5 && beam.shear_strong.abs() > 1e3);
    }
    let first = &result.steps[0];
    let pair = result
        .steps
        .windows(2)
        .find(|p| p[0].base_shear < 2e6 && p[1].base_shear >= 2e6)
        .unwrap();
    let fraction = (2e6 - pair[0].base_shear) / (pair[1].base_shear - pair[0].base_shear);
    for (index, expected_mm) in [18.98, 13.00].into_iter().enumerate() {
        let value = |i: usize| pair[i].story_drifts[index] - first.story_drifts[index];
        let drift_mm = (value(0) + fraction * (value(1) - value(0))).abs();
        // 同じ1階せん断力での比較計算との回帰照合。実験精度を示す許容差ではない。
        assert!(
            (drift_mm / expected_mm - 1.).abs() < 0.1,
            "{index} {drift_mm}"
        );
    }
}

fn prepared_rc_frame(comparison_stiffness: bool) -> Model {
    let mut m = rc_frame_input(comparison_stiffness);
    let settings = AnalysisSettings::default();
    let report = prepare_model_for_analysis(&mut m, &settings, None).unwrap();
    build_preparation_result(
        &m,
        &settings,
        &report.panels,
        Ok(sepika_solver::statics::analysis::approximate_period_s(&m)),
        (0, 0),
    )
    .unwrap();
    let mut m = sepika_core::wall_expand::with_wall_elements(&m).into_owned();
    // 剛床の加力位置と階外力を比較元の表示値に固定する。
    set_comparison_load_points(&mut m, &RC_LOAD_POINTS_MM);
    for (axis, name) in [EX_CASE_NAME, EY_CASE_NAME].into_iter().enumerate() {
        let c = m.load_cases.iter_mut().find(|c| c.name == name).unwrap();
        for l in &mut c.nodal {
            l.values[axis] = match l.node.0 {
                12 => 461420.,
                25 => 643490.,
                _ => unreachable!(),
            };
        }
    }
    m
}

#[test]
fn rc例題の耐震壁二枚で地震時負担と長期分を含む正負の安全性を照合する() {
    use sepika_design_jp::{
        joint_wiring::collect_wall_safety_checks,
        wall_check::{WallCheckKind, WallSafetyRoute, WallSafetySettings},
    };
    use sepika_solver::statics::linear::superpose_static;

    let m = prepared_rc_check_model();
    let (_, index) = sepika_core::wall_expand::with_wall_index(&m);
    let [dl, ll, ex] = [DL_CASE_NAME, LL_FRAME_CASE_NAME, EX_CASE_NAME]
        .map(|name| m.load_cases.iter().find(|c| c.name == name).unwrap().id);
    let [g, p, x] = [dl, ll, ex].map(|id| linear_static_once(&m, id).unwrap());
    let gravity = superpose_static(&[(&g, 1.), (&p, 1.)]).unwrap();
    // 解析の長期・地震時成分に基づく設計用せん断力と、配筋から別計算した許容値（kN）。
    for (case, sign, ratios) in [
        ("L+X", 1., [1535.04 / 1988.85, 852.75 / 1680.23]),
        ("L-X", -1., [1523.11 / 1988.85, 794.81 / 1680.23]),
    ] {
        let response = superpose_static(&[(&gravity, 1.), (&x, sign)]).unwrap();
        let checks = collect_wall_safety_checks(
            &m,
            &response.member_forces,
            index.as_ref(),
            case,
            Some(&[(dl, 1.), (ll, 1.), (ex, sign)]),
            WallSafetySettings {
                route: Some(WallSafetyRoute::Route1),
                factor: None,
            },
            Ok(&gravity.member_forces),
        );
        let walls: Vec<_> = checks
            .iter()
            .filter(|r| r.seismic_target && r.kind == WallCheckKind::SafetyShear)
            .collect();
        assert_eq!(walls.len(), 2);
        // 比較元の地震時せん断力は整数kN。長期分は照合条件での回帰値。
        for ((plate, qe_kn, ql_kn), ratio) in [(7, 764., 5.964), (19, 412., 28.973)]
            .into_iter()
            .zip(ratios)
        {
            let row = walls
                .iter()
                .find(|r| r.plate == Some(WallPlateId(plate)))
                .unwrap();
            let wall = m.elements.iter().find(|e| Some(e.id) == row.elem).unwrap();
            let shear_kn = |forces: &Forces| ends(forces, wall)[0][1].abs() / 1e3;
            let qe = shear_kn(&x.member_forces);
            let ql = shear_kn(&gravity.member_forces);
            assert!((qe - qe_kn).abs() < 1., "{plate} QE={qe} kN");
            assert!((ql - ql_kn).abs() < 0.01, "{plate} QL={ql} kN");
            let CheckOutcome::Checked(result) = &row.outcome else {
                panic!("{row:?}")
            };
            assert!(
                (result.ratio() - ratio).abs() < 0.0001,
                "{case} {plate} {result:?}"
            );
        }
    }
}

#[test]
fn rc例題の全長換算と方向別割増で端部応力と検定比を照合する() {
    use sepika_design_jp::{
        design_load::MemberLoadSource, run_member_design_checks_from_saved_response,
        MemberDesignCheckOptions, QdMethod, RcShearAmplification,
    };
    use sepika_solver::statics::linear::superpose_static;
    let m = prepared_rc_check_model();
    let adj = sepika_core::adjacency::NodeAdjacency::primary_frame(&m);
    let roof = member_at(&m, 26, 29);
    let faces = sepika_core::face_distance::girder_column_faces(&m, roof, &adj).unwrap();
    assert_eq!(faces.map(|v| v.unwrap().position_mm), [300., 4700.]);
    let mut raised = m.clone();
    raised.stories.last_mut().unwrap().elevation = Some(8350.);
    raised.stories.last_mut().unwrap().sl_offset_mm = Some(-375.);
    assert!(
        sepika_core::face_distance::girder_column_faces(&raised, roof, &adj)
            .unwrap()
            .iter()
            .all(Result::is_err)
    );
    let get = |name: &str| m.load_cases.iter().find(|c| c.name == name).unwrap().id;
    let dl = get(DL_CASE_NAME);
    let ll = get(LL_FRAME_CASE_NAME);
    let e = member_at(&m, 22, 23);
    let loads = m
        .load_cases
        .iter()
        .filter(|c| [dl, ll].contains(&c.id))
        .flat_map(|c| &c.member)
        .filter(|l| l.elem == e.id)
        .cloned()
        .collect::<Vec<_>>();
    let fixed = sepika_element::frame::member_load::cmq_with_rigid_zone(&m, e, &loads)
        .unwrap()
        .section
        .recover(&[0., 1.])
        .unwrap();
    for ((_, forces), expected) in fixed.at.iter().zip([115.31, 112.31]) {
        assert!(
            (forces[5].abs() / 1e6 - expected).abs() < 0.25,
            "{forces:?}"
        );
    }
    let g = linear_static_once(&m, dl).unwrap();
    let p = linear_static_once(&m, ll).unwrap();
    let gravity = superpose_static(&[(&g, 1.), (&p, 1.)]).unwrap();
    for (i, j, _, [mi, _, mj, qi, qj], _, _) in BEAM_CHECKS {
        let [a, b] = ends(&gravity.member_forces, member_at(&m, i, j));
        for (end, moment, q) in [(a, mi, qi), (b, mj, qj)] {
            assert!(
                (end[5].abs() / 1e6 - moment).abs() < 3.1,
                "{i}-{j} {end:?} {moment}"
            );
            assert!((end[1].abs() / 1e3 - q).abs() < 2.2);
        }
    }
    let mut reference_ends = 0;
    for (axis, name) in [EX_CASE_NAME, EY_CASE_NAME].into_iter().enumerate() {
        let ex = get(name);
        let x = linear_static_once(&m, ex).unwrap();
        for sign in [1., -1.] {
            let y = superpose_static(&[(&g, 1.), (&p, 1.), (&x, sign)]).unwrap();
            let options = MemberDesignCheckOptions {
                term: LoadTerm::Short,
                rc_damage_control: false,
                rc_shear_amplification: [
                    Default::default(),
                    RcShearAmplification {
                        route_two: true,
                        factor: None,
                    },
                ],
                qd_method: QdMethod::Qd2,
                long_member_forces: Some(&gravity.member_forces),
                gravity_load_terms: Some(&[(dl, 1.), (ll, 1.)]),
                rc_beam_qd1_gravity_faces: &gravity.girder_column_face_forces,
                rc_wall_shares: &x.wall_shares,
                rc_column_gravity_face_forces: &gravity.rc_column_face_forces,
                load: MemberLoadSource::Saved(&[(dl, 1.), (ll, 1.), (ex, sign)]),
                rc_beam_qd1_face_forces: &y.girder_column_face_forces,
                rc_column_face_forces: &y.rc_column_face_forces,
                ..Default::default()
            };
            let report =
                run_member_design_checks_from_saved_response(&m, &y.member_forces, &[], &options)
                    .unwrap();
            for (i, j, ..) in BEAM_CHECKS {
                if usize::from(j == i + 1) != axis {
                    continue;
                }
                let id = member_at(&m, i, j).id;
                for side in [false, true] {
                    let target =
                        |elem: ElemId, pos: f64| elem == id && pos != 0.5 && (pos > 0.5) == side;
                    let checks = report
                        .member_checks
                        .iter()
                        .filter(|(e, pos, _)| target(*e, *pos));
                    let reference = report
                        .rc_section_references
                        .iter()
                        .find(|(e, pos, _)| target(*e, *pos));
                    let result = if let Some((_, _, r)) = reference {
                        reference_ends += 1;
                        assert!(checks.clone().any(|(_,_,v)|matches!(v,CheckOutcome::Skipped{reason} if reason.contains("参考検定比"))));
                        assert!(!checks
                            .clone()
                            .any(|(_, _, v)| matches!(v,CheckOutcome::Checked(c) if c.ok())));
                        r
                    } else {
                        checks
                            .filter_map(|(_, _, v)| {
                                if let CheckOutcome::Checked(r) = v {
                                    Some(r)
                                } else {
                                    None
                                }
                            })
                            .find(|r| r.components.iter().any(|c| c.kind == CheckKind::Bending))
                            .unwrap()
                    };
                    for kind in [CheckKind::Bending, CheckKind::Shear] {
                        let component = result.components.iter().find(|c| c.kind == kind).unwrap();
                        if kind == CheckKind::Shear {
                            assert!(component.detail.contains(["n=1.5000", "n=2.0000"][axis]));
                        } else if (i, j, side, sign) == (20, 21, false, -1.) {
                            let mz = component.section.as_ref().unwrap().forces[5].unwrap();
                            assert!((mz.abs() / 1e6 - 503.).abs() < 0.5);
                            let sepika_design_jp::SectionComparison::RcBeamBending {
                                reference_nmm: Some(reference),
                                ..
                            } = component.section.as_ref().unwrap().comparison
                            else {
                                panic!()
                            };
                            assert!((mz.abs() / reference - 0.94).abs() < 0.04);
                            assert!((component.ratio - 0.35232).abs() < 0.0001);
                        }
                    }
                }
            }
            if axis == 1 && sign == 1. {
                let d3 = member_at(&m, 24, 37).id;
                assert!(report.member_checks.iter().any(|(id,_,outcome)|*id==d3 && matches!(outcome,CheckOutcome::Checked(r) if r.components.iter().any(|c|c.kind==CheckKind::Shear && c.detail.contains("n=3.1667") && (c.ratio-0.4549).abs()<0.001))));
            }
        }
    }
    assert_eq!(reference_ends, 0);
}

fn is_wall_girder(i: u32, j: u32) -> bool {
    matches!((i, j), (7, 10) | (20, 23) | (33, 36))
}

fn member_at(m: &Model, i: u32, j: u32) -> &ElementData {
    m.elements
        .iter()
        .find(|e| e.nodes.as_slice() == [NodeId(i), NodeId(j)])
        .unwrap()
}

fn ends(result: &Forces, e: &ElementData) -> [[f64; 6]; 2] {
    let at = &result.iter().find(|(id, _)| *id == e.id).unwrap().1.at;
    let (i, j) = (at.first().unwrap(), at.last().unwrap());
    assert_eq!((i.0, j.0), (0., 1.));
    [i.1, j.1]
}

fn apply_frame_data(m: &mut Model) {
    // 雑壁の寄与は XML の有効 I と準備計算の剛域に含まれる。独立した壁要素は無開口の2枚。
    m.wall_plates.retain(|p| p.openings.is_empty());
    for r in &mut m.wall_regions {
        r.wall_plate_ids
            .retain(|id| m.wall_plates.iter().any(|p| p.id == *id));
    }
    for e in &mut m.elements {
        // 梁天端の差は剛域に反映済み。フレームの応力出力位置は節点。
        e.end_offsets_mm = [[0.; 3]; 2];
        let s = &mut m.sections[e.section.unwrap().index()];
        s.j = 0.;
        s.property_basis.j = PropertyBasis::Supplied;
        s.property_basis.iy = PropertyBasis::Supplied;
        s.property_basis.as_z = PropertyBasis::Supplied;
    }
    for (i, iy, iz) in COLUMNS {
        let sid = member_at(m, i, i + 13).section.unwrap();
        let s = &mut m.sections[sid.index()];
        s.iy = iy;
        s.iz = iz;
        s.as_z = 240000.;
        s.as_y = 240000.;
        s.property_basis.iz = PropertyBasis::Supplied;
        s.property_basis.as_y = PropertyBasis::Supplied;
    }
    let mut nodal = (13..25)
        .chain(26..38)
        .map(|n| {
            NodalLoad::manual(
                NodeId(n),
                [0., 0., if n < 25 { -37400. } else { -18200. }, 0., 0., 0.],
            )
        })
        .collect::<Vec<_>>();
    for (i, j, iy, [ci, cj, qi, qj, _]) in BEAMS {
        let sid = member_at(m, i, j).section.unwrap();
        let s = &mut m.sections[sid.index()];
        s.as_z = match s.depth {
            1000. => 233330.,
            750. => 175000.,
            700. => 163330.,
            650. => 151670.,
            600. => 140000.,
            _ => unreachable!(),
        };
        s.iy = if is_wall_girder(i, j) {
            // XML の値は既に100倍。周辺梁の剛性増大を重ねない。
            assert!((iy / s.iy - 100.).abs() < 0.001);
            s.iy
        } else {
            iy
        };
        let [p, q] = [i, j].map(|n| m.nodes[n as usize].coord);
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let l_mm = dx.hypot(dy);
        let correction_n = (ci + cj) * 1e6 / l_mm;
        for (n, c, q, adj) in [(i, ci, qi, correction_n), (j, cj, qj, -correction_n)] {
            nodal.push(NodalLoad::manual(
                NodeId(n),
                [
                    0.,
                    0.,
                    -q * 1e3 + adj,
                    dy * c * 1e6 / l_mm,
                    -dx * c * 1e6 / l_mm,
                    0.,
                ],
            ));
        }
    }
    m.load_cases.clear();
    for axis in 0..3 {
        let loads = if axis == 2 {
            std::mem::take(&mut nodal)
        } else {
            [(12, 461420.), (25, 643490.)]
                .map(|(n, p)| {
                    let mut v = [0.; 6];
                    v[axis] = p;
                    NodalLoad::manual(NodeId(n), v)
                })
                .to_vec()
        };
        m.load_cases.push(LoadCase {
            id: LoadCaseId(axis as u32),
            name: ["X", "Y", "常時"][axis].into(),
            nodal: loads,
            member: vec![],
            origin: Default::default(),
            kind: Default::default(),
        });
    }
}

fn check_ratios(
    m: &Model,
    e: &ElementData,
    length_mm: f64,
    [mi, mc, mj, qi, qj]: [f64; 5],
    reference: [f64; 5],
) -> [f64; 5] {
    let mut diff = [0.; 5];
    for (k, position) in POSITIONS.into_iter().enumerate() {
        let section = m.member_section_at(e, position).unwrap();
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: length_mm,
            clear_length: Some(length_mm - 600.),
            rebar_material: Some(m.materials[section.rebar_material.unwrap().index()].clone()),
            shear_rebar_material: Some(
                m.materials[section.shear_rebar_material.unwrap().index()].clone(),
            ),
            shear_span: Some((
                mi.abs().max(mc.abs()).max(mj.abs()) * 1e6,
                qi.abs().max(qj.abs()) * 1e3,
            )),
            rc_beam_allows_long_shear_cracking: true,
            ..Default::default()
        };
        // 中央は曲げ単独の照合。中央せん断力は出力にない。
        let force = MemberForcesAt::from_local(
            k as f64 / 2.,
            [0., [qi, 0., qj][k] * 1e3, 0., 0., 0., [mi, mc, mj][k] * 1e6],
        )
        .unwrap();
        let outcome = RcDesign.check(&force, section, &m.materials[0], &ctx);
        let CheckOutcome::Checked(check) = outcome else {
            panic!("{:?} {outcome:?}", e.nodes)
        };
        let ratio = |kind| {
            check
                .components
                .iter()
                .find(|c| c.kind == kind)
                .unwrap()
                .ratio
        };
        diff[k] = (ratio(CheckKind::Bending) - reference[k]).abs();
        if k != 1 {
            let index = 3 + k / 2;
            diff[index] = (ratio(CheckKind::Shear) - reference[index]).abs();
        }
    }
    diff
}

fn record<const N: usize>(max: &mut [f64; N], actual: [f64; N], expected: [f64; N]) {
    for ((d, a), b) in max.iter_mut().zip(actual).zip(expected) {
        assert!(a.is_finite());
        *d = d.max((a.abs() - b).abs());
    }
}

#[test]
fn rc例題の二階梁の表示応力から曲げとせん断の検定比を照合する() {
    let (model, _) = rc_example();
    // 2G4A、C通り 2–3。検定式の差だけを確認するため表示応力を使う。
    let e = member_at(&model, 20, 21);
    let (_, _, _, [mi, mc, mj, qi, qj], ratios, _) = BEAM_CHECKS
        .into_iter()
        .find(|&(i, j, ..)| (i, j) == (20, 21))
        .unwrap();
    let diff = check_ratios(&model, e, 7000., [-mi, mc, -mj, qi, -qj], ratios);
    assert!(diff[..3].iter().all(|d| *d < 0.04), "{diff:?}");
    assert!(diff[3..].iter().all(|d| *d < 0.015), "{diff:?}");
}

#[test]
fn rc例題の左右非対称梁を地震応答から実柱面と内法中央で部材検定する() {
    use sepika_design_jp::{
        design_load::MemberLoadSource, run_member_design_checks_from_saved_response,
        MemberDesignCheckOptions, SectionComparison,
    };
    let (mut input, _) = rc_example();
    input.stress_cfg.wall_shear_area_method = WallShearAreaMethod::RectangularPlate;
    prepare_example(&mut input);
    apply_frame_data(&mut input);
    let m = sepika_core::wall_expand::with_wall_elements(&input);
    let y = linear_static_once(&m, LoadCaseId(1)).unwrap();
    let target = member_at(&m, 29, 30);
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        rc_damage_control: true,
        load: MemberLoadSource::Saved(&[(LoadCaseId(1), 1.)]),
        rc_beam_qd1_face_forces: &y.girder_column_face_forces,
        rc_column_face_forces: &y.rc_column_face_forces,
        ..Default::default()
    };
    let check = |forces: &Forces| {
        run_member_design_checks_from_saved_response(&m, forces, &[], &options)
            .unwrap()
            .member_checks
            .into_iter()
            .filter(|(id, _, _)| *id == target.id)
            .collect::<Vec<_>>()
    };
    let rows = check(&y.member_forces);
    let mut forces = y.member_forces;
    let response = &mut forces
        .iter_mut()
        .find(|(id, _)| *id == target.id)
        .unwrap()
        .1
        .at;
    // B通り RF 1–2 RG4。柱幅600。引張筋は順に下2、下3、上5本、D22、j=556.5 mm。
    let positions = [300. / 7000., 0.5, 6700. / 7000.];
    for (index, pos) in positions.into_iter().enumerate() {
        let section = m.member_section_at(target, POSITIONS[index]).unwrap();
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &section.shape else {
            unreachable!()
        };
        assert_eq!(rebar.main_dia, RebarSize::Standard(D22));
        assert_eq!(rebar.top, [[4], [2], [5]][index]);
        assert_eq!(rebar.bottom, [[2], [3], [4]][index]);
        let local = response.iter().find(|(xi, _)| *xi == pos).unwrap().1;
        let mut accepted = [0; 2];
        for (_, _, outcome) in rows.iter().filter(|(_, xi, _)| *xi == pos) {
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{pos} {outcome:?}")
            };
            for c in &result.components {
                if !matches!(c.kind, CheckKind::Bending | CheckKind::Shear) {
                    continue;
                }
                let details = c.section.as_ref().unwrap();
                assert_eq!(details.forces, local.map(Some));
                match (&c.kind, &details.comparison) {
                    (
                        CheckKind::Bending,
                        SectionComparison::RcBeamBending {
                            allowable_nmm: Some(ma),
                            ..
                        },
                    ) => {
                        assert!(
                            (ma / 1e6 - [147.70575, 221.55862, 369.26437][index]).abs() < 0.001
                        );
                        accepted[0] += 1;
                    }
                    (
                        CheckKind::Shear,
                        SectionComparison::RcShear {
                            demand_n: [Some(q), _],
                            ..
                        },
                    ) => {
                        assert_eq!(*q, local[1].abs());
                        assert!((c.ratio - 0.11804).abs() < 0.0001, "{c:?}");
                        accepted[1] += 1;
                    }
                    _ => panic!("{pos} {details:?}"),
                }
            }
        }
        assert_eq!(accepted, [1, 1], "{pos} {rows:?}");
    }

    // 中央Qの欠落を模擬する。0で補うと検定できたように見える。
    response.iter_mut().find(|(xi, _)| *xi == 0.5).unwrap().1[1] = f64::NAN;
    let missing = check(&forces);
    for pos in positions {
        let expected = if pos == 0.5 {
            "Qyが欠落"
        } else {
            "部材荷重の釣合い"
        };
        assert!(
            missing.iter().any(|(_, xi, row)| *xi == pos
                && matches!(row, CheckOutcome::Skipped{reason} if reason.contains(expected))),
            "{missing:?}"
        );
    }
}

pub(super) fn check_frame(mut input: Model) {
    apply_frame_data(&mut input);
    let m = sepika_core::wall_expand::with_wall_elements(&input);
    assert_eq!(m.elements.len(), 77);
    let [x, y, gravity] = [0, 1, 2].map(|id| linear_static_once(&m, LoadCaseId(id)).unwrap());
    let [matched, matched_shear] = gravity_with_frame_properties(&m, &gravity.disp);
    let mut beam_matched = [0.; 5];
    let mut column_matched = [0.; 7];
    let mut beam_shear_matched = [0.; 5];
    let mut column_shear_matched = [0.; 7];
    let mut ratios_matched = [0.; 5];
    let mut asymmetric = 0;
    let mut beam_l = [0.; 5];
    let mut beam_e = [[0.; 3]; 2];
    let mut ratios = [0.; 5];
    for (i, j, bars, reference, checks, earthquake) in BEAM_CHECKS {
        let e = member_at(&m, i, j);
        let actual = POSITIONS.map(|position| {
            let section = m.member_section_at(e, position).unwrap();
            let Some(SectionShape::RcBeamRect { rebar, .. }) = &section.shape else {
                unreachable!()
            };
            [
                rebar.top[0],
                rebar.top.get(1).copied().unwrap_or(0),
                rebar.bottom[0],
            ]
        });
        assert_eq!(actual, bars, "{i}-{j}");
        assert_ne!(actual[0], actual[1]);
        assert_ne!(actual[1], actual[2]);
        if actual[0] != actual[2] {
            assert!(i >= 26);
            asymmetric += 1;
        }
        let axis = usize::from(j == i + 1);
        let l_mm = m.nodes[j as usize].coord[axis] - m.nodes[i as usize].coord[axis];
        let [ci, cj, qi, qj, m0] = BEAMS
            .iter()
            .find(|(a, b, ..)| (*a, *b) == (i, j))
            .unwrap()
            .3;
        let recover = |result: &Forces| {
            let [u, v] = ends(result, e);
            let adj = (ci + cj) * 1e3 / l_mm;
            let mi = u[5] / 1e6 + ci;
            let mj = v[5] / 1e6 - cj;
            [
                mi,
                m0 + (mi + mj) / 2.,
                mj,
                u[1] / 1e3 + qi - adj,
                v[1] / 1e3 - qj - adj,
            ]
        };
        let forces = recover(&gravity.member_forces);
        let aligned = recover(&matched);
        let aligned_shear = recover(&matched_shear);
        record(&mut beam_shear_matched, aligned_shear, reference);
        record(
            &mut ratios_matched,
            check_ratios(&m, e, l_mm, aligned_shear, checks),
            [0.; 5],
        );
        let [mi, _, mj, _, _] = forces;
        record(&mut beam_matched, aligned, reference);
        let adjacent = matches!((i, j), (4, 7) | (17, 20) | (30, 33));
        if adjacent {
            eprintln!("常時梁 {i}-{j} 合成I {forces:?} 例題I {aligned:?} 例題IとAs {aligned_shear:?} 出力 {reference:?}");
        }
        record(&mut beam_l, forces, reference);
        // 耐震壁に隣接する2通り B–C には壁周辺梁の曲げ剛性差が残る。
        let limit_knm = if adjacent { 3.1 } else { 1.1 };
        assert!(
            (mi.abs() - reference[0]).abs() < limit_knm
                && (mj.abs() - reference[2]).abs() < limit_knm,
            "常時梁 {i}-{j} 解析値 {forces:?} 詳細表示 {reference:?}"
        );
        record(
            &mut ratios,
            check_ratios(&m, e, l_mm, forces, checks),
            [0.; 5],
        );
        let [u, v] = ends(&[&x, &y][axis].member_forces, e);
        record(
            &mut beam_e[axis],
            [u[5] / 1e6, v[5] / 1e6, u[1] / 1e3],
            earthquake,
        );
    }
    assert_eq!(asymmetric, 8);
    let mut column_l = [0.; 7];
    let mut column_e = [[0.; 4]; 2];
    let mut unscaled_x = [0.; 4];
    for (i, count, reference, earthquake) in COLUMN_CHECKS {
        let e = member_at(&m, i, i + 13);
        for position in POSITIONS {
            let section = m.member_section_at(e, position).unwrap();
            let Some(SectionShape::RcColumnRect { rebar, .. }) = &section.shape else {
                unreachable!()
            };
            assert_eq!(rebar.x, [3]);
            assert_eq!(rebar.y, [count]);
        }
        for (result, max) in [
            (&gravity.member_forces, &mut column_l),
            (&matched, &mut column_matched),
            (&matched_shear, &mut column_shear_matched),
        ] {
            let [u, v] = ends(result, e);
            record(
                max,
                [
                    u[0] / 1e3,
                    u[5] / 1e6,
                    v[5] / 1e6,
                    u[1] / 1e3,
                    u[4] / 1e6,
                    v[4] / 1e6,
                    u[2] / 1e3,
                ],
                reference,
            );
        }
        for (axis, result) in [&x, &y].into_iter().enumerate() {
            let [u, v] = ends(&result.member_forces, e);
            let factor = column_design_factor(axis, i);
            let frame = [
                u[0] / 1e3,
                u[5 - axis] / 1e6,
                v[5 - axis] / 1e6,
                u[1 + axis] / 1e3,
            ];
            if axis == 0 {
                record(&mut unscaled_x, frame, earthquake[axis]);
                if factor != 1. {
                    eprintln!(
                        "2通り柱 {:?} X 解析値 {frame:?} 詳細表示 {:?} 割増率 {factor}",
                        e.nodes, earthquake[axis]
                    );
                }
            }
            record(
                &mut column_e[axis],
                frame.map(|f| f * factor),
                earthquake[axis],
            );
        }
    }
    eprintln!("最大絶対差 梁 常時{beam_l:?} 地震{beam_e:?} 検定比{ratios:?} 柱 常時{column_l:?} 地震X割増前{unscaled_x:?} 地震割増後{column_e:?}");
    eprintln!("例題Iによる最大絶対差 梁 常時{beam_matched:?} 柱 常時{column_matched:?}");
    assert!(beam_matched[2] < 1.7);
    assert!(beam_matched
        .into_iter()
        .enumerate()
        .all(|(i, d)| i == 2 || d < 1.));
    assert!(column_matched.into_iter().all(|d| d < 0.9));
    eprintln!("例題I・Asによる最大絶対差 梁 常時{beam_shear_matched:?} 柱 常時{column_shear_matched:?} 検定比{ratios_matched:?}");
    assert!(beam_shear_matched
        .into_iter()
        .chain(column_shear_matched)
        .all(|d| d < 0.55));
    assert!(ratios_matched[..3].iter().all(|d| *d < 0.04));
    assert!(ratios_matched[3..].iter().all(|d| *d < 0.015));
    assert!(beam_l[1] < 1.1);
    assert!(beam_l[3..].iter().all(|d| *d < 1.1));
    assert!(column_l[0] < 1.3);
    assert!(column_l[1..].iter().all(|d| *d < 0.7));
    assert!(beam_e[0][0] < 1.1 && beam_e[0][1] < 2.5 && beam_e[0][2] < 0.9);
    assert!(beam_e[1].iter().all(|d| *d < 0.7));
    assert!(column_e[0].iter().all(|d| *d < 1.1));
    assert!(column_e[1].iter().all(|d| *d < 0.7));
    assert!(ratios[..3].iter().all(|d| *d < 0.04));
    assert!(ratios[3..].iter().all(|d| *d < 0.015));
}

#[test]
fn rc柱の形状条件は増分解析の破壊形式を与えず準備計算で照合する() {
    use sepika_design_jp::secondary::holding_capacity::MemberRank::{FA, FB, FC};
    // 部材種別図 pp.42–44 の内法比、入力図の梁面・開口位置から読んだ内法 [mm]。
    // 各階 A1～D3、X・Yの順。耐震壁端のXには柱単独の表示がない。
    let expected = [
        [(2550, 4.250), (2300, 3.833)],
        [(3350, 5.583), (2300, 3.833)],
        [(2550, 4.250), (2300, 3.833)],
        [(2550, 4.250), (3250, 5.417)],
        [(3350, 5.583), (3250, 5.417)],
        [(2550, 4.250), (3250, 5.417)],
        [(2550, 4.250), (3250, 5.417)],
        [(0, 0.), (2000, 3.333)],
        [(1200, 2.), (2000, 3.333)],
        [(2550, 4.250), (2500, 4.167)],
        [(0, 0.), (2400, 4.)],
        [(1200, 2.), (2400, 4.)],
        [(2400, 4.), (2300, 3.833)],
        [(3200, 5.333), (2300, 3.833)],
        [(2400, 4.), (2300, 3.833)],
        [(2400, 4.), (3100, 5.167)],
        [(3200, 5.333), (3100, 5.167)],
        [(2400, 4.), (3100, 5.167)],
        [(2400, 4.), (3100, 5.167)],
        [(0, 0.), (2000, 3.333)],
        [(1200, 2.), (2000, 3.333)],
        [(2400, 4.), (2300, 3.833)],
        [(0, 0.), (1900, 3.167)],
        [(1200, 2.), (2400, 4.)],
    ];
    let base = rc_frame_input(true);
    for method in [
        RcColumnRankMethod::OpeningEnvelope,
        RcColumnRankMethod::ColumnSide,
    ] {
        let mut m = base.clone();
        m.stress_cfg.rc_column_rank_method = method;
        let settings = AnalysisSettings::default();
        let report = prepare_model_for_analysis(&mut m, &settings, None).unwrap();
        let prep = build_preparation_result(
            &m,
            &settings,
            &report.panels,
            Ok(sepika_solver::statics::analysis::approximate_period_s(&m)),
            (0, 0),
        )
        .unwrap();
        assert_eq!(prep.rc_column_rank_method, method);
        let mut count = 0;
        for (index, pair) in expected.iter().enumerate() {
            let k = index % 12;
            let i = (index + index / 12) as u32;
            let id = member_at(&m, i, i + 13).id;
            for (axis, &(height, ratio)) in pair.iter().enumerate() {
                let mut rows = prep
                    .rc_column_shapes
                    .iter()
                    .filter(|r| r.elem == id && r.axis == axis)
                    .peekable();
                assert!(rows.peek().is_some());
                for row in rows {
                    if height == 0 {
                        assert!(
                            row.shape.as_ref().unwrap_err().contains("耐震壁"),
                            "{row:?}"
                        );
                        continue;
                    }
                    let s = row.shape.as_ref().unwrap();
                    assert_eq!(s.envelope_mm, f64::from(height), "{row:?}");
                    if method == RcColumnRankMethod::OpeningEnvelope {
                        assert_eq!(s.height_mm(), Ok(f64::from(height)));
                        assert_eq!((s.ratio().unwrap() * 1000.).round() / 1000., ratio);
                        let rank = if axis == 0 && matches!(k, 8 | 11) {
                            FB
                        } else {
                            FA
                        };
                        assert_eq!(s.shape_rank(), Some(rank));
                    } else {
                        let (near_mm, depth_mm, rank) = match (index, axis) {
                            (8 | 11 | 20 | 23, 0) => (1200, 1100, FC),
                            (9, 1) => (1200, 1400, FC),
                            (10, 1) => (1500, 1050, FC),
                            (22, 1) => (1000, 1050, FC),
                            (11 | 23, 1) => (1200, 900, FC),
                            _ => (height, 600, FA),
                        };
                        assert_eq!(s.height_mm(), Ok(f64::from(near_mm)), "{row:?}");
                        assert_eq!(s.depth_mm(), f64::from(depth_mm), "{row:?}");
                        assert_eq!(s.shape_rank(), Some(rank), "{row:?}");
                    }
                }
                count += usize::from(height != 0);
            }
        }
        assert_eq!(count, 44);
    }
}

#[test]
fn 柱際の完全スリットは当該端だけを解放し直交方向と反対柱を変えない() {
    use sepika_design_jp::secondary::rc_column_shape::ColumnRankWalls;
    let mut m = rc_frame_input(true);
    prepare_model_for_analysis(&mut m, &AnalysisSettings::default(), None).unwrap();
    let plate = m
        .wall_plates
        .iter()
        .position(|p| p.column_face_nodes(&m) == Some([NodeId(8), NodeId(11)]))
        .unwrap();
    m.wall_plates[plate].slit.column_face[1] = true;
    let m = sepika_core::wall_expand::with_wall_elements(&m);
    let walls = ColumnRankWalls::new(&m);
    let adj = sepika_core::adjacency::NodeAdjacency::primary_frame(&m);
    for (id, axis, h, d) in [
        (11, 0, 3350., 600.),
        (11, 1, 1200., 900.),
        (8, 0, 1200., 1100.),
    ] {
        let shape = walls
            .evaluate(&m, member_at(&m, id, id + 13), &adj, axis)
            .unwrap();
        assert_eq!(shape.height_mm(), Ok(h));
        assert_eq!(shape.depth_mm(), d);
    }
}

#[test]
fn rc柱の平均せん断応力度と表の候補を同一応力で照合し増分解析のfdを除く() {
    use sepika_design_jp::secondary::{
        holding_capacity::MemberRank::{FA, FB, FC},
        rc_column_ds::{evaluate_rc_column_direction, RcColumnDsInput},
        rc_column_shape::ColumnRankWalls,
    };
    // 計算書 pp.36–38、42–44 の柱Q [kN] と σ₀/Fc [千分率]。各方向 A1～D3、0組は壁端。
    let actions = [
        [
            [
                (213, 5),
                (162, 48),
                (214, 4),
                (342, 55),
                (256, 88),
                (349, 58),
                (318, 37),
                (0, 0),
                (498, 35),
                (291, 102),
                (0, 0),
                (504, 189),
            ],
            [
                (247, 0),
                (479, 71),
                (320, 84),
                (128, 32),
                (262, 85),
                (254, 82),
                (171, 29),
                (506, 23),
                (450, 145),
                (241, 2),
                (427, 19),
                (353, 128),
            ],
        ],
        [
            [
                (56, 5),
                (-11, 24),
                (55, 5),
                (216, 27),
                (72, 44),
                (211, 31),
                (227, 20),
                (0, 0),
                (344, 6),
                (38, 40),
                (0, 0),
                (248, 65),
            ],
            [
                (67, 6),
                (364, 35),
                (150, 33),
                (51, 19),
                (155, 44),
                (29, 37),
                (8, 16),
                (199, 13),
                (372, 58),
                (117, 7),
                (372, 8),
                (351, 44),
            ],
        ],
    ];
    // Q/ΣA、1.2Q/ΣA、区分一定幅の断面一次モーメントを多項式積分したQ/As [N/mm²]。
    let expected = [
        ((0, 0, 8), 1.14482759, 1.37379310, 1.58260328),
        ((0, 0, 11), 1.15862069, 1.39034483, 1.60167078),
        ((0, 1, 9), 0.50208333, 0.60250000, 0.83371843),
        ((0, 1, 10), 0.99883041, 1.19859649, 1.32399556),
        ((0, 1, 11), 0.87160494, 1.04592593, 1.03047365),
        ((1, 0, 8), 0.79080460, 0.94896552, 1.09320387),
        ((1, 0, 11), 0.57011494, 0.68413793, 0.78812372),
        ((1, 1, 10), 0.87017544, 1.04421053, 1.15345749),
        ((1, 1, 11), 0.86666667, 1.04000000, 1.02463527),
    ];
    let mut m = prepared_rc_check_model();
    for method in [
        RcColumnRankMethod::ColumnSide,
        RcColumnRankMethod::OpeningEnvelope,
    ] {
        m.stress_cfg.rc_column_rank_method = method;
        let walls = ColumnRankWalls::new(&m);
        let adj = sepika_core::adjacency::NodeAdjacency::primary_frame(&m);
        let mut counts = [0; 3];
        let mut wings = 0;
        for (floor, sets) in actions.iter().enumerate() {
            for (axis, row) in sets.iter().enumerate() {
                for (k, &(q, sigma)) in row.iter().enumerate() {
                    if q == 0 {
                        continue;
                    }
                    let i = (k + 13 * floor) as u32;
                    let e = member_at(&m, i, i + 13);
                    let g = walls.evaluate(&m, e, &adj, axis).unwrap();
                    let shape = m.element_section(e).unwrap().shape.as_ref().unwrap();
                    let evaluate = |wing_shear_method| {
                        evaluate_rc_column_direction(
                            shape,
                            RcColumnDsInput {
                                strong_axis: axis == 0,
                                height_ratio: g.ratio().ok(),
                                shear_section: g.shear_section(),
                                wing_shear_method,
                                shear_conditions: Default::default(),
                                fc_mpa: 21.,
                                hoop_yield_mpa: None,
                                max_compression_n: Some(f64::from(sigma) * 7560.),
                                table_shear_n: Some(f64::from(q).abs() * 1000.),
                                shear_actions: None,
                                bond_confirmed: false,
                                continuous_main_bars_without_hinges: false,
                                detailed_bond_confirmed: false,
                                compression_confirmed: false,
                                brittle_confirmed: false,
                            },
                        )
                        .unwrap()
                    };
                    let base = evaluate(RcWingShearMethod::default());
                    let amplified = evaluate(RcWingShearMethod::Amplified);
                    let rank = if let Some(&(_, gross, amp, energy)) =
                        expected.iter().find(|r| r.0 == (floor, axis, k))
                    {
                        wings += 1;
                        assert!((base.tau_mpa.unwrap() - gross).abs() < 1e-7);
                        assert!((amplified.tau_mpa.unwrap() - amp).abs() < 1e-7);
                        let r = base.elastic_reference.unwrap();
                        assert!((r.tau_mpa - energy).abs() < 1e-7);
                        assert_eq!(amplified.elastic_reference, Some(r));
                        assert_eq!(r.candidate, base.candidate);
                        if method == RcColumnRankMethod::ColumnSide {
                            FC
                        } else if axis == 0 {
                            FB
                        } else {
                            FA
                        }
                    } else {
                        assert_eq!(base, amplified);
                        assert!(base.elastic_reference.is_none());
                        FA
                    };
                    assert_eq!(base.candidate, Some(rank));
                    assert_eq!(amplified.candidate, Some(rank));
                    assert_eq!(base.confirmed, None);
                    counts[match rank {
                        FA => 0,
                        FB => 1,
                        FC => 2,
                        _ => unreachable!(),
                    }] += 1;
                }
            }
        }
        assert_eq!(wings, 9);
        assert_eq!(
            counts,
            if method == RcColumnRankMethod::ColumnSide {
                [35, 0, 9]
            } else {
                [40, 4, 0]
            }
        );
    }
}

#[test]
fn 上下梁スリットでも剛接側の柱は袖壁を実長で含める() {
    use sepika_design_jp::secondary::rc_column_shape::{ColumnRankWalls, ColumnShearSection};
    let mut m = rc_frame_input(true);
    prepare_model_for_analysis(&mut m, &AnalysisSettings::default(), None).unwrap();
    let index = m
        .wall_plates
        .iter()
        .position(|p| p.column_face_nodes(&m) == Some([NodeId(8), NodeId(11)]))
        .unwrap();
    m.wall_plates[index].slit.beam_face = [true; 2];
    m.wall_plates[index].slit.column_face[1] = true;
    let m = sepika_core::wall_expand::with_wall_elements(&m);
    let walls = ColumnRankWalls::new(&m);
    let adj = sepika_core::adjacency::NodeAdjacency::primary_frame(&m);
    let section = |id| {
        walls
            .evaluate(&m, member_at(&m, id, id + 13), &adj, 0)
            .unwrap()
            .shear_section()
    };
    assert_eq!(section(11), ColumnShearSection::Body);
    let ColumnShearSection::WithWings {
        gross_mm2,
        elastic_mm2,
        ..
    } = section(8)
    else {
        panic!()
    };
    assert_eq!(gross_mm2, 435000.);
    assert!((elastic_mm2.unwrap() - 314671.407428).abs() < 1e-5);
}

#[test]
fn rc柱の応力度比と脆性判定を与えた表の照合() {
    use sepika_design_jp::secondary::{
        ds_group::rc_column_type, holding_capacity::MemberRank, rc_column_shape::ColumnRankWalls,
    };
    let mut model = prepared_rc_check_model();
    model.stress_cfg.rc_column_rank_method = RcColumnRankMethod::OpeningEnvelope;
    let m = &model;
    let walls = ColumnRankWalls::new(m);
    let adj = sepika_core::adjacency::NodeAdjacency::primary_frame(m);
    // 1階 D1・D3 のX方向。応力度比と脆性判定だけを部材種別表から与える。
    for (i, axial, shear, brittle, reference) in [
        (9, 0.102, 0.049, false, MemberRank::FA),
        (11, 0.189, 0.066, true, MemberRank::FD),
    ] {
        let e = member_at(m, i, i + 13);
        for position in POSITIONS {
            let section = m.member_section_at(e, position).unwrap();
            let Some(SectionShape::RcColumnRect { rebar, b, d }) = &section.shape else {
                unreachable!()
            };
            let pt = 100. * rebar.x[0] as f64 * rebar.main_dia.area_mm2() / (b * d);
            assert!((pt - 0.322).abs() < 0.001);
            let local = m.member_at_position(e, position);
            let ratio = walls.evaluate(m, &local, &adj, 0).unwrap().ratio().unwrap();
            assert_eq!(rc_column_type(ratio, axial, pt, shear, brittle), reference);
        }
    }
}

// 合成後の面内 I、次にせん断断面積も置換する感度確認。2階は壁の寄与だけで目標値を超え、素断面 I の調整では一致しない。
fn gravity_with_frame_properties(
    m: &Model,
    baseline: &[[f64; 6]],
) -> [Vec<(ElemId, MemberForces)>; 2] {
    use sepika_core::dof::DofMap;
    use sepika_element::{
        behavior::{Ctx, ElementBehavior},
        factory::build_behavior,
    };
    use sepika_math::{
        solver::{make_solver, SolverBackend},
        sparse::assemble_csc,
    };
    use sepika_solver::common::{
        assemble::{add_support_spring_diag, assemble_global_f},
        constraint::Reducer,
    };

    let dofs = DofMap::build(m);
    let reducer = Reducer::build(m, &dofs);
    let rhs = reducer.reduce_f(&assemble_global_f(m, &dofs, LoadCaseId(2)));
    let x_rhs = reducer.reduce_f(&assemble_global_f(m, &dofs, LoadCaseId(0)));
    let mut forces = [vec![], vec![]];
    for (replace, reset_shear) in [(false, false), (true, false), (true, true)] {
        let mut beams = vec![];
        let mut triplets = vec![];
        let mut changed = 0;
        for e in &m.elements {
            let (i, j) = (e.nodes[0].0, e.nodes[1].0);
            let element: Box<dyn ElementBehavior> =
                if replace && e.kind == ElementKind::Beam && is_wall_girder(i, j) {
                    let mut beam = BeamElement::new(e, m);
                    assert!(beam.local_stiffness_cache.get().is_none());
                    beam.iz = BEAMS
                        .iter()
                        .find(|(a, b, ..)| (*a, *b) == (i, j))
                        .unwrap()
                        .2;
                    let area_mm2 = m.element_section(e).unwrap().as_z;
                    assert!((beam.as_y / area_mm2 - 100.).abs() < 1e-9);
                    if reset_shear {
                        beam.as_y = area_mm2;
                    }
                    changed += 1;
                    Box::new(beam)
                } else {
                    build_behavior(e, m)
                };
            let ids = element.global_dofs(&dofs);
            triplets.extend(
                element
                    .tangent_stiffness(&Ctx { model: m })
                    .to_triplets(&ids),
            );
            if e.kind == ElementKind::Beam {
                beams.push((e, element));
            }
        }
        assert_eq!(changed, if replace { 3 } else { 0 });
        add_support_spring_diag(m, &dofs, &mut triplets);
        let k = assemble_csc(dofs.n_active(), triplets);
        let mut solver = make_solver(SolverBackend::DirectSparseCholesky);
        solver.factorize(&reducer.reduce_k(&k)).unwrap();
        let ux = reducer.expand_u(&solver.solve(&x_rhs).unwrap());
        let x_disp = dofs.expand_to_nodes(&ux, m.nodes.len());
        let column = member_at(m, 0, 13);
        let x_column = beams.iter().find(|(e, _)| e.id == column.id).unwrap();
        let x_local: [f64; 12] =
            std::array::from_fn(|i| x_disp[column.nodes[i / 6].index()][i % 6]);
        let moment_knm = x_column.1.recover_forces(&x_local).unwrap().at[0].1[5] / 1e6;
        eprintln!("1階1通りA柱脚 地震X I置換{replace} As置換{reset_shear} {moment_knm} kN·m");
        assert!((moment_knm - 63.).abs() < 1.1);
        let u = reducer.expand_u(&solver.solve(&rhs).unwrap());
        let disp = dofs.expand_to_nodes(&u, m.nodes.len());
        if !replace {
            // 比較用の組立経路を通常の線形解析と全節点で照合する。
            assert!(disp
                .iter()
                .flatten()
                .zip(baseline.iter().flatten())
                .all(|(a, b)| (a - b).abs() < 1e-8));
            continue;
        }
        for (e, element) in beams {
            let u: [f64; 12] = std::array::from_fn(|i| disp[e.nodes[i / 6].index()][i % 6]);
            forces[usize::from(reset_shear)].push((e.id, element.recover_forces(&u).unwrap()));
        }
    }
    forces
}

#[test]
fn rc架構の床と雑壁を残して断面性能と層間変形角と地震時応力を照合する() {
    let mut m = super::cmq::seismic_example(false);
    let prepare = |m: &mut Model| {
        let settings = AnalysisSettings::default();
        let report = prepare_model_for_analysis(m, &settings, None).unwrap();
        let t = sepika_solver::statics::analysis::approximate_period_s(m);
        build_preparation_result(m, &settings, &report.panels, Ok(t), (0, 0)).unwrap()
    };
    assert_eq!(m.slabs.len(), 27);
    assert_eq!(m.secondary_beam_axes().len(), 18);
    let prep = prepare(&mut m);
    let row = |i, j| {
        prep.member_stiffness
            .iter()
            .find(|r| r.elem == member_at(&m, i, j).id)
            .unwrap()
    };
    let beam = row(20, 21);
    assert_eq!(beam.effective_area, Some(450_000.));
    assert!((beam.effective_inertia.unwrap() - 158_398_437_500.).abs() < 0.01);
    assert!((beam.shear_areas_mm2.unwrap()[0] - 314_200.683_668).abs() < 1e-6);
    assert!((row(13, 14).shear_areas_mm2.unwrap()[0] - 368_258.242_712).abs() < 1e-6);
    let column = row(9, 22);
    assert!((column.shear_areas_mm2.unwrap()[1] - 289_066.418_450).abs() < 1e-6);
    assert!((column.shear_areas_mm2.unwrap()[0] - 300_000.).abs() < 1e-6);
    m.stress_cfg.rc_frame_stiffness.bending = MiscWallBending::OriginalDepth;
    let bending_only = prepare(&mut m);
    let side_id = member_at(&m, 10, 23).id;
    let side = bending_only
        .member_stiffness
        .iter()
        .find(|r| r.elem == side_id)
        .unwrap();
    assert_eq!(side.effective_area, Some(427_500.));
    m.stress_cfg
        .rc_frame_stiffness
        .exclude_wings_from_column_area = true;
    let axial = prepare(&mut m);
    let bare = axial
        .member_stiffness
        .iter()
        .find(|r| r.elem == side_id)
        .unwrap();
    assert_eq!(bare.effective_area, Some(360_000.));
    assert_eq!(bare.flexural_inertia_mm4, side.flexural_inertia_mm4);
    assert_eq!(bare.shear_areas_mm2, side.shear_areas_mm2);
    assert_eq!(
        axial
            .member_stiffness
            .iter()
            .find(|r| r.elem == beam.elem)
            .unwrap()
            .effective_area,
        beam.effective_area
    );
    let selected = bending_only
        .member_stiffness
        .iter()
        .find(|r| r.elem == beam.elem)
        .unwrap();
    assert_eq!(selected.shear_areas_mm2, beam.shear_areas_mm2);
    assert_eq!(selected.effective_inertia, Some(33_398_437_500.));
    m.stress_cfg.rc_frame_stiffness.shear = RcFrameShearArea::BareRectangle;
    m.stress_cfg.wall_shear_area_method = WallShearAreaMethod::RectangularPlate;
    let prep = prepare(&mut m);
    assert_eq!(m.wall_plates.len(), 24);
    assert_eq!(prep.rc_frame_stiffness, m.stress_cfg.rc_frame_stiffness);
    let row = |i, j| {
        prep.member_stiffness
            .iter()
            .find(|r| r.elem == member_at(&m, i, j).id)
            .unwrap()
    };
    for (i, j, expected, _) in BEAMS {
        if is_wall_girder(i, j) {
            continue;
        }
        let r = row(i, j);
        let actual = r.flexural_inertia_mm4.unwrap()[0];
        assert!(
            (actual - expected).abs() <= 50_000.,
            "{i}-{j} {actual} {expected}"
        );
    }
    assert_eq!(row(20, 21).shear_areas_mm2, Some([175_000.; 2]));
    for (i, x, y) in COLUMNS {
        let r = row(i, i + 13);
        assert_eq!(r.shear_areas_mm2, Some([240_000.; 2]));
        for (a, b) in r.flexural_inertia_mm4.unwrap().into_iter().zip([x, y]) {
            assert!((a - b).abs() <= 50_000., "{i} {a} {b}");
        }
    }

    set_comparison_load_points(&mut m, &RC_LOAD_POINTS_MM);
    check_seismic_with_walls(&m);
    check_eccentricity_with_walls(&m);
}

fn check_eccentricity_with_walls(m: &Model) {
    use sepika_design_jp::secondary::story_metrics::StoryMetricsCtx;
    use sepika_solver::statics::analysis::SeismicDir;

    let [mut x, mut y] = [EX_CASE_NAME, EY_CASE_NAME].map(|name| {
        let id = m
            .load_cases
            .iter()
            .find(|case| case.name == name)
            .unwrap()
            .id;
        sepika_job::compute::compute_linear_static(m.clone(), id).unwrap()
    });
    let parallel = x.parallel_seismic.as_ref().unwrap().as_ref().unwrap();
    let forces = parallel.story_element_forces[1].1.as_ref().unwrap();
    assert!(forces.iter().any(|(_, q)| q[1].abs() > 4900.));
    assert!(forces.iter().map(|(_, q)| q[1]).sum::<f64>().abs() < 1e-6);

    // 切断力を通り別に独立集計した値。比較元の通常応答による偏心率とは算定条件が異なる。
    for cached in [true, false] {
        if !cached {
            x.story_rigidity.clear();
            y.story_rigidity.clear();
        }
        let ctx = StoryMetricsCtx {
            seismic_x: Some(&x),
            seismic_y: Some(&y),
            ..Default::default()
        };
        for (dir, expected) in [
            (SeismicDir::X, [0.018198, 0.017323]),
            (SeismicDir::Y, [0.004578, 0.070327]),
        ] {
            let metrics = sepika_job::compute_story_metrics(m, dir, &ctx);
            assert_eq!(metrics.len(), 2);
            for (metric, re) in metrics.iter().zip(expected) {
                assert!(
                    (metric.re.as_ref().unwrap() - re).abs() < 1e-6,
                    "{metric:?}"
                );
                assert_eq!(metric.re_ok, Some(true));
                assert_eq!(metric.re_reference, None);
                assert_eq!(metric.fes(), Ok(1.));
            }
        }
    }
}

fn check_seismic_with_walls(m: &Model) {
    let mut expanded = sepika_core::wall_expand::with_wall_elements(m).into_owned();
    for (axis, reference) in [[5137., 5272.], [1674., 2028.]].into_iter().enumerate() {
        let id = LoadCaseId(expanded.load_cases.len() as u32);
        expanded.load_cases.push(LoadCase {
            id,
            name: format!("地震力照合{axis}"),
            nodal: [(12, 461_420.), (25, 643_490.)]
                .map(|(node, force_n)| {
                    let mut forces = [0.; 6];
                    forces[axis] = force_n;
                    NodalLoad::manual(NodeId(node), forces)
                })
                .to_vec(),
            member: vec![],
            origin: Default::default(),
            kind: Default::default(),
        });
        let result = linear_static_once(&expanded, id).unwrap();
        for (k, (h_mm, den)) in [(4000., reference[0]), (3800., reference[1])]
            .into_iter()
            .enumerate()
        {
            let drift_mm = (0..12)
                .map(|n| {
                    let i = 13 * k + n;
                    (result.disp[i + 13][axis] - result.disp[i][axis]).abs()
                })
                .fold(0., f64::max);
            eprintln!("照合 {axis} {k} {}", h_mm / drift_mm);
            assert!((drift_mm * den / h_mm - 1.).abs() < 0.005);
        }
        let mut compared = 0;
        let mut compare = |i: u32, j: u32, component: &str, actual: f64, reference: f64| {
            // C2–D2 の耐震壁上下梁に接続する架構では、上下梁の I・As の差が残る。
            let limit = match (axis, i, j, component) {
                (0, 17, 20, "Mj") => 2.5,
                (0, 4, 17, "N") | (0, 17, 30, "N") => 1.,
                _ => 0.5 + 0.02 * reference,
            };
            let diff = (actual.abs() - reference).abs();
            assert!(
                diff <= limit,
                "方向{axis} {i}–{j} {component} 計算値{actual} 比較元{reference} 差{diff}"
            );
            compared += 1;
        };
        for (i, j, _, _, _, [mi, mj, q]) in BEAM_CHECKS {
            if usize::from(j == i + 1) != axis {
                continue;
            }
            let [u, v] = ends(&result.member_forces, member_at(&expanded, i, j));
            compare(i, j, "Mi", u[5] / 1e6, mi);
            compare(i, j, "Mj", v[5] / 1e6, mj);
            compare(i, j, "Q", u[1] / 1e3, q);
        }
        for (i, _, _, expected) in COLUMN_CHECKS {
            let j = i + 13;
            let [u, v] = ends(&result.member_forces, member_at(&expanded, i, j));
            let [n, mi, mj, q] = expected[axis];
            let factor = column_design_factor(axis, i);
            compare(i, j, "N", factor * u[0] / 1e3, n);
            compare(i, j, "Mi", factor * u[5 - axis] / 1e6, mi);
            compare(i, j, "Mj", factor * v[5 - axis] / 1e6, mj);
            compare(i, j, "Q", factor * u[1 + axis] / 1e3, q);
        }
        assert_eq!(compared, 168);
    }
}

fn column_design_factor(axis: usize, i: u32) -> f64 {
    // 柱の断面算定詳細は2通りの3本が地震時応力割増後の表示。
    match (axis, i) {
        (0, 1) => 1.53,
        (0, 14) => 1.14,
        (0, 4) => 1.28,
        _ => 1.,
    }
}

fn configure_indicators(m: &mut Model) {
    let mut settings = IrregularitySettings {
        ordinary_eccentricity: true,
        gravity_center: GravityCenter::Columns,
        mean_column_drift: true,
        use_added_only: true,
        ..Default::default()
    };
    for (level, layer) in m.layers().iter().enumerate() {
        let b2 = member_at(m, 4 + 13 * level as u32, 17 + 13 * level as u32).id;
        let basis = WallStiffnessBasis::Column {
            element: b2,
            factor: 1.,
        };
        settings.opening_piers.insert(layer.top, basis);
        // 小梁・床上の4区間とD通りの柱際の2区間だけを各層で明示する。
        let mut push = |start_mm, end_mm| {
            settings.walls.push(AdditionalWall {
                story: layer.top,
                start_mm,
                end_mm,
                thickness_mm: 150.,
                stiffness: basis,
            })
        };
        for y in [9800., 12300.] {
            push([10000., y], [15000., y]);
        }
        push([10000., 10800.], [11500., 10800.]);
        push([11500., 10800.], [11500., 12300.]);
        for (a, b) in [(7300., 7750.), (13400., 13700.)] {
            push([15000., a], [15000., b]);
        }
    }
    m.stress_cfg.irregularity = settings;
}

#[test]
fn rc例題の上下二層の腰壁と垂れ壁を柱から切って照合する() {
    use sepika_solver::statics::analysis::Analysis;

    for (cut, method) in [
        (false, SlitStiffness::WeightOnly),
        (true, SlitStiffness::WeightOnly),
        (true, SlitStiffness::Jsca),
    ] {
        let mut m = super::cmq::seismic_example(false);
        m.stress_cfg.rc_frame_stiffness = RcFrameStiffness {
            bending: MiscWallBending::OriginalDepth,
            shear: RcFrameShearArea::BareRectangle,
            exclude_wings_from_column_area: true,
            slit: method,
        };
        m.stress_cfg.wall_shear_area_method = WallShearAreaMethod::RectangularPlate;
        if cut {
            for n in [0, 13] {
                let index = m
                    .wall_plates
                    .iter()
                    .position(|p| {
                        p.boundary_nodes(&m).is_some_and(|nodes| {
                            [n, n + 3, n + 13, n + 16]
                                .iter()
                                .all(|i| nodes.contains(&NodeId(*i)))
                        })
                    })
                    .unwrap();
                m.wall_plates[index].slit.column_face = [true; 2];
            }
        }
        let settings = AnalysisSettings::default();
        let report = prepare_model_for_analysis(&mut m, &settings, None).unwrap();
        let prep = build_preparation_result(
            &m,
            &settings,
            &report.panels,
            Ok(sepika_solver::statics::analysis::approximate_period_s(&m)),
            (0, 0),
        )
        .unwrap();
        assert_eq!(
            (
                m.slabs.len(),
                m.secondary_beam_axes().len(),
                m.wall_plates.len()
            ),
            (27, 18, 24)
        );
        let zone = |i, j| member_at(&m, i, j).rigid_zone.bending_arms_mm();
        assert_eq!(
            zone(0, 13),
            [if cut { [350., 150.] } else { [850., 450.] }, [850., 700.]]
        );
        assert_eq!(
            zone(13, 26)[0],
            if cut { [200., 125.] } else { [700., 425.] }
        );
        let jsca = method == SlitStiffness::Jsca;
        for (i, rigid, before, after, area, factor) in [
            (0, [0., 50.], 354.167, 291.667, 350000., 1.129),
            (13, [0., 137.5], 162.398, 120.148, 227500., 1.81949104658604),
            (26, [75., 150.], 108., 94.5, 210000., 1.329),
        ] {
            let row = prep
                .member_stiffness
                .iter()
                .find(|r| r.elem == member_at(&m, i, i + 3).id)
                .unwrap();
            assert_eq!(zone(i, i + 3)[0], [rigid[usize::from(cut)]; 2]);
            let multiplier = if jsca { factor } else { 1. };
            let inertia = row.effective_inertia.unwrap();
            assert!(
                (inertia / multiplier - if cut { after } else { before } * 1e8).abs() <= 50000.,
                "{i}: {inertia}"
            );
            assert!((row.shear_areas_mm2.unwrap()[0] - area * multiplier / 1.5).abs() < 1e-5);
            if cut {
                assert_eq!(row.effective_area, Some(area));
            }
        }
        if jsca {
            continue;
        }
        // 骨組XMLの代表節点と水平力。再読込時の屋上階の重心差を除く。
        let mut model = sepika_core::wall_expand::with_wall_elements(&m).into_owned();
        set_comparison_load_points(&mut model, &[RC_LOAD_POINTS_MM[0], (25, [7595.9, 7139.7])]);
        let solver = Analysis::prepare(&model).unwrap();
        for (axis, name) in [EX_CASE_NAME, EY_CASE_NAME].into_iter().enumerate() {
            let mut c = model
                .load_cases
                .iter()
                .find(|c| c.name == name)
                .unwrap()
                .clone();
            assert_eq!(c.nodal.len(), 2);
            for load in &mut c.nodal {
                load.values[axis] = match load.node.0 {
                    12 => 461400.,
                    25 => 643500.,
                    _ => unreachable!(),
                };
            }
            let (r, f) = solver.linear_static_with_story_element_forces(&c).unwrap();
            if axis == 0 {
                // 1通りの応力図。両端曲げ [kN·m] とせん断 [kN] の絶対値。
                for (i, j, joined, slit) in [
                    (0, 3, [62., 52., 23.], [45., 44., 18.]),
                    (13, 16, [63., 59., 25.], [52., 53., 21.]),
                    (26, 29, [31., 28., 12.], [28., 27., 11.]),
                    (0, 13, [62., 38., 24.], [45., 30., 18.]),
                    (13, 26, [26., 31., 15.], [22., 28., 13.]),
                ] {
                    let [u, v] = ends(&r.member_forces, member_at(&m, i, j));
                    let reference = if cut { slit } else { joined };
                    for (actual, target) in [u[5] / 1e6, v[5] / 1e6, u[1] / 1e3]
                        .into_iter()
                        .zip(reference)
                    {
                        assert!(
                            (actual.abs() - target).abs() <= 0.5 + 0.02 * target,
                            "{i}-{j} {actual} {target}"
                        );
                    }
                }
            }
            let id = member_at(&m, 0, 13).id;
            let q = f[0]
                .1
                .as_ref()
                .unwrap()
                .iter()
                .find(|(elem, _)| *elem == id)
                .unwrap()
                .1[axis]
                / 1000.;
            let k = q / (r.disp[13][axis] - r.disp[0][axis]);
            let (target_q, target_k) = match (axis, cut) {
                (0, false) => (24., 31.1),
                (0, true) => (18., 22.7),
                _ => (81., 34.1),
            };
            assert!((q - target_q).abs() < 0.7, "{name}: {q}");
            assert!((k - target_k).abs() < 0.12, "{name}: {k}");
        }
    }
}

#[test]
fn rc例題の方立て壁は柱際を含めず開口変更と梁際スリットに追従する() {
    use sepika_design_jp::secondary::story_metrics::opening_piers;
    let mut m = super::cmq::seismic_example(false);
    sepika_core::wall_region_rebuild::rebuild_wall_regions(&mut m);
    let piers = opening_piers(&m);
    assert_eq!(piers.len(), 9, "{piers:?}");
    for (level, layer) in m.layers().iter().enumerate() {
        let mut expected = vec![
            (0., 1400., 5600.),
            (0., 8400., 12600.),
            (10000., 11800., 12700.),
            (15000., 8950., 9900.),
        ];
        if level == 0 {
            expected.push((15000., 2300., 4200.));
        }
        for (x, y0, y1) in expected {
            assert!(piers.iter().any(|p| p.story == layer.top
                && p.start_mm == [x, y0]
                && p.end_mm == [x, y1]
                && p.thickness_mm == 150.));
        }
    }
    let id = piers
        .iter()
        .find(|p| p.start_mm == [15000., 2300.])
        .unwrap()
        .plate;
    m.wall_plates[id.index()].openings[0].width += 100.;
    assert!(opening_piers(&m)
        .iter()
        .any(|p| p.plate == id && p.start_mm == [15000., 2400.]));
    m.wall_plates[id.index()].slit.column_face = [true, true];
    assert_eq!(opening_piers(&m).len(), 9);
    for side in [[true, false], [false, true]] {
        m.wall_plates[id.index()].slit.beam_face = side;
        assert_eq!(opening_piers(&m).len(), 8);
    }
}

#[test]
fn rc例題の方立て壁だけを一層に指定するとその層の壁面方向だけに加算し全階の剛性率に反映する() {
    use sepika_design_jp::secondary::story_metrics::StoryMetricsCtx;
    use sepika_solver::statics::analysis::SeismicDir;
    let mut m = super::cmq::seismic_example(false);
    let run = |m: &mut Model| {
        let report = prepare_model_for_analysis(m, &AnalysisSettings::default(), None).unwrap();
        let responses = [EX_CASE_NAME, EY_CASE_NAME].map(|name| {
            let case = m.load_cases.iter().find(|c| c.name == name).unwrap();
            sepika_job::compute::compute_linear_static(m.clone(), case.id).unwrap()
        });
        (report.notices, responses)
    };
    let (notices, baseline) = run(&mut m);
    assert_eq!(
        notices
            .iter()
            .filter(|n| n.contains("加算条件未指定"))
            .count(),
        2
    );
    let story = m.layers()[0].top;
    m.stress_cfg
        .irregularity
        .opening_piers
        .insert(story, WallStiffnessBasis::UnitArea { n_per_mm3: 0.1 });
    let bytes = rmp_serde::to_vec_named(&m.stress_cfg.irregularity).unwrap();
    m.stress_cfg.irregularity = rmp_serde::from_slice(&bytes).unwrap();
    let (notices, [x, y]) = run(&mut m);
    assert_eq!(
        notices
            .iter()
            .filter(|n| n.contains("加算条件未指定"))
            .count(),
        1
    );
    for (before, after) in baseline.iter().zip([&x, &y]) {
        assert!(before
            .disp
            .iter()
            .flatten()
            .zip(after.disp.iter().flatten())
            .all(|(a, b)| (a - b).abs() < 1e-8));
    }
    let ctx = StoryMetricsCtx {
        seismic_x: Some(&x),
        seismic_y: Some(&y),
        ..Default::default()
    };
    let metrics = sepika_job::compute_story_metrics(&m, SeismicDir::Y, &ctx);
    let first = metrics[0].rigidity_cases.as_ref().unwrap();
    assert_eq!(
        first.bare.stiffness_n_per_mm[0],
        first.added.stiffness_n_per_mm[0]
    );
    assert!(
        (first.added.stiffness_n_per_mm[1] - first.bare.stiffness_n_per_mm[1] - 182250.).abs()
            < 1e-6
    );
    assert_ne!(first.bare.eccentricity.re_y, first.added.eccentricity.re_y);
    let upper = metrics[1].rigidity_cases.as_ref().unwrap();
    assert_eq!(upper.bare, upper.added);
    for metric in metrics {
        let [bare, added] = metric.rs_cases.unwrap();
        assert_ne!(bare, added);
    }
    m.stress_cfg.irregularity.walls.push(AdditionalWall {
        story,
        start_mm: [0., 3000.],
        end_mm: [0., 1200.],
        thickness_mm: 150.,
        stiffness: WallStiffnessBasis::UnitArea { n_per_mm3: 0.1 },
    });
    assert!(
        prepare_model_for_analysis(&mut m, &AnalysisSettings::default(), None)
            .err()
            .unwrap()
            .to_string()
            .contains("重複")
    );
}

#[test]
fn rc例題の剛心と偏心率と剛性率() {
    use sepika_design_jp::secondary::story_metrics::StoryMetricsCtx;
    use sepika_solver::statics::analysis::SeismicDir;
    let mut m = super::cmq::seismic_example(false);
    m.stress_cfg.rc_frame_stiffness = RcFrameStiffness {
        bending: MiscWallBending::OriginalDepth,
        shear: RcFrameShearArea::BareRectangle,
        exclude_wings_from_column_area: true,
        slit: sepika_core::model::SlitStiffness::WeightOnly,
    };
    m.stress_cfg.wall_shear_area_method = WallShearAreaMethod::RectangularPlate;
    configure_indicators(&mut m);
    assert_eq!(m.stress_cfg.irregularity.walls.len(), 12);
    let report = prepare_model_for_analysis(&mut m, &AnalysisSettings::default(), None).unwrap();
    set_comparison_load_points(&mut m, &RC_LOAD_POINTS_MM);
    for count in [5, 4] {
        assert!(report.notices.iter().any(|n| n.contains(&format!(
            "方立て壁{count}区間を認識。偏心率・剛性率に別途加算"
        ))));
    }
    let [x, y] = [EX_CASE_NAME, EY_CASE_NAME].map(|name| {
        let case = m.load_cases.iter().find(|c| c.name == name).unwrap();
        sepika_job::compute::compute_linear_static(m.clone(), case.id).unwrap()
    });
    let ctx = StoryMetricsCtx {
        seismic_x: Some(&x),
        seismic_y: Some(&y),
        ..Default::default()
    };
    // 例題の剛性率を「柱の層間変形角の平均」に設定。数表は重心・剛心がmm、Re・Rsは小数3桁。
    for (dir, rows) in [
        (
            SeismicDir::X,
            [
                [7344., 7346., 7715., 0.001, 0.068, 0.988, 0.945],
                [7158., 7218., 7875., 0.012, 0.126, 1.012, 1.055],
            ],
        ),
        (
            SeismicDir::Y,
            [
                [7086., 7771., 7063., 0.079, 0.003, 0.888, 0.870],
                [6932., 8060., 6702., 0.137, 0.028, 1.112, 1.130],
            ],
        ),
    ] {
        m.stress_cfg.irregularity.use_added_only = true;
        let metrics = sepika_job::compute_story_metrics(&m, dir, &ctx);
        assert_eq!(metrics.len(), 2);
        m.stress_cfg.irregularity.use_added_only = false;
        let envelope = sepika_job::compute_story_metrics(&m, dir, &ctx);
        for ((metric, design), [g, c0, c1, re0, re1, rs0, rs1]) in
            metrics.iter().zip(&envelope).zip(rows)
        {
            let cases = metric.rigidity_cases.as_ref().unwrap();
            let axis = if dir == SeismicDir::X { 1 } else { 0 };
            assert!((cases.gravity_mm[axis] - g).abs() < 5.);
            assert!((cases.bare.center_mm[axis] - c0).abs() < 3.);
            assert!((cases.added.center_mm[axis] - c1).abs() < 3.);
            let bare = &cases.bare.eccentricity;
            let r0 = if axis == 1 {
                bare.re_x.as_ref().unwrap()
            } else {
                bare.re_y.as_ref().unwrap()
            };
            assert!((r0 - re0).abs() < 0.001);
            let r1 = *metric.re.as_ref().unwrap();
            assert!((r1 - re1).abs() < 0.001);
            let [s0, s1] = metric.rs_cases.unwrap();
            assert!((s0 - rs0).abs() < 0.0025 && (s1 - rs1).abs() < 0.0025);
            assert_eq!(metric.rs, Ok(s1));
            assert_eq!(design.re, Ok(r1.max(*r0)));
            assert_eq!(design.rs, Ok(s0.min(s1)));
            assert_eq!(design.fes(), Ok(1.));
        }
    }
    // 比較元の水平剛性図はD2–D3の開口間と柱際の区間を合算して表示する。
    let mut exterior = m.clone();
    exterior
        .stress_cfg
        .irregularity
        .walls
        .retain(|w| w.start_mm[0] == 15000. && w.end_mm[0] == 15000.);
    let metrics = sepika_job::compute_story_metrics(&exterior, SeismicDir::Y, &ctx);
    for (metric, expected) in metrics.iter().zip([198.1, 166.6]) {
        let pair = metric.rigidity_cases.as_ref().unwrap();
        let delta_kn_per_mm =
            (pair.added.stiffness_n_per_mm[1] - pair.bare.stiffness_n_per_mm[1]) / 1000.;
        assert!((delta_kn_per_mm - expected).abs() < 1.);
    }
    // 元の床並進条件では、耐震壁が負担する圧縮力を壁芯に加えた重心と整合する。
    m.stress_cfg.irregularity.gravity_center = GravityCenter::ColumnsAndWalls;
    m.stress_cfg.irregularity.mean_column_drift = false;
    m.stress_cfg.irregularity.use_added_only = true;
    let [x, y] = [EX_CASE_NAME, EY_CASE_NAME].map(|name| {
        let case = m.load_cases.iter().find(|c| c.name == name).unwrap();
        sepika_job::compute::compute_linear_static(m.clone(), case.id).unwrap()
    });
    let ctx = StoryMetricsCtx {
        seismic_x: Some(&x),
        seismic_y: Some(&y),
        ..Default::default()
    };
    for (dir, re, rs) in [
        (SeismicDir::X, [0.077, 0.129], [0.946907, 1.053093]),
        (SeismicDir::Y, [0.093, 0.113], [0.871298, 1.128702]),
    ] {
        let metrics = sepika_job::compute_story_metrics(&m, dir, &ctx);
        assert_eq!(metrics.len(), 2);
        for (i, metric) in metrics.iter().enumerate() {
            let pair = metric.rigidity_cases.as_ref().unwrap();
            let [x, y] = pair.gravity_mm;
            assert!((x - [7838., 7613.][i]).abs() < 3.);
            assert!((y - [7296., 7139.][i]).abs() < 3.);
            assert!((metric.re.as_ref().unwrap() - re[i]).abs() < 0.001);
            // Rsは並進変位と層剛性の別集計。比較元の床並進モデルのRsとは差がある。
            assert!((metric.rs.as_ref().unwrap() - rs[i]).abs() < 1e-6);
        }
    }
    let mut invalid = m.clone();
    let wall = invalid.stress_cfg.irregularity.walls[0].clone();
    invalid.stress_cfg.irregularity.walls.push(wall);
    assert!(
        prepare_model_for_analysis(&mut invalid, &AnalysisSettings::default(), None)
            .err()
            .unwrap()
            .to_string()
            .contains("重複")
    );
    let w = &mut m.stress_cfg.irregularity.walls[0];
    w.start_mm = [15000., 7000.];
    w.end_mm = [11000., 7000.];
    assert!(
        prepare_model_for_analysis(&mut m, &AnalysisSettings::default(), None)
            .err()
            .unwrap()
            .to_string()
            .contains("耐震壁")
    );
}
#[test]
fn rc例題の床と小梁を含む準備計算から大梁の長短期許容値と付着を照合する() {
    use sepika_design_jp::{
        design_load::MemberLoadSource, run_member_design_checks_from_saved_response,
        MemberDesignCheckOptions, QdMethod, RcBeamChecks, RcShearAmplification, SectionComparison,
    };
    use sepika_solver::statics::linear::superpose_static;
    let mut m = prepared_rc_check_model();
    m.rc_beam_long_shear_cracking = BEAM_CHECKS
        .iter()
        .map(|&(i, j, ..)| sepika_core::model::RcBeamLongShearCracking {
            elem: member_at(&m, i, j).id,
        })
        .collect();
    let get = |name: &str| m.load_cases.iter().find(|c| c.name == name).unwrap().id;
    let dl = get(DL_CASE_NAME);
    let ll = get(LL_FRAME_CASE_NAME);
    let g = linear_static_once(&m, dl).unwrap();
    let p = linear_static_once(&m, ll).unwrap();
    let gravity = superpose_static(&[(&g, 1.), (&p, 1.)]).unwrap();
    for comparison in [false, true] {
        let mut n = 0;
        let mut bottom_tension = 0;
        let mut spacing_failures = vec![];
        for (axis, name) in [EX_CASE_NAME, EY_CASE_NAME].into_iter().enumerate() {
            let ex = get(name);
            let x = linear_static_once(&m, ex).unwrap();
            for sign in [0., 1., -1.] {
                let long = sign == 0.;
                let factors = [(dl, 1.), (ll, 1.), (ex, sign)];
                let y = superpose_static(&[(&g, 1.), (&p, 1.), (&x, sign)]).unwrap();
                let opts = MemberDesignCheckOptions {
                    term: if long {
                        LoadTerm::Long
                    } else {
                        LoadTerm::Short
                    },
                    rc_beam_checks: RcBeamChecks {
                        centroid_bending: comparison,
                        three_point_shear: comparison,
                        ..Default::default()
                    },
                    rc_shear_amplification: [
                        Default::default(),
                        RcShearAmplification {
                            route_two: true,
                            factor: None,
                        },
                    ],
                    qd_method: QdMethod::Qd2,
                    long_member_forces: (!long).then_some(&gravity.member_forces),
                    gravity_load_terms: Some(&factors[..2]),
                    rc_beam_qd1_gravity_faces: &gravity.girder_column_face_forces,
                    rc_wall_shares: &x.wall_shares,
                    rc_column_gravity_face_forces: &gravity.rc_column_face_forces,
                    load: MemberLoadSource::Saved(if long { &factors[..2] } else { &factors }),
                    rc_beam_qd1_face_forces: &y.girder_column_face_forces,
                    rc_column_face_forces: &y.rc_column_face_forces,
                    ..Default::default()
                };
                let report =
                    run_member_design_checks_from_saved_response(&m, &y.member_forces, &[], &opts)
                        .unwrap();
                for (i, j, ma_l, qa_l, tau_l, ma_s, qa_s, tau_s) in BEAM_LIMITS {
                    if usize::from(j == i + 1) != axis {
                        continue;
                    }
                    let e = member_at(&m, i, j);
                    let mut rows = report
                        .member_checks
                        .iter()
                        .filter(|(id, _, _)| *id == e.id)
                        .filter_map(|(_, xi, out)| {
                            let CheckOutcome::Checked(r) = out else {
                                return None;
                            };
                            r.components
                                .iter()
                                .any(|c| c.kind == CheckKind::Bending)
                                .then_some((*xi, &r.components))
                        })
                        .collect::<Vec<_>>();
                    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
                    assert_eq!(rows.len(), 3, "{comparison} {i} {j} {sign}");
                    for (k, (xi, parts)) in rows.into_iter().enumerate() {
                        let find = |kind| {
                            report
                                .member_checks
                                .iter()
                                .filter(|(id, p, _)| *id == e.id && *p == xi)
                                .find_map(|(_, _, out)| {
                                    let CheckOutcome::Checked(r) = out else {
                                        return None;
                                    };
                                    r.components.iter().find(|c| c.kind == kind)
                                })
                                .unwrap_or_else(|| panic!("{i} {j} {sign} {k} {kind:?} {parts:?}"))
                        };
                        let section = |kind| find(kind).section.as_ref().unwrap();
                        let SectionComparison::RcBeamBending {
                            reference_nmm,
                            allowable_nmm: Some(adopted),
                            ..
                        } = section(CheckKind::Bending).comparison
                        else {
                            panic!()
                        };
                        // 帳票は壁なし。壁付きの採用値は同じ応力から別に検証する。
                        let ma = reference_nmm.unwrap_or(adopted);
                        let SectionComparison::RcShear {
                            allowable_n: [Some(qa), _],
                            ..
                        } = section(CheckKind::Shear).comparison
                        else {
                            panic!()
                        };
                        let SectionComparison::RcBond {
                            demand_mpa: tau,
                            allowable_mpa: Some(fa),
                            ..
                        } = section(CheckKind::FlexuralBond).comparison
                        else {
                            panic!()
                        };
                        let mz = section(CheckKind::Bending).forces[5].unwrap() / 1e6;
                        let q = section(CheckKind::FlexuralBond).forces[1].unwrap() / 1000.;
                        let at_end = k != 1;
                        let check_diff = |value: f64, printed: f64, bound: f64| {
                            assert!((value - printed).abs() < bound,
                                "{i}-{j} 位置{k} 符号{sign} 照合設定{comparison} 算定値{value} 帳票{printed}");
                        };
                        // 差の上限は例題での回帰監視用。帳票にない長期中央のQ・付着と短期中央のMは除く。
                        if long {
                            check_diff(ma / 1e6, ma_l[k], if comparison { 8.4 } else { 9.6 });
                            if at_end {
                                check_diff(
                                    qa / 1e3,
                                    qa_l[k / 2],
                                    if comparison { 7.4 } else { 42. },
                                );
                                check_diff(tau, tau_l[k / 2], 0.034);
                                if parts.iter().any(|c| {
                                    c.kind == CheckKind::Provision
                                        && c.ratio > 1.
                                        && c.detail.contains("53.50 mm < 59.0 mm")
                                }) {
                                    spacing_failures.push((i, j, k));
                                }
                            }
                        } else {
                            check_diff(qa / 1e3, qa_s[k], if comparison { 24.2 } else { 138. });
                            if at_end && sign == k as f64 - 1. {
                                assert!(mz < 0.);
                                check_diff(ma / 1e6, ma_s[k], if comparison { 4.3 } else { 14.8 });
                                check_diff(tau, tau_s[k], 0.036);
                            } else if at_end && mz > 0. {
                                check_diff(
                                    ma / 1e6,
                                    ma_s[k + 1],
                                    if comparison { 21. } else { 12.6 },
                                );
                                bottom_tension += 1;
                            } else if !at_end {
                                check_diff(tau, tau_s[1], 0.504);
                            }
                        }
                        if (i, j, k) == (32, 33, 1) {
                            // 集中荷重の左右を検討し、地震時にも長期分を残す。
                            let (expected_q, expected_tau) = if long {
                                (-57.891, 0.49993)
                            } else if sign > 0. {
                                (-84.955, 0.73365)
                            } else {
                                (59.367, 0.51268)
                            };
                            assert!((q - expected_q).abs() < 0.001);
                            assert!((tau - expected_tau).abs() < 1e-5);
                        }
                        assert!((find(CheckKind::FlexuralBond).ratio - tau / fa).abs() < 1e-12);
                        for kind in [
                            CheckKind::Bending,
                            CheckKind::Shear,
                            CheckKind::Bond,
                            CheckKind::FlexuralBond,
                        ] {
                            let ratio = if kind == CheckKind::Bending {
                                mz.abs() * 1e6 / ma
                            } else {
                                find(kind).ratio
                            };
                            assert!((0.0..=1.).contains(&ratio), "{i}-{j} {k} {kind:?}");
                        }
                        n += 1;
                    }
                }
            }
        }
        assert_eq!(n, 432);
        assert_eq!(bottom_tension, 58);
        spacing_failures.sort_unstable();
        assert_eq!(
            spacing_failures,
            [(29, 30, 2), (30, 31, 0), (32, 33, 2), (33, 34, 0)]
        );
    }
}

#[test]
fn rc例題の二階壁付き梁と直交袖壁付き柱を実際の検定位置で確認する() {
    use sepika_design_jp::{
        design_load::MemberLoadSource, run_member_design_checks_from_saved_response,
        MemberDesignCheckOptions, QdMethod, SectionComparison,
    };
    use sepika_solver::statics::linear::superpose_static;
    let m = prepared_rc_frame(false);
    let [dl, ll, ex] = [DL_CASE_NAME, LL_FRAME_CASE_NAME, EX_CASE_NAME]
        .map(|name| m.load_cases.iter().find(|c| c.name == name).unwrap().id);
    let [g, p, x] = [dl, ll, ex].map(|id| linear_static_once(&m, id).unwrap());
    let gravity = superpose_static(&[(&g, 1.), (&p, 1.)]).unwrap();
    let check = |sign, damage, method, wall| {
        let y = superpose_static(&[(&g, 1.), (&p, 1.), (&x, sign)]).unwrap();
        let factors = [(dl, 1.), (ll, 1.), (ex, sign)];
        let opts = MemberDesignCheckOptions {
            term: LoadTerm::Short,
            rc_damage_control: damage,
            qd_method: method,
            rc_attached_shear: wall,
            long_member_forces: Some(&gravity.member_forces),
            gravity_load_terms: Some(&factors[..2]),
            rc_beam_qd1_gravity_faces: &gravity.girder_column_face_forces,
            rc_wall_shares: &x.wall_shares,
            rc_column_gravity_face_forces: &gravity.rc_column_face_forces,
            rc_beam_qd1_face_forces: &y.girder_column_face_forces,
            rc_column_face_forces: &y.rc_column_face_forces,
            load: MemberLoadSource::Saved(&factors),
            ..Default::default()
        };
        run_member_design_checks_from_saved_response(&m, &y.member_forces, &[], &opts).unwrap()
    };
    let parts = |r: &sepika_design_jp::MemberDesignCheckReport, i, j, kind| {
        let id = member_at(&m, i, j).id;
        let mut rows = r
            .member_checks
            .iter()
            .filter_map(|(e, x, out)| {
                if *e != id {
                    return None;
                }
                let CheckOutcome::Checked(c) = out else {
                    return None;
                };
                c.components
                    .iter()
                    .find(|v| v.kind == kind)
                    .map(|c| (*x, c.ratio, c.section.as_ref().unwrap().comparison.clone()))
            })
            .collect::<Vec<_>>();
        rows.sort_by(|a, b| a.0.total_cmp(&b.0));
        rows
    };
    let near = |actual: f64, expected: f64| {
        assert!((actual - expected).abs() < 0.0001, "{actual} ≠ {expected}")
    };
    let a = check(1., true, QdMethod::Min, false);
    let beam = parts(&a, 21, 24, CheckKind::Bending);
    assert_eq!(beam.len(), 3);
    let SectionComparison::RcBeamBending {
        demand_nmm,
        allowable_nmm: Some(ma),
        reference_nmm: Some(bare),
        ..
    } = beam[0].2
    else {
        panic!()
    };
    near(demand_nmm / 1e6, 217.834);
    near(ma / 1e6, 389.42836);
    near(demand_nmm / bare, 1.6015);
    near(beam[0].1, 0.55937);
    near(parts(&a, 21, 24, CheckKind::Shear)[2].1, 0.98582);
    let c3 = parts(&a, 8, 21, CheckKind::AxialBending);
    assert_eq!(c3.len(), 4);
    near(c3[3].1, 1.26792);
    let SectionComparison::RcBiaxial { wall_ratio, .. } = c3[3].2 else {
        panic!()
    };
    near(wall_ratio, 1.26792);
    let d3 = parts(&a, 11, 24, CheckKind::AxialBending);
    assert_eq!(d3.len(), 4);
    near(d3[2].1, 0.35259);
    near(d3[3].1, 0.38130);
    let reverse = check(-1., true, QdMethod::Min, true);
    near(
        parts(&reverse, 11, 24, CheckKind::AxialBending)[3].1,
        0.97062,
    );
    near(parts(&reverse, 21, 24, CheckKind::Bending)[2].1, 0.53904);
    for (method, b, c, d) in [
        (QdMethod::Qd1, 0.70350, 2.18406, 1.97640),
        (QdMethod::Qd2, 0.44400, 0.38319, 0.30344),
        (QdMethod::Min, 0.44400, 0.38319, 0.30344),
    ] {
        let report = check(1., false, method, true);
        near(parts(&report, 21, 24, CheckKind::Shear)[2].1, b);
        near(parts(&report, 8, 21, CheckKind::Shear)[0].1, c);
        near(parts(&report, 11, 24, CheckKind::Shear)[0].1, d);
    }
}

#[test]
fn rc例題の二十四柱で長短期の段差両面と最低地震力と付着を照合する() {
    use sepika_design_jp::{
        design_load::MemberLoadSource, run_member_design_checks_from_saved_response,
        MemberDesignCheckOptions, QdMethod, RcColumnChecks, RcShearAmplification,
        SectionComparison,
    };
    use sepika_solver::statics::linear::superpose_static;
    let m = prepared_rc_check_model();
    let [dl, ll, ex, ey] = [DL_CASE_NAME, LL_FRAME_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME]
        .map(|name| m.load_cases.iter().find(|c| c.name == name).unwrap().id);
    let [g, p, x, y] = [dl, ll, ex, ey].map(|id| linear_static_once(&m, id).unwrap());
    let gravity = superpose_static(&[(&g, 1.), (&p, 1.)]).unwrap();
    for (id, action, sign, proportional, snow) in [
        (ex, &x, 0., false, false),
        (ex, &x, 1., false, false),
        (ex, &x, -1., true, false),
        (ey, &y, 1., true, false),
        (ey, &y, -1., false, false),
        (ex, &x, 1., false, true),
    ] {
        let response = superpose_static(&[(&g, 1.), (&p, 1.), (action, sign)]).unwrap();
        let terms = [(dl, 1.), (ll, 1.), (id, sign)];
        let long = sign == 0.;
        let opts = MemberDesignCheckOptions {
            term: if long {
                LoadTerm::Long
            } else {
                LoadTerm::Short
            },
            load: MemberLoadSource::Saved(if long { &terms[..2] } else { &terms }),
            rc_column_checks: RcColumnChecks {
                proportional,
                uniaxial_sum: true,
            },
            heavy_snow_zone: snow,
            rc_wall_shares: &action.wall_shares,
            rc_shear_amplification: [
                Default::default(),
                RcShearAmplification {
                    route_two: false,
                    factor: Some(2.),
                },
            ],
            rc_damage_control: false,
            qd_method: QdMethod::Qd2,
            gravity_load_terms: Some(&terms[..2]),
            long_member_forces: (!long).then_some(&gravity.member_forces),
            rc_column_gravity_face_forces: &gravity.rc_column_face_forces,
            rc_column_face_forces: &response.rc_column_face_forces,
            rc_beam_qd1_gravity_faces: &gravity.girder_column_face_forces,
            rc_beam_qd1_face_forces: &response.girder_column_face_forces,
            ..Default::default()
        };
        let report =
            run_member_design_checks_from_saved_response(&m, &response.member_forces, &[], &opts)
                .unwrap();
        for (i, ..) in COLUMN_CHECKS {
            let column = member_at(&m, i, i + 13).id;
            let rows = report.member_checks.iter().filter(|r| r.0 == column);
            if snow {
                if i == 1 {
                    assert!(rows.clone().any(|r|matches!(&r.2,CheckOutcome::Skipped{reason} if reason.contains("多雪区域"))));
                }
                continue;
            }
            let mut checked = 0;
            for (_, xi, check) in rows {
                let CheckOutcome::Checked(r) = check else {
                    panic!("柱{i} {xi} {check:?}")
                };
                let extra = !long && id == ex && [1, 4, 14].contains(&i);
                let count = 1 + usize::from(extra);
                assert_eq!(
                    r.components
                        .iter()
                        .filter(|c| c.kind == CheckKind::AxialBending
                            && c.detail.contains("曲げ比の和 "))
                        .count(),
                    count,
                    "柱{i} {xi}"
                );
                assert_eq!(
                    r.components
                        .iter()
                        .filter(|c| c.kind == CheckKind::FlexuralBond)
                        .count(),
                    2 * count
                );
                assert_eq!(
                    r.components
                        .iter()
                        .filter(|c| c.kind == CheckKind::Shear && c.detail.contains("最低地震力"))
                        .count(),
                    count - 1
                );
                for c in &r.components {
                    let section = c.section.as_ref().unwrap();
                    match section.comparison {
                        SectionComparison::RcShear { demand_n, .. }
                            if extra
                                && proportional
                                && c.detail.contains("最低地震力")
                                && i == 1 =>
                        {
                            assert!((demand_n[0].unwrap() / 1000. - 45.).abs() < 1.);
                        }
                        SectionComparison::RcBiaxial { wall_ratio, .. }
                            if id == ey && i == 10 && *xi < 0.2 && sign < 0. =>
                        {
                            assert!(wall_ratio > 1.2 && c.ratio >= wall_ratio);
                            assert!(c.detail.contains("曲げ比の和 0.64"));
                        }
                        _ => {}
                    }
                }
                checked += 1;
            }
            assert_eq!(checked, 4, "柱{i}");
        }
    }
}

#[test]
fn rc例題の梁上下と直交袖壁は定着側にだけ壁筋とコンクリートを持つ() {
    use sepika_element::{factory::StrengthBasis, frame::fiber::FiberBeam};
    let mut m = prepared_rc_frame(false);
    let areas = |m: &Model, pair: [u32; 2]| {
        let expanded = sepika_core::wall_expand::with_wall_elements(m);
        let mut elem = expanded
            .elements
            .iter()
            .find(|e| e.nodes.as_slice() == pair.map(NodeId))
            .unwrap()
            .clone();
        let section = |e: &ElementData| {
            let beam = FiberBeam::try_for_member(
                e,
                &expanded,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
            )
            .unwrap();
            [0, 1].map(|end| {
                let gp = &beam.gauss_points[end];
                let area = |tag| {
                    gp.section
                        .fibers
                        .iter()
                        .filter(|f| f.material == tag)
                        .map(|f| f.area)
                        .sum::<f64>()
                };
                [area(4), area(3)]
            })
        };
        let a = section(&elem);
        elem.nodes.reverse();
        let r = section(&elem);
        assert_eq!(a, [r[1], r[0]]);
        a
    };
    let col = areas(&m, [11, 24]);
    let beam = areas(&m, [21, 24]);
    for [ac, as_] in col.into_iter().chain(beam) {
        assert!(ac > 0.);
        assert!((as_ / ac - 71.33 / (150. * 150.)).abs() < 1e-8);
    }
    m.wall_plates[9].slit.column_face = [true, false];
    m.wall_plates[21].slit.column_face = [true, false];
    let cut = areas(&m, [21, 24]);
    assert_eq!(cut[0], [0., 0.]);
    assert_eq!(cut[1], beam[1]);
    m.wall_plates[9].slit.beam_face = [true, false];
    let one = areas(&m, [11, 24]);
    assert!(one[0][0] > 0. && one[0][0] < col[0][0]);
    assert_eq!(one[1], col[1]);
    m.wall_plates[11].slit.beam_face = [true, false];
    assert_eq!(areas(&m, [11, 24])[0], [0., 0.]);
}

fn rc_incremental_frame() -> Model {
    let mut m = rc_fiber_frame(false);
    m.combinations = default_combinations();
    m.ultimate_gravity_combination = Some(0);
    let settings = AnalysisSettings::default();
    let report = prepare_model_for_analysis(&mut m, &settings, None).unwrap();
    let prep = build_preparation_result(
        &m,
        &settings,
        &report.panels,
        Ok(sepika_solver::statics::analysis::approximate_period_s(&m)),
        (0, 0),
    )
    .unwrap();
    assert!(prep.is_ready());
    for i in [12, 25] {
        m.nodes[i].restraint.set(sepika_core::dof::Dof::Rz, true);
    }
    m
}

#[test]
fn rc例題の無載荷からの初回増分と線形弾性の層間変位を比較する() {
    use sepika_solver::{
        nonlinear::pushover::PushoverSign::{Negative, Positive},
        statics::analysis::SeismicDir::{X, Y},
    };
    let m = rc_incremental_frame();
    let work = sepika_core::wall_expand::with_wall_elements(&m);
    // 逆符号では重力なしの壁脚に引張が生じ、耐力の適用範囲から外れる。
    for (axis, name, dir, sign) in [
        (0, EX_CASE_NAME, X, Positive),
        (1, EY_CASE_NAME, Y, Negative),
    ] {
        let case = work.load_cases.iter().find(|c| c.name == name).unwrap();
        let u = linear_static_once(&work, case.id).unwrap().disp;
        let linear_mm = [u[12][axis], u[25][axis] - u[12][axis]];
        let cfg = AnalysisSettings {
            push_apply_long_term: false,
            push_dir: dir,
            push_sign: sign,
            push_steps: 100,
            push_use_drift_angle: false,
            push_use_max_disp: true,
            push_max_disp: 0.1,
            ..Default::default()
        };
        let r = sepika_job::compute::compute_pushover_signed(m.clone(), cfg, sign).unwrap();
        let step = &r.steps[0];
        assert!((step.load_factor.abs() - 0.01).abs() < 1e-10);
        for (i, linear) in linear_mm.into_iter().enumerate() {
            let ratio = (step.story_drifts[i] / (step.load_factor * linear)).abs();
            assert!(
                (ratio - 1.).abs() < 0.005,
                "{dir:?} 層{} 変位比 {ratio}",
                i + 1
            );
        }
    }
}

#[test]
#[ignore = "4方向で圧縮限界まで増分解析を行う長時間の照合"]
fn rc例題の壁付きファイバーで長期後の四方向を同じ一階せん断力で比較する() {
    use sepika_solver::{
        nonlinear::pushover::{
            HingeLevel,
            PushoverSign::{Negative, Positive},
            PushoverTermination,
        },
        statics::analysis::SeismicDir::{X, Y},
    };
    let m = rc_incremental_frame();
    let settings = AnalysisSettings::default();
    let cases = [
        (
            X,
            Positive,
            [(1203.8, [0.57, 0.47]), (3000., [2.2202, 1.4556])],
        ),
        (
            X,
            Negative,
            [(1013.4, [0.48, 0.39]), (3000., [2.1790, 1.4434])],
        ),
        (
            Y,
            Positive,
            [(813.1, [0.87, 0.48]), (3000., [8.7479, 3.7905])],
        ),
        (
            Y,
            Negative,
            [(835.2, [0.90, 0.50]), (3000., [9.3547, 3.5010])],
        ),
    ];
    std::thread::scope(|scope| {
        for (dir, sign, references) in cases {
            let m = m.clone();
            scope.spawn(move || {
                let cfg = AnalysisSettings {
                    push_apply_long_term: true,
                    push_dir: dir,
                    push_sign: sign,
                    push_steps: 100,
                    push_use_drift_angle: false,
                    push_use_max_disp: true,
                    push_max_disp: 80.,
                    ..settings
                };
                let r = sepika_job::compute::compute_pushover_signed(m, cfg, sign).unwrap();
                let last = r.steps.last().unwrap();
                let first = r.hinges.iter().find(|h| h.level == HingeLevel::Yield);
                eprintln!(
                    "{dir:?} {sign:?} {:?} Q={} kN, 初回降伏={first:?}",
                    r.termination,
                    last.base_shear / 1000.
                );
                for (load_kn, reference_mm) in references {
                    let pair = r
                        .steps
                        .windows(2)
                        .find(|s| s[1].base_shear.abs() >= load_kn * 1000.)
                        .unwrap();
                    let t = (load_kn * 1000. - pair[0].base_shear.abs())
                        / (pair[1].base_shear.abs() - pair[0].base_shear.abs());
                    for (i, reference) in reference_mm.into_iter().enumerate() {
                        let d0 = pair[0].story_drifts[i];
                        let disp = (d0 + t * (pair[1].story_drifts[i] - d0)
                            - r.steps[0].story_drifts[i])
                            .abs();
                        eprintln!(
                            "{dir:?}{sign:?} {}階 {load_kn} kN 層間変位 {disp} mm 比較元 {reference} mm",
                            i + 1
                        );
                        assert!(disp.is_finite() && disp > 0.);
                    }
                }
                assert!(matches!(
                    r.termination,
                    PushoverTermination::ConcreteCompressionLimit { .. }
                ));
            });
        }
    });
}
