#[path = "../../sepika-design-jp/tests/fixtures/rc_column_long_term_shear_model.rs"]
mod input;

#[allow(dead_code)]
#[path = "../../sepika-design-jp/tests/fixtures/rc_beam_asymmetric_model.rs"]
mod beam_input;
#[path = "../../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_model.rs"]
mod column_input;

use input::{distributed, COLUMN, LENGTH_MM};
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::{FrameSectionUse, MemberLoad, MemberLoadKind, Model, NodalLoad, Section};
use sepika_core::section_shape::{RebarSize, SectionShape};
use sepika_design_jp::{
    run_member_design_checks_from_saved_response, CheckComponent, CheckKind, CheckOutcome,
    MemberDesignCheckOptions, MemberDesignCheckReport, QdMethod,
};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::analysis::Analysis;
use sepika_solver::statics::linear::{RcColumnFaceEnds, RcColumnFaceForce, StaticOnce};

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];

fn model(circle: bool, inner_peak: bool) -> Model {
    input::model(
        column_input::column_model(circle, 0.0),
        beam_input::section(300.0, 600.0, 19.0, &[3], &[3]),
        inner_peak,
    )
}

fn alpha_model(circle: bool, tip_moment_nmm: f64) -> Model {
    let mut model = model(circle, false);
    let section = &mut model.sections[0];
    let mut shape = section.shape.take().unwrap();
    let main_dia = RebarSize::DiameterMm(29.0);
    match &mut shape {
        SectionShape::RcColumnRect { rebar, .. } => rebar.main_dia = main_dia,
        SectionShape::RcColumnCircle { rebar, .. } => {
            rebar.main_dia = main_dia;
            rebar.count = 16;
        }
        other => panic!("{other:?}"),
    }
    *section = Section {
        material: section.material,
        rebar_material: section.rebar_material,
        shear_rebar_material: section.shear_rebar_material,
        frame_use: section.frame_use,
        ..shape.to_section(section.id, section.name.clone())
    };
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [25_000.0, 0.0, 0.0, 0.0, tip_moment_nmm, 0.0],
    )];
    model.load_cases[0].member = vec![distributed(X, 0.0, LENGTH_MM, 60.0, 60.0)];
    model
}

fn specify_oblique_joint_zones(model: &mut Model) {
    use sepika_core::model::ZoneSource;
    use sepika_element::frame::beam::auto_rigid_zones;
    // フェース照査の対象となる45度接合では、自動判定できない両材の接合端に
    // 従来の試験の剛域長（せい600 mmの半分から150 mmを控除）を両方向に指定する。
    for i in 0..model.elements.len() {
        let elem = &model.elements[i];
        assert_eq!(elem.nodes[0], NodeId(0));
        let auto = auto_rigid_zones(model, elem.id, &Default::default());
        assert_eq!(auto.source_i, ZoneSource::RequiresManual);
        let zone = &mut model.elements[i].rigid_zone;
        zone.source_i = ZoneSource::Manual;
        zone.length_i = 150.;
    }
}

fn analyze(model: &mut Model) -> StaticOnce {
    sepika_job::prepare_model_for_analysis(model, &Default::default(), None).unwrap();
    let combo = &model.combinations[0];
    Analysis::prepare(model)
        .unwrap()
        .linear_combination(combo)
        .unwrap()
}

fn assert_preparation_rejects_clear_height(model: &mut Model, expected: &str) {
    let error = match sepika_job::prepare_model_for_analysis(model, &Default::default(), None) {
        Ok(_) => panic!("RC柱の内法高さを確認できないモデルは準備計算で停止する"),
        Err(error) => error,
    };
    let message = format!("{error:?}");
    assert!(
        message.contains("RC柱の内法高さを確認できません"),
        "{message}"
    );
    assert!(message.contains("部材 ID 0"), "{message}");
    assert!(message.contains(expected), "{message}");
}

fn check(model: &Model, solved: &StaticOnce) -> Vec<(f64, CheckOutcome)> {
    column_section_checks(check_report(model, solved))
}

fn column_section_checks(report: MemberDesignCheckReport) -> Vec<(f64, CheckOutcome)> {
    report
        .member_checks
        .into_iter()
        .filter(|(id, _, _)| *id == COLUMN)
        .filter(|(_, _, row)| row.rc_column_slenderness_reason().is_none())
        .map(|(_, xi, outcome)| (xi, outcome))
        .collect()
}

fn check_report(model: &Model, solved: &StaticOnce) -> MemberDesignCheckReport {
    run_member_design_checks_from_saved_response(
        model,
        &solved.member_forces,
        &solved.panel_moments,
        &MemberDesignCheckOptions {
            rc_column_face_forces: &solved.rc_column_face_forces,
            ..Default::default()
        },
    )
    .unwrap()
}

fn assert_column_supports_unconfirmed(report: &MemberDesignCheckReport, column: ElemId) {
    let slenderness: Vec<_> = report
        .member_checks
        .iter()
        .filter(|(id, _, _)| *id == column)
        .filter_map(|(_, xi, row)| {
            row.rc_column_slenderness_reason()
                .map(|reason| (*xi, reason))
        })
        .collect();
    assert!(
        matches!(&slenderness[..], [(0.5, reason)]
            if reason.contains("主要支点間距離を確認できません")),
        "{slenderness:?}"
    );
}

fn shear(outcome: &CheckOutcome) -> &CheckComponent {
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}");
    };
    result
        .components
        .iter()
        .find(|c| c.kind == CheckKind::Shear)
        .unwrap()
}

fn axial_bending_reference_ratio(result: &sepika_design_jp::CheckResult) -> f64 {
    if let Some(component) = result
        .components
        .iter()
        .find(|part| part.kind == CheckKind::AxialBending)
    {
        return component.ratio;
    }
    result
        .detail
        .split_once("細長さ照査前の検定比の下限 ")
        .unwrap()
        .1
        .split_whitespace()
        .next()
        .unwrap()
        .trim_end_matches('。')
        .parse()
        .unwrap()
}

fn point(a: f64, p: f64) -> MemberLoad {
    MemberLoad::manual(COLUMN, X, MemberLoadKind::Point { a, p })
}

fn assert_close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() < tolerance,
        "{actual} != {expected}"
    );
}

#[test]
fn 回転大梁の実面の符号付き断面力を長期と短期の検定に使う() {
    for circle in [false, true] {
        for (reference, section_mm) in [([0.0, 0.0, 1.0], 300.0), (Y, 150.0)] {
            let mut model = model(circle, false);
            model.elements[1].local_axis.ref_vector = reference;
            model.load_cases[0].nodal = vec![NodalLoad::manual(
                NodeId(1),
                [20_000.0, 5000.0, -40_000.0, 1e6, 2e6, 0.0],
            )];
            model.load_cases[0].member =
                vec![distributed([0.0, 0.0, 1.0], 0.0, LENGTH_MM, -10.0, -10.0)];
            let response = analyze(&mut model);
            let face = response
                .rc_column_face_forces
                .iter()
                .find(|(id, _)| *id == COLUMN)
                .unwrap()
                .1[0]
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap();
            assert_eq!(face.face.position_mm, section_mm);
            let arm_mm = LENGTH_MM - section_mm;
            let area_mm2 = if circle {
                std::f64::consts::PI * 300.0_f64.powi(2)
            } else {
                400.0 * 600.0
            };
            let top_weight_n = 2.4e-9 * 9806.65 * area_mm2 * 1500.0;
            let expected = [
                -40_000.0 - 10.0 * arm_mm - top_weight_n,
                -20_000.0,
                -5000.0,
                0.0,
                1e6 - 5000.0 * arm_mm,
                2e6 + 20_000.0 * arm_mm,
            ];
            for (actual, expected) in face.forces.as_ref().unwrap().iter().zip(expected) {
                assert_close(*actual.as_ref().unwrap(), expected, 1e-4);
            }
            for term in [
                sepika_design_jp::LoadTerm::Long,
                sepika_design_jp::LoadTerm::Short,
            ] {
                let check = run_member_design_checks_from_saved_response(
                    &model,
                    &response.member_forces,
                    &response.panel_moments,
                    &MemberDesignCheckOptions {
                        term,
                        rc_column_face_forces: &response.rc_column_face_forces,

                        ..Default::default()
                    },
                )
                .unwrap();
                let station = section_mm / LENGTH_MM;
                assert_column_supports_unconfirmed(&check, COLUMN);
                let demand = format!(
                    "N={:.1} N（圧縮正）、My={:.1} N·mm、Mz={:.1} N·mm",
                    -expected[0], expected[4], expected[5],
                );
                assert!(check.member_checks.iter().any(|(id, xi, outcome)| *id == COLUMN && *xi == station
                    && matches!(outcome, CheckOutcome::Checked(result)
                        if result.detail.contains(&demand)
                            || result.components.iter().any(|part| part.kind == CheckKind::AxialBending
                                && part.detail.contains(&demand)))),
                    "{check:?}");
                assert!(
                    section_mm == 300.0
                        || check
                            .member_checks
                            .iter()
                            .all(|(id, xi, _)| *id != COLUMN || *xi != 0.1)
                );
            }
        }
    }
}

#[test]
fn 回転大梁の実面で軸力ゼロの長期曲げ不適合が確定する条件が変わる() {
    for (axis, station, is_ng) in [([0.0, 0.0, 1.0], 0.1, false), (Y, 0.05, true)] {
        let mut model = model(false, false);
        model.elements[1].local_axis.ref_vector = axis;
        model.load_cases[0].member.clear();
        model.load_cases[0].nodal = vec![NodalLoad::manual(
            NodeId(1),
            [36_100.0, 0.0, 8472.9456, 0.0, 0.0, 0.0],
        )];
        let response = analyze(&mut model);
        let report = check_report(&model, &response);
        assert_column_supports_unconfirmed(&report, COLUMN);
        let rows = column_section_checks(report);
        let outcome = &rows.iter().find(|(xi, _)| *xi == station).unwrap().1;
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{rows:?}");
        };
        let nm = axial_bending_reference_ratio(result);
        // 三角形コンクリート圧縮域と主筋合力の釣合いから、N=0の強軸許容曲げは約100.20 kN·m。
        let demand_knm = if is_ng { 102.885 } else { 97.470 };
        assert_close(nm, demand_knm / 100.20, 0.002);
        assert_eq!(nm > 1.0, is_ng, "{rows:?}");
        assert_eq!(
            result
                .components
                .iter()
                .find(|part| part.kind == CheckKind::AxialBending)
                .map(|part| part.ratio > 1.0),
            is_ng.then_some(true),
            "{rows:?}",
        );
    }
}

#[test]
fn 同じ位置の保存応答がない実面は未算定で中央の曲げ不適合は残す() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, 0.0, 0.0, 170e6, 0.0],
    ));
    let mut response = analyze(&mut model);
    response.rc_column_face_forces.clear();
    let rows = check(&model, &response);
    assert!(rows.iter().any(|(xi, outcome)| *xi == 0.05
        && matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("実材端面の断面力がありません"))));
    assert!(rows.iter().any(|(xi, outcome)| *xi == 0.5 && matches!(outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))));
    assert!(rows.iter().all(|(xi, _)| *xi != 0.1));
}

#[test]
fn 形状不明と非一意の柱脚を検定せず確認済みの柱頭を検定する() {
    let mut model = model(false, false);
    let response = analyze(&mut model);
    for (shape, axis, diagnostic) in [
        (None, [0.0, 0.0, 1.0], "実断面形状が未指定"),
        (
            model.sections[1].shape.clone(),
            [0.0, 1.0, 1.0],
            "接合境界を一つの断面位置で表せません",
        ),
    ] {
        model.sections[1].shape = shape;
        model.elements[1].local_axis.ref_vector = axis;
        let rows = check(&model, &response);
        assert!(rows.iter().any(|(xi, outcome)| *xi == 0.1
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains(diagnostic))), "{rows:?}");
        assert!(rows
            .iter()
            .all(|(xi, outcome)| *xi != 0.1 || !matches!(outcome, CheckOutcome::Checked(_))));
        assert!(rows
            .iter()
            .any(|(xi, outcome)| *xi == 1.0 && matches!(outcome, CheckOutcome::Checked(_))));
    }
}

#[test]
fn 実柱端面の集中荷重では柱区間側を採用する() {
    let mut model = model(false, false);
    let mut upper_end = model.nodes[2].clone();
    upper_end.id = NodeId(3);
    upper_end.coord[2] = LENGTH_MM;
    upper_end.restraint = sepika_core::dof::Dof6Mask::FREE;
    model.nodes.push(upper_end);
    let mut upper = model.elements[1].clone();
    upper.id = ElemId(2);
    upper.nodes = [NodeId(1), NodeId(3)].into_iter().collect();
    model.elements.push(upper);
    model.elements[1].local_axis.ref_vector = Y;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [12_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    model.load_cases[0].member = vec![point(150.0, 50_000.0), point(2700.0, 30_000.0)];
    let response = analyze(&mut model);
    let ends = &response
        .rc_column_face_forces
        .iter()
        .find(|(id, _)| *id == COLUMN)
        .unwrap()
        .1;
    for (cut, (position, q)) in ends.iter().zip([(150.0, -42_000.0), (2700.0, -42_000.0)]) {
        let face = cut.as_ref().unwrap().as_ref().unwrap();
        assert_eq!(face.face.position_mm, position);
        assert_close(*face.forces.as_ref().unwrap()[1].as_ref().unwrap(), q, 1e-5);
    }
    model.load_cases[0].member[0] = point(150.0 + 1e-11, 50_000.0);
    let response = analyze(&mut model);
    let ends = &response
        .rc_column_face_forces
        .iter()
        .find(|(id, _)| *id == COLUMN)
        .unwrap()
        .1;
    let i = ends[0]
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap()
        .forces
        .as_ref()
        .unwrap();
    assert_close(*i[1].as_ref().unwrap(), -92_000.0, 1e-5);
    assert!(i.iter().all(Result::is_ok));
    assert!(ends[1].as_ref().unwrap().as_ref().unwrap().forces.is_ok());
}

#[test]
fn 集中荷重点と同じ座標に丸まる実材端面でも両側の軸力を検定する() {
    for shift_mm in [0.0, 1000.0] {
        for (beam_offset_mm, expected_axial_n) in [
            (-0.01, -38_472.946),
            (-1e-14, -8_472.946),
            (0.0, -8_472.946),
        ] {
            let mut model = model(false, false);
            translate_z(&mut model, shift_mm);
            model.elements[1].end_offsets_mm = [[0.0, 0.0, beam_offset_mm]; 2];
            model.load_cases[0].member = vec![MemberLoad::manual(
                COLUMN,
                [0.0, 0.0, 1.0],
                MemberLoadKind::Point {
                    a: 300.0,
                    p: -30_000.0,
                },
            )];
            let response = analyze(&mut model);
            let face = saved_column_face(&response, 0).as_ref().unwrap();
            let forces = face.forces.as_ref().unwrap();
            assert_close(*forces[0].as_ref().unwrap(), expected_axial_n, 0.2);
            if beam_offset_mm.abs() <= 1e-14 {
                assert_eq!(face.face.position_mm, 300.0);
                let left = face.opposite.as_ref().unwrap().as_ref().unwrap();
                assert_close(*left[0].as_ref().unwrap(), -38_472.946, 0.2);
                let rows: Vec<_> = check(&model, &response)
                    .into_iter()
                    .filter(|(xi, _)| *xi == 0.1)
                    .collect();
                assert!(
                    matches!(&rows[..], [(_, CheckOutcome::Checked(result))]
                    if result.detail.contains("集中荷重の右側")),
                    "{rows:?}"
                );
            }
            assert!(forces[1..].iter().all(Result::is_ok), "{forces:?}");
        }
    }
}

#[test]
fn 柱頭の実配置と解析材軸が一致しない場合は集中荷重の切断力を採用しない() {
    let mut model = model(false, false);
    model.nodes[2].coord[2] = LENGTH_MM;
    model.stories[1].elevation = Some(LENGTH_MM + 1.0);
    model.nodes[2].restraint = sepika_core::dof::Dof6Mask::FREE;
    model.elements[1].nodes = [NodeId(1), NodeId(2)].into_iter().collect();
    model.elements[0].end_offsets_mm[1][2] = 0.00025;
    let load = |a| {
        MemberLoad::manual(
            COLUMN,
            [0.0, 0.0, 1.0],
            MemberLoadKind::Point { a, p: -30_000.0 },
        )
    };
    model.load_cases[0].member = vec![load(2699.999875)];
    let mut translated = model.clone();
    translate_z(&mut translated, 2_f64.powi(43));
    let reason = "実配置で求めた柱の材軸と解析材軸の一致を確認できません";
    assert_preparation_rejects_clear_height(&mut translated, reason);

    let mut n = Vec::new();
    for a in [2699.999875, 2700.000125] {
        model.load_cases[0].member = vec![load(a)];
        let response = analyze(&mut model);
        let face = saved_column_face(&response, 1).as_ref().unwrap();
        assert_close(face.face.position_mm, 2700.0, 1e-9);
        n.push(*face.forces.as_ref().unwrap()[0].as_ref().unwrap());
    }
    assert_close(n[0] - n[1], 30_000.0, 0.2);

    model.elements[0].end_offsets_mm[1][2] = 0.0;
    model.load_cases[0].member = vec![load(2700.0)];
    for shift_mm in [0.0, 1000.0] {
        let mut model = model.clone();
        translate_z(&mut model, shift_mm);
        let mut known_axial = Vec::new();
        for beam_offset_mm in [0.0, 1e-14, 0.01] {
            model.elements[1].end_offsets_mm = [[0.0, 0.0, beam_offset_mm]; 2];
            let response = analyze(&mut model);
            let face = saved_column_face(&response, 1).as_ref().unwrap();
            let forces = face.forces.as_ref().unwrap();
            if beam_offset_mm == 1e-14 {
                assert_eq!(face.face.position_mm, 2700.0);
                let right = face.opposite.as_ref().unwrap().as_ref().unwrap();
                assert_close(
                    *right[0].as_ref().unwrap() - *forces[0].as_ref().unwrap(),
                    30_000.0,
                    0.2,
                );
            }
            known_axial.push(*forces[0].as_ref().unwrap());
            assert!(forces[1..].iter().all(Result::is_ok), "{forces:?}");
        }
        assert_close(known_axial[1], known_axial[0], 0.2);
        assert_close(known_axial[2] - known_axial[0], 30_000.0, 0.2);
    }
}

#[test]
fn 短期地震時の実面で同位置の重力せん断を使い別経路の同位置試料で代用しない() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    model.load_cases[0].member = vec![point(225.0, 12_000.0)];
    model.load_cases[3].name = "試験用水平力".into();
    model.load_cases[3].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [80_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    let combo = sepika_core::model::LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "DL+EX".into(),
        terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(3), 1.0)],
    };
    sepika_job::prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let analysis = Analysis::prepare(&model).unwrap();
    let mut gravity = analysis.linear_static(LoadCaseId(0)).unwrap();
    let response = analysis.linear_combination(&combo).unwrap();
    gravity
        .member_forces
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap()
        .1
        .at
        .push((0.05, [0.0, -20_000.0, 0.0, 0.0, 0.0, 0.0]));
    let run = |gravity_faces: &[_], gravity_error: Option<&str>, ordinary: bool| {
        run_member_design_checks_from_saved_response(
            &model,
            &response.member_forces,
            &response.panel_moments,
            &MemberDesignCheckOptions {
                term: sepika_design_jp::LoadTerm::Short,
                qd_method: sepika_design_jp::QdMethod::Qd2,
                long_member_forces: gravity_error.is_none().then_some(if ordinary {
                    gravity.member_forces.as_slice()
                } else {
                    &[]
                }),
                rc_column_face_forces: &response.rc_column_face_forces,
                rc_column_gravity_face_forces: gravity_faces,
                rc_column_gravity_error: gravity_error,
                ..Default::default()
            },
        )
        .unwrap()
        .member_checks
        .into_iter()
        .filter(|(id, xi, _)| *id == COLUMN && *xi == 0.05)
        .map(|(_, _, outcome)| outcome)
        .collect::<Vec<_>>()
    };
    for ordinary in [true, false] {
        let rows = run(&gravity.rc_column_face_forces, None, ordinary);
        let component = shear(&rows[0]);
        assert_close(component.ratio * displayed_qay(component), 152_000.0, 0.2);
        let rows = run(&[], None, ordinary);
        assert!(
            rows.iter()
                .any(|outcome| matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("同位置の重力参照内力が不足"))),
            "{rows:?}"
        );
        assert!(rows.iter().any(|outcome| matches!(outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))));
    }
    let rows = run(&[], Some("重力再計算が失敗しました"), false);
    assert!(
        rows.iter()
            .any(|outcome| matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("重力再計算が失敗しました"))),
        "{rows:?}"
    );
    assert!(rows.iter().any(|outcome| matches!(outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0)
        && result.components.iter().all(|part| part.kind != CheckKind::Shear))));
}

fn displayed_qay(component: &CheckComponent) -> f64 {
    component
        .detail
        .split("QAy=")
        .nth(1)
        .unwrap()
        .split(" N")
        .next()
        .unwrap()
        .parse()
        .unwrap()
}

#[test]
fn 同じ位置の短期qd2は重力参照の側をそろえて大きい検定比を返す() {
    for (axis, expected_q_n) in [([0.0, 0.0, 1.0], 320_000.0), (X, 370_000.0)] {
        let mut model = model(false, false);
        model.elements[1].local_axis.ref_vector = Y;
        model.load_cases[0].nodal = vec![NodalLoad::manual(
            NodeId(1),
            [20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )];
        model.load_cases[0].member = vec![MemberLoad::manual(
            COLUMN,
            axis,
            MemberLoadKind::Point {
                a: 150.0,
                p: 50_000.0,
            },
        )];
        model.load_cases[3].name = "試験用水平力".into();
        model.load_cases[3].nodal = vec![NodalLoad::manual(
            NodeId(1),
            [200_000.0, 0.0, 0.0, 0.0, -627_000_000.0, 0.0],
        )];
        let combo = sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "DL+EX".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(3), 1.0)],
        };
        sepika_job::prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
        let analysis = Analysis::prepare(&model).unwrap();
        let gravity = analysis.linear_static(LoadCaseId(0)).unwrap();
        let response = analysis.linear_combination(&combo).unwrap();
        for solved in [&gravity, &response] {
            let forces = solved
                .rc_column_face_forces
                .iter()
                .find(|(id, _)| *id == COLUMN)
                .unwrap()
                .1[0]
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .forces
                .as_ref()
                .unwrap();
            assert!(
                forces
                    .iter()
                    .all(|value| matches!(value, Ok(value) if value.is_finite())),
                "{forces:?}"
            );
        }
        let report = run_member_design_checks_from_saved_response(
            &model,
            &response.member_forces,
            &response.panel_moments,
            &MemberDesignCheckOptions {
                term: sepika_design_jp::LoadTerm::Short,
                qd_method: sepika_design_jp::QdMethod::Qd2,
                long_member_forces: Some(&[]),
                rc_column_face_forces: &response.rc_column_face_forces,
                rc_column_gravity_face_forces: &gravity.rc_column_face_forces,
                ..Default::default()
            },
        )
        .unwrap();
        let rows = report
            .member_checks
            .iter()
            .filter(|(id, xi, _)| *id == COLUMN && *xi == 0.05)
            .map(|(_, _, row)| row)
            .collect::<Vec<_>>();
        assert!(matches!(&rows[..], [CheckOutcome::Checked(_)]), "{rows:?}");
        let failure = rows.iter().find_map(|row| match row {
            CheckOutcome::Checked(result) => result
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Shear && c.ratio > 1.0),
            _ => None,
        });
        let component = failure.unwrap_or_else(|| panic!("{rows:?}"));
        let actual_q_n = component.ratio * displayed_qay(component);
        assert!(
            (actual_q_n - expected_q_n).abs() < 0.2,
            "{actual_q_n} != {expected_q_n}: {rows:?}"
        );
    }
}

#[test]
fn 長期単独の実材端面で集中荷重を照査し直交曲げの許容値超過を残す() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    model.elements[1].end_offsets_mm = [[0.0, 0.0, -1e-14]; 2];
    model.load_cases[0].member = vec![point(150.0, 50_000.0)];
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, 0.0, 150_000_000.0, 0.0, 0.0],
    )];
    let response = analyze(&mut model);
    let rows = check(&model, &response);
    assert!(
        rows.iter()
            .all(|(xi, outcome)| *xi != 0.05 || matches!(outcome, CheckOutcome::Checked(_))),
        "{rows:?}"
    );
    assert!(rows.iter().any(|(xi, outcome)| *xi == 0.05 && matches!(
        outcome, CheckOutcome::Checked(result) if result.components.iter().any(|part|
            part.kind == CheckKind::AxialBending && part.ratio.is_finite() && part.ratio > 1.0)
    )), "{rows:?}");
}

#[test]
fn 実面のqd1とminは指定した両端の軸力を使う() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    let solved = analyze(&mut model);
    let mut incomplete_gravity = solved.member_forces.clone();
    let (_, column) = incomplete_gravity
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    column.at.retain(|(pos, _)| *pos != 1.0);
    let mut unneeded_node_response = solved.member_forces.clone();
    let (_, column) = unneeded_node_response
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    column.at.iter_mut().find(|(pos, _)| *pos == 0.0).unwrap().1[0] = f64::NAN;
    for method in [QdMethod::Qd1, QdMethod::Min] {
        for gravity in [&[][..], incomplete_gravity.as_slice()] {
            let rows = check_short_face(
                &model,
                &solved,
                method,
                &solved.member_forces,
                Some(gravity),
                &solved.rc_column_face_forces,
            );
            assert!(
                rows.iter().any(
                    |outcome| matches!(outcome, CheckOutcome::Skipped { reason: detail }
                if detail.contains("柱端の重力参照軸力"))
                ),
                "{rows:?}"
            );
            assert!(rows.iter().any(|outcome| matches!(outcome, CheckOutcome::Checked(result)
                if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0)
                && result.components.iter().all(|part| part.kind != CheckKind::Shear))), "{rows:?}");
        }
        let rows = check_short_face(
            &model,
            &solved,
            method,
            &unneeded_node_response,
            Some(&solved.member_forces),
            &solved.rc_column_face_forces,
        );
        assert!(
            rows.iter()
                .any(|outcome| matches!(outcome, CheckOutcome::Checked(result)
            if result.components.iter().any(|part| part.kind == CheckKind::Shear
                && part.detail.contains("QD1用の内法高さ 2850.000 mm")))),
            "{rows:?}"
        );

        let mut incomplete_face = solved.clone();
        let (_, faces) = incomplete_face
            .rc_column_face_forces
            .iter_mut()
            .find(|(id, _)| *id == COLUMN)
            .unwrap();
        let forces = faces[0]
            .as_mut()
            .unwrap()
            .as_mut()
            .unwrap()
            .forces
            .as_mut()
            .unwrap();
        forces[0] = Err("実材端面の軸力が未確認です".into());
        let rows = check_short_face(
            &model,
            &incomplete_face,
            method,
            &solved.member_forces,
            Some(&solved.member_forces),
            &solved.rc_column_face_forces,
        );
        assert!(
            rows.iter().any(|outcome| matches!(
                outcome, CheckOutcome::Skipped { reason } if reason.contains("柱端の応答軸力")
            )),
            "{rows:?}"
        );
        assert!(
            !rows
                .iter()
                .any(|outcome| matches!(outcome, CheckOutcome::Checked(result)
            if result.components.iter().any(|part| part.kind == CheckKind::Shear))),
            "{rows:?}"
        );

        let rows = check_short_face(
            &model,
            &solved,
            method,
            &solved.member_forces,
            None,
            &solved.rc_column_face_forces,
        );
        assert!(rows
            .iter()
            .any(|outcome| matches!(outcome, CheckOutcome::Checked(result)
            if result.components.iter().any(|part| part.kind == CheckKind::Shear))));
    }
}

fn check_short_face(
    model: &Model,
    solved: &StaticOnce,
    method: QdMethod,
    regular: &[(ElemId, MemberForces)],
    gravity: Option<&[(ElemId, MemberForces)]>,
    gravity_faces: &[(ElemId, RcColumnFaceEnds)],
) -> Vec<CheckOutcome> {
    run_member_design_checks_from_saved_response(
        model,
        regular,
        &solved.panel_moments,
        &MemberDesignCheckOptions {
            term: sepika_design_jp::LoadTerm::Short,
            qd_method: method,
            long_member_forces: gravity,
            rc_column_face_forces: &solved.rc_column_face_forces,
            rc_column_gravity_face_forces: gravity_faces,
            ..Default::default()
        },
    )
    .unwrap()
    .member_checks
    .into_iter()
    .filter(|(id, xi, _)| *id == COLUMN && *xi == 0.05)
    .map(|(_, _, outcome)| outcome)
    .collect()
}

#[test]
fn 実面のqd1とminでは採用する柱端軸力の重複だけで判定を保留する() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    let solved = analyze(&mut model);
    let original = &solved.member_forces;
    let column_index = original.iter().position(|(id, _)| *id == COLUMN).unwrap();
    for reverse in [false, true] {
        for end in [0.0, 1.0] {
            let mut repeated_end = original.clone();
            let stations = &mut repeated_end[column_index].1.at;
            let mut extra = *stations.iter().find(|(pos, _)| *pos == end).unwrap();
            extra.1[0] += 40_000.0;
            stations.push(extra);
            if reverse {
                stations.reverse();
            }
            let mut repeated_column = original.clone();
            let mut extra = original[column_index].clone();
            extra
                .1
                .at
                .iter_mut()
                .find(|(pos, _)| *pos == end)
                .unwrap()
                .1[0] += 40_000.0;
            repeated_column.push(extra);
            if reverse {
                repeated_column.reverse();
            }
            for (regular, gravity, source, used_end_is_repeated) in [
                (&repeated_end, original, "柱端の応答軸力", end == 1.0),
                (original, &repeated_end, "柱端の重力参照軸力", end == 1.0),
                (original, &repeated_column, "柱端の重力参照軸力", true),
            ] {
                for method in [QdMethod::Qd1, QdMethod::Min, QdMethod::Qd2] {
                    let rows = check_short_face(
                        &model,
                        &solved,
                        method,
                        regular,
                        Some(gravity),
                        &solved.rc_column_face_forces,
                    );
                    assert!(rows.iter().any(|outcome| matches!(outcome, CheckOutcome::Checked(result)
                        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0)
                    )), "{rows:?}");
                    let shear = rows.iter().find_map(|outcome| match outcome {
                        CheckOutcome::Checked(result) => result
                            .components
                            .iter()
                            .find(|c| c.kind == CheckKind::Shear),
                        _ => None,
                    });
                    let repeated = rows.iter().any(|outcome| {
                        matches!(outcome, CheckOutcome::Skipped { reason }
                        if reason.contains(source) && reason.contains("重複"))
                    });
                    if method == QdMethod::Qd2 {
                        assert!(!repeated, "{rows:?}");
                        let component = shear.expect("同じ実材端面だけでQD2を算定できる");
                        assert_close(component.ratio * displayed_qay(component), 100_000.0, 0.2);
                    } else if used_end_is_repeated {
                        assert!(repeated && shear.is_none(), "{rows:?}");
                    } else {
                        assert!(!repeated, "{rows:?}");
                        assert!(
                            shear.is_some_and(|component| component
                                .detail
                                .contains("QD1用の内法高さ 2850.000 mm")),
                            "{rows:?}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn 偏心で柱軸を外れても正面積の接触なら実面を定め線接触では定めない() {
    for (circle, tangent) in [(false, 350.0), (true, 450.0)] {
        let mut model = model(circle, false);
        for (offset, has_face) in [
            (tangent - 0.001, true),
            (tangent, false),
            (tangent + 0.001, false),
        ] {
            model.elements[1].end_offsets_mm = [[0.0, offset, 0.0]; 2];
            let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(&model);
            let geometry = sepika_core::face_distance::rc_column_girder_faces(
                &model,
                &model.elements[0],
                &adjacency,
            )
            .unwrap();
            let face = geometry.ends[0].as_ref().unwrap();
            if has_face {
                assert_eq!(face.as_ref().unwrap().position_mm, 300.0);
            } else {
                assert!(matches!(face, Err(reason) if reason.contains("正の面積")));
            }
        }
    }
}

#[test]
fn 回転した平面内で丸めにより正となる線接触を面接触にしない() {
    for (circle, offset) in [
        (false, [-148.0, -514.0, 0.0]),
        (true, [-177.0, -486.0, 0.0]),
    ] {
        let mut column = column_input::column_model(circle, 0.0);
        match column.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcColumnRect { b, d, .. } => {
                *b = 200.0;
                *d = 200.0;
            }
            SectionShape::RcColumnCircle { d, .. } => *d = 200.0,
            _ => unreachable!(),
        }
        let shape = SectionShape::RcBeamRect {
            b: 100.0,
            d: 600.0,
            rebar: sepika_core::section_shape::RcBeamRebar {
                main_dia: RebarSize::DiameterMm(19.0),
                top: Vec::new(),
                bottom: Vec::new(),
                cover: 40.0,
                stirrup: sepika_core::section_shape::BeamStirrup {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        };
        let girder = Section {
            frame_use: Some(FrameSectionUse::Girder),
            material: Some(MaterialId(0)),
            ..shape.to_section(SectionId(1), "接触判定用の矩形大梁".into())
        };
        let mut model = input::model(column, girder, false);
        model.nodes[2].coord = [300.0, 400.0, 0.0];
        for (offset, contact) in [
            (offset, false),
            ([offset[0] - 0.008, offset[1] + 0.006, 0.0], true),
        ] {
            model.elements[1].end_offsets_mm = [offset; 2];
            let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(&model);
            let faces = sepika_core::face_distance::rc_column_girder_faces(
                &model,
                &model.elements[0],
                &adjacency,
            )
            .unwrap();
            let i = faces.ends[0].as_ref().unwrap();
            if contact {
                assert_eq!(i.as_ref().unwrap().position_mm, 300.0);
            } else {
                assert!(
                    matches!(i, Err(reason) if reason.contains("正の面積") && reason.contains("丸め誤差")),
                    "{i:?}"
                );
            }
        }
    }
}

#[test]
fn 平行移動しても柱軸方向の微小な隙間を真の接触と区別する() {
    for translate_mm in [0.0, 1000.0] {
        for (beam_z_mm, column_z_mm, expected_face_mm) in [
            (300.0, -1e-14, None),
            (300.0, 0.0, Some(600.0)),
            (-300.0, 1e-14, None),
            (-300.0, 0.0, Some(0.0)),
        ] {
            let mut model = model(false, false);
            translate_z(&mut model, translate_mm);
            model.elements[0].end_offsets_mm = [[0.0, 0.0, column_z_mm]; 2];
            model.elements[1].end_offsets_mm = [[0.0, 0.0, beam_z_mm]; 2];
            if let Some(distance_mm) = expected_face_mm {
                let solved = analyze(&mut model);
                assert_ordinary_foot(&model, &solved, Ok(distance_mm));
            } else {
                assert_preparation_rejects_clear_height(&mut model, "接触しません");
            }
        }
    }
}

#[test]
fn 汎用柱応答の重複で専用実面と構造規定の不適合を消さない() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    if let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape {
        rebar.hoop.pitch = 120.0;
    }
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [36_100.0, 0.0, 8472.9456, 0.0, 0.0, 0.0],
    )];
    model.load_cases[0].member.clear();
    let mut response = analyze(&mut model);
    let duplicate = response
        .member_forces
        .iter()
        .find(|(id, _)| *id == COLUMN)
        .unwrap()
        .clone();
    response.member_forces.push(duplicate);
    let rows = check(&model, &response);
    assert!(rows.iter().any(|(xi, outcome)| *xi == 0.05 && matches!(outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))), "{rows:?}");
    assert!(rows.iter().any(|(xi, outcome)| *xi == 0.5
        && matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("重複"))));
    assert_eq!(rows.iter().filter(|(_, outcome)| matches!(outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::Provision && part.ratio > 1.0))).count(), 1);
    assert!(rows.iter().all(
        |(xi, outcome)| !matches!(outcome, CheckOutcome::Checked(result)
        if *xi != 0.05 && result.components.iter().any(|part| part.kind == CheckKind::Shear))
    ));
}

#[test]
fn 区間外の中央で構造規定が警告のみなら偽の未検定行を作らない() {
    let mut column = column_input::column_model(false, 0.0);
    if let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut column.sections[0].shape {
        rebar.main_dia = RebarSize::DiameterMm(13.0);
    }
    let mut model = input::model(
        column,
        beam_input::section(300.0, 3200.0, 19.0, &[3], &[3]),
        false,
    );
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal.clear();
    let response = analyze(&mut model);
    let rows = check(&model, &response);
    assert_eq!(
        rows.iter().map(|(pos, _)| *pos).collect::<Vec<_>>(),
        [1600.0 / LENGTH_MM, 1.0]
    );
    assert!(
        rows.iter().all(
            |(_, outcome)| matches!(outcome, CheckOutcome::Checked(result)
        if !result.components.is_empty() && result.ok())
        ),
        "{rows:?}"
    );
    assert_eq!(
        rows.iter()
            .filter(
                |(_, outcome)| matches!(outcome, CheckOutcome::Checked(result)
        if result.detail.contains("主筋比 pg="))
            )
            .count(),
        1
    );
}

#[test]
fn 短期圧縮靱性は実面の軸力で比較する() {
    use sepika_design_jp::RcColumnDuctilityComparison as Comparison;
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, -1_900_000.0 + 8472.9456, 0.0, 0.0, 0.0],
    )];
    model.load_cases[0].member = vec![MemberLoad::manual(
        COLUMN,
        [0.0, 0.0, 1.0],
        MemberLoadKind::Point {
            a: 225.0,
            p: -30_000.0,
        },
    )];
    let run = |model: &Model, response: &StaticOnce, use_faces: bool| {
        let report = run_member_design_checks_from_saved_response(
            model,
            &response.member_forces,
            &response.panel_moments,
            &MemberDesignCheckOptions {
                term: sepika_design_jp::LoadTerm::Short,
                rc_column_face_forces: if use_faces {
                    &response.rc_column_face_forces
                } else {
                    &[]
                },
                ..Default::default()
            },
        )
        .unwrap();
        report
            .rc_column_ductility_advisories
            .into_iter()
            .find(|advisory| advisory.elem == COLUMN)
            .unwrap()
            .positions
    };
    let response = analyze(&mut model);
    let rows = run(&model, &response, true);
    assert!(
        matches!(rows[0], (0.05, Comparison::Compared { exceeds_standard: true, compression_n_per_mm2, .. })
        if (compression_n_per_mm2 - 1_930_000.0 / 240_000.0).abs() < 1e-10),
        "{rows:?}"
    );
    assert!(rows.iter().all(|(xi, _)| *xi != 0.1));
    assert_eq!(
        run(&model, &response, false)[0],
        (0.05, Comparison::Unavailable)
    );
}

#[test]
fn 中央を越える柱脚面を切り詰めず構造規定の不適合を保持する() {
    let mut column = column_input::column_model(false, 0.0);
    if let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut column.sections[0].shape {
        rebar.hoop.pitch = 120.0;
    }
    let mut model = input::model(
        column,
        beam_input::section(300.0, 3200.0, 19.0, &[3], &[3]),
        false,
    );
    let response = analyze(&mut model);
    let report = check_report(&model, &response);
    assert_column_supports_unconfirmed(&report, COLUMN);
    let rows = column_section_checks(report);
    assert!(
        rows.iter().any(|(xi, outcome)| *xi == 1600.0 / LENGTH_MM
            && matches!(outcome, CheckOutcome::Checked(result)
            if result.detail.contains("圧縮縁コンクリート"))),
        "{rows:?}"
    );
    assert!(
        rows.iter().any(|(xi, outcome)| *xi == 0.5
            && matches!(outcome, CheckOutcome::Checked(result)
            if result.components.len() == 1 && result.components[0].kind == CheckKind::Provision
                && result.components[0].ratio > 1.0)),
        "{rows:?}"
    );
    assert!(rows.iter().all(|(xi, _)| *xi != 0.5 - 1e-9));
}

#[test]
fn 両端の大梁面が一致または逆転するときは柱区間を設けない() {
    for depth_mm in [3000.0, 3200.0] {
        let mut model = input::model(
            column_input::column_model(false, 0.0),
            beam_input::section(300.0, depth_mm, 19.0, &[3], &[3]),
            false,
        );
        let mut upper_end = model.nodes[2].clone();
        upper_end.id = NodeId(3);
        upper_end.coord[2] = LENGTH_MM;
        model.nodes.push(upper_end);
        let mut upper = model.elements[1].clone();
        upper.id = ElemId(2);
        upper.nodes = [NodeId(1), NodeId(3)].into_iter().collect();
        model.elements.push(upper);
        let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(&model);
        let geometry = sepika_core::face_distance::rc_column_girder_faces(
            &model,
            &model.elements[0],
            &adjacency,
        )
        .unwrap();
        assert!(!geometry.has_positive_span);
        assert!(geometry.ends.iter().all(|cut| matches!(
            cut, Some(Err(reason)) if reason.contains("正の長さの柱区間がありません")
        )));
    }
}

#[test]
fn 矩形と円形で柱脚と柱頭の小さい方の割増係数を採用する() {
    for (circle, tip_moment, face_moment, expected_qa_n, alpha) in [
        (false, -145_000_000.0, 141_200_000.0, 136_820.250, "1.000"),
        (
            true,
            -145_000_000.0,
            141_200_000.0,
            158_695.110_485_7,
            "1.000",
        ),
        (
            false,
            -30_000_000.0,
            256_200_000.0,
            153_797.297_846,
            "1.124",
        ),
        (true, -30_000_000.0, 256_200_000.0, 161_429.296_698, "1.017"),
    ] {
        let mut model = alpha_model(circle, tip_moment);
        let solved = analyze(&mut model);
        let (_, column) = solved
            .member_forces
            .iter()
            .find(|(id, _)| *id == COLUMN)
            .unwrap();
        let face = |xi| column.at.iter().find(|(x, _)| *x == xi).unwrap().1;
        assert_close(face(0.1)[5], face_moment, 1e-2);
        assert_close(face(0.1)[1], -187_000.0, 1e-5);
        assert_close(face(1.0)[5], tip_moment, 1e-2);
        assert_close(face(1.0)[1], -25_000.0, 1e-5);
        let report = check_report(&model, &solved);
        assert_column_supports_unconfirmed(&report, COLUMN);
        let rows = column_section_checks(report);
        assert_eq!(
            rows.iter().map(|(xi, _)| *xi).collect::<Vec<_>>(),
            [0.1, 0.5, 1.0]
        );
        for (_, outcome) in rows.into_iter().take(1) {
            let CheckOutcome::Checked(ref result) = outcome else {
                panic!("{outcome:?}");
            };
            assert!(!result.ok(), "{outcome:?}");
            if tip_moment == -145_000_000.0 {
                assert!(axial_bending_reference_ratio(result) < 1.0);
                assert!(
                    result
                        .components
                        .iter()
                        .all(|part| part.kind != CheckKind::AxialBending),
                    "{outcome:?}"
                );
            }
            let component = shear(&outcome);
            assert_close(component.ratio, 187_000.0 / expected_qa_n, 1e-8);
            assert!(component
                .detail
                .contains(&format!("QAy={expected_qa_n:.1} N")));
            assert!(component.detail.contains(&format!("αy={alpha}, αz=1.000")));
        }
    }
}

#[test]
fn 両方向が割増を要するとき対応する曲げと有効せいを使う() {
    let mut model = alpha_model(false, -30_000_000.0);
    let tip = &mut model.load_cases[0].nodal[0].values;
    tip[1] = 170_000.0;
    tip[3] = 225_000_000.0;
    let solved = analyze(&mut model);
    let (_, column) = solved
        .member_forces
        .iter()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    let face = |xi| column.at.iter().find(|(x, _)| *x == xi).unwrap().1;
    assert_close(face(0.1)[4], -234_000_000.0, 1e-2);
    assert_close(face(1.0)[4], 225_000_000.0, 1e-2);
    assert_close(face(0.1)[2], -170_000.0, 1e-5);
    assert_close(face(1.0)[2], -170_000.0, 1e-5);
    for (_, outcome) in check(&model, &solved).into_iter().take(1) {
        let component = shear(&outcome);
        assert_close(component.ratio, 170_000.0 / 128_580.375, 1e-8);
        assert!(component.detail.contains("QAy=153797.3 N, QAz=128580.4 N"));
        assert!(component.detail.contains("αy=1.124, αz=1.000"));
    }
}

#[test]
fn 回転大梁の実材端面で集中荷重と一致する断面は最大検定比を使う() {
    for (rotated, expected_q_n, expected_qa_n) in [
        (false, 237_000.0, 153_797.297_846),
        (true, 196_000.0, 147_330.145_705),
    ] {
        let mut model = alpha_model(false, -30_000_000.0);
        if rotated {
            model.elements[1].local_axis.ref_vector = Y;
        } else {
            model.load_cases[0].member.push(point(300.0, 50_000.0));
        }
        let solved = analyze(&mut model);
        let rows = check(&model, &solved);
        let mut positions = rows.iter().map(|(xi, _)| *xi).collect::<Vec<_>>();
        positions.dedup();
        assert_eq!(positions, [if rotated { 0.05 } else { 0.1 }, 0.5, 1.0]);
        let mut face=rows.iter().filter(|(xi,outcome)| *xi==positions[0] && matches!(outcome,CheckOutcome::Checked(result) if result.components.iter().any(|c|c.kind==CheckKind::Shear)));
        let component = shear(&face.next().unwrap().1);
        assert!(face.next().is_none());
        assert_close(component.ratio, expected_q_n / expected_qa_n, 1e-8);
    }
}

#[test]
fn 必要な割増係数が不足した断面と割増不要の断面を区別する() {
    let mut model = alpha_model(false, -145_000_000.0);
    model.load_cases[0]
        .member
        .push(distributed(Y, 800.0, 2800.0, 50.0, -50.0));
    model.load_cases[1]
        .member
        .push(distributed(Y, 800.0, 2800.0, -10.0, -10.0));
    let mut solved = analyze(&mut model);
    let (_, column) = solved
        .member_forces
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    let (_, face) = column.at.iter_mut().find(|(xi, _)| *xi == 0.1).unwrap();
    face[5] = f64::NAN;
    face[4] = f64::NAN;
    let (_, faces) = solved
        .rc_column_face_forces
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    let saved = faces[0]
        .as_mut()
        .unwrap()
        .as_mut()
        .unwrap()
        .forces
        .as_mut()
        .unwrap();
    saved[4] = Err("曲げMyが非有限です".into());
    saved[5] = Err("曲げMzが非有限です".into());
    let rows = check(&model, &solved);
    assert!(
        rows.iter().any(|(xi, result)| *xi == 0.1
            && matches!(
                result, CheckOutcome::Skipped { reason } if reason.contains("長期せん断（局所Qy）")
                    && !reason.contains("長期せん断（局所Qz）")
            )),
        "{rows:?}"
    );
    assert!(rows
        .iter()
        .any(|(xi, result)| *xi == 1.0 && shear(result).ratio < 1.0));
}

#[test]
fn 割増なしで需要を満たせば両方向の材端曲げモーメントを要しない() {
    let mut model = model(false, false);
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(1),
        [0.0, 2000.0, 0.0, 0.0, 0.0, 0.0],
    ));
    let mut solved = analyze(&mut model);
    let (_, column) = solved
        .member_forces
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    column.at[0].1[4] = f64::NAN;
    column.at[0].1[5] = f64::INFINITY;
    let rows = check(&model, &solved);
    for (_, outcome) in rows {
        let component = shear(&outcome);
        assert!(component.detail.contains("αy=1.000, αz=1.000"));
        assert!(component.ratio < 1.0);
    }
}

#[test]
fn 材中央の非有限な軸力や曲げは実フェースのせん断判定に影響しない() {
    let mut model = alpha_model(false, -145_000_000.0);
    let solved = analyze(&mut model);
    for index in [0, 4, 5] {
        let mut incomplete = solved.clone();
        let (_, column) = incomplete
            .member_forces
            .iter_mut()
            .find(|(id, _)| *id == COLUMN)
            .unwrap();
        let (_, mid) = column.at.iter_mut().find(|(xi, _)| *xi == 0.5).unwrap();
        mid[index] = f64::NAN;
        let rows = check(&model, &incomplete);
        assert!(
            rows.iter().any(|(xi, outcome)| *xi == 0.5
                && matches!(
                    outcome, CheckOutcome::Skipped { reason } if reason.contains("欠落")
                        && !reason.contains("長期せん断（局所")
                )),
            "{rows:?}"
        );
        assert!(rows.iter().any(|(xi, outcome)| *xi == 0.1 && matches!(
            outcome, CheckOutcome::Checked(result) if result.components.iter().any(|component| {
                component.kind == CheckKind::Shear
                    && component.ratio > 1.0
                    && component.detail.contains("αy=1.000, αz=1.000")
                    && !component.detail.contains("検定比の下限")
            })
        )), "{rows:?}");
    }
}

#[test]
fn 釣合いを満たす内力系列が重複しても他の柱の長期せん断検定を継続する() {
    let mut model = model(false, true);
    let mut other_tip = model.nodes[1].clone();
    other_tip.id = NodeId(3);
    other_tip.coord[0] = 3000.0;
    model.nodes.push(other_tip);
    let mut other = model.elements[0].clone();
    other.id = ElemId(2);
    other.nodes = [NodeId(2), NodeId(3)].into_iter().collect();
    model.elements.push(other);
    let mut solved = analyze(&mut model);

    let original = check_report(&model, &solved);
    let mut duplicate = solved
        .member_forces
        .iter()
        .find(|(id, _)| *id == COLUMN)
        .unwrap()
        .clone();
    for (_, values) in &mut duplicate.1.at {
        values[1] += 500_000.0;
    }
    solved.member_forces.push(duplicate);
    let report = check_report(&model, &solved);
    for column in [COLUMN, ElemId(2)] {
        assert_column_supports_unconfirmed(&original, column);
        assert_column_supports_unconfirmed(&report, column);
    }
    let target: Vec<_> = report
        .member_checks
        .iter()
        .filter(|(id, _, outcome)| {
            *id == COLUMN && outcome.rc_column_slenderness_reason().is_none()
        })
        .collect();
    assert_eq!(target.len(), 3);
    assert!(
        target.iter().filter(|(_, xi, _)| *xi != 0.1).all(
            |(_, _, outcome)| matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("解析内力が重複し、一意の断面力を確認できません"))
        ),
        "{target:?}"
    );
    let other_column_sections = |(id, _, outcome): &&(ElemId, f64, CheckOutcome)| {
        *id == ElemId(2) && outcome.rc_column_slenderness_reason().is_none()
    };
    assert_eq!(
        original
            .member_checks
            .iter()
            .filter(other_column_sections)
            .count(),
        3
    );
    assert!(original.member_checks.iter().filter(other_column_sections).all(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(|component| component.kind == CheckKind::Shear))
    }));
    assert!(report
        .member_checks
        .iter()
        .filter(|(id, _, _)| *id == ElemId(2))
        .eq(original
            .member_checks
            .iter()
            .filter(|(id, _, _)| *id == ElemId(2))));
}

#[test]
fn 長期保存組合せは矩形と円形の指定断面だけでせん断を検定する() {
    for circle in [false, true] {
        for inner_peak in [false, true] {
            let mut model = model(circle, inner_peak);
            let mut solved = analyze(&mut model);
            if inner_peak {
                let forces = solved
                    .member_forces
                    .iter_mut()
                    .find(|(id, _)| *id == COLUMN)
                    .unwrap();
                forces
                    .1
                    .at
                    .push((1100.0 / LENGTH_MM, [0.0, -313_900.0, 0.0, 0.0, 0.0, 0.0]));
            }
            let qa = if circle { 160_393.3 } else { 138_097.8 };
            let rows = check(&model, &solved);
            assert_eq!(
                rows.iter().map(|(xi, _)| *xi).collect::<Vec<_>>(),
                [0.1, 0.5, 1.0]
            );
            for ((_, outcome), q) in rows.into_iter().zip([14_700.0, 13_500.0, 12_000.0]) {
                assert_close(shear(&outcome).ratio, q / qa, 1e-7);
                assert!(shear(&outcome).detail.contains("αy=1.000, αz=1.000"));
            }
        }
    }
}

#[test]
fn 回転した大梁断面の実フェースだけを柱脚の長期せん断に用いる() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = Y;
    model.load_cases[0].member.extend([
        distributed(X, 175.0, 225.0, -6000.0, -6000.0),
        distributed(X, 225.0, 275.0, 6000.0, 6000.0),
    ]);
    let solved = analyze(&mut model);
    let rows = check(&model, &solved);
    assert_eq!(
        rows.iter().map(|(xi, _)| *xi).collect::<Vec<_>>(),
        [0.05, 0.5, 1.0]
    );
    assert_close(shear(&rows[0].1).ratio, 14_850.0 / 138_097.8, 1e-7);
}

#[test]
fn 斜めの梁断面で材端フェースを特定できない場合は未算定になる() {
    let mut model = model(false, false);
    model.elements[1].local_axis.ref_vector = [0.0, 1.0, 1.0];
    specify_oblique_joint_zones(&mut model);
    assert_preparation_rejects_clear_height(&mut model, "接合境界を一つの断面位置で表せません");
}

#[test]
fn 接続大梁の段差は柱脚の両面を検定する() {
    for unequal in [false, true] {
        let mut model = model(false, false);
        model.load_cases[0].member.extend([
            distributed(X, 175.0, 225.0, -6000.0, -6000.0),
            distributed(X, 225.0, 275.0, 6000.0, 6000.0),
        ]);
        let mut end = model.nodes[2].clone();
        end.id = NodeId(3);
        end.coord = [-3000.0, 0.0, 0.0];
        model.nodes.push(end);
        let mut girder = model.elements[1].clone();
        girder.id = ElemId(2);
        girder.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
        if unequal {
            girder.local_axis.ref_vector = Y;
        }
        model.elements.push(girder);
        let solved = analyze(&mut model);
        assert_eq!(model.elements[0].rigid_zone.face_i, Some(300.0));
        let rows = check(&model, &solved);
        assert_eq!(rows.len(), if unequal { 4 } else { 3 });
        if unequal {
            assert!(rows[0].0 < rows[1].0);
            assert!(shear(&rows[0].1).ratio.is_finite());
        }
        assert_close(
            shear(&rows[usize::from(unequal)].1).ratio,
            14_700.0 / 138_097.8,
            1e-7,
        );
    }
}

#[test]
fn 大梁面が丸めで同じmm表示になる場合も共通面とみなさない() {
    for translate_z_mm in [0.0, 1000.0] {
        for beam_offset_mm in [0.0, 25.0, 1e-14] {
            let mut model = model(false, false);
            let mut end = model.nodes[2].clone();
            end.id = NodeId(3);
            end.coord = [-3000.0, 0.0, 0.0];
            model.nodes.push(end);
            let mut girder = model.elements[1].clone();
            girder.id = ElemId(2);
            girder.nodes = [NodeId(3), NodeId(0)].into_iter().collect();
            girder.end_offsets_mm = [[0.0, 0.0, beam_offset_mm]; 2];
            model.elements.push(girder);
            translate_z(&mut model, translate_z_mm);
            if beam_offset_mm == 1e-14 {
                assert_preparation_rejects_clear_height(
                    &mut model,
                    "接続大梁によって材端フェースの位置が異なります",
                );
            } else {
                let solved = analyze(&mut model);
                assert_ordinary_foot(&model, &solved, Ok(300.0 + beam_offset_mm));
            }
        }
    }
}

#[test]
fn 傾斜柱でも反対側の梁が同じ法線入力と半厚なら共通面を採用する() {
    for opposite in [false, true] {
        let mut model = model(false, false);
        model.nodes[1].coord = [0.0, 3000.0, 4000.0];
        model.stories[1].elevation = Some(4000.0);
        model.elements[1].local_axis.ref_vector = [0.0, 3.0, 4.0];
        if opposite {
            let mut end = model.nodes[2].clone();
            end.id = NodeId(3);
            end.coord[0] = -3000.0;
            model.nodes.push(end);
            let mut beam = model.elements[1].clone();
            beam.id = ElemId(2);
            beam.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
            model.elements.push(beam);
        }
        let response = analyze(&mut model);
        let face = saved_column_face(&response, 0).as_ref().unwrap();
        assert_eq!(face.face.length_mm, 5000.0);
        assert_ordinary_foot(&model, &response, Ok(300.0));
    }
}

#[test]
fn 傾斜柱の共通面は法線への寄与がゼロと分かる梁の偏心では変わらない() {
    for (offset_mm, expected) in [
        ([0.0; 3], Ok(300.0)),
        ([100.0, 0.0, 0.0], Ok(300.0)),
        (
            [100.0, 1e-14, 0.0],
            Err("材端フェースが同じ位置にあることを丸め誤差の範囲で確認できません"),
        ),
    ] {
        let mut model = model(false, false);
        model.nodes[1].coord = [0.0, 3000.0, 4000.0];
        model.stories[1].elevation = Some(4000.0);
        model.elements[1].local_axis.ref_vector = [0.0, 3.0, 4.0];
        let mut end = model.nodes[2].clone();
        end.id = NodeId(3);
        end.coord[0] = -3000.0;
        model.nodes.push(end);
        let mut beam = model.elements[1].clone();
        beam.id = ElemId(2);
        beam.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
        beam.end_offsets_mm = [offset_mm; 2];
        model.elements.push(beam);
        match expected {
            Ok(distance_mm) => {
                let response = analyze(&mut model);
                assert_ordinary_foot(&model, &response, Ok(distance_mm));
            }
            Err(reason) => assert_preparation_rejects_clear_height(&mut model, reason),
        }
    }
}

#[test]
fn 傾斜柱でも正確な柱頭面と一致する集中荷重は柱区間側の切断力に入る() {
    let mut model = model(false, false);
    model.load_cases[0].nodal.clear();
    model.nodes[1].coord = [0.0, 3000.0, 4000.0];
    model.nodes[2].coord = [3000.0, 3000.0, 4000.0];
    model.nodes[2].restraint = sepika_core::dof::Dof6Mask::FREE;
    model.stories[1].elevation = Some(4000.0);
    model.elements[1].nodes = [NodeId(1), NodeId(2)].into_iter().collect();
    model.elements[1].local_axis.ref_vector = [0.0, 3.0, 4.0];
    let mut known_axial = Vec::new();
    for a in [4699.99, 4700.0, 4700.0 + 1e-11] {
        model.load_cases[0].member = vec![MemberLoad::manual(
            COLUMN,
            [0.0, 0.6, 0.8],
            MemberLoadKind::Point { a, p: -30_000.0 },
        )];
        let response = analyze(&mut model);
        let face = saved_column_face(&response, 1).as_ref().unwrap();
        assert_eq!(face.face.length_mm, 5000.0);
        assert_eq!(face.face.position_mm, 4700.0);
        let forces = face.forces.as_ref().unwrap();
        let rows = check(&model, &response);
        known_axial.push(*forces[0].as_ref().unwrap());
        assert!(rows.iter().any(|(xi, _)| *xi == 0.94), "{rows:?}");
        assert!(rows.iter().all(|(xi, outcome)| *xi != 0.94 || !matches!(
            outcome, CheckOutcome::Skipped { reason } if reason.contains("軸力N") && reason.contains("丸め誤差")
        )), "{rows:?}");
    }
    assert_close(known_axial[0] - known_axial[1], 30_000.0, 0.2);
    assert_close(known_axial[1], known_axial[2], 0.2);
}

#[test]
fn 梁軸が直交でも断面を微小回転させると実面を確定しない() {
    for (reference, expected) in [
        ([0.0, 0.0, 1.0], Ok(300.0)),
        ([0.0, 1e-15, 1.0], Err("断面の外面が柱軸に直交しない")),
        ([0.0, 1.0, 0.0], Ok(150.0)),
        ([0.0, 1.0, 1e-15], Err("断面の外面が柱軸に直交しない")),
    ] {
        let mut model = model(false, false);
        model.elements[1].local_axis.ref_vector = reference;
        match expected {
            Ok(distance_mm) => {
                let response = analyze(&mut model);
                assert_ordinary_foot(&model, &response, Ok(distance_mm));
            }
            Err(reason) => assert_preparation_rejects_clear_height(&mut model, reason),
        }
    }
}

#[test]
fn 傾斜柱の直交と微小斜交は柱と梁に共通する偏心で変わらない() {
    let reason = "断面の外面が柱軸に直交しない";
    for common_x_offset_mm in [0.0, 100.0] {
        for (reference, expected) in [
            ([0.0, 3.0, 4.0], Ok(300.0)),
            ([0.0, 3.0, 4.00000000000001], Err(reason)),
            ([0.0, 3.0000000000000004, 4.000000000000001], Err(reason)),
        ] {
            let mut model = model(false, false);
            model.nodes[1].coord = [0.0, 3000.0, 4000.0];
            model.stories[1].elevation = Some(4000.0);
            for element in &mut model.elements {
                element.end_offsets_mm = [[common_x_offset_mm, 0.0, 0.0]; 2];
            }
            model.elements[1].local_axis.ref_vector = reference;
            model.load_cases[0].member = vec![MemberLoad::manual(
                COLUMN,
                [0.0, 0.6, 0.8],
                MemberLoadKind::Point {
                    a: 300.0,
                    p: -30_000.0,
                },
            )];
            if let Ok(distance_mm) = expected {
                let response = analyze(&mut model);
                assert_ordinary_foot(&model, &response, Ok(distance_mm));
                let face = saved_column_face(&response, 0).as_ref().unwrap();
                assert!(face.forces.as_ref().unwrap()[0].is_ok());
            } else {
                assert_preparation_rejects_clear_height(&mut model, reason);
            }
        }
    }
}

#[test]
fn 傾斜柱でも計算用座標が一致する集中荷重点では両側の軸力を回収する() {
    let mut model = model(false, false);
    model.nodes[1].coord = [0.0, 3000.0, 4000.0];
    model.stories[1].elevation = Some(4000.0);
    model.elements[0].end_offsets_mm[1][1] = 1e-14;
    model.elements[1].local_axis.ref_vector = [0.0, 3.0, 4.0];
    model.load_cases[0].member = vec![MemberLoad::manual(
        COLUMN,
        [0.0, 0.6, 0.8],
        MemberLoadKind::Point {
            a: 300.0,
            p: -30_000.0,
        },
    )];
    let response = analyze(&mut model);
    let face = saved_column_face(&response, 0).as_ref().unwrap();
    assert_eq!(face.face.position_mm, 300.0);
    let forces = face.forces.as_ref().unwrap();
    let left = face.opposite.as_ref().unwrap().as_ref().unwrap();
    assert_close(
        *forces[0].as_ref().unwrap() - *left[0].as_ref().unwrap(),
        30_000.0,
        0.2,
    );
    let rows = check(&model, &response);
    assert!(
        rows.iter().all(|(xi, outcome)| *xi != 0.06
            || !matches!(
                outcome, CheckOutcome::Skipped { reason } if reason.contains("丸め誤差")
            )),
        "{rows:?}"
    );
}

#[test]
fn 平面内で斜めの梁でも参照の材軸方向成分は面上の荷重の切断側を変えない() {
    let reason = "断面の外面が柱軸に直交しない";
    for (reference, expected) in [
        ([0.0, 0.0, 1.0], Ok(300.0)),
        ([3.0, 4.0, 1.0], Ok(300.0)),
        ([3.0, 4.000000000000001, 1.0], Err(reason)),
        ([3.0000000000000004, 4.000000000000001, 1.0], Err(reason)),
    ] {
        let mut model = model(false, false);
        model.nodes[2].coord = [3000.0, 4000.0, 0.0];
        model.elements[1].local_axis.ref_vector = reference;
        model.load_cases[0].member = vec![MemberLoad::manual(
            COLUMN,
            [0.0, 0.0, 1.0],
            MemberLoadKind::Point {
                a: 300.0,
                p: -30_000.0,
            },
        )];
        if let Ok(distance_mm) = expected {
            let response = analyze(&mut model);
            assert_ordinary_foot(&model, &response, Ok(distance_mm));
            let face = saved_column_face(&response, 0).as_ref().unwrap();
            let axial_n = *face.forces.as_ref().unwrap()[0].as_ref().unwrap();
            assert_close(axial_n, -8_472.946, 0.2);
        } else {
            assert_preparation_rejects_clear_height(&mut model, reason);
        }
    }
}

#[test]
fn 投影後の局所基底が丸めでずれても証明済みの共通面を採用する() {
    for reference in [[0.0, 0.0, 1.0], [1.0, 1.0, 1.0]] {
        let mut model = model(false, false);
        model.nodes[2].coord = [1000.0, 1000.0, 0.0];
        let mut end = model.nodes[2].clone();
        end.id = NodeId(3);
        end.coord = [-1000.0, -1000.0, 0.0];
        model.nodes.push(end);
        let mut beam = model.elements[1].clone();
        beam.id = ElemId(2);
        beam.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
        beam.local_axis.ref_vector = reference;
        model.elements.push(beam);
        specify_oblique_joint_zones(&mut model);
        let response = analyze(&mut model);
        assert_ordinary_foot(&model, &response, Ok(300.0));
    }
}

#[test]
fn 高さに偏心がある梁でも証明済みの310mm面と一致する集中荷重を採用する() {
    for (reference, expected) in [
        ([0.0, 0.0, 1.0], Ok(310.0)),
        ([1.0, 1.0, 1.0], Ok(310.0)),
        (
            [1.0, 1.0000000000000002, 1.0],
            Err("断面の外面が柱軸に直交しない"),
        ),
    ] {
        let mut model = model(false, false);
        model.nodes[2].coord = [1000.0, 1000.0, 0.0];
        model.elements[1].local_axis.ref_vector = reference;
        model.elements[1].end_offsets_mm = [[0.0, 0.0, 10.0]; 2];
        specify_oblique_joint_zones(&mut model);
        model.load_cases[0].member = vec![MemberLoad::manual(
            COLUMN,
            [0.0, 0.0, 1.0],
            MemberLoadKind::Point {
                a: 310.0,
                p: -30_000.0,
            },
        )];
        if let Ok(distance_mm) = expected {
            let response = analyze(&mut model);
            assert_ordinary_foot(&model, &response, Ok(distance_mm));
            let face = saved_column_face(&response, 0).as_ref().unwrap();
            let axial_n = *face.forces.as_ref().unwrap()[0].as_ref().unwrap();
            assert_close(axial_n, -8_472.946, 0.2);
        } else {
            assert_preparation_rejects_clear_height(&mut model, "断面の外面が柱軸に直交しない");
        }
    }
}

#[test]
fn 梁遠端だけが柱軸方向に微小偏心する場合は直交面とみなさない() {
    for z_shift_mm in [0.0, 1000.0] {
        for offset_mm in [0.0, 1e-12] {
            let mut model = model(false, false);
            translate_z(&mut model, z_shift_mm);
            model.elements[1].end_offsets_mm[1][2] = offset_mm;
            if offset_mm == 0.0 {
                let response = analyze(&mut model);
                assert_ordinary_foot(&model, &response, Ok(300.0));
            } else {
                assert_preparation_rejects_clear_height(
                    &mut model,
                    "大梁 ID 1 の材軸が柱軸に直交しない",
                );
            }
        }
    }
}

#[test]
fn 同軸でも柱区間と重なる接続柱がある場合は柱脚を検定しない() {
    for overlaps in [false, true] {
        let mut model = model(false, false);
        let mut end = model.nodes[0].clone();
        end.id = NodeId(3);
        end.coord = [0.0, 0.0, if overlaps { 1500.0 } else { -3000.0 }];
        model.nodes.push(end);
        let mut column = model.elements[0].clone();
        column.id = ElemId(2);
        column.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
        model.elements.push(column);
        if overlaps {
            assert_preparation_rejects_clear_height(&mut model, "柱の材軸が連続しない接合");
        } else {
            let solved = analyze(&mut model);
            let rows = check(&model, &solved);
            assert_eq!(rows.len(), 3);
            let component = shear(&rows[0].1);
            assert_close(component.ratio, 14_700.0 / 138_097.8, 1e-7);
        }
    }
}

#[test]
fn 接続柱の偏心差による微小な離隔は平行移動後も連続とみなさない() {
    for translate_z_mm in [0.0, 1000.0] {
        for z_offset_mm in [0.0, -1e-14] {
            let mut model = model(false, false);
            let mut end = model.nodes[0].clone();
            end.id = NodeId(3);
            end.coord[2] = -3000.0;
            model.nodes.push(end);
            let mut column = model.elements[0].clone();
            column.id = ElemId(2);
            column.nodes = [NodeId(3), NodeId(0)].into_iter().collect();
            column.end_offsets_mm[1][2] = z_offset_mm;
            model.elements.push(column);
            translate_z(&mut model, translate_z_mm);
            if z_offset_mm == 0.0 {
                let solved = analyze(&mut model);
                assert_ordinary_foot(&model, &solved, Ok(300.0));
            } else {
                assert_preparation_rejects_clear_height(&mut model, "柱の材軸が連続しない接合");
            }
        }
    }
}

#[test]
fn 平面内の大きな平行移動でも梁側面との重なりと離隔を区別する() {
    for translate_y_mm in [0.0, 2_f64.powi(43)] {
        for offset_y_mm in [349.99975, 350.0, 350.00025] {
            let mut model = model(false, false);
            model.elements[1].end_offsets_mm = [[0.0, offset_y_mm, 0.0]; 2];
            for node in &mut model.nodes {
                node.coord[1] += translate_y_mm;
            }
            if offset_y_mm < 350.0 {
                let solved = analyze(&mut model);
                assert_ordinary_foot(&model, &solved, Ok(300.0));
            } else {
                assert_preparation_rejects_clear_height(&mut model, "正の面積で接触");
            }
        }
    }
}

fn translate_z(model: &mut Model, shift_mm: f64) {
    for node in &mut model.nodes {
        node.coord[2] += shift_mm;
    }
    for story in &mut model.stories {
        story.elevation = story.elevation.map(|z| z + shift_mm);
    }
}

fn saved_column_face(solved: &StaticOnce, side: usize) -> &Result<RcColumnFaceForce, String> {
    solved
        .rc_column_face_forces
        .iter()
        .find(|(id, _)| *id == COLUMN)
        .unwrap()
        .1[side]
        .as_ref()
        .unwrap()
}

fn assert_ordinary_foot(model: &Model, solved: &StaticOnce, expected: Result<f64, &str>) {
    let face = saved_column_face(solved, 0);
    let rows = check(model, solved);
    match expected {
        Ok(distance_mm) => {
            let face = face.as_ref().unwrap().face;
            assert_eq!(face.position_mm, distance_mm);
            let cut_xi = distance_mm / face.length_mm;
            assert!(rows.iter().any(|(xi, outcome)| *xi == cut_xi
                && matches!(outcome, CheckOutcome::Checked(result) if !result.components.is_empty())), "{rows:?}");
        }
        Err(expected) => {
            assert!(
                matches!(face, Err(reason) if reason.contains(expected)),
                "{face:?}"
            );
            assert!(rows.iter().any(|(_, outcome)|
                matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains(expected))), "{rows:?}");
        }
    }
}

#[test]
fn 節点芯と実面が一致する場合は採用し隙間がある場合は未算定になる() {
    for beam_offset_z_mm in [-300.0, -320.0] {
        let mut model = model(false, false);
        model.elements[1].end_offsets_mm = [[0.0, 0.0, beam_offset_z_mm]; 2];
        if beam_offset_z_mm == -300.0 {
            let solved = analyze(&mut model);
            let rows = check(&model, &solved);
            assert_eq!(rows.len(), 3);
            let component = shear(&rows[0].1);
            assert_close(component.ratio, 15_000.0 / 138_097.8, 1e-7);
            println!("{}", component.detail);
        } else {
            assert_preparation_rejects_clear_height(&mut model, "正の面積で接触しません");
        }
    }
}

#[test]
fn 不明な指定断面の長期せん断を別の断面で代用しない() {
    let mut model = model(false, true);
    let mut solved = analyze(&mut model);
    let (_, column) = solved
        .member_forces
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    column.at.retain(|(xi, _)| *xi != 0.5);
    let rows = check(&model, &solved);
    assert!(rows.iter().any(|(xi, result)| *xi == 0.5 && matches!(
        result, CheckOutcome::Skipped { reason } if reason.contains("検定位置の解析断面力がありません")
    )));
    assert!(rows
        .iter()
        .filter(|(xi, _)| *xi != 0.5)
        .all(|(_, result)| shear(result).ratio < 1.0));
}

#[test]
fn 指定した中央断面の長期せん断超過を他の断面に写さない() {
    let mut model = model(false, false);
    model.load_cases[0].member.extend([
        distributed(X, 1450.0, 1500.0, -6000.0, -6000.0),
        distributed(X, 1500.0, 1550.0, 6000.0, 6000.0),
    ]);
    let solved = analyze(&mut model);
    let rows = check(&model, &solved);
    assert_eq!(rows.len(), 3);
    assert!(shear(&rows[0].1).ratio < 1.0);
    assert_eq!(rows[1].0, 0.5);
    assert_close(shear(&rows[1].1).ratio, 313_500.0 / 138_097.8, 1e-6);
    assert!(shear(&rows[2].1).ratio < 1.0);
}

#[test]
fn 指定断面で曲げ参照を欠いても許容上限でせん断の不適合を確定する() {
    let mut model = model(false, false);
    model.load_cases[0].member.extend([
        distributed(X, 1450.0, 1500.0, -6000.0, -6000.0),
        distributed(X, 1500.0, 1550.0, 6000.0, 6000.0),
    ]);
    let mut solved = analyze(&mut model);
    let (_, faces) = solved
        .rc_column_face_forces
        .iter_mut()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    let forces = faces[0]
        .as_mut()
        .unwrap()
        .as_mut()
        .unwrap()
        .forces
        .as_mut()
        .unwrap();
    forces[5] = Err("曲げMzが未確認です".into());
    let rows = check(&model, &solved);
    let middle = || {
        rows.iter()
            .filter(|(xi, _)| *xi == 0.5)
            .map(|(_, result)| result)
    };
    assert!(middle().any(|outcome| matches!(
        outcome, CheckOutcome::Skipped { reason } if reason.contains("両材端の割増係数を確認できません")
    )));
    let checked = middle()
        .find(|outcome| matches!(outcome, CheckOutcome::Checked(_)))
        .unwrap();
    assert!(shear(checked).detail.contains("検定比の下限"));
    assert_close(shear(checked).ratio, 313_500.0 / 207_146.7, 1e-6);
}

#[test]
fn 単独ケースと保存組合せで同じ指定断面のせん断を使う() {
    let mut model = model(false, true);
    let combo = analyze(&mut model);
    let single = Analysis::prepare(&model)
        .unwrap()
        .linear_static(LoadCaseId(0))
        .unwrap();
    let ratios = |solved| {
        check(&model, solved)
            .iter()
            .map(|(xi, outcome)| (*xi, shear(outcome).ratio))
            .collect::<Vec<_>>()
    };
    let a = ratios(&single);
    let b = ratios(&combo);
    assert_eq!(a.len(), 3);
    assert_eq!(b.len(), 3);
    for ((p, r), (q, s)) in a.into_iter().zip(b) {
        assert_eq!(p, q);
        assert_close(r, s, 1e-9);
    }
}
