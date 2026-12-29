use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::*;
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::{
    run_member_design_checks, CheckKind, CheckOutcome, DesignCheck, DesignCtx, LoadTerm,
    MemberDesignCheckOptions, MemberForcesAt, MemberKind, SteelDesign,
};
use sepika_solver::statics::linear::linear_static_once;

const COLUMN: ElemId = ElemId(0);
const POSITIONS: [f64; 3] = [0.0, 0.5, 1.0];
const EXCLUDED: &str = "材軸ねじりとそれを含む組合せは検定対象外";

fn pipe_column(mx_nmm: f64) -> Model {
    let mut section = SectionShape::SteelPipe {
        outer_dia: 200.0,
        thick: 10.0,
    }
    .to_section(SectionId(0), "円形鋼管 D200×10".into());
    section.material = Some(MaterialId(0));
    section.frame_use = Some(FrameSectionUse::Column);

    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0; 3],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        materials: vec![Material {
            id: MaterialId(0),
            name: "STK400".into(),
            category: MaterialCategory::Steel,
            young: 205_000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(235.0),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        }],
        sections: vec![section],
        elements: vec![ElementData {
            id: COLUMN,
            kind: ElementKind::Beam,
            nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        }],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(0),
            name: "柱頭のねじり".into(),
            kind: LoadCaseKind::Dead,
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [0.0, 0.0, 0.0, 0.0, 0.0, mx_nmm],
            )],
            member: vec![],
        }],
        panel_zone: PanelZoneMode::None,
        ..Default::default()
    }
}

fn assert_skipped(outcome: &CheckOutcome, expected: &str) {
    assert!(
        matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("Mx") && reason.contains(expected)),
        "{outcome:?}"
    );
}

#[test]
fn analysis_torque_reaches_all_three_public_design_positions() {
    let min_torque_nmm = 4.547_473_508_864_641e-13;
    let max_torque_nmm = 2.328_306_436_538_696_3e-10;
    for (mx_nmm, fx_n, excluded) in [
        (-100e6_f64, 0., true),
        (0., 0., false),
        (100e6, 0., true),
        (-min_torque_nmm, 0., true),
        (max_torque_nmm, 0., true),
        (0., 2., false),
        (max_torque_nmm, 1., true),
        (max_torque_nmm, 2., false),
    ] {
        let mut model = pipe_column(mx_nmm);
        let moment_y_nmm = if fx_n == 0. { 0. } else { 500. };
        model.load_cases[0].nodal[0].values[0] = fx_n;
        model.load_cases[0].nodal[0].values[4] = moment_y_nmm;
        let solved = linear_static_once(&model, LoadCaseId(0)).unwrap();
        let reaction = solved
            .support_reactions
            .as_ref()
            .unwrap()
            .nodes
            .iter()
            .find(|(id, _)| *id == NodeId(0))
            .unwrap()
            .1;
        assert!((reaction[5] + mx_nmm).abs() <= mx_nmm.abs() * 1e-14);
        assert!((reaction[4] + moment_y_nmm + fx_n * 3000.).abs() <= 1e-9);
        let (_, forces) = solved
            .member_forces
            .iter()
            .find(|(id, _)| *id == COLUMN)
            .unwrap();
        for position in POSITIONS {
            let (_, [n, qy, qz, mx, my, mz]) =
                forces.at.iter().find(|(pos, _)| *pos == position).unwrap();
            assert!((*mx - mx_nmm).abs() <= mx_nmm.abs() * 1e-14);
            if fx_n == 0. {
                assert_eq!([*n, *qy, *qz, *my, *mz], [0.; 5]);
            } else {
                assert_eq!([*n, *qz, *my], [0.; 3]);
                assert!((*qy + fx_n).abs() <= 1e-12);
                assert!((*mz - moment_y_nmm - fx_n * 3000. * (1. - position)).abs() <= 1e-9);
            }
        }
        let report = run_member_design_checks(
            &model,
            &solved.member_forces,
            &solved.panel_moments,
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                ..Default::default()
            },
        )
        .unwrap();
        let (diameter, stresses) = report.member_checks.split_last().unwrap();
        assert_eq!(stresses.len(), POSITIONS.len());
        assert!(matches!(&diameter.2, CheckOutcome::Checked(result)
            if result.basis.contains("9.6") && result.ok()));
        for ((elem, pos, outcome), position) in stresses.iter().zip(POSITIONS) {
            assert_eq!((*elem, *pos), (COLUMN, position));
            if excluded {
                assert_skipped(outcome, EXCLUDED);
            } else if fx_n != 0. {
                assert!(matches!(outcome, CheckOutcome::Skipped { reason }
                    if reason.contains("式(5.24)の同一点") && !reason.contains("Mx")));
            } else {
                let CheckOutcome::Checked(result) = outcome else {
                    panic!("{outcome:?}");
                };
                assert_eq!(result.ratio(), 0.0);
                assert!(result.ok());
            }
        }
    }
}

#[test]
fn steel_bending_ratio_is_retained_with_tiny_torque_and_exactly_zero_shear() {
    use sepika_element::frame::beam::MemberForces;

    // 片持ち柱の先端偶力は各断面で一定。Z = π(100⁴−90⁴)/400 mm³、短期許容曲げ応力度は235 N/mm²。
    for torque_nmm in [0., 2.328_306_436_538_696_3e-10] {
        let mut model = pipe_column(torque_nmm);
        model.load_cases[0].nodal[0].values[4] = 6000.;
        let at = POSITIONS
            .map(|xi| (xi, [0., 0., 0., torque_nmm, 0., 6000.]))
            .to_vec();
        let report = run_member_design_checks(
            &model,
            &[(COLUMN, MemberForces { at })],
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                ..Default::default()
            },
        )
        .unwrap();
        let (_, stresses) = report.member_checks.split_last().unwrap();
        assert_eq!(stresses.len(), POSITIONS.len());
        for ((id, xi, outcome), position) in stresses.iter().zip(POSITIONS) {
            assert_eq!((*id, *xi), (COLUMN, position));
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{outcome:?}");
            };
            assert!(
                (result.ratio() - 9.452_818_754_104_641e-5).abs() < 1e-14,
                "{result:?}"
            );
        }
    }
}

#[test]
fn steel_excludes_pure_and_combined_torsion_across_shapes() {
    let model = pipe_column(0.0);
    let pipe = &model.sections[0];
    let h = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(1), "H形鋼".into());
    let ctx = DesignCtx {
        term: LoadTerm::Short,
        kind: MemberKind::Column,
        length: 3000.0,
        ..Default::default()
    };
    let check = |section: &Section, forces: [f64; 6], ctx: &DesignCtx| {
        SteelDesign.check(
            &MemberForcesAt::from_components(0.5, forces.map(|v| v.is_finite().then_some(v)))
                .unwrap(),
            section,
            &model.materials[0],
            ctx,
        )
    };

    let torque_only = [0.0, 0.0, 0.0, 100e6, 0.0, 0.0];
    assert_skipped(&check(pipe, torque_only, &ctx), EXCLUDED);
    assert_skipped(&check(&h, torque_only, &ctx), EXCLUDED);
    for component in [0, 1, 2, 4, 5] {
        let mut forces = torque_only;
        forces[component] = 1.0;
        assert_skipped(&check(pipe, forces, &ctx), EXCLUDED);
    }
    for mx_nmm in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_skipped(
            &check(pipe, [0.0, 0.0, 0.0, mx_nmm, 0.0, 0.0], &ctx),
            "欠落",
        );
    }
    assert_skipped(
        &check(pipe, [0.0, 0.0, 0.0, f64::MIN_POSITIVE, 0.0, 0.0], &ctx),
        EXCLUDED,
    );

    let long_column = DesignCtx {
        length: 30_000.0,
        lk_y: Some(30_000.0),
        lk_z: Some(30_000.0),
        ..ctx
    };
    for (mx_nmm, expected) in [(100e6, "作用"), (f64::NAN, "欠落")] {
        let outcome = check(pipe, [-10_000.0, 0.0, 0.0, mx_nmm, 0.0, 0.0], &long_column);
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        assert!(!result.ok());
        let provision = &result.components[0];
        assert_eq!(provision.kind, CheckKind::Provision);
        assert!(result.basis.contains("Mx"), "{result:?}");
        assert!(result.basis.contains(EXCLUDED), "{result:?}");
        assert!(result.basis.contains(expected), "{result:?}");
    }

    let invalid_column = DesignCtx {
        lk_y: Some(f64::NAN),
        ..long_column
    };
    let outcome = check(
        pipe,
        [-10_000.0, 0.0, 0.0, 100e6, 0.0, 0.0],
        &invalid_column,
    );
    assert_skipped(&outcome, "圧縮材の強軸・弱軸の座屈長さ");
    assert_skipped(&outcome, EXCLUDED);
}

#[test]
fn steel_torsion_does_not_hide_an_independent_axial_failure() {
    let model = pipe_column(0.0);
    let ctx = DesignCtx {
        term: LoadTerm::Short,
        kind: MemberKind::Column,
        length: 3000.0,
        ..Default::default()
    };
    // 円形鋼管の断面積は π(100²−90²) mm²。引張1,500 kNは短期許容235 N/mm²を超える。
    let axial_n = 1.5e6;
    let expected = axial_n / (1900.0 * std::f64::consts::PI * 235.0);
    for mx in [100e6, f64::NAN] {
        let forces = MemberForcesAt::from_components(
            0.5,
            [axial_n, 0.0, 0.0, mx, 0.0, 0.0].map(|v| v.is_finite().then_some(v)),
        )
        .unwrap();
        let rows: Vec<_> = SteelDesign
            .check_outcomes(&forces, &model.sections[0], &model.materials[0], &ctx)
            .collect();
        let [CheckOutcome::Checked(independent), excluded] = rows.as_slice() else {
            panic!("{rows:?}");
        };
        assert_skipped(excluded, EXCLUDED);
        let [axial] = independent.components.as_slice() else {
            panic!("{independent:?}");
        };
        assert_eq!(axial.kind, CheckKind::Axial);
        assert!((axial.ratio - expected).abs() < 1e-12, "{axial:?}");
        assert!(!independent.ok());
    }
}
