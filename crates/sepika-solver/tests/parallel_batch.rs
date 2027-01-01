// 並列度はプロセス全体で共有されるため、並行実行中に Deterministic へ戻せない。

use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LoadCase,
    LoadCombination, LocalAxis, Material, MaterialCategory, MemberLoad, MemberLoadKind, Model,
    NodalLoad, Node, Section,
};
use sepika_math::parallelism::{set_parallelism, Parallelism};
use sepika_solver::statics::analysis::Analysis;

/// 片持ち梁の先端に X、Y、Z 方向の集中荷重を順に繰り返す。第 n ケースは 100n N。
fn make_model(n_cases: usize) -> Model {
    let load_cases: Vec<LoadCase> = (0..n_cases)
        .map(|i| {
            let mut values = [0.0; 6];
            values[i % 3] = 100.0 * (i as f64 + 1.0);
            LoadCase {
                origin: Default::default(),
                kind: Default::default(),
                id: LoadCaseId(i as u32 + 1),
                name: format!("case{}", i + 1),
                nodal: vec![NodalLoad::manual(NodeId(1), values)],
                member: Vec::new(),
            }
        })
        .collect();
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [1000.0, 0.0, 0.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![Section {
            frame_use: Some(FrameSectionUse::Girder),
            id: SectionId(0),
            name: "beam".into(),
            area: 100.0,
            iy: 833.33,
            iz: 833.33,
            j: 100.0,
            depth: 10.0,
            width: 10.0,
            as_y: 83.33,
            as_z: 83.33,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "mat".into(),
            category: MaterialCategory::Steel,
            young: 20000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: None,
        }],
        load_cases,
        combinations: vec![LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "combo1".into(),
            terms: vec![(LoadCaseId(1), 1.2), (LoadCaseId(2), 1.5)],
        }],
        ..Default::default()
    }
}

#[test]
fn test_parallel_batch_matches_individual() {
    set_parallelism(Parallelism::Threads(2));
    let model = make_model(8);
    let analysis = Analysis::prepare(&model).unwrap();

    let lcs: Vec<LoadCaseId> = (1..=8).map(LoadCaseId).collect();
    let batch = analysis.linear_static_batch(&lcs);
    assert_eq!(batch.len(), 8);
    for (i, lc) in lcs.iter().enumerate() {
        let individual = analysis.linear_static(*lc).unwrap();
        let b = batch[i].as_ref().unwrap();
        assert_eq!(b.disp, individual.disp, "case {} disp mismatch", i + 1);
        assert_eq!(
            b.member_forces.len(),
            individual.member_forces.len(),
            "case {} member_forces length mismatch",
            i + 1
        );
    }
}

#[test]
fn test_parallel_axial_tension_extends_cantilever_by_0_05_mm() {
    set_parallelism(Parallelism::Auto);
    let model = make_model(3);
    let analysis = Analysis::prepare(&model).unwrap();
    let res = analysis.linear_static(LoadCaseId(1)).unwrap();
    let ux_mm = res.disp[1][0];
    assert!((ux_mm - 0.05).abs() < 1e-9, "ux={ux_mm} mm");
}

#[test]
fn test_parallel_combination_batch_matches_individual_displacements() {
    set_parallelism(Parallelism::Threads(2));
    let model = make_model(4);
    let analysis = Analysis::prepare(&model).unwrap();
    let combos = vec![
        model.combinations[0].clone(),
        LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "combo2".into(),
            terms: vec![(LoadCaseId(3), 1.0), (LoadCaseId(4), -0.5)],
        },
    ];
    let batch = analysis.linear_combination_batch(&combos);
    assert_eq!(batch.len(), combos.len());
    for (i, combo) in combos.iter().enumerate() {
        let individual = analysis.linear_combination(combo).unwrap();
        assert_eq!(
            batch[i].as_ref().unwrap().disp,
            individual.disp,
            "combo {} mismatch",
            i
        );
    }
}

#[test]
fn combination_entries_apply_one_effective_coefficient_per_response() {
    let model = make_model(2);
    let analysis = Analysis::prepare(&model).unwrap();
    let case = LoadCaseId(1);
    let irrelevant = LoadCaseId(2);
    let baseline = analysis.linear_static(case).unwrap();
    let other = analysis.linear_static(irrelevant).unwrap();
    let combo = LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "係数が相殺する組合せ".into(),
        terms: vec![
            (case, f64::MAX),
            (irrelevant, 1.0),
            (case, f64::MAX),
            (case, 1.0),
            (case, -f64::MAX),
            (irrelevant, -1.0),
            (case, -f64::MAX),
        ],
    };
    let confirmed = analysis.confirmed_linear_combination(&combo).unwrap();
    assert_eq!(
        confirmed.effective_terms(),
        &[(case, 1.0), (irrelevant, 0.0)]
    );
    assert_eq!(confirmed.result().disp, baseline.disp);

    let combos = std::slice::from_ref(&combo);
    let cases = analysis.linear_static_batch(&[irrelevant, case, irrelevant]);
    assert_eq!(cases.len(), 3);
    assert_eq!(cases[0].as_ref().unwrap().disp, other.disp);
    assert_eq!(cases[1].as_ref().unwrap().disp, baseline.disp);
    assert_eq!(cases[2].as_ref().unwrap().disp, other.disp);
    for result in [
        analysis.linear_combination(&combo),
        analysis.linear_combination_batch(combos).pop().unwrap(),
    ] {
        let result = result.unwrap();
        assert_eq!(result.disp, baseline.disp);
        assert_eq!(result.member_forces[0].1.at, baseline.member_forces[0].1.at);
        assert_eq!(result.story_shears, baseline.story_shears);
    }
}

mod static_analysis_model {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/support/static_analysis_model.rs"
    ));
}

#[test]
fn distinct_case_cancellation_keeps_the_spring_and_member_load_shares_in_any_order() {
    let mut model = static_analysis_model::scalar_model(ElementKind::Beam);
    let [a, b, c] = [0, 1, 2].map(LoadCaseId);
    for id in [b, c] {
        let mut case = model.load_cases[0].clone();
        case.id = id;
        case.name = format!("荷重{}", id.0);
        model.load_cases.push(case);
    }
    for scale in [1e20, f64::MAX] {
        for terms in [
            vec![(a, scale), (b, 1.), (c, -scale)],
            vec![(a, scale), (c, -scale), (b, 1.)],
        ] {
            model.combinations.push(LoadCombination {
                id: sepika_core::ids::LoadCombinationId(model.combinations.len() as _),
                name: "鉛直荷重の相殺".into(),
                display_only: false,
                terms,
            });
        }
    }
    let analysis = Analysis::prepare(&model).unwrap();
    let batch = analysis.linear_combination_batch(&model.combinations);
    for (combo, batched) in model.combinations.iter().zip(batch) {
        let confirmed = analysis.confirmed_linear_combination(combo).unwrap();
        for result in [
            &analysis.linear_combination(combo).unwrap(),
            confirmed.result(),
            &batched.unwrap(),
        ] {
            assert!((result.member_forces[0].1.at[0].1[0] + 500.).abs() < 1e-9);
            assert!((result.disp[1][2] + 0.0025).abs() < 1e-12);
            assert!((result.support_reactions.as_ref().unwrap().total_n[2] - 1000.).abs() < 1e-9);
        }
    }
    let mut overflow = model.combinations[0].clone();
    overflow.terms = vec![(b, f64::MAX)];
    let err = analysis
        .linear_combination(&overflow)
        .unwrap_err()
        .to_string();
    assert!(
        err.contains(&overflow.name) && err.contains("非有限") && err.contains("支点反力"),
        "{err}"
    );
}

#[test]
fn long_axial_reduction_rejects_only_cases_that_lose_positive_brace_stiffness() {
    use sepika_core::model::LoadCaseKind;
    use sepika_solver::statics::linear::linear_static_once;
    let mut model = static_analysis_model::scalar_model(ElementKind::Brace);
    model.nodes[1].coord[2] = 1e155;
    model.elements[0].end_offsets_mm[1][2] = 1e154;
    let mut seismic = model.load_cases[0].clone();
    seismic.kind = LoadCaseKind::Seismic;
    seismic.id = LoadCaseId(1);
    seismic.name = "地震".into();
    model.load_cases.push(seismic);
    let [dead, earthquake] = [LoadCaseId(0), LoadCaseId(1)];
    for (young_n_mm2, area_mm2) in [(2e5, 1e-173), (1e155, 1e-318)] {
        model.materials[0].young = young_n_mm2;
        model.sections[0].area = area_mm2;
        model.stress_cfg.no_long_axial_brace = false;
        let normal = linear_static_once(&model, dead).unwrap();
        model.stress_cfg.no_long_axial_brace = true;
        let analysis = Analysis::prepare(&model).unwrap();
        let batch = analysis.linear_static_batch(&[dead, earthquake]);
        for (case, result) in [dead, earthquake].into_iter().zip(batch) {
            for response in [linear_static_once(&model, case), result] {
                if case == dead {
                    let reason = response.unwrap_err().to_string();
                    assert!(
                        reason.contains("ブレース ID 0")
                            && reason.contains("1e-6")
                            && reason.contains("軸剛性 EA/L が演算で0"),
                        "{reason}"
                    );
                } else {
                    assert_eq!(response.unwrap().disp, normal.disp);
                }
            }
        }
    }
}

#[test]
fn parallel_settings_use_two_stiffness_classes() {
    use sepika_core::model::LoadCaseKind;
    set_parallelism(Parallelism::Threads(2));
    for kind in [ElementKind::Beam, ElementKind::Brace] {
        let mut model = static_analysis_model::scalar_model(kind);
        model.stress_cfg.no_long_axial_column = true;
        model.stress_cfg.no_long_axial_brace = true;
        for (id, load_kind, force) in [
            (1, LoadCaseKind::Dead, 1000.0),
            (2, LoadCaseKind::Seismic, -1000.0),
        ] {
            let mut case = model.load_cases[0].clone();
            case.id = LoadCaseId(id);
            case.kind = load_kind;
            case.nodal[0].values[2] = force;
            model.load_cases.push(case);
        }
        let analysis = Analysis::prepare(&model).unwrap();
        let ids = [LoadCaseId(0), LoadCaseId(1), LoadCaseId(2), LoadCaseId(0)];
        let batch = analysis.linear_static_batch(&ids);
        for (id, result) in ids.iter().zip(batch) {
            let factor = if id.0 == 2 { 1.0 } else { 1e-6 };
            let force = if id.0 == 1 { 1000.0 } else { -1000.0 };
            let expected_u = force / (200000.0 + factor * 200000.0);
            let expected_n = factor * 200000.0 * expected_u;
            let result = result.unwrap();
            assert!((result.disp[1][2] / expected_u - 1.0).abs() < 1e-10);
            assert!((result.member_forces[0].1.at[0].1[0] / expected_n - 1.0).abs() < 1e-10);
            assert_eq!(result.disp, analysis.linear_static(*id).unwrap().disp);
        }
    }
}

#[test]
fn loaded_frame_and_legacy_brace_cases_remain_independent_in_parallel() {
    use sepika_core::model::LoadCaseKind;
    use sepika_solver::statics::linear::linear_static_once;
    set_parallelism(Parallelism::Threads(2));
    for fixed in [false, true] {
        let mut model = static_analysis_model::scalar_model(ElementKind::Beam);
        let mut brace = model.elements[0].clone();
        brace.id = ElemId(1);
        brace.kind = ElementKind::Brace;
        let mut section = model.sections[0].clone();
        section.id = SectionId(1);
        section.frame_use = Some(FrameSectionUse::Brace);
        brace.section = Some(section.id);
        model.elements.push(brace);
        model.sections.push(section);
        model.stress_cfg.no_long_axial_column = true;
        model.stress_cfg.no_long_axial_brace = true;
        if fixed {
            model.nodes[1].restraint = Dof6Mask::FIXED;
        }
        model.load_cases.clear();
        for (id, kind, sign) in [
            (0, LoadCaseKind::Dead, 1.0),
            (1, LoadCaseKind::Seismic, -1.0),
        ] {
            model.load_cases.push(LoadCase {
                origin: Default::default(),
                id: LoadCaseId(id),
                name: format!("loaded-{id}"),
                kind,
                nodal: vec![NodalLoad::manual(
                    NodeId(1),
                    [0.0, 0.0, sign * 1000.0, 0.0, 0.0, 0.0],
                )],
                member: vec![
                    MemberLoad::manual(
                        ElemId(0),
                        [0.0, 0.0, sign],
                        MemberLoadKind::Point { a: 500.0, p: 600.0 },
                    ),
                    MemberLoad::manual(
                        ElemId(1),
                        [0.0, 0.0, sign],
                        MemberLoadKind::Point { a: 500.0, p: 200.0 },
                    ),
                ],
            });
        }
        let analysis = Analysis::prepare(&model).unwrap();
        let expected: Vec<_> = model
            .load_cases
            .iter()
            .map(|case| linear_static_once(&model, case.id).unwrap())
            .collect();
        if !fixed {
            assert!((expected[0].disp[1][2] - 1400.0 / 200000.4).abs() < 1e-12);
        }
        for ids in [
            [LoadCaseId(0), LoadCaseId(1), LoadCaseId(0)],
            [LoadCaseId(1), LoadCaseId(0), LoadCaseId(1)],
        ] {
            for (id, result) in ids.into_iter().zip(analysis.linear_static_batch(&ids)) {
                let actual = result.unwrap();
                let expected = &expected[id.index()];
                assert_eq!(actual.disp, expected.disp);
                assert_eq!(actual.panel_moments, expected.panel_moments);
                assert_eq!(actual.member_forces.len(), expected.member_forces.len());
                for (actual, expected) in actual.member_forces.iter().zip(&expected.member_forces) {
                    assert_eq!(actual.0, expected.0);
                    assert_eq!(actual.1.at, expected.1.at);
                }
            }
        }
    }
}
