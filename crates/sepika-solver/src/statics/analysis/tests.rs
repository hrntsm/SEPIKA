use super::seismic::{distribute_seismic_forces, main_system_weight};
use super::*;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    Constraint, ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LoadCase,
    LoadCombination, LocalAxis, Material, MaterialCategory, MemberLoad, MemberLoadKind, NodalLoad,
    Node, Section, Story, StoryLevelKind, StoryStructure,
};
use sepika_core::model::{FloorRegion, SlabPlate};

fn make_cantilever_model() -> Model {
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
        load_cases: vec![
            LoadCase {
                origin: Default::default(),
                kind: Default::default(),
                id: LoadCaseId(1),
                name: "axial".into(),
                nodal: vec![NodalLoad::manual(
                    NodeId(1),
                    [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                )],
                member: Vec::new(),
            },
            LoadCase {
                origin: Default::default(),
                kind: Default::default(),
                id: LoadCaseId(2),
                name: "shear".into(),
                nodal: vec![NodalLoad::manual(
                    NodeId(1),
                    [0.0, 500.0, 0.0, 0.0, 0.0, 0.0],
                )],
                member: Vec::new(),
            },
        ],
        combinations: vec![LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "combo1".into(),
            terms: vec![(LoadCaseId(1), 1.2), (LoadCaseId(2), 1.5)],
        }],
        ..Default::default()
    }
}

fn add_concrete_wall_section(model: &mut Model, thickness: Option<f64>) -> SectionId {
    let material_id = MaterialId(model.materials.len() as u32);
    model.materials.push(Material {
        id: material_id,
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 23_000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    let id = SectionId(model.sections.len() as u32);
    let mut section = Section::zero(id, "W".into());
    section.frame_use = Some(FrameSectionUse::Wall);
    section.material = Some(material_id);
    section.thickness = thickness;
    model.sections.push(section);
    id
}

fn direction_model(loads: Vec<MemberLoad>) -> Model {
    let mut model = make_cantilever_model();
    model.load_cases = vec![LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "方向対照".into(),
        nodal: vec![],
        member: loads,
        kind: Default::default(),
    }];
    model.combinations.clear();
    model
}

#[test]
fn nodal_planar_flexibility_requires_existing_node_and_independent_dofs() {
    let mut model = make_cantilever_model();
    let analysis = Analysis::prepare(&model).unwrap();
    let c = analysis.nodal_planar_flexibility(NodeId(1)).unwrap();
    assert!(c[0][0] > 0.0 && c[1][1] > 0.0 && c[2][2] > 0.0);
    let response = analysis.rigid_floor_response(NodeId(1)).unwrap();
    assert_eq!(response, rigid_floor_response(&model, NodeId(1)).unwrap());
    assert!(response.torsional_stiffness_nmm > 0.0);
    assert!(analysis.rigid_floor_response(NodeId(2)).is_err());
    let missing = analysis.nodal_planar_flexibility(NodeId(2)).unwrap_err();
    assert!(
        matches!(missing, SolveError::InvalidInput(reason) if reason.contains("節点2が存在しません"))
    );

    let mut tied = Dof6Mask::FREE;
    tied.set_fixed(Dof::Ux);
    model.constraints.push(Constraint::RigidLink {
        master: NodeId(0),
        slaves: vec![NodeId(1)],
        dofs: tied,
    });
    let analysis = Analysis::prepare(&model).unwrap();
    let dependent = analysis.nodal_planar_flexibility(NodeId(1)).unwrap_err();
    assert!(
        matches!(dependent, SolveError::InvalidInput(reason) if reason.contains("節点1") && reason.contains("独立自由度"))
    );
}

#[test]
fn member_load_directions_reject_before_solve_even_with_zero_intensity_and_all_dofs_fixed() {
    for kind in [
        MemberLoadKind::Point { a: 250.0, p: 100.0 },
        MemberLoadKind::Point { a: 250.0, p: 0.0 },
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 7.0,
            w2: 7.0,
        },
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 0.0,
            w2: 0.0,
        },
    ] {
        for dir in [
            [0.0; 3],
            [1e-13, 0.0, 0.0],
            [1e-300, 0.0, 0.0],
            [1e300, 0.0, 0.0],
            [f64::from_bits(1e-12_f64.to_bits() - 1), 0.0, 0.0],
            [f64::NAN, 0.0, 0.0],
            [0.0, f64::INFINITY, 0.0],
            [0.0, 0.0, f64::NEG_INFINITY],
        ] {
            for all_fixed in [false, true] {
                let mut load = MemberLoad::manual(ElemId(0), dir, kind.clone());
                load.name = "保持する荷重".into();
                let mut model = direction_model(vec![load]);
                if all_fixed {
                    model.nodes[1].restraint = Dof6Mask::FIXED;
                }
                assert!(model.validate().is_ok(), "未完成入力の保存契約を維持する");
                let before = format!("{model:?}");
                let error = Analysis::prepare(&model)
                    .err()
                    .expect("不正方向は解析を拒否する")
                    .to_string();
                let Err(direct_error) =
                    crate::statics::linear::linear_static_once(&model, LoadCaseId(0))
                else {
                    panic!("公開静解析も方向不備を拒否する");
                };
                assert_eq!(direct_error.to_string(), error);
                for token in [
                    "荷重ケース 0",
                    "方向対照",
                    "member[0]",
                    "保持する荷重",
                    "部材 0",
                    "作用方向",
                ] {
                    assert!(error.contains(token), "{error}");
                }
                assert!(precheck::model_issues(&model)
                    .iter()
                    .any(|issue| issue.message.contains("作用方向")
                        && issue.severity == precheck::IssueSeverity::Error));
                assert_eq!(format!("{model:?}"), before);
            }
        }
    }
}

#[test]
fn defined_member_load_directions_preserve_equilibrium_and_zero_effect_cases() {
    for (kind, force_n, moment_nmm) in [
        (MemberLoadKind::Point { a: 250.0, p: 100.0 }, 100.0, 25000.0),
        (
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 7.0,
                w2: 7.0,
            },
            7000.0,
            3500000.0,
        ),
    ] {
        for dir in [
            [0.0, 0.0, -1.0],
            [0.0, 0.0, -2.0],
            [0.0, 3.0, -4.0],
            [0.0, 0.0, -1e-12],
            [0.0, 0.0, -f64::from_bits(1e-12_f64.to_bits() + 1)],
            [1e-10, 0.0, -2.0],
            [0.0, 2.0, 0.0],
            [2.0, 0.0, 0.0],
        ] {
            let load = MemberLoad::manual(ElemId(0), dir, kind.clone());
            let model = direction_model(vec![load]);
            let result = Analysis::prepare(&model)
                .unwrap()
                .linear_static(LoadCaseId(0))
                .unwrap();
            let direct = crate::statics::linear::linear_static_once(&model, LoadCaseId(0)).unwrap();
            assert_eq!(direct.disp, result.disp);
            assert_eq!(direct.member_forces[0].1.at, result.member_forces[0].1.at);
            let f = result.member_forces[0].1.at[0].1;
            let axial = dir == [2.0, 0.0, 0.0];
            assert!(
                (f[0].hypot(f[1]).hypot(f[2]) - force_n).abs() < 1e-6,
                "{dir:?}: {f:?}"
            );
            assert!(
                (f[4].hypot(f[5]) - if axial { 0.0 } else { moment_nmm }).abs() < 1e-5,
                "{dir:?}: {f:?}"
            );
            assert!(result.disp.iter().flatten().all(|x| x.is_finite()));
            assert_eq!(model.load_cases[0].member[0].dir, dir);
        }
        let down = MemberLoad::manual(ElemId(0), [0.0, 0.0, -2.0], kind.clone());
        let up = MemberLoad::manual(ElemId(0), [0.0, 0.0, 1.0], kind);
        let model = direction_model(vec![down, up]);
        let result = Analysis::prepare(&model)
            .unwrap()
            .linear_static(LoadCaseId(0))
            .unwrap();
        assert!(result.disp.iter().flatten().all(|x| x.abs() < 1e-10));
        assert!(result.member_forces[0]
            .1
            .at
            .iter()
            .flat_map(|(_, f)| f)
            .all(|x| x.abs() < 1e-6));
    }
    for loads in [
        vec![],
        vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -2.0],
            MemberLoadKind::Point { a: 250.0, p: 0.0 },
        )],
        vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -2.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 0.0,
                w2: 0.0,
            },
        )],
    ] {
        let result = Analysis::prepare(&direction_model(loads))
            .unwrap()
            .linear_static(LoadCaseId(0))
            .unwrap();
        assert!(result.disp.iter().flatten().all(|x| x.abs() < 1e-10));
    }
    let signed = MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -2.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 7.0,
            w2: -7.0,
        },
    );
    let result = Analysis::prepare(&direction_model(vec![signed]))
        .unwrap()
        .linear_static(LoadCaseId(0))
        .unwrap();
    let f = result.member_forces[0].1.at[0].1;
    assert!(f[1].hypot(f[2]) < 1e-6);
    assert!((f[4].hypot(f[5]) - 1166666.6666666667).abs() < 1e-5);
}

#[test]
fn public_dynamic_and_pushover_entries_reject_direction_before_early_returns() {
    use crate::common::constraint::Reducer;
    use crate::dynamic::{damping::Damping, eigen::solve_eigen, timehistory::*};
    use sepika_core::dof::DofMap;
    for kind in [
        MemberLoadKind::Point { a: 250.0, p: 100.0 },
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 7.0,
            w2: 7.0,
        },
    ] {
        for all_fixed in [false, true] {
            let mut model =
                direction_model(vec![MemberLoad::manual(ElemId(0), [0.0; 3], kind.clone())]);
            if all_fixed {
                model.nodes[1].restraint = Dof6Mask::FIXED;
            }
            let dofmap = DofMap::build(&model);
            let reducer = Reducer::build(&model, &dofmap);
            let wave = GroundMotion {
                dt: 0.01,
                accel_x: vec![0.0],
                accel_y: None,
            };
            let newmark = NewmarkCfg::average_accel();
            let damping = Damping::MassProportional { h: 0.0, omega: 1.0 };
            let initial = vec![0.0; reducer.n_indep];
            let errors = [
                {
                    let Err(error) = solve_eigen(&model, &dofmap, &reducer, 0) else {
                        panic!("固有値入口も全ケースを検査する");
                    };
                    error.to_string()
                },
                {
                    let Err(error) = linear_time_history_analysis(
                        &model, &dofmap, &reducer, &wave, &newmark, &damping, &initial, &initial,
                        None,
                    ) else {
                        panic!("線形時刻歴入口も全ケースを検査する");
                    };
                    error.to_string()
                },
                {
                    let Err(error) = nonlinear_time_history_analysis(
                        &model,
                        &dofmap,
                        &reducer,
                        &wave,
                        &newmark,
                        &damping,
                        Default::default(),
                        &initial,
                        &initial,
                        NonlinearThCfg::default(),
                    ) else {
                        panic!("非線形時刻歴は長期載荷前に拒否する");
                    };
                    error.to_string()
                },
                {
                    let Err(error) = crate::nonlinear::pushover::pushover_analysis::<
                        crate::mechanics::Mechanics,
                    >(
                        &model, &dofmap, &reducer, SeismicDir::X, 1, 1.0, &[]
                    ) else {
                        panic!("増分解析は長期載荷前に拒否する");
                    };
                    error
                },
            ];
            for error in errors {
                for token in ["荷重ケース 0", "member[0]", "部材 0", "作用方向"] {
                    assert!(error.contains(token), "{error}");
                }
            }
        }
    }
}

#[test]
fn test_prepare_reports_diagnostics() {
    let expect = |model: &Model, needle: &str| {
        let err = Analysis::prepare(model)
            .err()
            .unwrap_or_else(|| panic!("不備「{needle}」を検出せず prepare が成功した"));
        let msg = err.to_string();
        assert!(msg.contains(needle), "期待={needle} 実際={msg}");
    };

    let err = Analysis::prepare(&Model::default()).err().unwrap();
    assert!(matches!(err, SolveError::InvalidInput(_)), "{err:?}");

    let mut model = make_cantilever_model();
    for n in &mut model.nodes {
        n.restraint = Dof6Mask::FREE;
    }
    expect(&model, "拘束");

    let mut model = make_cantilever_model();
    model.elements[0].section = None;
    expect(&model, "i/j端の断面");

    let mut model = make_cantilever_model();
    model.sections[0].material = None;
    expect(&model, "i/j端の材料");

    let mut model = make_cantilever_model();
    model.nodes.push(Node {
        id: NodeId(2),
        coord: [0.0, 5000.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    expect(&model, "接続されていない節点");

    let mut model = make_cantilever_model();
    model.constraints.push(Constraint::RigidLink {
        master: NodeId(99),
        slaves: vec![NodeId(1)],
        dofs: Dof6Mask::FIXED,
    });
    expect(&model, "constraints[0] RigidLink.master -> Node 99");

    let mut model = make_cantilever_model();
    model.sections[0].as_y = 0.0;
    expect(&model, "有効せん断断面積");
    let mut model = make_cantilever_model();
    model.sections[0].as_z = 0.0;
    expect(&model, "有効せん断断面積");
}

mod steel_shear_area {
    use super::precheck::{elastic_member_issues, model_issues, IssueSeverity, IssueTargets};
    use super::*;
    use sepika_core::model::PropertyBasis::{Shape, Supplied};
    use sepika_core::section_shape::SectionShape;

    fn girder(shape: SectionShape) -> Model {
        let mut model = make_cantilever_model();
        let mut section = shape.input_section(SectionId(0), "G1".into()).unwrap();
        section.material = Some(MaterialId(0));
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections[0] = section;
        model
    }

    fn box_shape(horizontal_thick_mm: f64, corner_r_mm: Option<f64>) -> SectionShape {
        SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: horizontal_thick_mm,
            corner_r: corner_r_mm,
        }
    }

    #[test]
    fn only_unverified_automatic_directions_warn_without_blocking_preparation() {
        for shape in [
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(13.0),
            },
            box_shape(12.0, Some(0.0)),
            box_shape(12.0, Some(24.0)),
            SectionShape::SteelRoundBar { dia: 40.0 },
        ] {
            let mut model = girder(shape);
            assert!(model_issues(&model).is_empty());
            model.materials[0].poisson = 0.25;
            for (asy, asz, qy, qz) in [
                (Shape, Shape, true, true),
                (Supplied, Shape, true, false),
                (Shape, Supplied, false, true),
                (Supplied, Supplied, false, false),
            ] {
                model.sections[0].property_basis.as_y = asy;
                model.sections[0].property_basis.as_z = asz;
                let issues = model_issues(&model);
                assert_eq!(issues.len(), usize::from(qy || qz));
                if let Some(issue) = issues.first() {
                    assert_eq!(issue.code, "D06067");
                    assert_eq!(issue.severity, IssueSeverity::Warning);
                    assert_eq!(issue.targets, IssueTargets::Members(vec![ElemId(0)]));
                    assert_eq!(issue.short.contains("Asz（Qy）"), qy);
                    assert_eq!(issue.short.contains("Asy（Qz）"), qz);
                    assert!(issue.short.contains("せん断変形を過小評価"));
                }
                assert!(elastic_member_issues(&model).is_empty());
                Analysis::prepare(&model).unwrap();
            }
        }
    }

    #[test]
    fn unknown_radius_and_stale_shape_values_still_warn() {
        let mut model = girder(box_shape(12., Some(24.)));
        model.sections[0].as_z = 9024.;
        let rows = model_issues(&model);
        assert_eq!(rows.len(), 1);
        assert!(rows[0].short.contains("Asz（Qy）") && !rows[0].short.contains("Asy"));
        let model = girder(SectionShape::SteelH {
            height: 400.,
            width: 200.,
            web_thick: 8.,
            flange_thick: 13.,
            root_r: None,
        });
        assert!(model_issues(&model).iter().any(|row| row.code == "D06067"));
    }

    #[test]
    fn unused_end_only_and_axial_sections_do_not_warn() {
        let mut model = girder(SectionShape::SteelPipe {
            outer_dia: 200.0,
            thick: 10.0,
        });
        let mut section =
            SectionShape::SteelRoundBar { dia: 40.0 }.to_section(SectionId(1), "G2".into());
        section.material = Some(MaterialId(0));
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(section);
        assert!(model_issues(&model).is_empty());
        model.set_member_end_sections(ElemId(0), [Some(SectionId(1)); 2]);
        assert!(model_issues(&model).is_empty());
        model.set_member_end_sections(ElemId(0), [None; 2]);
        model.elements[0].section = Some(SectionId(1));
        model.elements[0].kind = ElementKind::Brace;
        model.sections[1].frame_use = Some(FrameSectionUse::Brace);
        assert!(model_issues(&model).is_empty());
    }

    #[test]
    fn unresolved_box_or_zero_supplied_area_remains_an_error() {
        let mut zero = girder(SectionShape::SteelRoundBar { dia: 40.0 });
        zero.sections[0].property_basis.as_z = Supplied;
        zero.sections[0].as_z = 0.0;
        for model in [
            girder(box_shape(12.0, None)),
            girder(box_shape(16.0, Some(0.0))),
            zero,
        ] {
            let issues = model_issues(&model);
            assert!(issues
                .iter()
                .any(|issue| issue.severity == IssueSeverity::Error));
            assert!(issues.iter().all(|issue| issue.code != "D06067"));
            assert!(Analysis::prepare(&model).is_err());
        }
    }
}

#[test]
fn brace_unknown_box_radius_is_returned_as_prepare_error_before_factory_construction() {
    use sepika_core::section_shape::SectionShape;
    let mut model = make_cantilever_model();
    let mut section = SectionShape::SteelBox {
        height: 400.0,
        width: 200.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: None,
    }
    .input_section(SectionId(0), "未知ブレース".into())
    .unwrap();
    section.material = Some(MaterialId(0));
    section.frame_use = Some(FrameSectionUse::Brace);
    model.sections[0] = section;
    model.elements[0].kind = ElementKind::Brace;
    let error = Analysis::prepare(&model)
        .err()
        .expect("未知寸法は公開解析入口でエラーにする");
    assert!(error.to_string().contains("角R"));
    assert!(error.to_string().contains("未算定"));
}

#[test]
fn test_model_issues_collects_every_issue() {
    use super::precheck::{model_issues, IssueTargets};

    let mut model = make_cantilever_model();
    // 材料は断面が持つため、断面未割当と材料未割当は別々の部材でしか同時に起きない。
    let mut second = model.elements[0].clone();
    second.id = sepika_core::ids::ElemId(1);
    model.elements.push(second);
    model.elements[0].section = None;
    model.sections[0].material = None;
    for n in &mut model.nodes {
        n.restraint = Dof6Mask::FREE;
    }

    let issues = model_issues(&model);
    let messages: Vec<&str> = issues.iter().map(|i| i.message.as_str()).collect();
    assert!(
        messages.iter().any(|m| m.contains("拘束(支点)")),
        "{messages:?}"
    );
    assert!(
        messages.iter().any(|m| m.contains("断面が未割当")),
        "{messages:?}"
    );
    assert!(
        messages.iter().any(|m| m.contains("材料が未割当")),
        "{messages:?}"
    );

    let section_issue = issues
        .iter()
        .find(|i| i.message.contains("断面が未割当"))
        .unwrap();
    assert_eq!(
        section_issue.targets,
        IssueTargets::Members(vec![model.elements[0].id])
    );

    assert!(model_issues(&make_cantilever_model()).is_empty());
}

#[test]
fn linear_preparation_accepts_vertical_girder_and_horizontal_column() {
    for (usage, point) in [
        (FrameSectionUse::Girder, [0., 0., 1000.]),
        (FrameSectionUse::Column, [0., 1000., 0.]),
    ] {
        let mut model = make_cantilever_model();
        model.nodes[1].coord = point;
        model.elements[0].local_axis.ref_vector = [1., 0., 0.];
        model.sections[0].frame_use = Some(usage);
        let before = model.clone();
        Analysis::prepare(&model).unwrap_or_else(|e| panic!("{usage:?}: {e}"));
        assert!(model.eq_ignoring_dofmap(&before));
    }
}

#[test]
fn test_model_issues_errors_on_invalid_rebar_geometry() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity};
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};

    let mut model = make_cantilever_model();
    model.nodes[1].coord = [0.0, 0.0, 3000.0];
    let mut sec = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4, 2],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
    .to_section(SectionId(0), "RCC".into());
    sec.rebar_material = Some(MaterialId(0));
    sec.shear_rebar_material = Some(MaterialId(0));
    sec.frame_use = Some(FrameSectionUse::Column);
    model.sections[0] = sec;

    let issues = model_issues(&model);
    assert!(
        issues
            .iter()
            .any(|i| i.severity == IssueSeverity::Error
                && i.message.contains("実配筋の幾何が不整合")),
        "{:?}",
        issues.iter().map(|i| &i.message).collect::<Vec<_>>()
    );
    assert!(precheck_model(&model).is_err());
}

#[test]
fn 準備診断は柱頭だけにある未割当材料と不正な配筋を特定する() {
    use super::precheck::elastic_member_issues;
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};

    let mut model = make_cantilever_model();
    model.nodes[1].coord = [0.0, 0.0, 3000.0];
    let sec = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
    .to_section(SectionId(0), "RCC".into());
    let mut sec = sec;
    sec.frame_use = Some(FrameSectionUse::Column);
    model.sections[0] = sec;

    let mut head = model.sections[0].clone();
    head.id = SectionId(1);
    head.name = "柱頭".into();
    model.sections[0].material = Some(MaterialId(0));
    model.sections[0].rebar_material = Some(MaterialId(0));
    model.sections[0].shear_rebar_material = Some(MaterialId(0));
    if let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut head.shape {
        rebar.cover = 400.;
    }
    model.sections.push(head);
    model.set_member_end_sections(model.elements[0].id, [None, Some(SectionId(1))]);
    let issues = elastic_member_issues(&model);
    for needle in [
        "断面に材料が未割当",
        "主筋の材料が未割当",
        "せん断補強筋の材料が未割当",
        "実配筋の幾何が不整合",
    ] {
        assert!(
            issues
                .iter()
                .any(|i| i.message.contains("j端") && i.message.contains(needle)),
            "{needle} {:?}",
            issues.iter().map(|i| &i.message).collect::<Vec<_>>()
        );
    }
}

#[test]
fn test_model_issues_detects_new_rc_column_material_missing() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};

    let mut model = make_cantilever_model();
    model.nodes[1].coord = [0.0, 0.0, 3000.0];
    let sec = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
    .to_section(SectionId(0), "RCC".into());
    let mut sec = sec;
    sec.frame_use = Some(FrameSectionUse::Column);
    model.sections[0] = sec;

    let issues = model_issues(&model);
    assert!(
        issues.iter().any(|i| i.severity == IssueSeverity::Error
            && i.message.contains("主筋の材料が未割当")),
        "{:?}",
        issues.iter().map(|i| &i.message).collect::<Vec<_>>()
    );
    assert!(
        issues.iter().any(|i| i.severity == IssueSeverity::Error
            && i.message.contains("せん断補強筋の材料が未割当")),
        "{:?}",
        issues.iter().map(|i| &i.message).collect::<Vec<_>>()
    );
}

#[test]
fn test_model_issues_rejects_a_secondary_section_on_a_primary_member() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity};
    use sepika_core::section_shape::SectionShape;

    let mut model = make_cantilever_model();
    let mut sec = SectionShape::SteelBox {
        height: 300.0,
        width: 300.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    }
    .to_section(SectionId(0), "間柱用鋼管".into());
    sec.material = Some(MaterialId(0));
    sec.frame_use = Some(FrameSectionUse::Post);
    model.sections[0] = sec;

    let issues = model_issues(&model);
    assert!(
        issues.iter().any(|i| {
            i.severity == IssueSeverity::Error
                && i.message.contains("SectionId(0)")
                && i.message.contains("用途")
        }),
        "{:?}",
        issues
            .iter()
            .map(|issue| &issue.message)
            .collect::<Vec<_>>()
    );
    assert!(precheck_model(&model).is_err());
}

#[test]
fn test_model_issues_errors_on_invalid_rc_material() {
    use super::precheck::{model_issues, IssueSeverity, IssueTargets};
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, SectionShape};

    for fc in [None, Some(0.0), Some(f64::NAN)] {
        let mut model = make_cantilever_model();
        model.sections[0].shape = Some(SectionShape::RcBeamRect {
            b: 600.0,
            d: 600.0,
            rebar: RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                top: vec![8],
                bottom: vec![8],
                cover: 50.0,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        });
        model.materials[0].fc = fc;
        let issue = model_issues(&model)
            .into_iter()
            .find(|i| i.short == "コンクリート Fc が未設定、0 以下、または非有限値です")
            .expect("不正な RC の Fc は入力不備になるはず");
        assert_eq!(issue.severity, IssueSeverity::Error);
        assert_eq!(issue.targets, IssueTargets::Members(vec![ElemId(0)]));
    }
}

#[test]
fn test_model_issues_rejects_slab_without_section() {
    use super::precheck::{model_issues, precheck_model};
    use sepika_core::ids::{FloorRegionId, SectionId};
    use sepika_core::model::DistributionMethod;

    let mut model = make_cantilever_model();
    let n = model.nodes.len() as u32;
    for (i, c) in [[0.0, 1000.0, 0.0], [1000.0, 1000.0, 0.0]]
        .into_iter()
        .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(n + i as u32),
            coord: c,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(n + 1), NodeId(n)];
    // 既存の梁0→1だけでは床領域が閉じず、床板の未所属エラーも発生する。
    for (i, j) in [(1, n + 1), (n + 1, n), (n, 0)] {
        model.elements.push(ElementData {
            id: ElemId(model.elements.len() as u32),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(i), NodeId(j)],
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
        });
    }
    let slab_id = model.add_enclosed_slab_from_nodes(
        &boundary,
        SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section: None,
            loads: Vec::new(),
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        },
    );
    let mut region = FloorRegion::new(FloorRegionId(0), boundary);
    region.slab_ids.push(slab_id);
    model.floor_regions.push(region);

    model.stories.push(sepika_core::model::Story::new(
        sepika_core::ids::StoryId(0),
        "基準階".into(),
        Some(0.),
        Some(0.),
    ));
    model.stories.push(sepika_core::model::Story::new(
        sepika_core::ids::StoryId(1),
        "上階".into(),
        Some(3000.),
        Some(0.),
    ));
    model.slabs[0].reference_story = Some(sepika_core::ids::StoryId(0));
    model.slabs[0].vertical_eccentricity_mm = Some(0.);
    let msgs: Vec<String> = model_issues(&model)
        .into_iter()
        .map(|i| i.message)
        .collect();
    assert!(
        msgs.iter().any(|m| m.contains("断面が未割当の床")),
        "{msgs:?}"
    );
    assert!(precheck_model(&model).is_err());

    let sid = SectionId(model.sections.len() as u32);
    model.sections.push(sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Slab),
        ..sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
            .to_section(sid, "S15".into())
    });
    model.slabs[0].plate.section = Some(sid);
    let msgs: Vec<String> = model_issues(&model)
        .into_iter()
        .map(|i| i.message)
        .collect();
    assert!(
        msgs.iter().any(|m| m.contains("断面の材料または板厚")),
        "{msgs:?}"
    );

    let mid = sepika_core::ids::MaterialId(model.materials.len() as u32);
    model.materials.push(sepika_core::model::Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: mid,
        name: "Fc24".into(),
        category: sepika_core::model::MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    model.sections[sid.index()].material = Some(mid);
    let msgs: Vec<String> = model_issues(&model)
        .into_iter()
        .filter(|i| i.severity == super::precheck::IssueSeverity::Error)
        .map(|i| i.message)
        .collect();
    assert!(!msgs.iter().any(|m| m.contains("床")), "{msgs:?}");
}

#[test]
fn test_model_issues_warns_story_without_diaphragm() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity};
    use sepika_core::ids::StoryId;
    use sepika_core::model::Story;

    let mut model = make_cantilever_model();
    model
        .stories
        .push(Story::new(StoryId(0), "1F".into(), Some(0.0), Some(0.0)));
    model.stories.push(Story {
        node_ids: vec![NodeId(1)],
        ..Story::new(StoryId(1), "2F".into(), Some(3000.0), Some(0.0))
    });

    let issues = model_issues(&model);
    let warning = issues
        .iter()
        .find(|i| i.message.contains("剛床のない階"))
        .unwrap_or_else(|| panic!("剛床のない階の警告が出ていない: {:?}", issues.len()));
    assert_eq!(warning.severity, IssueSeverity::Warning);
    assert!(warning.message.contains("2F"), "{}", warning.message);
    assert!(precheck_model(&model).is_ok());
}

#[test]
fn test_model_issues_errors_on_duplicate_story_names() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity};
    use sepika_core::ids::StoryId;
    use sepika_core::model::Story;

    let mut model = make_cantilever_model();
    let story = |id: u32, name: &str, elevation: f64| {
        Story::new(StoryId(id), name.into(), Some(elevation), Some(0.0))
    };
    model.stories.push(story(0, "2F", 3000.0));
    model.stories.push(story(1, "2F ", 6000.0));

    let issues = model_issues(&model);
    let issue = issues
        .iter()
        .find(|i| i.message.contains("階名が重複"))
        .expect("階名の重複が診断に出ていない");
    assert_eq!(issue.severity, IssueSeverity::Error);
    assert!(issue.message.contains("2F"), "{}", issue.message);
    assert!(precheck_model(&model).is_err());

    model.stories[1].name = "3F".into();
    assert!(precheck_model(&model).is_ok());
}

/// 剛床マスターの水平拘束検査用の 2 階モデル。
///
/// `story_index` の階に剛床を 1 つ置き、マスター節点の拘束と地震用重量を指定する。
fn make_two_story_diaphragm_model(
    story_index: usize,
    master_restraint: Dof6Mask,
    seismic_weight: Option<f64>,
    diaphragm_weight: Option<f64>,
) -> Model {
    let master = NodeId(story_index as u32);
    let mut nodes = vec![
        Node {
            id: NodeId(0),
            coord: [0.0, 0.0, 0.0],
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: Some(StoryId(0)),
            support_spring: None,
        },
        Node {
            id: NodeId(1),
            coord: [0.0, 0.0, 3000.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: Some(StoryId(1)),
            support_spring: None,
        },
    ];
    nodes[master.index()].restraint = master_restraint;
    Model {
        nodes,
        stories: vec![
            Story {
                node_ids: vec![NodeId(0)],
                seismic_weight: Some(500.0),
                structure: StoryStructure::Rc,
                ..Story::new(StoryId(0), "1F".into(), Some(0.0), Some(0.0))
            },
            Story {
                node_ids: vec![NodeId(1)],
                seismic_weight,
                structure: StoryStructure::Rc,
                ..Story::new(StoryId(1), "2F".into(), Some(3000.0), Some(0.0))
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
            name: "col".into(),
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
        constraints: vec![Constraint::RigidDiaphragm {
            story: StoryId(story_index as u32),
            master,
            slaves: Vec::new(),
            weight: diaphragm_weight,
            ci_override: None,
        }],
        ..Default::default()
    }
}

fn has_restrained_diaphragm_master_issue(model: &Model) -> bool {
    use super::precheck::model_issues;
    model_issues(model)
        .iter()
        .any(|i| i.message.contains("剛床マスターが水平拘束"))
}

#[test]
fn test_model_issues_diaphragm_master_horizontal_restraint() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity, IssueTargets};
    use sepika_core::dof::Dof;

    let mut r = Dof6Mask::FREE;
    r.set_fixed(Dof::Ux);
    r.set_fixed(Dof::Uy);
    r.set_fixed(Dof::Rz);
    let model = make_two_story_diaphragm_model(0, r, Some(800.0), Some(800.0));
    assert!(
        !has_restrained_diaphragm_master_issue(&model),
        "基部の水平拘束は許容される"
    );

    let mut r = Dof6Mask::FREE;
    r.set_fixed(Dof::Ux);
    let model = make_two_story_diaphragm_model(1, r, Some(800.0), None);
    assert!(has_restrained_diaphragm_master_issue(&model));
    assert!(precheck_model(&model).is_err());
    let issue = model_issues(&model)
        .into_iter()
        .find(|i| i.message.contains("剛床マスターが水平拘束"))
        .expect("水平拘束の不備が出ていない");
    assert_eq!(issue.severity, IssueSeverity::Error);
    assert!(issue.message.contains("2F"), "{}", issue.message);
    assert_eq!(issue.targets, IssueTargets::Nodes(vec![NodeId(1)]));

    let mut r = Dof6Mask::FREE;
    r.set_fixed(Dof::Uy);
    let model = make_two_story_diaphragm_model(1, r, Some(0.0), Some(0.0));
    assert!(
        !has_restrained_diaphragm_master_issue(&model),
        "重量 0 の階は対象外"
    );
}

#[test]
fn test_model_issues_errors_on_member_load_beyond_length() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity};
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    let mut model = make_cantilever_model();
    let elem = model.elements[0].id;
    let l = model.member_length(&model.elements[0]);
    assert!(l > 0.0);

    model.load_cases[0].member.push(MemberLoad::manual(
        elem,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: l,
            w1: 1.0,
            w2: 1.0,
        },
    ));
    assert!(
        !model_issues(&model)
            .iter()
            .any(|i| i.message.contains("集中荷重位置")),
        "全長載荷は不備ではない"
    );

    model.load_cases[0].member.push(MemberLoad::manual(
        elem,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Point {
            a: l + 100.0,
            p: 1000.0,
        },
    ));
    let issues = model_issues(&model);
    let issue = issues
        .iter()
        .find(|i| i.message.contains("集中荷重位置"))
        .expect("集中荷重位置の不備が診断に出ていない");
    assert!(
        issue.message.contains("member[1] 部材 0"),
        "{}",
        issue.message
    );
    assert!(
        issue.message.contains("a=1100 mm") && issue.message.contains("材長 1000 mm"),
        "{}",
        issue.message
    );
    assert_eq!(issue.severity, IssueSeverity::Error);
    assert!(precheck_model(&model).is_err());
}

#[test]
fn test_model_issues_skips_isolated_nodes_without_elements() {
    use super::precheck::model_issues;

    let mut model = make_cantilever_model();
    model.elements.clear();

    let messages: Vec<String> = model_issues(&model)
        .into_iter()
        .map(|i| i.message)
        .collect();
    assert!(
        messages.iter().any(|m| m.contains("部材がありません")),
        "{messages:?}"
    );
    assert!(
        !messages.iter().any(|m| m.contains("接続されていない節点")),
        "{messages:?}"
    );
}

#[test]
fn test_linear_static_unknown_load_case_is_error() {
    let model = make_cantilever_model();
    let analysis = Analysis::prepare(&model).unwrap();
    let err = analysis.linear_static(LoadCaseId(99)).err().unwrap();
    assert!(
        matches!(err, SolveError::InvalidInput(ref msg) if msg.contains("99")),
        "{err:?}"
    );
}

#[test]
fn test_linear_static_zero_independent_dofs_load_case_validation() {
    for all_fixed in [true, false] {
        let mut model = make_cantilever_model();
        if all_fixed {
            model.nodes[1].restraint = Dof6Mask::FIXED;
        } else {
            model.constraints.push(Constraint::RigidLink {
                master: NodeId(0),
                slaves: vec![NodeId(1)],
                dofs: Dof6Mask::FIXED,
            });
        }
        let analysis = Analysis::prepare(&model).unwrap();
        assert_eq!(analysis.reducer.n_indep, 0);
        assert_eq!(analysis.dofmap.n_active() == 0, all_fixed);
        let result = analysis.linear_static(LoadCaseId(1)).unwrap();
        assert_eq!(result.disp, vec![[0.0; 6]; model.nodes.len()]);
        assert_eq!(result.member_forces.len(), model.elements.len());
        assert!(result.member_forces.iter().all(|(_, f)| f
            .at
            .iter()
            .all(|(_, values)| values.iter().all(|v| *v == 0.0))));
        assert!(result.panel_moments.is_empty());
        let err = analysis.linear_static(LoadCaseId(99)).unwrap_err();
        assert!(
            matches!(err, SolveError::InvalidInput(ref msg) if msg.contains("99")),
            "{err:?}"
        );
    }
}

#[test]
fn test_linear_static_batch_load_case_validation_preserves_order() {
    for all_fixed in [false, true] {
        let mut model = make_cantilever_model();
        if all_fixed {
            model.nodes[1].restraint = Dof6Mask::FIXED;
        }
        let analysis = Analysis::prepare(&model).unwrap();
        let ids = [LoadCaseId(2), LoadCaseId(99), LoadCaseId(1)];
        let batch = analysis.linear_static_batch(&ids);
        assert_eq!(batch.len(), ids.len());
        for i in [0, 2] {
            assert_eq!(
                batch[i].as_ref().unwrap().disp,
                analysis.linear_static(ids[i]).unwrap().disp
            );
        }
        let err = batch[1].as_ref().unwrap_err();
        assert!(
            matches!(err, SolveError::InvalidInput(msg) if msg.contains("99")),
            "{err:?}"
        );
    }
}

#[test]
fn test_linear_combination_zero_dofs_load_case_validation() {
    let mut model = make_cantilever_model();
    model.nodes[1].restraint = Dof6Mask::FIXED;
    let analysis = Analysis::prepare(&model).unwrap();
    let invalid = LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "不存在ケースを含む組合せ".into(),
        terms: vec![(LoadCaseId(1), 1.0), (LoadCaseId(99), 1.0)],
    };
    let err = analysis.linear_combination(&invalid).unwrap_err();
    assert!(
        matches!(err, SolveError::InvalidInput(ref msg) if msg.contains("99")),
        "{err:?}"
    );
    let combos = [model.combinations[0].clone(), invalid];
    let batch = analysis.linear_combination_batch(&combos);
    assert!(batch[0].is_ok());
    let err = batch[1].as_ref().unwrap_err();
    assert!(
        matches!(err, SolveError::InvalidInput(msg) if msg.contains("99")),
        "{err:?}"
    );
    let cases = analysis.linear_static_batch(&[LoadCaseId(1), LoadCaseId(99), LoadCaseId(2)]);
    assert!(cases[0].is_ok());
    assert!(cases[2].is_ok());
    assert!(
        matches!(cases[1].as_ref().unwrap_err(), SolveError::InvalidInput(msg) if msg.contains("99"))
    );
}

#[test]
fn test_seismic_without_stories_is_error() {
    let model = make_cantilever_model();
    let analysis = Analysis::prepare(&model).unwrap();
    let err = analysis
        .seismic_static(SeismicDir::X, AiMode::Approx)
        .err()
        .unwrap();
    let msg = format!("{}", err);
    assert!(msg.contains("階"), "{}", msg);
}

#[test]
fn test_bernoulli_strict_1e9() {
    let mut model = make_cantilever_model();
    model.sections[0].as_y = 1e12;
    model.sections[0].as_z = 1e12;
    let analysis = Analysis::prepare(&model).unwrap();
    let r1 = analysis.linear_static(LoadCaseId(1)).unwrap();
    let r2 = analysis.linear_static(LoadCaseId(2)).unwrap();
    let ux = r1.disp[1][0];
    let uy = r2.disp[1][1];
    let ux_expected = 1000.0 * 1000.0 / (20000.0 * 100.0);
    let l = 1000.0_f64;
    let uy_expected = 500.0 * l.powi(3) / (3.0 * 20000.0 * 833.33);
    let ux_rel = (ux - ux_expected).abs() / ux_expected.abs();
    let uy_rel = (uy - uy_expected).abs() / uy_expected.abs();
    assert!(ux_rel < 1e-9, "ux rel err={}", ux_rel);
    assert!(uy_rel < 1e-4, "uy rel err={}", uy_rel);
}

/// 基部を Z=0、各層の高さを 1000 mm とし、構造種別を下から順に指定する。
fn make_story_ratio_model(structures: &[StoryStructure]) -> Model {
    let mut nodes = vec![Node {
        id: NodeId(0),
        coord: [0.0, 0.0, 0.0],
        restraint: Dof6Mask::FIXED,
        mass: None,
        story: Some(StoryId(0)),
        support_spring: None,
    }];
    let mut stories = vec![Story {
        node_ids: vec![NodeId(0)],
        ..Story::new(StoryId(0), "F1".to_string(), Some(0.0), Some(0.0))
    }];
    for (i, s) in structures.iter().enumerate() {
        let elev = (i as f64 + 1.0) * 1000.0;
        let nid = NodeId((i + 1) as u32);
        nodes.push(Node {
            id: nid,
            coord: [0.0, 0.0, elev],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: Some(StoryId((i + 1) as u32)),
            support_spring: None,
        });
        stories.push(Story {
            node_ids: vec![nid],
            seismic_weight: Some(1000.0),
            structure: *s,
            ..Story::new(
                StoryId((i + 1) as u32),
                format!("F{}", i + 2),
                Some(elev),
                Some(0.0),
            )
        });
    }
    Model {
        nodes,
        stories,
        ..Default::default()
    }
}

#[test]
fn test_steel_height_ratio_uses_layer_heights_and_defaults_to_zero() {
    let mixed = [StoryStructure::S, StoryStructure::Rc, StoryStructure::Rc];
    let mut model = make_story_ratio_model(&mixed);
    let alpha = steel_height_ratio(&model);
    assert!((alpha - 1.0 / 3.0).abs() < 1e-9, "alpha={alpha}");

    model.stories[1].elevation = Some(1500.0);
    model.nodes[1].coord[2] = 1500.0;
    assert_eq!(steel_height_ratio(&model), 0.5);

    let rc = [StoryStructure::Rc; 3];
    assert_eq!(steel_height_ratio(&make_story_ratio_model(&rc)), 0.0);
    let s = [StoryStructure::S; 3];
    let alpha = steel_height_ratio(&make_story_ratio_model(&s));
    assert!((alpha - 1.0).abs() < 1e-9, "alpha={alpha}");

    assert_eq!(steel_height_ratio(&Model::default()), 0.0);
}

#[test]
fn 指定した地盤面から最下層の鉄骨部分を算入する() {
    let mut model = make_story_ratio_model(&[StoryStructure::S, StoryStructure::Rc]);
    model
        .load_cfg
        .get_or_insert_with(Default::default)
        .ground_elevation_mm = Some(-500.);
    assert_eq!(building_height_mm(&model), 2500.);
    assert_eq!(steel_height_ratio(&model), 0.6);
    assert_eq!(approximate_period_s(&model), 0.065);
    model.load_cfg.as_mut().unwrap().ground_elevation_mm = Some(500.);
    assert_eq!(steel_height_ratio(&model), 1. / 3.);
    model.load_cfg.as_mut().unwrap().ground_elevation_mm = Some(1000.);
    assert!(validate_basement_ground(&model).is_err());
    model.load_cfg.as_mut().unwrap().ground_elevation_mm = Some(0.);
    model.stories[1].level_kind = StoryLevelKind::Basement { depth_mm: 300. };
    assert!(validate_basement_ground(&model).is_err());
}

#[test]
fn test_ground_elevation_from_basement_and_fallback() {
    let story = |id: u32, z: f64, kind: StoryLevelKind| Story {
        level_kind: kind,
        ..Story::new(StoryId(id), format!("S{id}"), Some(z), Some(0.0))
    };
    let model = Model {
        nodes: vec![Node {
            id: NodeId(0),
            coord: [0.0, 0.0, -9000.0],
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: Some(StoryId(0)),
            support_spring: None,
        }],
        stories: vec![
            story(0, -9000.0, StoryLevelKind::Normal),
            story(1, -5000.0, StoryLevelKind::Basement { depth_mm: 5000.0 }),
            story(2, -1000.0, StoryLevelKind::Basement { depth_mm: 1000.0 }),
            story(3, 3000.0, StoryLevelKind::Normal),
        ],
        ..Default::default()
    };
    assert!(
        (ground_elevation(&model) - 0.0).abs() < 1e-9,
        "GL={}",
        ground_elevation(&model)
    );

    let no_basement = Model {
        nodes: vec![Node {
            id: NodeId(0),
            coord: [0.0, 0.0, -2000.0],
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: Some(StoryId(0)),
            support_spring: None,
        }],
        stories: vec![
            story(0, -2000.0, StoryLevelKind::Normal),
            story(1, 1000.0, StoryLevelKind::Normal),
        ],
        ..Default::default()
    };
    assert!(
        (ground_elevation(&no_basement) - (-2000.0)).abs() < 1e-9,
        "GL={}",
        ground_elevation(&no_basement)
    );
}

/// 剛床の分配規則の検証用モデル。地震用重量 400 の階を 1 つ持ち、指定した
/// `(マスター, 剛床重量, ci_override)` の剛床拘束を備える。剛床は階ではなく
/// 拘束として保持されるため、分配関数はモデルごと受け取る。
fn make_diaphragm_model(diaphragms: Vec<(NodeId, Option<f64>, Option<f64>)>) -> Model {
    let mut model = Model {
        stories: vec![Story {
            seismic_weight: Some(400.0),
            structure: StoryStructure::Rc,
            ..Story::new(StoryId(0), "F1".into(), Some(1000.0), Some(0.0))
        }],
        ..Default::default()
    };
    for (master, weight, ci_override) in diaphragms {
        model.constraints.push(Constraint::RigidDiaphragm {
            story: StoryId(0),
            master,
            slaves: Vec::new(),
            weight,
            ci_override,
        });
    }
    model
}

#[test]
fn test_distribute_pi_over_diaphragms() {
    let model = make_diaphragm_model(vec![(NodeId(10), None, None)]);
    assert_eq!(
        distribute_seismic_forces(&model, &model.stories[0], 40.0).unwrap(),
        vec![(NodeId(10), 40.0)]
    );

    let model = make_diaphragm_model(vec![
        (NodeId(10), Some(300.0), None),
        (NodeId(11), Some(100.0), None),
    ]);
    let pi = 40.0;
    let shares = distribute_seismic_forces(&model, &model.stories[0], pi).unwrap();
    let s10 = shares.iter().find(|(n, _)| *n == NodeId(10)).unwrap().1;
    let s11 = shares.iter().find(|(n, _)| *n == NodeId(11)).unwrap().1;
    assert!((s10 - 30.0).abs() < 1e-9, "s10={s10}");
    assert!((s11 - 10.0).abs() < 1e-9, "s11={s11}");
    let total: f64 = shares.iter().map(|(_, v)| v).sum();
    assert!((total - pi).abs() < 1e-9, "total={total}");

    let model = make_diaphragm_model(vec![(NodeId(10), None, None), (NodeId(11), None, None)]);
    let shares = distribute_seismic_forces(&model, &model.stories[0], pi).unwrap();
    for (_, v) in &shares {
        assert!((*v - 20.0).abs() < 1e-9, "share={v}");
    }
    let total: f64 = shares.iter().map(|(_, v)| v).sum();
    assert!((total - pi).abs() < 1e-9, "total={total}");
}

#[test]
fn test_distribute_pi_without_diaphragm_uses_story_nodes() {
    let mut model = make_diaphragm_model(vec![]);
    model.nodes = vec![
        Node {
            id: NodeId(0),
            coord: [0.0, 0.0, 1000.0],
            restraint: Dof6Mask::FREE,
            mass: Some([3.0, 3.0, 3.0, 0.0, 0.0, 0.0]),
            story: Some(StoryId(0)),
            support_spring: None,
        },
        Node {
            id: NodeId(1),
            coord: [6000.0, 0.0, 1000.0],
            restraint: Dof6Mask::FREE,
            mass: Some([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]),
            story: Some(StoryId(0)),
            support_spring: None,
        },
    ];
    model.stories[0].node_ids = vec![NodeId(0), NodeId(1)];

    let pi = 40.0;
    let shares = distribute_seismic_forces(&model, &model.stories[0], pi).unwrap();
    let s0 = shares.iter().find(|(n, _)| *n == NodeId(0)).unwrap().1;
    let s1 = shares.iter().find(|(n, _)| *n == NodeId(1)).unwrap().1;
    assert!((s0 - 30.0).abs() < 1e-9, "s0={s0}");
    assert!((s1 - 10.0).abs() < 1e-9, "s1={s1}");
    let total: f64 = shares.iter().map(|(_, v)| v).sum();
    assert!(
        (total - pi).abs() < 1e-9,
        "層せん断力の総量は保たれる: {total}"
    );

    for n in &mut model.nodes {
        n.mass = None;
    }
    let shares = distribute_seismic_forces(&model, &model.stories[0], pi).unwrap();
    for (_, v) in &shares {
        assert!((*v - 20.0).abs() < 1e-9, "share={v}");
    }
}

#[test]
fn test_ci_override_separates_main_system_weight_and_force() {
    let model = make_diaphragm_model(vec![
        (NodeId(10), Some(300.0), None),
        (NodeId(11), Some(100.0), Some(0.3)),
    ]);
    // 地震用重量400のうち指定Ciの副剛床分は100。主系統の60とは別に副剛床に30が作用する。
    let w = main_system_weight(&model, &model.stories[0]);
    assert!((w - 300.0).abs() < 1e-9, "main_system_weight={}", w);

    let pi = 60.0;
    let shares = distribute_seismic_forces(&model, &model.stories[0], pi).unwrap();
    let s10 = shares.iter().find(|(n, _)| *n == NodeId(10)).unwrap().1;
    let s11 = shares.iter().find(|(n, _)| *n == NodeId(11)).unwrap().1;
    assert!((s10 - 60.0).abs() < 1e-9, "s10={}", s10);
    assert!((s11 - 30.0).abs() < 1e-9, "s11={}", s11);

    let model = make_diaphragm_model(vec![
        (NodeId(10), Some(300.0), None),
        (NodeId(11), Some(100.0), None),
    ]);
    assert_eq!(
        distribute_seismic_forces(&model, &model.stories[0], 40.0).unwrap(),
        vec![(NodeId(10), 30.0), (NodeId(11), 10.0)]
    );
}

#[test]
fn test_linear_static_batch_matches_individual() {
    let model = make_cantilever_model();
    let analysis = Analysis::prepare(&model).unwrap();
    let batch = analysis.linear_static_batch(&[LoadCaseId(1), LoadCaseId(2)]);
    assert_eq!(batch.len(), 2);
    let r1 = analysis.linear_static(LoadCaseId(1)).unwrap();
    let r2 = analysis.linear_static(LoadCaseId(2)).unwrap();
    let b1 = batch[0].as_ref().unwrap();
    let b2 = batch[1].as_ref().unwrap();
    assert_eq!(b1.disp, r1.disp);
    assert_eq!(b2.disp, r2.disp);

    let combos = vec![model.combinations[0].clone()];
    let cb = analysis.linear_combination_batch(&combos);
    let c1 = analysis.linear_combination(&model.combinations[0]).unwrap();
    assert_eq!(cb[0].as_ref().unwrap().disp, c1.disp);

    let with_missing = analysis.linear_static_batch(&[LoadCaseId(1), LoadCaseId(99)]);
    assert!(with_missing[0].is_ok());
    assert!(matches!(with_missing[1], Err(SolveError::InvalidInput(_))));
}

/// 単純梁（i:ピン+ねじり拘束, j:ローラ）に全長 UDL を与えるモデル。
/// LoadCaseId(1) が UDL（強度 `w`）、combinations[0] は 1.5 倍の組合せ。
fn ss_beam_udl(l: f64, w: f64) -> Model {
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask(0b001111),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [l, 0.0, 0.0],
                restraint: Dof6Mask(0b000110),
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
            name: "s".into(),
            area: 1000.0,
            iy: 1.0e7,
            iz: 1.0e7,
            j: 1.0e6,
            depth: 200.0,
            width: 100.0,
            as_y: 800.0,
            as_z: 800.0,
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
            name: "m".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: None,
        }],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            kind: Default::default(),
            id: LoadCaseId(1),
            name: "udl".into(),
            nodal: vec![],
            member: vec![MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: l,
                    w1: w,
                    w2: w,
                },
            )],
        }],
        combinations: vec![LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "1.5UDL".into(),
            terms: vec![(LoadCaseId(1), 1.5)],
        }],
        ..Default::default()
    }
}

fn mz_at(mf: &sepika_element::frame::beam::MemberForces, xi_target: f64) -> f64 {
    mf.at
        .iter()
        .find(|(xi, _)| (xi - xi_target).abs() < 1e-9)
        .map(|(_, v)| v[5])
        .expect("section present")
}

#[test]
fn analysis_linear_static_superposes_member_load() {
    let l = 1000.0_f64;
    let w = 2.0_f64;
    let model = ss_beam_udl(l, w);
    let analysis = Analysis::prepare(&model).unwrap();
    let res = analysis.linear_static(LoadCaseId(1)).unwrap();
    let (_, mf) = res
        .member_forces
        .iter()
        .find(|(id, _)| *id == ElemId(0))
        .expect("member forces");

    let expected_mid = w * l * l / 8.0;
    let mid = mz_at(mf, 0.5).abs();
    assert!(
        (mid - expected_mid).abs() / expected_mid < 1e-3,
        "midspan Mz={} expected {}",
        mid,
        expected_mid
    );
    let end = mz_at(mf, 0.0).abs().max(mz_at(mf, 1.0).abs());
    assert!(
        end < expected_mid * 1e-3,
        "end Mz should be ~0, got {}",
        end
    );
}

#[test]
fn analysis_linear_combination_matches_assembled_load_case() {
    let l = 1000.0_f64;
    let w = 3.0_f64;
    let (c_axial, c_shear, c_udl) = (1.2_f64, 1.5_f64, -0.8_f64);
    let udl = |scale: f64| {
        MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: l,
                w1: w * scale,
                w2: w * scale,
            },
        )
    };

    let mut model = make_cantilever_model();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(3),
        name: "udl".into(),
        nodal: Vec::new(),
        member: vec![udl(1.0)],
    });
    model.combinations = vec![LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "combo".into(),
        terms: vec![
            (LoadCaseId(1), c_axial),
            (LoadCaseId(2), c_shear),
            (LoadCaseId(3), c_udl),
        ],
    }];

    let scale_nodal = |lc: &LoadCase, factor: f64| -> Vec<NodalLoad> {
        lc.nodal
            .iter()
            .map(|n| NodalLoad::manual(n.node, n.values.map(|v| v * factor)))
            .collect()
    };
    let mut nodal = scale_nodal(&model.load_cases[0], c_axial);
    nodal.extend(scale_nodal(&model.load_cases[1], c_shear));
    let mut merged = model.clone();
    merged.combinations.clear();
    merged.load_cases = vec![LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(9),
        name: "merged".into(),
        nodal,
        member: vec![udl(c_udl)],
    }];

    let superposed = Analysis::prepare(&model)
        .unwrap()
        .linear_combination(&model.combinations[0])
        .unwrap();
    let assembled = Analysis::prepare(&merged)
        .unwrap()
        .linear_static(LoadCaseId(9))
        .unwrap();

    let scale = superposed
        .disp
        .iter()
        .flatten()
        .fold(0.0_f64, |m, v| m.max(v.abs()))
        .max(1.0);
    for (i, (a, b)) in superposed
        .disp
        .iter()
        .zip(assembled.disp.iter())
        .enumerate()
    {
        for (d, (x, y)) in a.iter().zip(b.iter()).enumerate() {
            assert!(
                (x - y).abs() < 1e-9 * scale,
                "節点 {} 成分 {}: 線形和 {} ≠ 合成荷重 {}",
                i,
                d,
                x,
                y
            );
        }
    }

    assert_eq!(
        superposed.member_forces.len(),
        assembled.member_forces.len()
    );
    for ((id_a, mf_a), (id_b, mf_b)) in superposed
        .member_forces
        .iter()
        .zip(assembled.member_forces.iter())
    {
        assert_eq!(id_a, id_b);
        let scale = mf_a
            .at
            .iter()
            .flat_map(|(_, v)| v.iter())
            .fold(0.0_f64, |m, v| m.max(v.abs()))
            .max(1.0);
        for ((xi_a, v_a), (xi_b, v_b)) in mf_a.at.iter().zip(mf_b.at.iter()) {
            assert!((xi_a - xi_b).abs() < 1e-12, "評価断面位置がずれている");
            for (c, (x, y)) in v_a.iter().zip(v_b.iter()).enumerate() {
                assert!(
                    (x - y).abs() < 1e-9 * scale,
                    "部材 {} xi={} 成分 {}: 線形和 {} ≠ 合成荷重 {}",
                    id_a.0,
                    xi_a,
                    c,
                    x,
                    y
                );
            }
        }
    }
}

#[test]
fn test_crossing_beams_reported_as_warning() {
    use crate::statics::analysis::precheck::{model_issues, IssueSeverity};
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node,
    };

    let mut model = Model::default();
    let pts = [(0.0, 0.0), (4000.0, 4000.0), (0.0, 4000.0), (4000.0, 0.0)];
    for (i, (x, y)) in pts.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: [*x, *y, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    for (k, (i, j)) in [(0u32, 1u32), (2, 3)].into_iter().enumerate() {
        model.elements.push(ElementData {
            id: ElemId(k as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }

    let issues = model_issues(&model);
    let crossing = issues
        .iter()
        .find(|i| i.message.contains("交差する大梁"))
        .expect("交差の診断が出る");
    assert_eq!(crossing.severity, IssueSeverity::Warning);
    assert!(
        crossing.message.contains("部材 0, 1"),
        "{}",
        crossing.message
    );
}

fn register_test_secondary_beam(model: &mut Model) -> SectionId {
    let mut section = model.sections[0].clone();
    section.id = SectionId(model.sections.len() as u32);
    section.name = "小梁断面".into();
    section.frame_use = Some(FrameSectionUse::Beam);
    let id = section.id;
    model.sections.push(section);
    id
}

#[test]
fn test_model_issues_errors_on_unassigned_secondary_beam() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity};
    use sepika_core::model::{SecondaryMember, SecondaryMemberKind};

    let mut model = make_cantilever_model();
    let section = register_test_secondary_beam(&mut model);
    let n = model.nodes.len() as u32;
    model.nodes.push(Node {
        id: NodeId(n),
        coord: [10000.0, 0.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.nodes.push(Node {
        id: NodeId(n + 1),
        coord: [10000.0, 4000.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    let beam_ends = sepika_core::model::SecondaryMemberEnds::Detached([
        model.nodes[n as usize].coord,
        model.nodes[(n + 1) as usize].coord,
    ]);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: beam_ends,
        section: Some(section),
        name: "孤立小梁".into(),
    });

    let issues = model_issues(&model);
    let issue = issues
        .iter()
        .find(|i| {
            (i.message.contains("小梁") || i.short.contains("小梁"))
                && (i.message.contains("所属")
                    || i.message.contains("割り当て")
                    || i.short.contains("所属")
                    || i.short.contains("割り当て"))
        })
        .unwrap_or_else(|| {
            let msgs: Vec<_> = issues.iter().map(|i| i.message.as_str()).collect();
            panic!("所属なし小梁の指摘がない: {msgs:?}")
        });
    assert_eq!(issue.severity, IssueSeverity::Error);
    assert!(precheck_model(&model).is_err(), "解析を止める");

    model.unassigned_beams[0].ends = sepika_core::model::SecondaryMemberEnds::Cantilever {
        support: sepika_core::model::SecondaryMemberAnchor {
            support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
            position: 0.5,
        },
        free_end_vector: [0.0, 1000.0],
    };
    let issues = model_issues(&model);
    assert!(
        !issues
            .iter()
            .any(|i| i.message.contains("どの床領域にも所属しない小梁")),
        "片持ち小梁は所属なしのエラーにしない"
    );

    let (a, b) = (NodeId(n), NodeId(n + 1));
    model.elements.push(sepika_core::model::ElementData {
        id: ElemId(model.elements.len() as u32),
        kind: sepika_core::model::ElementKind::Beam,
        nodes: [a, b].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: sepika_core::model::LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [
            sepika_core::model::EndCondition::Fixed,
            sepika_core::model::EndCondition::Fixed,
        ],
        force_regime: sepika_core::model::ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model.unassigned_beams[0].ends = beam_ends;
    let issues = model_issues(&model);
    assert!(
        issues.iter().any(|i| i.message.contains("完全に重複")),
        "{:?}",
        issues.iter().map(|i| &i.message).collect::<Vec<_>>()
    );
    model.elements.last_mut().unwrap().end_offsets_mm = [[0.0, 0.0, -300.0]; 2];
    let issues = model_issues(&model);
    assert!(issues
        .iter()
        .any(|issue| issue.severity == IssueSeverity::Error
            && issue.message.contains("どの床領域にも所属しない小梁")));
}

#[test]
fn test_model_issues_allows_steel_secondary_section() {
    use super::precheck::precheck_model;
    use sepika_core::model::{
        SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds, SecondaryMemberKind,
        SupportMemberId,
    };

    let mut model = make_cantilever_model();
    model.sections[0].shape = Some(sepika_core::section_shape::SectionShape::SteelFlatBar {
        width: 10.0,
        thick: 10.0,
    });
    let section = register_test_secondary_beam(&mut model);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: SecondaryMemberEnds::Cantilever {
            support: SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 0.5,
            },
            free_end_vector: [0.0, 1000.0],
        },
        section: Some(section),
        name: "S小梁".into(),
    });

    assert!(
        precheck_model(&model).is_ok(),
        "鋼材断面の二次部材は解析前チェックを通す: {:?}",
        precheck_model(&model)
    );
}

#[test]
fn test_model_issues_errors_unresolved_secondary() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::model::{SecondaryMember, SecondaryMemberKind};

    let mut model = make_cantilever_model();
    let section = register_test_secondary_beam(&mut model);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: sepika_core::model::SecondaryMemberEnds::Detached([
            [500.0, 1000.0, 0.0],
            [800.0, 1000.0, 0.0],
        ]),
        section: Some(section),
        name: "支持なし".into(),
    });

    let issues = model_issues(&model);
    let issue = issues
        .iter()
        .find(|i| i.message.contains("アンカーへ解決できない"))
        .unwrap_or_else(|| {
            let msgs: Vec<_> = issues.iter().map(|i| i.message.as_str()).collect();
            panic!("未解決のエラーがない: {msgs:?}")
        });
    assert_eq!(issue.severity, IssueSeverity::Error);
}

#[test]
fn test_model_issues_warns_free_end_on_support() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::model::{
        SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds, SecondaryMemberKind,
        SupportMemberId,
    };

    let mut model = make_cantilever_model();
    let section = register_test_secondary_beam(&mut model);
    model.sections[0].shape = Some(sepika_core::section_shape::SectionShape::SteelFlatBar {
        width: 10.0,
        thick: 10.0,
    });
    let origin = model.nodes[0].coord;
    let tip = model.nodes[1].coord;
    for (id, coord) in [
        (2, [origin[0], 500.0, origin[2]]),
        (3, [tip[0], 500.0, tip[2]]),
    ] {
        let mut node = model.nodes[0].clone();
        node.id = NodeId(id);
        node.coord = coord;
        model.nodes.push(node);
    }
    let mut support = model.elements[0].clone();
    support.id = ElemId(1);
    support.nodes = [NodeId(2), NodeId(3)].into_iter().collect();
    model.elements.push(support);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: SecondaryMemberEnds::Cantilever {
            support: SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 0.5,
            },
            free_end_vector: [500.0, 500.0],
        },
        section: Some(section),
        name: "自由端が大梁上".into(),
    });

    let issues = model_issues(&model);
    let issue = issues
        .iter()
        .find(|i| i.message.contains("自由端として扱う"))
        .unwrap_or_else(|| {
            let msgs: Vec<_> = issues.iter().map(|i| i.message.as_str()).collect();
            panic!("自由端指定の警告がない: {msgs:?}")
        });
    assert_eq!(issue.severity, IssueSeverity::Warning);
}

#[test]
fn test_model_issues_warns_free_end_on_free_tip() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::model::{
        SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds, SecondaryMemberKind,
        SupportMemberId,
    };

    let mut model = make_cantilever_model();
    let section = register_test_secondary_beam(&mut model);
    model.sections[0].shape = Some(sepika_core::section_shape::SectionShape::SteelFlatBar {
        width: 10.0,
        thick: 10.0,
    });
    for (id, name) in [(0u32, "CA"), (1, "CB")] {
        model.unassigned_beams.push(SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            id: sepika_core::ids::SecondaryMemberId(id),
            kind: SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Cantilever {
                support: SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(0)),
                    position: 0.5,
                },
                free_end_vector: [0.0, 500.0],
            },
            section: Some(section),
            name: name.into(),
        });
    }

    let issues = model_issues(&model);
    let issue = issues
        .iter()
        .find(|i| i.message.contains("自由端どうしが同じ節点"))
        .unwrap_or_else(|| {
            let msgs: Vec<_> = issues.iter().map(|i| i.message.as_str()).collect();
            panic!("自由端の接続の警告がない: {msgs:?}")
        });
    assert_eq!(issue.severity, IssueSeverity::Warning);
}

#[test]
fn test_model_issues_warns_floating_plate() {
    use super::precheck::{model_issues, precheck_model, IssueSeverity};
    use sepika_core::ids::{MaterialId, SlabId};
    use sepika_core::model::{
        DistributionMethod, Material, MaterialCategory, Slab, SupportBoundary, SupportMemberId,
    };

    let mut model = make_cantilever_model();
    let sid = SectionId(model.sections.len() as u32);
    let mid = MaterialId(model.materials.len() as u32);
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: mid,
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    let mut sec = sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
        .to_section(sid, "S15".into());
    sec.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    sec.material = Some(mid);
    model.sections.push(sec);
    for i in 0..2 {
        let mut node = model.nodes[i].clone();
        node.id = NodeId(2 + i as u32);
        node.coord[1] = 1000.0;
        model.nodes.push(node);
    }
    for (a, b) in [(1, 3), (3, 2), (2, 0), (0, 3)] {
        let mut beam = model.elements[0].clone();
        beam.id = ElemId(model.elements.len() as u32);
        beam.nodes = smallvec::smallvec![NodeId(a), NodeId(b)];
        model.elements.push(beam);
    }
    // 対角大梁上の重心は、両側の床領域の境界に重なる。
    let regions = sepika_core::region_gen::generate_region_boundaries(&model);
    assert_eq!(regions.len(), 2);
    assert!(regions
        .iter()
        .all(|region| !region.contains(&model, [500.0, 500.0])));
    let slab_id = SlabId(0);
    model.slabs.push(Slab {
        id: slab_id,
        plate: SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section: Some(sid),
            loads: Vec::new(),
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        },
        reference_story: None,
        vertical_eccentricity_mm: None,
    });
    model
        .floor_assignment_regions
        .regions
        .push(sepika_core::model::FloorPlateAssignmentRegion {
            id: sepika_core::ids::FloorPlateAssignmentRegionId(0),
            boundary: (0..4)
                .map(|id| SupportBoundary {
                    support: SupportMemberId::Primary(ElemId(id)),
                    span: [0.0, 1.0],
                })
                .collect(),
            assignment: sepika_core::model::PlateAssignment::Plate(slab_id),
        });
    assert!(model.validate().is_ok(), "{:?}", model.validate());
    assert_eq!(
        model.slabs[0].boundary_coords(&model),
        Some(vec![
            [0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [1000.0, 1000.0, 0.0],
            [0.0, 1000.0, 0.0],
        ])
    );

    model.stories.push(sepika_core::model::Story::new(
        sepika_core::ids::StoryId(0),
        "基準階".into(),
        Some(0.),
        Some(0.),
    ));
    model.stories.push(sepika_core::model::Story::new(
        sepika_core::ids::StoryId(1),
        "上階".into(),
        Some(3000.),
        Some(0.),
    ));
    model.slabs[0].reference_story = Some(sepika_core::ids::StoryId(0));
    model.slabs[0].vertical_eccentricity_mm = Some(0.);
    let issues = model_issues(&model);
    let warning = issues
        .iter()
        .find(|i| {
            i.severity == IssueSeverity::Warning
                && (i.message.contains("床板") || i.short.contains("床板"))
                && (i.message.contains("割り当て")
                    || i.message.contains("浮")
                    || i.short.contains("割り当て")
                    || i.short.contains("浮"))
        })
        .unwrap_or_else(|| {
            let msgs: Vec<_> = issues.iter().map(|i| i.message.as_str()).collect();
            panic!("浮き床板の警告がない: {msgs:?}")
        });
    assert_eq!(warning.severity, IssueSeverity::Warning);
    assert!(
        precheck_model(&model).is_ok(),
        "解析は止めない: {:?}",
        precheck_model(&model).err()
    );
}

#[test]
fn test_model_issues_errors_on_both_beam_face_slit() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::ids::WallPlateId;
    use sepika_core::model::{WallPlate, WallSlit};

    let mut model = make_cantilever_model();
    let wall_section = add_concrete_wall_section(&mut model, Some(200.0));
    let n = model.nodes.len() as u32;
    for (i, c) in [[1000.0, 0.0, 3000.0], [0.0, 0.0, 3000.0]]
        .into_iter()
        .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(n + i as u32),
            coord: c,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    for (i, ends) in [[NodeId(0), NodeId(n + 1)], [NodeId(1), NodeId(n)]]
        .into_iter()
        .enumerate()
    {
        let mut column = model.elements[0].clone();
        column.id = ElemId(1 + i as u32);
        column.nodes = smallvec::smallvec![ends[0], ends[1]];
        column.local_axis.ref_vector = [1.0, 0.0, 0.0];
        model.elements.push(column);
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(n), NodeId(n + 1)];
    model.add_enclosed_wall_plate_from_nodes(
        &boundary,
        WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: vec![0.0, 0.5, 0.0, 0.5],
            id: WallPlateId(0),
            section: Some(wall_section),
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: WallSlit {
                column_face: [false, false],
                beam_face: [true, true],
            },
        },
    );

    assert!(
        sepika_load::wall_plate_load::wall_plates_without_load_path(&model).is_empty(),
        "鉛直支持辺へ負担率を明示しているため、自重の行き先はある"
    );

    let issues = model_issues(&model);
    let hit = issues
        .iter()
        .find(|i| i.message.contains("上下の梁際がともに切れた壁版"));
    let hit = hit.expect("エラーが出る");
    assert_eq!(hit.severity, IssueSeverity::Error, "{}", hit.message);

    model.wall_plates[0].slit.column_face = [false, true];
    let rejected = |m: &Model| {
        model_issues(m)
            .iter()
            .any(|issue| issue.message.contains("上下の梁際がともに切れた壁版"))
    };
    assert!(rejected(&model));
    model.wall_plates[0].self_weight_shares = vec![0., 0., 0., 1.];
    assert!(!rejected(&model));
    model.wall_plates[0].slit.beam_face = [true, false];
    assert!(
        !model_issues(&model)
            .iter()
            .any(|i| i.message.contains("上下の梁際がともに切れた壁版")),
        "片側スリットはエラーにしない"
    );
}

#[test]
fn test_model_issues_errors_on_both_beam_face_slit_on_element_plate() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::ids::{WallPlateId, WallRegionId};
    use sepika_core::model::{WallPlate, WallRegion, WallSlit};

    let mut model = make_cantilever_model();
    let wall_section = add_concrete_wall_section(&mut model, Some(200.0));
    let n = model.nodes.len() as u32;
    for (i, c) in [[1000.0, 0.0, 3000.0], [0.0, 0.0, 3000.0]]
        .into_iter()
        .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(n + i as u32),
            coord: c,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    for (i, ends) in [[NodeId(0), NodeId(n + 1)], [NodeId(1), NodeId(n)]]
        .into_iter()
        .enumerate()
    {
        let mut column = model.elements[0].clone();
        column.id = ElemId(1 + i as u32);
        column.nodes = smallvec::smallvec![ends[0], ends[1]];
        column.local_axis.ref_vector = [1.0, 0.0, 0.0];
        model.elements.push(column);
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(n), NodeId(n + 1)];
    let plate_id = model.add_enclosed_wall_plate_from_nodes(
        &boundary,
        WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: vec![0.0, 0.5, 0.0, 0.5],
            id: WallPlateId(0),
            section: Some(wall_section),
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: WallSlit {
                column_face: [false, false],
                beam_face: [true, true],
            },
        },
    );
    model.wall_regions.push(WallRegion {
        id: WallRegionId(0),
        name: String::new(),
        boundary: boundary.clone(),
        wall_plate_ids: vec![plate_id],
        posts: Vec::new(),
    });
    assert!(
        model.wall_plate_becomes_element(&model.wall_plates[0]),
        "解析要素になる壁版であることを前提にする"
    );
    assert!(
        sepika_load::wall_plate_load::wall_plates_without_load_path(&model).is_empty(),
        "解析要素の壁版は行き先判定の対象外であり、この止めは解析前チェックだけが担う"
    );

    let issues = model_issues(&model);
    let hit = issues
        .iter()
        .find(|i| i.message.contains("上下の梁際がともに切れた壁版"))
        .expect("要素壁版でもエラーが出る");
    assert_eq!(hit.severity, IssueSeverity::Error, "{}", hit.message);
}

#[test]
fn test_model_issues_warns_ignored_slit_on_non_quad_plate() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::ids::WallPlateId;
    use sepika_core::model::{WallPlate, WallSlit};

    let mut model = make_cantilever_model();
    let wall_section = add_concrete_wall_section(&mut model, None);
    let n = model.nodes.len() as u32;
    for (i, c) in [
        [1000.0, 0.0, 3000.0],
        [0.0, 0.0, 3000.0],
        [500.0, 0.0, 3000.0],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(n + i as u32),
            coord: c,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.add_enclosed_wall_plate_from_nodes(
        &[
            NodeId(0),
            NodeId(1),
            NodeId(n),
            NodeId(n + 2),
            NodeId(n + 1),
        ],
        WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            section: Some(wall_section),
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: WallSlit {
                column_face: [true, true],
                beam_face: [true, true],
            },
        },
    );

    let issues = model_issues(&model);
    let warn = issues
        .iter()
        .find(|i| i.message.contains("耐震スリットの指定が効かない壁版"))
        .expect("警告が出る");
    assert_eq!(warn.severity, IssueSeverity::Warning, "{}", warn.message);
    assert!(
        !issues
            .iter()
            .any(|i| i.message.contains("上下の梁際がともに切れた壁版")),
        "効かない指定でエラーにしない"
    );
}

#[test]
fn test_model_issues_errors_on_same_kind_support_overlap() {
    use super::precheck::{model_issues, IssueSeverity};

    let mut model = make_cantilever_model();
    let mut duplicate = model.elements[0].clone();
    duplicate.id = ElemId(1);
    model.elements.push(duplicate);

    let issues = model_issues(&model);
    let hit = issues
        .iter()
        .find(|i| i.message.contains("同じ位置に重なった同種の支持部材"))
        .expect("エラーが出る");
    assert_eq!(hit.severity, IssueSeverity::Error, "{}", hit.message);
    assert!(hit.message.contains("主架構 部材 0"), "{}", hit.message);
    assert!(hit.message.contains("主架構 部材 1"), "{}", hit.message);
}

#[test]
fn test_model_issues_warns_ignored_slit_without_boundary_nodes() {
    use super::precheck::{model_issues, IssueSeverity};
    use sepika_core::ids::{SecondaryMemberId, WallPlateId};
    use sepika_core::model::{
        PlateAssignment, SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds,
        SecondaryMemberKind, SupportMemberId, WallPlate, WallSlit,
    };

    let mut model = Model::default();
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [4000.0, 0.0, 3000.0],
        [0.0, 0.0, 3000.0],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: c,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let mk_beam = |id: u32, a: u32, b: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(a), NodeId(b)],
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    model.elements.push(mk_beam(0, 0, 1));
    model.elements.push(mk_beam(1, 1, 2));
    model.elements.push(mk_beam(2, 2, 3));
    model.elements.push(mk_beam(3, 3, 0));
    model.unassigned_posts.push(SecondaryMember {
        id: SecondaryMemberId(0),
        kind: SecondaryMemberKind::Post,
        ends: SecondaryMemberEnds::Supported([
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 0.5,
            },
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(2)),
                position: 0.5,
            },
        ]),
        ..Default::default()
    });
    model.rebuild_wall_assignment_regions();
    let region_id = model
        .wall_assignment_regions
        .regions
        .iter()
        .find(|region| {
            region.boundary.len() == 4
                && region
                    .boundary
                    .iter()
                    .any(|edge| edge.support == SupportMemberId::Secondary(SecondaryMemberId(0)))
        })
        .map(|region| region.id)
        .expect("間柱を辺に持つ 4 辺の壁版割当領域");
    let plate_id = WallPlateId(0);
    model.wall_plates.push(WallPlate {
        opening_height_uses_beam_tops: false,
        dl_support: None,
        self_weight_shares: vec![1.0, 0.0, 0.0, 0.0],
        id: plate_id,
        section: None,
        opening_weight: 0.0,
        openings: Vec::new(),
        loads: vec![],
        slit: WallSlit {
            column_face: [true, false],
            beam_face: [false, false],
        },
    });
    model
        .wall_assignment_regions
        .get_mut(region_id)
        .expect("直前に見つけた割当領域")
        .assignment = PlateAssignment::Plate(plate_id);
    assert!(
        !sepika_load::wall_plate_load::slit_specification_is_reflected(
            &model,
            &model.wall_plates[0]
        ),
        "境界頂点にモデル節点が無いので指定を反映できない"
    );

    let issues = model_issues(&model);
    let hit = issues
        .iter()
        .find(|i| i.message.contains("耐震スリットの指定が効かない壁版"))
        .expect("警告が出る");
    assert_eq!(hit.severity, IssueSeverity::Warning, "{}", hit.message);
}

#[test]
fn seismic_distribution_reports_the_coefficients_used_for_the_layer_shear() {
    let model = make_two_story_diaphragm_model(1, Dof6Mask::FREE, Some(100_000.0), Some(100_000.0));
    let result = seismic_distribution_and_layers(&model, SeismicCfg::default(), 1.2).unwrap();
    assert_eq!(result.layers.len(), 1);
    assert_eq!(result.tc, 0.6);
    assert!((result.rt - 0.8).abs() < 1e-12);
    assert!((result.distribution.qi[0] - 16_000.0).abs() < 1e-8);
}

#[test]
fn seismic_standard_entry_rejects_invalid_inputs_and_unsupported_routes() {
    let original =
        make_two_story_diaphragm_model(1, Dof6Mask::FREE, Some(100_000.0), Some(100_000.0));
    let cfg = SeismicCfg::default();
    let distribution = seismic_distribution_for_model(&original, cfg, 0.5).unwrap();
    assert_eq!(distribution.qi, [20_000.0]);
    for t in [0.0, -0.1, f64::NAN, f64::INFINITY] {
        assert!(seismic_distribution_for_model(&original, cfg, t).is_err());
    }
    for z in [0.0, -0.1, f64::NAN, f64::INFINITY] {
        assert!(seismic_distribution_for_model(&original, SeismicCfg { z, ..cfg }, 0.5).is_err());
    }
    for c0 in [0.0, 0.19, f64::NAN, f64::INFINITY] {
        assert!(seismic_distribution_for_model(&original, SeismicCfg { c0, ..cfg }, 0.5).is_err());
    }
    assert_eq!(
        seismic_distribution_for_model(&original, SeismicCfg { c0: 1.0, ..cfg }, 0.5)
            .unwrap()
            .qi,
        [100_000.0]
    );
    let err = seismic_distribution_for_model(
        &original,
        SeismicCfg {
            mode: AiMode::SemiPrecise,
            ..cfg
        },
        0.5,
    )
    .unwrap_err();
    assert!(err.to_string().contains("未対応"));
    for weight in [
        None,
        Some(-1.0),
        Some(f64::NAN),
        Some(f64::INFINITY),
        Some(0.0),
    ] {
        let mut model = original.clone();
        model.stories[1].seismic_weight = weight;
        assert!(seismic_distribution_for_model(&model, cfg, 0.5).is_err());
    }
    for depth_mm in [-1.0, f64::NAN, f64::INFINITY] {
        let mut model = original.clone();
        model.stories[1].level_kind = StoryLevelKind::Basement { depth_mm };
        assert!(seismic_distribution_for_model(&model, cfg, 0.5).is_err());
    }
    let mut model = original.clone();
    model.stories[1].level_kind = StoryLevelKind::Penthouse { k: 1.0 };
    assert!(seismic_distribution_for_model(&model, cfg, 0.5)
        .unwrap_err()
        .to_string()
        .contains("未検証"));
    for elevation in [0.0, -1.0, f64::NAN] {
        let mut model = original.clone();
        model.stories[1].elevation = Some(elevation);
        assert!(seismic_distribution_for_model(&model, cfg, 0.5).is_err());
    }
}

#[test]
fn seismic_load_case_preserves_independent_resultant_and_rejects_missing_destination() {
    let mut model =
        make_two_story_diaphragm_model(1, Dof6Mask::FREE, Some(100_000.0), Some(100_000.0));
    let cfg = SeismicCfg::default();
    let load = build_seismic_load_case_from_model(&model, cfg, 0.5).unwrap();
    assert_eq!(
        load.nodal.iter().map(|l| l.values[0]).sum::<f64>(),
        20_000.0
    );
    model.constraints.clear();
    model.stories[1].node_ids.clear();
    assert!(build_seismic_load_case_from_model(&model, cfg, 0.5)
        .unwrap_err()
        .to_string()
        .contains("合力"));
}

fn seismic_two_layer_contract_model() -> Model {
    let mut model =
        make_two_story_diaphragm_model(1, Dof6Mask::FREE, Some(100_000.0), Some(100_000.0));
    let mut top = model.stories[1].clone();
    top.id = StoryId(2);
    top.name = "3F".into();
    top.elevation = Some(6000.0);
    top.node_ids = vec![NodeId(2)];
    model.stories.push(top);
    let mut node = model.nodes[1].clone();
    node.id = NodeId(2);
    node.coord[2] = 6000.0;
    node.story = Some(StoryId(2));
    model.nodes.push(node);
    model.constraints.push(Constraint::RigidDiaphragm {
        story: StoryId(2),
        master: NodeId(2),
        slaves: Vec::new(),
        weight: Some(100_000.0),
        ci_override: None,
    });
    model
}

fn seismic_two_floor_resultant_model() -> Model {
    let mut model = seismic_two_layer_contract_model();
    for story in &mut model.stories[1..] {
        story.seismic_weight = Some(500_000.0);
    }
    for constraint in &mut model.constraints {
        if let Constraint::RigidDiaphragm { weight, .. } = constraint {
            *weight = Some(500_000.0);
        }
    }
    model.nodes[1].coord = [3000.0, 1000.0, 6500.0];
    model.nodes[2].coord = [5000.0, 7000.0, 1500.0];
    model
}

fn seismic_case_for_resultant(
    model: &Model,
    dir: SeismicDir,
) -> (LoadCase, Vec<SeismicLayerResultant>) {
    let cfg = SeismicCfg {
        dir,
        ..SeismicCfg::default()
    };
    let t = 0.2 / (2.0 * (2.0_f64.sqrt() - 0.5) - 0.6);
    let [ex, ey] = build_standard_seismic_cases(model, cfg, t).unwrap();
    let case = match dir {
        SeismicDir::X => ex,
        SeismicDir::Y => ey,
    };
    let resultants = seismic_layer_resultants(model, &case);
    (case, resultants)
}

#[test]
fn seismic_resultant_sums_actual_ai_forces_at_and_above_each_floor() {
    let model = seismic_two_floor_resultant_model();
    for (dir, values) in [
        (SeismicDir::X, [(200.0, -920.0, 4.6), (120.0, -840.0, 7.0)]),
        (SeismicDir::Y, [(200.0, 840.0, 4.2), (120.0, 600.0, 5.0)]),
    ] {
        let (mut case, generated) = seismic_case_for_resultant(&model, dir);
        assert_eq!(seismic_layer_resultants(&model, &case), generated);
        let loads = std::mem::take(&mut case.nodal);
        case.replace_auto_loads(loads, Vec::new());
        assert_eq!(seismic_layer_resultants(&model, &case), generated);
        let reloaded: LoadCase = bincode::deserialize(&bincode::serialize(&case).unwrap()).unwrap();
        assert_eq!(seismic_layer_resultants(&model, &reloaded), generated);
        assert_eq!(generated.len(), 2);
        for (i, (row, (force, moment, coord))) in generated.into_iter().zip(values).enumerate() {
            assert_eq!(row.story_id, StoryId((i + 1) as u32));
            let row = row.resultant.unwrap();
            assert!((row.total_force_kn - force).abs() < 1e-10);
            assert!((row.signed_moment_kn_m - moment).abs() < 1e-10);
            assert!((row.transverse_coordinate_m - coord).abs() < 1e-10);
        }
    }
}

#[test]
fn seismic_resultant_requires_every_loaded_destination_in_each_contributing_floor() {
    let mut model = seismic_two_floor_resultant_model();
    model.nodes[1].coord[1] = -2000.0;
    let mut node = model.nodes[1].clone();
    node.id = NodeId(3);
    node.coord[1] = 2000.0;
    model.nodes.push(node);
    let Constraint::RigidDiaphragm { weight, .. } = &mut model.constraints[0] else {
        unreachable!();
    };
    *weight = Some(125_000.0);
    model.constraints.push(Constraint::RigidDiaphragm {
        story: StoryId(1),
        master: NodeId(3),
        slaves: Vec::new(),
        weight: Some(375_000.0),
        ci_override: None,
    });
    let (mut case, generated) = seismic_case_for_resultant(&model, SeismicDir::X);
    let lower = generated[0].resultant.as_ref().unwrap();
    assert!((lower.transverse_coordinate_m - 4.6).abs() < 1e-10);

    case.nodal.retain(|load| load.node != NodeId(3));
    let resultants = seismic_layer_resultants(&model, &case);
    assert!(resultants[0]
        .resultant
        .as_ref()
        .unwrap_err()
        .contains("一部が欠け"));
    assert_eq!(resultants[1], generated[1]);

    case.nodal.retain(|load| load.node != NodeId(2));
    let resultants = seismic_layer_resultants(&model, &case);
    assert!(resultants.iter().all(|row| row
        .resultant
        .as_ref()
        .unwrap_err()
        .contains("載荷記録がありません")));
}

#[test]
fn seismic_resultant_does_not_replace_invalid_coordinates_or_zero_shear() {
    let mut model = seismic_two_floor_resultant_model();
    let (mut case, generated) = seismic_case_for_resultant(&model, SeismicDir::X);
    model.nodes[1].coord[1] = f64::INFINITY;
    let resultants = seismic_layer_resultants(&model, &case);
    assert!(resultants[0]
        .resultant
        .as_ref()
        .unwrap_err()
        .contains("座標が不正"));
    assert_eq!(resultants[1], generated[1]);

    model.nodes[1].coord[1] = 1000.0;
    for load in &mut case.nodal {
        load.values = [0.0; 6];
    }
    let resultants = seismic_layer_resultants(&model, &case);
    assert!(resultants.iter().all(|row| row
        .resultant
        .as_ref()
        .unwrap_err()
        .contains("水平力が 0")));

    case.nodal[0].source = sepika_core::model::LoadSource::Auto;
    let resultants = seismic_layer_resultants(&model, &case);
    assert!(resultants.iter().all(|row| row
        .resultant
        .as_ref()
        .unwrap_err()
        .contains("載荷階を確認できません")));
}

#[test]
fn seismic_two_layer_entry_matches_hand_values_and_rejects_negative_pi() {
    let mut model = seismic_two_layer_contract_model();
    let cfg = SeismicCfg::default();
    let d = seismic_distribution_for_model(&model, cfg, 0.5).unwrap();
    assert!((d.qi[0] - 40_000.0).abs() < 1e-8);
    assert!((d.qi[1] - 27_313.708_498_984_76).abs() < 1e-8);
    let lc = build_seismic_load_case_from_model(&model, cfg, 0.5).unwrap();
    assert!((lc.nodal.iter().map(|n| n.values[0]).sum::<f64>() - 40_000.0).abs() < 1e-8);
    if let Constraint::RigidDiaphragm { ci_override, .. } = &mut model.constraints[0] {
        *ci_override = Some(0.2);
    }
    assert!(seismic_distribution_for_model(&model, cfg, 0.5)
        .unwrap_err()
        .to_string()
        .contains("Pi"));
}

#[test]
fn seismic_entry_rejects_reference_corruption_and_wrong_kind_order() {
    let cfg = SeismicCfg::default();
    let mut model = seismic_two_layer_contract_model();
    model.stories[1].id = StoryId(99);
    assert!(seismic_distribution_for_model(&model, cfg, 0.5)
        .unwrap_err()
        .to_string()
        .contains("階ID"));
    let mut model = seismic_two_layer_contract_model();
    model.stories[2].level_kind = StoryLevelKind::Basement { depth_mm: 0.0 };
    assert!(seismic_distribution_for_model(&model, cfg, 0.5)
        .unwrap_err()
        .to_string()
        .contains("階種別"));
    for node_ids in [vec![NodeId(99)], vec![NodeId(1), NodeId(1)]] {
        let mut model = seismic_two_layer_contract_model();
        model.stories[1].node_ids = node_ids;
        assert!(build_seismic_load_case_from_model(&model, cfg, 0.5).is_err());
    }
    let mut model = seismic_two_layer_contract_model();
    if let Constraint::RigidDiaphragm { master, .. } = &mut model.constraints[0] {
        *master = NodeId(99);
    }
    assert!(build_seismic_load_case_from_model(&model, cfg, 0.5).is_err());
}

#[test]
fn seismic_basement_entry_adds_above_shear_at_depth_boundaries() {
    for (depth_mm, expected_k, expected_q) in [
        (0.0, 0.1, 30_000.0),
        (20_000.0, 0.05, 25_000.0),
        (25_000.0, 0.05, 25_000.0),
    ] {
        let mut model = seismic_two_layer_contract_model();
        model.stories[1].level_kind = StoryLevelKind::Basement { depth_mm };
        let cfg = SeismicCfg {
            dir: SeismicDir::Y,
            ..SeismicCfg::default()
        };
        let d = seismic_distribution_for_model(&model, cfg, 0.5).unwrap();
        assert!((d.ci[0] - expected_k).abs() < 1e-12);
        assert!((d.qi[0] - expected_q).abs() < 1e-8);
        assert!((d.qi[1] - 20_000.0).abs() < 1e-8);
        let lc = build_seismic_load_case_from_model(&model, cfg, 0.5).unwrap();
        assert!((lc.nodal.iter().map(|l| l.values[1]).sum::<f64>() - expected_q).abs() < 1e-8);
        assert!(lc.nodal.iter().all(|l| l.values[0] == 0.0));
    }
}

#[test]
fn seismic_common_ground_rejects_conflicting_depths_and_preserves_hand_values() {
    let mut model = seismic_two_layer_contract_model();
    model.nodes.truncate(1);
    model.stories.truncate(1);
    model.constraints.clear();
    model.nodes[0].coord[2] = -9000.0;
    model.stories[0].elevation = Some(-9000.0);
    let template = seismic_two_layer_contract_model();
    for (i, elevation) in [-6000.0, -3000.0, 6000.0, 12000.0].into_iter().enumerate() {
        let id = (i + 1) as u32;
        let mut story = template.stories[1].clone();
        story.id = StoryId(id);
        story.name = format!("floor{id}");
        story.elevation = Some(elevation);
        story.node_ids = vec![NodeId(id)];
        if i < 2 {
            story.level_kind = StoryLevelKind::Basement {
                depth_mm: -elevation,
            };
        }
        model.stories.push(story);
        let mut node = template.nodes[1].clone();
        node.id = NodeId(id);
        node.coord[2] = elevation;
        node.story = Some(StoryId(id));
        model.nodes.push(node);
    }
    let cfg = SeismicCfg::default();
    assert_eq!(ground_elevation(&model), 0.0);
    assert_eq!(building_height_mm(&model), 12000.0);
    let dist = seismic_distribution_for_model(&model, cfg, 0.24).unwrap();
    assert!((dist.qi[0] - 57_750.0).abs() < 1e-8);
    assert!(
        (build_seismic_load_case_from_model(&model, cfg, 0.24)
            .unwrap()
            .nodal
            .iter()
            .map(|l| l.values[0])
            .sum::<f64>()
            - 57_750.0)
            .abs()
            < 1e-8
    );
    for (offset, accepted) in [(0.0005, true), (0.002, false), (3000.0, false)] {
        model.stories[1].level_kind = StoryLevelKind::Basement {
            depth_mm: 6000.0 + offset,
        };
        assert_eq!(
            seismic_distribution_for_model(&model, cfg, 0.24).is_ok(),
            accepted
        );
    }
    let error = build_seismic_load_case_from_model(&model, cfg, 0.18)
        .unwrap_err()
        .to_string();
    assert!(error.contains("GL"), "{error}");
    for story in &mut model.stories {
        story.elevation = story.elevation.map(|fl| fl + 1e12);
    }
    model.stories[1].level_kind = StoryLevelKind::Basement { depth_mm: 6000.002 };
    assert!(seismic_distribution_for_model(&model, cfg, 0.24)
        .unwrap_err()
        .to_string()
        .contains("GL"));
}

#[test]
fn mixed_steel_period_excludes_below_ground_height_and_matches_hand_load() {
    let mut model = make_story_ratio_model(&[
        StoryStructure::S,
        StoryStructure::S,
        StoryStructure::S,
        StoryStructure::Rc,
    ]);
    for (i, elevation) in [-9000.0, -6000.0, -3000.0, 15000.0, 30000.0]
        .into_iter()
        .enumerate()
    {
        model.stories[i].elevation = Some(elevation);
        model.nodes[i].coord[2] = elevation;
        model.stories[i].seismic_weight = Some(100_000.0);
        if i == 1 || i == 2 {
            model.stories[i].level_kind = StoryLevelKind::Basement {
                depth_mm: -elevation,
            };
        }
    }
    assert_eq!(building_height_mm(&model), 30_000.0);
    assert_eq!(steel_height_ratio(&model), 0.5);
    let t = sepika_load::ai::approx_t(30.0, steel_height_ratio(&model));
    assert!((t - 0.75).abs() < 1e-12);
    assert!((sepika_load::ai::rt(t, 0.6) - 0.9875).abs() < 1e-12);
    let cfg = SeismicCfg::default();
    let dist = seismic_distribution_for_model(&model, cfg, t).unwrap();
    assert!((dist.qi[2] - 39_500.0).abs() < 1e-8);
    assert!((dist.qi[0] - 57_250.0).abs() < 1e-8);
    let load = build_seismic_load_case_from_model(&model, cfg, t).unwrap();
    assert!((load.nodal.iter().map(|l| l.values[0]).sum::<f64>() - 57_250.0).abs() < 1e-8);
    let qud = seismic_distribution_for_model(&model, SeismicCfg { c0: 1.0, ..cfg }, t).unwrap();
    assert!((qud.qi[0] - 215_250.0).abs() < 1e-8);
    model.stories[2].elevation = Some(0.0);
    model.stories[2].level_kind = StoryLevelKind::Basement { depth_mm: 0.0 };
    assert_eq!(steel_height_ratio(&model), 0.5);
    model.stories[4].structure = StoryStructure::S;
    assert_eq!(steel_height_ratio(&model), 1.0);
    model.stories[3].structure = StoryStructure::Rc;
    model.stories[4].structure = StoryStructure::Rc;
    assert_eq!(steel_height_ratio(&model), 0.0);
    let mut ph = model.stories[4].clone();
    ph.id = StoryId(5);
    ph.elevation = Some(40_000.0);
    ph.structure = StoryStructure::S;
    ph.level_kind = StoryLevelKind::Penthouse { k: 1.0 };
    model.stories.push(ph);
    assert_eq!(building_height_mm(&model), 30_000.0);
    assert_eq!(steel_height_ratio(&model), 0.0);
}

#[test]
fn seismic_multiple_diaphragm_weights_require_complete_consistent_inputs() {
    let mut model = seismic_two_layer_contract_model();
    if let Constraint::RigidDiaphragm { weight, .. } = &mut model.constraints[0] {
        *weight = Some(70_000.0);
    }
    let mut node = model.nodes[1].clone();
    node.id = NodeId(model.nodes.len() as u32);
    let master = node.id;
    model.nodes.push(node);
    model.constraints.push(Constraint::RigidDiaphragm {
        story: StoryId(1),
        master,
        slaves: Vec::new(),
        weight: Some(30_000.0),
        ci_override: Some(0.3),
    });
    let cfg = SeismicCfg::default();
    let case = build_seismic_load_case_from_model(&model, cfg, 0.5).unwrap();
    assert!((case.nodal.iter().map(|load| load.values[0]).sum::<f64>() - 43_000.0).abs() < 1e-8);
    for weight in [
        None,
        Some(0.0),
        Some(-1.0),
        Some(f64::NAN),
        Some(f64::INFINITY),
    ] {
        let mut invalid = model.clone();
        if let Constraint::RigidDiaphragm { weight: value, .. } =
            invalid.constraints.last_mut().unwrap()
        {
            *value = weight;
        }
        assert!(seismic_distribution_for_model(&invalid, cfg, 0.5)
            .unwrap_err()
            .to_string()
            .contains("有限の正の重量"));
    }
    if let Constraint::RigidDiaphragm { weight, .. } = model.constraints.last_mut().unwrap() {
        *weight = Some(40_000.0);
    }
    assert!(seismic_distribution_for_model(&model, cfg, 0.5)
        .unwrap_err()
        .to_string()
        .contains("階重量が一致しません"));
    let mut partial_zero = seismic_two_layer_contract_model();
    partial_zero.stories[1].seismic_weight = Some(0.0);
    assert!(seismic_distribution_for_model(&partial_zero, cfg, 0.5).is_err());
}

#[test]
fn generated_ai_uses_seismic_adoption_and_preserves_period_baseline() {
    use sepika_core::model::LoadCaseKind;
    let mut model =
        make_two_story_diaphragm_model(1, Dof6Mask::FREE, Some(100_000.0), Some(100_000.0));
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    model.elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
    model.nodes[1].mass = Some([1.0; 6]);
    model.nodes[1].restraint = Dof6Mask(0b111100);
    model.nodes[1].support_spring = Some([200000.0, 200000.0, 0.0, 0.0, 0.0, 0.0]);
    model.nodes.push(Node {
        id: NodeId(2),
        coord: [3000.0, 3000.0, 0.0],
        restraint: Dof6Mask::FIXED,
        mass: None,
        story: Some(StoryId(0)),
        support_spring: None,
    });
    model.stories[0].node_ids.push(NodeId(2));
    let mut section = model.sections[0].clone();
    section.id = SectionId(1);
    section.frame_use = Some(FrameSectionUse::Brace);
    model.sections.push(section);
    let mut brace = model.elements[0].clone();
    brace.id = ElemId(1);
    brace.kind = ElementKind::Brace;
    brace.nodes = smallvec::smallvec![NodeId(2), NodeId(1)];
    brace.section = Some(SectionId(1));
    model.elements.push(brace);
    let baseline_period = Analysis::prepare(&model)
        .unwrap()
        .seismic_period(AiMode::SemiPrecise)
        .unwrap();
    model.stress_cfg.no_long_axial_column = true;
    model.stress_cfg.no_long_axial_brace = true;
    for dir in [SeismicDir::X, SeismicDir::Y] {
        let cfg = SeismicCfg {
            dir,
            ..SeismicCfg::default()
        };
        let case = build_seismic_load_case_from_model(&model, cfg, 0.5).unwrap();
        assert_eq!(case.kind, LoadCaseKind::Seismic);
        assert!(!model.load_cases.iter().any(|c| c.id == case.id));
        let mut ordinary_case = case.clone();
        ordinary_case.name = match dir {
            SeismicDir::X => sepika_core::model::EX_CASE_NAME,
            SeismicDir::Y => sepika_core::model::EY_CASE_NAME,
        }
        .into();
        model.load_cases = vec![ordinary_case];
        let analysis = Analysis::prepare(&model).unwrap();
        let direct = analysis.seismic_static_with_period(cfg, 0.5).unwrap();
        let ordinary = analysis.linear_static(case.id).unwrap();
        assert_eq!(direct.disp, ordinary.disp);
        assert_eq!(direct.member_forces[1].1.at, ordinary.member_forces[1].1.at);
        assert!(direct.member_forces[1].1.at[0].1[0] < 0.0);
        assert_eq!(
            analysis.seismic_period(AiMode::SemiPrecise).unwrap(),
            baseline_period
        );
        let period = analysis.seismic_period(cfg.mode).unwrap();
        assert_eq!(
            analysis.seismic_static_with(cfg).unwrap().disp,
            analysis
                .seismic_static_with_period(cfg, period)
                .unwrap()
                .disp
        );
        model.load_cases.clear();
    }
}

#[test]
fn public_static_entries_reject_unexcited_mechanism_and_zero_load() {
    use crate::common::assemble::assemble_global_k;
    use sepika_math::solver::{make_solver, SolverBackend};

    for force in [1000.0, 0.0] {
        let mut model = make_cantilever_model();
        model.elements[0].kind = ElementKind::Brace;
        model.sections[0].frame_use = Some(FrameSectionUse::Brace);
        model.nodes[1].restraint = Dof6Mask(0b111100);
        model.load_cases.truncate(1);
        model.load_cases[0].nodal[0].values = [force, 0.0, 0.0, 0.0, 0.0, 0.0];
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let k = reducer.reduce_k(&assemble_global_k(&model, &dofmap));
        assert_eq!(k.nrows(), 2);
        let mut direct = make_solver(SolverBackend::DirectSparseCholesky);
        assert!(matches!(
            direct.factorize(&k),
            Err(SolveError::NotPositiveDefinite)
        ));
        let error = Analysis::prepare(&model)
            .err()
            .expect("不安定な架構のモデルから解析成果を生成しない");
        assert!(
            matches!(&error, SolveError::InvalidInput(message) if message.contains("不安定") && message.contains("非正定値"))
        );
        let error = crate::statics::linear::linear_static_once(&model, LoadCaseId(1)).unwrap_err();
        assert!(
            matches!(error, SolveError::InvalidInput(message) if message.contains("不安定") && message.contains("非正定値"))
        );
    }
}

#[test]
fn issue635_public_prepare_rejects_fixed_distance_geometry_and_keeps_normal_controls() {
    for length_mm in [0.0, 0.5e-9, 1e-9, f64::NAN, f64::INFINITY] {
        let mut model = make_cantilever_model();
        model.nodes[1].coord = [length_mm, 0.0, 0.0];
        model.load_cases[0].member = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a: 0.0, p: 0.0 },
        )];
        assert!(model.validate().is_err(), "L={length_mm} mm");
        let reason = Analysis::prepare(&model)
            .err()
            .expect("invalid loaded span must fail")
            .to_string();
        assert!(
            reason.contains("member[0] 部材 0") && reason.contains("mm"),
            "{reason}"
        );
    }
    for (a, expected) in [
        (-1.0, false),
        (0.0, true),
        (3000.0, true),
        (6000.0, true),
        (6000.5, false),
        (6001.5, false),
        (7000.0, false),
        (f64::NAN, false),
        (f64::INFINITY, false),
    ] {
        let mut model = make_cantilever_model();
        model.nodes[1].coord = [6000.0, 0.0, 0.0];
        model.load_cases[0].member = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a, p: 0.0 },
        )];
        let result = Analysis::prepare(&model);
        assert_eq!(result.is_ok(), expected, "a={a} mm");
        if !expected {
            let reason = result.err().unwrap().to_string();
            assert!(
                reason.contains("member[0] 部材 0") && reason.contains("mm"),
                "{reason}"
            );
        }
    }
    for (a, b, expected) in [
        (-2000.0, -1000.0, false),
        (-1000.0, 1000.0, false),
        (5000.0, 7000.0, false),
        (7000.0, 8000.0, false),
        (0.0, 6000.0, true),
        (1000.0, 3000.0, true),
        (0.0, 6000.5, false),
        (0.0, 6001.5, false),
        (1000.0, 1000.0, false),
        (3000.0, 1000.0, false),
        (1000.0, 1000.0 + 1e-10, true),
    ] {
        let mut model = make_cantilever_model();
        model.nodes[1].coord = [6000.0, 0.0, 0.0];
        model.load_cases[0].member = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a,
                b,
                w1: 1.0,
                w2: -1.0,
            },
        )];
        let result = Analysis::prepare(&model);
        assert_eq!(result.is_ok(), expected, "[{a},{b}] mm");
        if !expected {
            let reason = result.err().unwrap().to_string();
            assert!(
                reason.contains("member[0] 部材 0") && reason.contains("mm"),
                "{reason}"
            );
        }
    }
}
