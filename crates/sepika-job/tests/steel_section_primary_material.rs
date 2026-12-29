use sepika_core::dof::{Dof6Mask, DofMap};
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    AnalysisKind, DamperSpec, ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse,
    LoadCase, LoadCaseKind, LoadCfg, LoadCombination, LocalAxis, Material, MaterialCategory, Model,
    Node, Story, DL_CASE_NAME,
};
use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
use sepika_element::factory::{
    build_hinge_view, ensure_nonlinear_input, nonlinear_input_issues_for_kind, AnalysisHingeModel,
    HingeView, StrengthBasis,
};
use sepika_job::compute::{compute_linear_static, compute_pushover, compute_time_history};
use sepika_job::error::JobError;
use sepika_job::{prepare_model_for_analysis, AnalysisSettings};
use sepika_math::solver::SolveError;
use sepika_solver::common::constraint::Reducer;
use sepika_solver::nonlinear::pushover::{pushover_analysis, PushoverTermination};
use sepika_solver::statics::analysis::{Analysis, SeismicDir};
use sepika_solver::statics::linear::linear_static_once;

const DL: LoadCaseId = LoadCaseId(0);

fn h_section() -> SectionShape {
    SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 12.0,
        root_r: Some(0.0),
    }
}

fn cantilever(material: Material, damper_weight: bool) -> Model {
    cantilever_with_shape(material, damper_weight, h_section())
}

fn cantilever_with_shape(material: Material, damper_weight: bool, shape: SectionShape) -> Model {
    let mut section = shape.to_section(SectionId(0), "C1".into());
    section.material = Some(material.id);
    section.frame_use = Some(FrameSectionUse::Column);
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
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
            section: Some(section.id),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::ConcentratedSpring,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        }],
        materials: vec![material],
        sections: vec![section],
        stories: vec![
            Story::new(StoryId(0), "B".into(), Some(0.0), Some(0.0)),
            Story::new(StoryId(1), "R".into(), Some(3000.0), Some(0.0)),
        ],
        load_cases: [
            (DL_CASE_NAME, LoadCaseKind::Dead),
            ("P=0", LoadCaseKind::Live),
        ]
        .into_iter()
        .enumerate()
        .map(|(index, (name, kind))| LoadCase {
            origin: Default::default(),
            id: LoadCaseId(index as u32),
            name: name.into(),
            kind,
            nodal: vec![],
            member: vec![],
        })
        .collect(),
        combinations: vec![LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "G+P".into(),
            terms: vec![(DL, 1.0), (LoadCaseId(1), 1.0)],
        }],
        ultimate_gravity_combination: Some(0),
        load_cfg: damper_weight.then(|| LoadCfg {
            dampers: vec![DamperSpec {
                elem: ElemId(0),
                total_weight: 20_000.0,
            }],
            ..Default::default()
        }),
        ..Default::default()
    }
}

fn concrete(fy: Option<f64>) -> Material {
    Material {
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 22_700.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    }
}

fn steel() -> Material {
    Material {
        name: "SS400".into(),
        category: MaterialCategory::Steel,
        young: 205_000.0,
        poisson: 0.3,
        density: 7.85e-9,
        fc: None,
        fy: Some(235.0),
        ..concrete(None)
    }
}

#[test]
fn symmetric_h_and_unlipped_channel_keep_mass_analysis_and_design() {
    use sepika_core::model::{NodalLoad, SectionMassProperties};
    use sepika_design_jp::{
        CheckOutcome, DesignCheck, DesignCtx, MemberForcesAt, MemberKind, SteelDesign,
    };

    let h = |root_r| SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
        root_r,
    };
    for (shape, expected_mass_t_per_mm) in [
        (h(None), 0.000_064_307_2),
        (h(Some(13.0)), 0.000_065_446_006_106_115_11),
        (
            SectionShape::SteelChannel {
                height: 150.0,
                width: 75.0,
                web_thick: 6.0,
                flange_thick: 8.0,
            },
            0.000_015_731_4,
        ),
    ] {
        let mut model = cantilever(steel(), false);
        let mut section = shape.input_section(SectionId(0), "C1".into()).unwrap();
        section.frame_use = Some(FrameSectionUse::Column);
        section.material = Some(MaterialId(0));
        let mass =
            SectionMassProperties::try_from_section(&section, model.materials.first(), None, None)
                .unwrap();
        assert!((mass.mass_per_length - expected_mass_t_per_mm).abs() < 1e-12);
        model.sections[0] = section;
        model.load_cases[1].nodal.push(NodalLoad {
            node: NodeId(1),
            values: [0.0, 0.0, 1000.0, 0.0, 0.0, 0.0],
            name: "軸引張".into(),
            source: Default::default(),
        });
        prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        let solved = compute_linear_static(model.clone(), LoadCaseId(1)).unwrap();
        let (pos, forces) = solved.member_forces[0].1.at[0];
        assert!((forces[0] - 1000.0).abs() < 1e-6, "{forces:?}");
        let ctx = DesignCtx {
            kind: MemberKind::Column,
            length: 3000.0,
            ..DesignCtx::default()
        };
        let outcome = SteelDesign.check(
            &MemberForcesAt::from_local(pos, forces).unwrap(),
            &model.sections[0],
            &model.materials[0],
            &ctx,
        );
        assert!(
            matches!(&outcome, CheckOutcome::Checked(result) if result.ok()),
            "{outcome:?}"
        );
    }
}

fn rebar() -> Material {
    Material {
        name: "SD295".into(),
        category: MaterialCategory::Rebar,
        fy: Some(295.0),
        ..steel()
    }
}

fn hinge_view(model: &Model) -> HingeView {
    build_hinge_view(
        &model.elements[0],
        model,
        StrengthBasis::MaterialStrength,
        AnalysisKind::Incremental,
        0.0,
        12,
        24,
    )
    .unwrap()
}

fn assert_material_mismatch(reason: &str, material: &Material) {
    for expected in [
        "部材 ID 0",
        "鋼材断面「C1」",
        "断面 ID 0",
        &format!("主材料「{}」", material.name),
        &format!("区分が{}", material.category.label()),
        "鋼材を割り当て",
    ] {
        assert!(reason.contains(expected), "{reason}");
    }
    assert!(!reason.contains("降伏強度"), "{reason}");
}

fn steel_shapes() -> Vec<SectionShape> {
    vec![
        h_section(),
        SectionShape::SteelBox {
            height: 300.0,
            width: 300.0,
            thick: 10.0,
            horizontal_thick: 10.0,
            corner_r: Some(0.0),
        },
        SectionShape::SteelPipe {
            outer_dia: 300.0,
            thick: 10.0,
        },
        SectionShape::SteelChannel {
            height: 150.0,
            width: 75.0,
            web_thick: 6.0,
            flange_thick: 8.0,
        },
        SectionShape::SteelAngle {
            leg_a: 100.0,
            leg_b: 100.0,
            thick: 10.0,
        },
        SectionShape::SteelTee {
            height: 300.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: 12.0,
        },
        SectionShape::SteelFlatBar {
            width: 100.0,
            thick: 12.0,
        },
        SectionShape::SteelRoundBar { dia: 50.0 },
    ]
}

#[test]
fn 鋼断面と主材料の区分不一致は自重方式とfyによらず診断する() {
    for shape in steel_shapes() {
        for damper_weight in [false, true] {
            for material in [rebar(), concrete(None), concrete(Some(100.0))] {
                let mut model =
                    cantilever_with_shape(material.clone(), damper_weight, shape.clone());
                model.validate().unwrap();

                let error =
                    prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None)
                        .err()
                        .unwrap();
                let JobError::InvalidInput(reason) = error else {
                    panic!("{error}");
                };
                assert_material_mismatch(&reason, &material);

                let error = compute_linear_static(model.clone(), DL).unwrap_err();
                let JobError::Prepare(reason) = error else {
                    panic!("{error}");
                };
                assert_material_mismatch(&reason, &material);

                for error in [
                    Analysis::prepare(&model).err().unwrap(),
                    linear_static_once(&model, DL).unwrap_err(),
                ] {
                    let SolveError::InvalidInput(reason) = error else {
                        panic!("{error}");
                    };
                    assert_material_mismatch(&reason, &material);
                }
                let dofmap = DofMap::build(&model);
                let reducer = Reducer::build(&model, &dofmap);
                assert_material_mismatch(
                    &pushover_analysis::<sepika_design_jp::steel::limits::SteelLimits>(
                        &model,
                        &dofmap,
                        &reducer,
                        SeismicDir::X,
                        24,
                        5.0,
                        &[],
                    )
                    .unwrap_err(),
                    &material,
                );

                let error = compute_pushover(model.clone(), AnalysisSettings::default())
                    .unwrap_err()
                    .to_string();
                assert_material_mismatch(&error, &material);

                for th_nonlinear in [false, true] {
                    let settings = AnalysisSettings {
                        th_nonlinear,
                        ..Default::default()
                    };
                    let error = compute_time_history(
                        model.clone(),
                        settings,
                        sepika_solver::dynamic::timehistory::GroundMotion {
                            dt: 0.01,
                            accel_x: vec![0.0, 0.0],
                            accel_y: None,
                        },
                    )
                    .unwrap_err()
                    .to_string();
                    assert_material_mismatch(&error, &material);
                }

                assert_material_mismatch(&ensure_nonlinear_input(&model).unwrap_err(), &material);
                for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
                    let issues = nonlinear_input_issues_for_kind(&model, kind);
                    assert_eq!(issues.len(), 1, "{issues:?}");
                    assert_material_mismatch(&issues[0], &material);
                }
                let view = hinge_view(&model);
                assert!(matches!(view.model, AnalysisHingeModel::ConcentratedSpring));
                assert!(view.backbone.is_none() && view.total_backbone.is_none());
                assert_material_mismatch(&view.unavailability_reason.unwrap(), &material);
            }
        }
    }
}

#[test]
fn 鋼主材料を割り当てると自重方式ごとに重力を伝え降伏面と解析結果を得られる() {
    let settings = AnalysisSettings {
        push_steps: 24,
        push_use_max_disp: false,
        push_use_drift_angle: false,
        push_apply_long_term: true,
        ..Default::default()
    };
    // H形の断面積 7,808 mm² と単位体積重量 78.5 kN/m³ による自重の半分。
    let self_weight_at_top_n = 919.392;
    for (damper_weight, expected_compression_n) in [(false, self_weight_at_top_n), (true, 10_000.0)]
    {
        let mut model = cantilever(steel(), damper_weight);
        prepare_model_for_analysis(&mut model, &settings, None).unwrap();
        let result = compute_linear_static(model.clone(), DL).unwrap();
        let axial_n = result.member_forces[0].1.at[0].1[0];
        assert!((axial_n + expected_compression_n).abs() < 1e-6, "{axial_n}");

        ensure_nonlinear_input(&model).unwrap();
        let view = hinge_view(&model);
        assert_eq!(view.model, AnalysisHingeModel::SteelCoupledSpring);
        assert!(view.unavailability_reason.is_none());
        let surface = view.mn_surface.unwrap();
        assert!(surface.n_comp < 0.0 && surface.n_tens > 0.0);
        assert!(surface.mp_y > 0.0 && surface.mp_z > 0.0);

        let result = compute_pushover(model, settings).unwrap();
        assert_eq!(
            result.termination,
            PushoverTermination::LambdaCap { lambda: 1.0 }
        );
        assert_eq!(result.steps.first().unwrap().load_factor, 0.0);
        let last = result.steps.last().unwrap();
        assert_eq!(last.load_factor, 1.0);
        // 1 層では Ai = Rt = Z = 1。荷重係数 1 の層せん断力は屋上重量の 0.2 倍。
        let expected_base_shear_n = 0.2 * expected_compression_n;
        assert!(
            (last.base_shear - expected_base_shear_n).abs() < 1e-6,
            "{last:?}"
        );
    }
}

#[test]
fn rc断面の配筋に鉄筋を割り当てると解析できる() {
    let rebar_layout = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(19.0),
        x: vec![3],
        y: vec![3],
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let rc = SectionShape::RcColumnRect {
        b: 400.0,
        d: 600.0,
        rebar: rebar_layout.clone(),
    };
    // 0.4 m × 0.6 m × 3 m、入力密度 2.4 t/m³ と重力加速度 9.80665 m/s² による自重の半分。
    let self_weight_at_top_n = 8_472.945_6;
    let shape = rc;
    let mut model = cantilever(concrete(None), false);
    let mut section = shape.to_section(SectionId(0), "C1".into());
    section.frame_use = Some(FrameSectionUse::Column);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.materials.push(Material {
        id: MaterialId(1),
        ..rebar()
    });
    model.sections[0] = section;

    prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
    ensure_nonlinear_input(&model).unwrap();
    let result = compute_linear_static(model, DL).unwrap();
    let axial_n = result.member_forces[0].1.at[0].1[0];
    assert!((axial_n + self_weight_at_top_n).abs() < 1e-6, "{axial_n}");
}

#[test]
fn 形状なし断面のコンクリート主材料は引き続き解析準備できる() {
    for damper_weight in [false, true] {
        let mut model = cantilever(concrete(None), damper_weight);
        model.sections[0].shape = None;
        model.sections[0].property_basis.area = sepika_core::model::PropertyBasis::Supplied;
        prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        ensure_nonlinear_input(&model).unwrap();
        let view = hinge_view(&model);
        assert!(view.unavailability_reason.is_none());
        assert!(view.backbone.is_some());
    }
}
