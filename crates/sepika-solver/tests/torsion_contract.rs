use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::*;
use sepika_core::section_shape::SectionShape;
use sepika_solver::statics::analysis::Analysis;

const LENGTH_MM: f64 = 3000.0;
const TORQUE_NMM: f64 = 1.0e6;
const STEEL_G_MPA: f64 = 79_000.0;

fn cantilever(shape: SectionShape, kind: ElementKind) -> Model {
    let mut section = shape
        .input_section(SectionId(0), "ねじり試験断面".into())
        .unwrap();
    section.frame_use = Some(FrameSectionUse::Column);
    section.material = Some(MaterialId(0));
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
                coord: [0.0, 0.0, LENGTH_MM],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![section],
        materials: vec![
            Material {
                id: MaterialId(0),
                name: "SN400B".into(),
                category: MaterialCategory::Steel,
                young: 205_000.0,
                poisson: 0.3,
                density: 0.0,
                shear: None,
                fc: None,
                fy: Some(235.0),
                concrete_class: Default::default(),
                approved_rebar: Default::default(),
                strength_factor: None,
            },
            Material {
                id: MaterialId(1),
                name: "Fc24".into(),
                category: MaterialCategory::Concrete,
                young: 25_000.0,
                poisson: 0.2,
                density: 2.3e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
                concrete_class: Default::default(),
                approved_rebar: Default::default(),
                strength_factor: None,
            },
        ],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(0),
            name: "純ねじり".into(),
            kind: Default::default(),
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [0.0, 0.0, 0.0, 0.0, 0.0, TORQUE_NMM],
            )],
            member: vec![],
        }],
        girder_torsion: GirderTorsionMode::Keep,
        ..Default::default()
    }
}

fn assert_twist(model: &Model, gj_nmm2: f64) {
    let before = model.clone();
    let result = Analysis::prepare(model)
        .unwrap()
        .linear_static(LoadCaseId(0))
        .unwrap();
    let expected_rad = TORQUE_NMM * LENGTH_MM / gj_nmm2;
    let actual_rad = result.disp[1][5];
    assert!(
        (actual_rad / expected_rad - 1.0).abs() <= 1e-8,
        "theta={actual_rad}, TL/GJ={expected_rad}"
    );
    assert!(model.eq_ignoring_dofmap(&before));
}

#[test]
fn public_analysis_uses_current_h_and_rounded_box_j_in_tl_over_gj() {
    for root_r in [0.0, 13.0] {
        let mut model = cantilever(
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(root_r),
            },
            ElementKind::Beam,
        );
        model.sections[0].j = 1.0;
        assert_twist(&model, STEEL_G_MPA * 358_981.333_333_333_3);
    }
    let mut model = cantilever(
        SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(30.0),
        },
        ElementKind::Beam,
    );
    model.sections[0].j = 1.0;
    assert_twist(&model, STEEL_G_MPA * 453_213_215.442_827_4);
    model.sections[0].j = 8.0e8;
    model.sections[0].property_basis.j = PropertyBasis::Supplied;
    assert_twist(&model, STEEL_G_MPA * 8.0e8);
}

fn prepare_error(model: &Model) -> String {
    match Analysis::prepare(model) {
        Ok(_) => panic!("未算定のねじり剛性を受理した"),
        Err(error) => error.to_string(),
    }
}

#[test]
fn public_analysis_rejects_pending_j_and_unknown_radius_with_the_reason() {
    let mut pending = cantilever(
        SectionShape::SteelBox {
            height: 300.0,
            width: 300.0,
            thick: 10.0,
            horizontal_thick: 10.0,
            corner_r: Some(0.0),
        },
        ElementKind::Beam,
    );
    pending.sections[0].property_basis.j = PropertyBasis::PendingShape;
    let error = prepare_error(&pending);
    assert!(error.contains("J") && error.contains("未算定"), "{error}");
    let mut unknown = cantilever(
        SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: None,
        },
        ElementKind::Beam,
    );
    unknown.sections[0].j = 8.0e8;
    unknown.sections[0].property_basis.j = PropertyBasis::Supplied;
    let error = prepare_error(&unknown);
    assert!(error.contains("未算定") || error.contains("角R"), "{error}");
}
