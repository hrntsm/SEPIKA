use super::BeamElement;
use crate::behavior::{Ctx, ElementBehavior, LocalVec};
use crate::factory::StrengthBasis;
use crate::frame::fiber::FiberBeam;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    AnalysisKind, ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material,
    MaterialCategory, Model, Node, PropertyBasis,
};
use sepika_core::section_shape::SectionShape;

fn model(shape: SectionShape, composite: bool) -> Model {
    let mut section = shape.to_section(SectionId(0), "ねじり断面".into());
    section.material = Some(MaterialId(if composite { 1 } else { 0 }));
    Model {
        nodes: (0..2)
            .map(|i| Node {
                id: NodeId(i),
                coord: [3000.0 * i as f64, 0.0, 0.0],
                restraint: if i == 0 {
                    Dof6Mask::FIXED
                } else {
                    Dof6Mask::FREE
                },
                mass: None,
                story: None,
                support_spring: None,
            })
            .collect(),
        sections: vec![section],
        materials: vec![
            Material {
                id: MaterialId(0),
                name: "鋼材".into(),
                category: MaterialCategory::Steel,
                young: 205000.0,
                poisson: 0.3,
                density: 7.85e-9,
                shear: None,
                fc: None,
                fy: Some(295.0),
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
            },
            Material {
                id: MaterialId(1),
                name: "Fc24".into(),
                category: MaterialCategory::Concrete,
                young: 23000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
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
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        ..Default::default()
    }
}

fn fiber(model: &Model) -> Result<FiberBeam, String> {
    FiberBeam::try_with_plastic_zone(
        &model.elements[0],
        model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    )
}

fn relative(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual / expected - 1.0).abs() <= tolerance,
        "actual={actual}, expected={expected}, tolerance={tolerance}"
    );
}

fn observe_torsion(element: &mut dyn ElementBehavior, model: &Model, gj_n_mm2: f64) -> f64 {
    let ctx = Ctx { model };
    let stiffness = element.tangent_stiffness(&ctx);
    let k = gj_n_mm2 / 3000.0;
    for (i, j, expected) in [(3, 3, k), (9, 9, k), (3, 9, -k), (9, 3, -k)] {
        relative(stiffness.get(i, j), expected, 1.0e-10);
    }
    let torque_n_mm = 1.0e6;
    let theta = torque_n_mm / stiffness.get(9, 9);
    let mut displacement = LocalVec {
        data: smallvec::SmallVec::from_elem(0.0, 12),
    };
    displacement.data[9] = theta;
    element.update_state(&displacement, false, &ctx).unwrap();
    let force = element.internal_force(&ctx);
    relative(force.data[9], torque_n_mm, 1.0e-8);
    relative(force.data[3], -torque_n_mm, 1.0e-8);
    stiffness.get(9, 9) * 3000.0
}

#[test]
fn h_root_radius_preserves_conventional_j_in_actual_beam_and_fiber_torque_response() {
    for root_r in [0.0, 13.0] {
        let mut m = model(
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(root_r),
            },
            false,
        );
        m.sections[0].j = 123.0;
        relative(
            m.sections[0].resolved_j().unwrap(),
            358981.3333333333,
            1.0e-10,
        );
        let gj = m.materials[0].shear_modulus() * 358981.3333333333;
        observe_torsion(
            &mut BeamElement::try_new(&m.elements[0], &m).unwrap(),
            &m,
            gj,
        );
        observe_torsion(&mut fiber(&m).unwrap(), &m, gj);
    }
}

#[test]
fn rounded_box_uses_current_shape_j_and_prioritizes_supplied_j_without_changing_cache() {
    let mut m = model(
        SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(30.0),
        },
        false,
    );
    let old_j = 4.0 * 12.0 * (388.0_f64 * 288.0).powi(2) / (2.0 * (388.0 + 288.0));
    m.sections[0].j = old_j;
    let gs = m.materials[0].shear_modulus();
    for (basis, expected_j) in [
        (PropertyBasis::Shape, 453213215.4428274),
        (PropertyBasis::Supplied, old_j),
    ] {
        m.sections[0].property_basis.j = basis;
        observe_torsion(
            &mut BeamElement::try_new(&m.elements[0], &m).unwrap(),
            &m,
            gs * expected_j,
        );
        observe_torsion(&mut fiber(&m).unwrap(), &m, gs * expected_j);
    }
}

#[test]
fn 半剛柱脚でもねじりだけを解放し曲げばねは残す() {
    let mut m = model(
        SectionShape::SteelBox {
            height: 250.,
            width: 250.,
            thick: 12.,
            horizontal_thick: 12.,
            corner_r: Some(30.),
        },
        false,
    );
    m.elements[0].end_cond[0] = EndCondition::SemiRigid { k_theta: 4e10 };
    m.nodes[1].restraint = Dof6Mask::FIXED;
    let ctx = Ctx { model: &m };
    let mut beam = BeamElement::try_new(&m.elements[0], &m).unwrap();
    let mut fiber = fiber(&m).unwrap();
    for el in [&mut beam as &mut dyn ElementBehavior, &mut fiber] {
        let k = el.tangent_stiffness(&ctx);
        assert!(k.get(3, 3).abs() < 1e-5 && k.get(9, 9).abs() < 1e-5);
        assert!(k.get(4, 4) > 0. && k.get(4, 4) < 4e10 && k.get(5, 5) > 0. && k.get(5, 5) < 4e10);
    }
}
