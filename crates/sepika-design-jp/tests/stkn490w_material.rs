use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, SectionId};
use sepika_core::model::FrameSectionUse;
use sepika_core::section_shape::SectionShape;
use sepika_core::standard_material::standard_material_properties;
use sepika_design_jp::{run_member_design_checks, CheckOutcome};
use sepika_solver::statics::analysis::Analysis;
use sepika_solver::statics::linear::StaticOnce;
use std::f64::consts::PI;

use sepika_core::dof::Dof6Mask;
use sepika_core::ids::NodeId;
use sepika_core::model::*;

const COLUMN: ElemId = ElemId(0);
const TENSION_N: f64 = 20_000_000.0;
const NOMINAL_FY: f64 = 277.0;
const PIPE_DIAMETER_MM: f64 = 400.0;

fn cantilever(shape: SectionShape) -> Model {
    Model {
        nodes: [
            ([0.0; 3], Dof6Mask::FIXED),
            ([0.0, 0.0, 3000.0], Dof6Mask::FREE),
        ]
        .into_iter()
        .enumerate()
        .map(|(id, (coord, restraint))| Node {
            id: NodeId(id as u32),
            coord,
            restraint,
            mass: None,
            story: None,
            support_spring: None,
        })
        .collect(),
        sections: vec![Section {
            frame_use: Some(FrameSectionUse::Column),
            material: Some(MaterialId(0)),
            ..shape.to_section(SectionId(0), "円形鋼管柱".into())
        }],
        materials: vec![Material {
            id: MaterialId(0),
            name: "SN400B".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        }],
        elements: vec![ElementData {
            id: COLUMN,
            kind: ElementKind::Beam,
            nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: Default::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        }],
        load_cases: vec![LoadCase {
            id: LoadCaseId(0),
            name: "柱頭引張".into(),
            origin: Default::default(),
            kind: LoadCaseKind::Dead,
            member: vec![],
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [0.0, 0.0, TENSION_N, 0.0, 0.0, 0.0],
            )],
        }],
        ..Default::default()
    }
}

#[test]
fn stkn490w_is_outside_steel_design_even_with_nominal_yield_strength() {
    let stock = standard_material_properties("STKN490B").unwrap();
    assert_eq!(stock.fy, Some(325.0));
    assert!(standard_material_properties("STKN490W").is_none());

    {
        for (thick, standard_f) in [(40.0, 325.0), (41.0, 295.0)] {
            let mut model = cantilever(SectionShape::SteelPipe {
                outer_dia: PIPE_DIAMETER_MM,
                thick,
            });
            let steel_area_mm2 = PI * (PIPE_DIAMETER_MM - thick) * thick;
            for (name, fy, adopted_f) in [
                ("STKN490B", stock.fy, Some(standard_f)),
                ("STKN490B", Some(NOMINAL_FY), Some(standard_f)),
                ("STKN490W", Some(NOMINAL_FY), None),
                ("STKN490W", None, None),
            ] {
                let mat = &mut model.materials[0];
                mat.name = name.into();
                mat.fy = fy;
                let check = |solved: &StaticOnce| {
                    run_member_design_checks(
                        &model,
                        &solved.member_forces,
                        &solved.panel_moments,
                        &Default::default(),
                    )
                };
                let case = format!("t={thick}, {name}, fy={fy:?}");
                let solved = Analysis::prepare(&model)
                    .unwrap()
                    .linear_static(LoadCaseId(0))
                    .unwrap();
                let report = check(&solved).unwrap();
                let Some(adopted_f) = adopted_f else {
                    assert!(
                        matches!(&report.member_checks[..],
                            [(COLUMN, _, CheckOutcome::Skipped { reason })]
                            if reason.contains(name) && reason.contains("対応リスト")
                        ),
                        "{case}: {:?}",
                        report.member_checks
                    );
                    assert_eq!(model.materials[0].fy, fy, "{case}");
                    continue;
                };
                let (diameter, stresses) = report.member_checks.split_last().unwrap();
                assert_eq!(stresses.len(), 3, "{case}");
                assert!(matches!(&diameter.2, CheckOutcome::Checked(result)
                    if result.basis.contains("9.6") && result.ok()));
                let expected_ratio = 1.5 * TENSION_N / (steel_area_mm2 * adopted_f);
                for (_, _, outcome) in stresses {
                    let CheckOutcome::Checked(result) = outcome else {
                        panic!("{case}: {outcome:?}");
                    };
                    assert!(
                        (result.ratio() - expected_ratio).abs() < 1e-9,
                        "{case}: expected {expected_ratio}, got {result:?}"
                    );
                    assert!(!result.ok(), "{case}: {result:?}");
                }
                assert_eq!(model.materials[0].fy, fy, "{case}");
            }
        }
    }
}
