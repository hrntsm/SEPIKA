#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod beam_input;
#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod column_input;

use sepika_core::{
    dof::Dof6Mask,
    ids::MaterialId,
    model::{default_combinations, default_load_cases, MaterialCategory, Model},
};
use sepika_design_jp::ultimate::{
    collect_rc_ultimate_checks, MemberDemand, StaticBeamHingeMechanism, UltimateShearOptions,
};

fn members() -> [Model; 3] {
    let mut beam = beam_input::model(false);
    beam.nodes[1].restraint = Dof6Mask::FIXED;
    [
        beam,
        column_input::column_model(false, 0.0),
        column_input::column_model(true, 0.0),
    ]
    .map(|mut model| {
        model.load_cases = default_load_cases();
        model.combinations = default_combinations();
        model.ultimate_gravity_combination = Some(0);
        model.elements[0].rigid_zone.face_i = Some(0.0);
        model.elements[0].rigid_zone.face_j = Some(0.0);
        model
    })
}

fn assign_round_main_bars(model: &mut Model, grade: &str) {
    let mut material = beam_input::material("SD295", MaterialCategory::Rebar);
    material.name = grade.into();
    material.fy = Some(if grade == "SR295" { 295.0 } else { 235.0 });
    material.id = MaterialId(2);
    model.sections[0].rebar_material = Some(material.id);
    model.materials.push(material);
}

fn demands() -> [MemberDemand; 2] {
    [
        MemberDemand {
            mz: -1e7,
            q_long: Some(0.0),
            q_long_weak: Some(0.0),
            static_beam_hinge_mechanism: Some(StaticBeamHingeMechanism::ITopJBottom),
            ..Default::default()
        },
        MemberDemand {
            min_axial_for_shear_n: Some(0.0),
            ..MemberDemand::from_pushover(0.0, -1e7, 0.0, 30_000.0, 0.0, 0.0)
        },
    ]
}

#[test]
fn round_main_bars_are_unsupported_even_without_bond_checks() {
    for (grade, mut model) in ["SR235", "SR295", "SRR235"].into_iter().zip(members()) {
        assign_round_main_bars(&mut model, grade);
        assert!(model.validate().unwrap_err().to_string().contains(grade));
        for include_bond in [true, false] {
            let opts = UltimateShearOptions {
                include_bond,
                ..Default::default()
            };
            for demand in demands() {
                let error =
                    collect_rc_ultimate_checks(&model, &[(model.elements[0].id, demand)], &opts)
                        .unwrap_err();
                assert!(error.contains(grade) && error.contains("対象外"), "{error}");
            }
        }
    }
}
