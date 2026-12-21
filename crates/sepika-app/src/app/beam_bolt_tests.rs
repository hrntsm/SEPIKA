use super::*;
use sepika_core::ids::{ElemId, SecondaryMemberId, SectionId, SlabId};
use sepika_core::model::{
    HighStrengthBolt, PlateAssignment, SecondaryBeamBoltConnection, SecondaryMemberAnchor,
    SecondaryMemberEnds, SupportMemberId,
};

include!("../../tests/support/beam_bolt_fixtures.rs");

fn multiple_beams() -> App {
    let mut app = super::result_contract_tests::direct_secondary_beam_app();
    let model = &mut app.core.model;
    let mut second = model.floor_regions[0].secondary_beams[0].clone();
    second.id = SecondaryMemberId(1);
    second.name = "J2".into();
    let SecondaryMemberEnds::Supported(ref mut ends) = second.ends else {
        panic!()
    };
    ends[0].position = 0.25;
    ends[1].position = 0.75;
    model.floor_regions[0].secondary_beams.push(second);
    let mut third = model.floor_regions[0].secondary_beams[0].clone();
    third.id = SecondaryMemberId(2);
    third.name = "J3".into();
    third.ends = SecondaryMemberEnds::Supported([
        SecondaryMemberAnchor {
            support: SupportMemberId::Primary(ElemId(1)),
            position: 0.25,
        },
        SecondaryMemberAnchor {
            support: SupportMemberId::Secondary(SecondaryMemberId(0)),
            position: 0.25,
        },
    ]);
    model.floor_regions[0].secondary_beams.push(third);
    model.next_secondary_member_id = 3;
    let slab = model.slabs[0].clone();
    model.slabs.clear();
    model.floor_assignment_regions = Default::default();
    model.rebuild_floor_assignment_regions();
    model.floor_regions[0].slab_ids.clear();
    for (index, region) in model
        .floor_assignment_regions
        .regions
        .iter_mut()
        .enumerate()
    {
        let mut s = slab.clone();
        s.id = SlabId(index as u32);
        for load in &mut s.plate.loads {
            load.value *= (index + 1) as f64;
        }
        region.assignment = PlateAssignment::Plate(s.id);
        model.floor_regions[0].slab_ids.push(s.id);
        model.slabs.push(s);
    }
    model.validate().unwrap();
    app
}

#[test]
fn symbol_counts_apply_to_all_beams_and_follow_assignment_changes() {
    let mut app = multiple_beams();
    let symbol = app.core.model.sections[0].name.clone();
    app.core
        .model
        .secondary_beam_bolts
        .insert(symbol.clone(), connection(2));
    let checks = sepika_design_jp::floor::floor_design_checks(&app.core.model)
        .unwrap()
        .0;
    assert_eq!(checks.len(), 3);
    let first = checks[0].2.bolts.as_ref().unwrap();
    let second = checks[1].2.bolts.as_ref().unwrap();
    assert_ne!(first.q_n, second.q_n);
    assert_ne!(first.q_n[0], first.q_n[1]);
    for end in 0..2 {
        assert_eq!(first.ratios[end], Some(first.q_n[end].abs() / 141_600.0));
    }
    for (_, _, r) in &checks {
        let b = r.bolts.as_ref().unwrap();
        assert!(b.complete());
        assert_eq!(b.qa_n, Some(141_600.0));
    }
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetSecondaryBeamBolts {
            symbol: symbol.clone(),
            input: Some(connection(4)),
        }),
    );
    let changed = sepika_design_jp::floor::floor_design_checks(&app.core.model)
        .unwrap()
        .0;
    for ((_, _, before), (_, _, after)) in checks.iter().zip(&changed) {
        let before = before.bolts.as_ref().unwrap();
        let after = after.bolts.as_ref().unwrap();
        assert_eq!(after.qa_n, Some(283_200.0));
        assert_eq!(after.max_ratio(), before.max_ratio().map(|r| r / 2.0));
    }
    let mut other = app.core.model.sections[0].clone();
    other.id = SectionId(app.core.model.sections.len() as u32);
    other.name = "b2".into();
    let id = other.id;
    app.core.model.sections.push(other);
    app.core
        .model
        .secondary_beam_bolts
        .insert("b2".into(), connection(1));
    app.core.model.floor_regions[0].secondary_beams[1].section = Some(id);
    let checks = sepika_design_jp::floor::floor_design_checks(&app.core.model)
        .unwrap()
        .0;
    assert_eq!(checks[0].2.bolts.as_ref().unwrap().qa_n, Some(283_200.0));
    assert_eq!(checks[1].2.bolts.as_ref().unwrap().qa_n, Some(70_800.0));
    app.core.model.sections[id.index()].name = symbol;
    app.core.model.sections[id.index()].floor = Some("2F".into());
    assert_eq!(
        sepika_design_jp::floor::floor_design_checks(&app.core.model)
            .unwrap()
            .0[1]
            .2
            .bolts
            .as_ref()
            .unwrap()
            .qa_n,
        Some(283_200.0)
    );
}

#[test]
fn unset_connection_stops_preparation_and_direct_design_until_corrected() {
    let mut app = super::result_contract_tests::direct_secondary_beam_app();
    let symbol = app.core.model.sections[0].name.clone();
    app.run_design_check();
    assert!(app.current_design_results().is_some());
    for invalid in [None, Some(connection(0))] {
        app.core.model.secondary_beam_bolts.clear();
        if let Some(input) = invalid {
            app.core
                .model
                .secondary_beam_bolts
                .insert(symbol.clone(), input);
        }
        app.run_preparation();
        let error = app.core.scoped.last_error.as_deref().unwrap();
        assert!(
            error.contains(&symbol) && error.contains("高力ボルト"),
            "{error}"
        );
        app.core.scoped.last_error = None;
        app.ensure_preparation();
        assert!(app
            .core
            .scoped
            .last_error
            .as_deref()
            .unwrap()
            .contains("高力ボルト"));
        app.core.scoped.last_error = None;
        app.run_design_check();
        let error = app.core.scoped.last_error.as_deref().unwrap();
        assert!(
            error.contains(&symbol) && error.contains("高力ボルト"),
            "{error}"
        );
        assert!(app.current_design_results().is_none());
    }
    app.core
        .model
        .secondary_beam_bolts
        .insert(symbol, connection(2));
    app.run_design_check();
    assert!(app.current_design_results().is_some());
}

#[test]
fn saved_bolt_without_surface_override_uses_grade_and_keeps_eccentricity_check() {
    for old_confirmation in [false, true] {
        let bytes = rmp_serde::to_vec_named(&serde_json::json!({
            "bolt": "F8TGalvanized",
            "diameter_mm": 20,
            "friction_surfaces": 2,
            "count": 3,
            "surface_treatment_confirmed": old_confirmation,
            "concentric_shear_only_confirmed": false,
        }))
        .unwrap();
        let restored: SecondaryBeamBoltConnection = rmp_serde::from_slice(&bytes).unwrap();
        assert_eq!(
            restored,
            SecondaryBeamBoltConnection {
                concentric_shear_only_confirmed: false,
                ..connection(3)
            }
        );
    }
}

#[test]
fn bolt_conditions_and_results_roundtrip_and_edit_invalidates() {
    let mut app = super::result_contract_tests::direct_secondary_beam_app();
    let symbol = app.core.model.sections[0].name.clone();
    app.core.model.secondary_beam_bolts.insert(
        symbol.clone(),
        SecondaryBeamBoltConnection {
            nonstandard_friction_surface: true,
            ..connection(3)
        },
    );
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let (mut loaded, path) = super::result_contract_tests::restore(
        &app,
        None,
        Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION),
        "1048-bolts",
    );
    assert_eq!(
        loaded.core.model.secondary_beam_bolts,
        app.core.model.secondary_beam_bolts
    );
    assert_eq!(
        loaded.current_design_results().unwrap().beam_checks,
        app.current_design_results().unwrap().beam_checks
    );
    loaded.core.scoped.undo.run(
        &mut loaded.core.model,
        Box::new(sepika_edit::SetSecondaryBeamBolts {
            symbol,
            input: Some(connection(4)),
        }),
    );
    loaded.core.scoped.staleness.mark_edited();
    assert!(loaded.current_design_results().is_none());
    loaded.run_design_check();
    assert_eq!(
        loaded.current_design_results().unwrap().beam_checks[0]
            .2
            .bolts
            .as_ref()
            .unwrap()
            .qa_n,
        Some(283_200.0)
    );
    std::fs::remove_file(path).unwrap();
}
