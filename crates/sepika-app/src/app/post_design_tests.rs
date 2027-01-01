use super::*;
use sepika_core::model::BeamSupport;
mod fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-core/tests/support/steel_secondary_post_model.rs"
    ));
}

include!("../../tests/support/post_design_fixtures.rs");

#[test]
fn floor_load_checks_the_selected_small_beam_before_the_nominal_boundary() {
    use sepika_core::{ids::*, model::*};
    let mut model = fixture::steel_post_model();
    model.panel_zone = PanelZoneMode::None;
    model.load_cases[0].kind = LoadCaseKind::Other;
    let mut beam = model.sections[1].clone();
    beam.id = SectionId(3);
    beam.name = "J".into();
    beam.frame_use = Some(FrameSectionUse::Beam);
    model.sections.push(beam);
    let mut slab = sepika_core::section_shape::SectionShape::RcSlab { thickness: 150. }
        .to_section(SectionId(4), "S150".into());
    slab.frame_use = Some(FrameSectionUse::Slab);
    slab.material = Some(MaterialId(0));
    model.sections.push(slab);
    for (i, [x, y]) in [
        [0., 5000.],
        [4000., 5000.],
        [4000., 8000.],
        [0., 8000.],
        [-500., 4000.],
        [-500., 6000.],
        [4500., 4000.],
        [4500., 6000.],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(4 + i as u32),
            coord: [x, y, 0.],
            ..model.nodes[0].clone()
        });
    }
    for (i, [a, b]) in [[4, 5], [5, 6], [6, 7], [7, 4], [8, 9], [10, 11]]
        .into_iter()
        .enumerate()
    {
        model.elements.push(ElementData {
            id: ElemId(4 + i as u32),
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            ..model.elements[0].clone()
        });
    }
    let slab_id = model.add_enclosed_slab_from_nodes(
        &[NodeId(4), NodeId(5), NodeId(6), NodeId(7)],
        SlabPlate {
            section: Some(SectionId(4)),
            method: DistributionMethod::OneWay,
            one_way: Some(OneWayDir::Y),
            loads: vec![AreaLoad {
                kind: "DL".into(),
                value: 0.005,
            }],
            ..Default::default()
        },
    );
    model
        .secondary_beam_bolts
        .insert("J".into(), super::beam_bolt_tests::connection(2));
    let key = SecondaryMemberId(1);
    model.unassigned_beams.push(SecondaryMember {
        id: key,
        section: Some(SectionId(3)),
        ends: SecondaryMemberEnds::Supported([ElemId(8), ElemId(9)].map(|elem| {
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(elem),
                position: 0.5,
            }
        })),
        ..Default::default()
    });
    model.next_secondary_member_id = 2;
    model.elements[4].section = None;
    let mut app = App::default();
    assert!(app.load_model(model));
    for section in [None, Some(SectionId(2))] {
        let model = &mut app.core.model;
        model.elements[4].section = section;
        let slab = model.slab(slab_id).unwrap();
        assert!(sepika_load::floor::distribute_slab_w(model, slab, 0.005).is_ok());
        assert!(sepika_load::floor::distribute_slab_resolved(model, slab, 0.005).is_ok());
        let transfer = sepika_load::cascade::solve(model, |_| 0.005, false).unwrap();
        assert!(transfer.members[&key].distribution_ready);
        assert_eq!(transfer.members[&key].reactions, [15000.; 2]);
        let (nodal, primary) = transfer.primary_loads(model);
        assert!(nodal.is_empty());
        assert_eq!(
            primary.iter().map(|load| load.elem).collect::<Vec<_>>(),
            [ElemId(8), ElemId(9)]
        );
        assert_eq!(transfer.leftover_region_loads.len(), 1);
        assert_eq!(transfer.leftover_region_loads[0].elem, ElemId(6));

        let before = model.clone();
        app.core.scoped.staleness.mark_edited();
        app.run_design_check();
        let results = app
            .current_design_results()
            .unwrap_or_else(|| panic!("{:?}", app.core.scoped.last_error));
        assert_eq!(
            results.slab_checks.len(),
            1,
            "{:?}",
            app.core.scoped.last_error
        );
        assert_eq!(app.core.model.slabs, before.slabs);
        assert_eq!(
            app.core.model.floor_assignment_regions,
            before.floor_assignment_regions
        );
        assert_eq!(app.core.model.unassigned_beams, before.unassigned_beams);
        assert_eq!(app.core.model.elements[4].section, section);
    }
    app.core.model.elements[6].section = None;
    let local = sepika_load::cascade::solve_for_design(&app.core.model, |_| 0.005, false).unwrap();
    assert!(local
        .member_support_error(key)
        .unwrap()
        .contains("支持部材 6"));
    assert!(local.leftover_region_loads.is_empty());
    app.core.model.elements[6].section = Some(SectionId(1));
    app.core.model.unassigned_beams.clear();
    let model = &app.core.model;
    let slab = model.slab(slab_id).unwrap();
    for error in [
        sepika_load::floor::distribute_slab_w(model, slab, 0.005).unwrap_err(),
        sepika_load::floor::distribute_slab_resolved(model, slab, 0.005).unwrap_err(),
        sepika_load::cascade::solve(model, |_| 0.005, false).unwrap_err(),
    ] {
        assert!(matches!(
            error,
            sepika_load::floor::FloorDistributionError::Support(reason)
                if reason.contains("支持部材 4") && reason.contains("大梁用途")
        ));
    }
}

#[test]
fn post_lateral_sections_roundtrip_without_axial_force_or_section_check() {
    let mut app = calculated();
    calculate_post_with_gravity_overflow(&mut app);
    let path = std::env::temp_dir().join(format!("sepika-1628-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert_eq!(app.core.scoped.last_error, None);
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert_eq!(
        loaded.current_design_results().unwrap().beam_checks,
        app.current_design_results().unwrap().beam_checks
    );
    loaded.save_project_to(path.clone());
    assert_eq!(loaded.core.scoped.last_error, None);
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let checks = &reopened.current_design_results().unwrap().beam_checks;
    assert_eq!(*checks, app.current_design_results().unwrap().beam_checks);
    let row = &checks[0].2;
    assert!(row.unchecked && !row.forces_available());
    let post = row.post.as_ref().unwrap();
    assert_eq!(post.verdict(), None);
    let c = &post.combinations[0];
    assert!(c.gravity_reactions.is_none() && c.positions.is_empty());
    assert!(c
        .reasons
        .iter()
        .any(|r| r.contains("鉛直端部反力を有限値で算定できません")));
    let [start, center, end] = c.lateral_sections.as_slice() else {
        panic!("{c:?}");
    };
    assert_eq!(start.qy_n, Some(3000.));
    assert_eq!(center.mz_n_mm, Some(2_250_000.));
    assert_eq!(end.qy_n, Some(-3000.));

    let mut old = c.clone();
    old.lateral_sections.clear();
    let saved = rmp_serde::to_vec_named(&old).unwrap();
    let restored: sepika_design_jp::post::PostCombinationResult =
        rmp_serde::from_slice(&saved).unwrap();
    assert_eq!(restored, old);
}

#[test]
fn post_deflection_overflow_failure_roundtrips_without_a_numeric_ratio() {
    let mut app = calculated();
    calculate_post_with_deflection_ratio_overflow(&mut app);
    let version = sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
    let (loaded, path) = super::result_contract_tests::restore(
        &app,
        None,
        Some(version),
        "1577-deflection-overflow",
    );
    let checks = &loaded.current_design_results().unwrap().beam_checks;
    assert_eq!(*checks, app.current_design_results().unwrap().beam_checks);
    let c = &checks[0].2.post.as_ref().unwrap().combinations[0];
    assert!(c.deflection_limit_exceeded_without_ratio);
    assert!(c.deflection_ratio.is_none());
    assert!(checks[0].2.deflection_span_ratio.is_finite());
    std::fs::remove_file(path).unwrap();
}

#[test]
fn post_inputs_results_roundtrip_and_design_edit_invalidates() {
    let mut app = calculated();
    app.core.model.post_design_inputs[0].web_bolts =
        Some(sepika_core::model::SecondaryBoltConnection {
            count: 2,
            ..Default::default()
        });
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    assert!(app.current_design_results().unwrap().beam_checks[0]
        .2
        .post
        .as_ref()
        .unwrap()
        .combinations[0]
        .bolts
        .as_ref()
        .unwrap()
        .complete());
    let version = sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
    let (mut loaded, path) =
        super::result_contract_tests::restore(&app, None, Some(version), "1097-post");
    assert_eq!(
        loaded.core.model.post_design_inputs,
        app.core.model.post_design_inputs
    );
    assert_eq!(
        loaded.current_design_results().unwrap().beam_checks,
        app.current_design_results().unwrap().beam_checks
    );
    let mut changed = loaded.core.model.post_design_inputs[0].clone();
    changed.web_bolts = None;
    changed.lateral_support = BeamSupport::FixedStart;
    assert!(loaded.core.scoped.undo.run(
        &mut loaded.core.model,
        Box::new(sepika_edit::SetPostDesignInput {
            member: changed.member,
            input: Some(changed)
        })
    ));
    loaded.core.scoped.staleness.mark_edited();
    assert!(loaded.current_design_results().is_none());
    loaded.run_design_check();
    assert!(loaded.current_design_results().unwrap().beam_checks[0]
        .2
        .post
        .as_ref()
        .unwrap()
        .complete());
    let (old, old_path) =
        super::result_contract_tests::restore(&app, None, Some(version - 1), "1097-old");
    assert!(old.current_design_results().is_none());

    let normal_load = loaded.core.model.post_design_inputs[0].lateral_loads[0]
        .load
        .clone();
    loaded.core.model.post_design_inputs[0].lateral_loads[0].load =
        sepika_core::model::MemberLoadKind::Point {
            a: 3000.0,
            p: 1e306,
        };
    loaded.core.scoped.staleness.mark_edited();
    loaded.run_design_check();
    let (partial, partial_path) =
        super::result_contract_tests::restore(&loaded, None, Some(version), "1577-partial-post");
    let saved_checks = &partial.current_design_results().unwrap().beam_checks;
    assert_eq!(
        *saved_checks,
        loaded.current_design_results().unwrap().beam_checks
    );
    let combination = &saved_checks[0].2.post.as_ref().unwrap().combinations[0];
    assert!(combination.gravity_reactions.is_some());
    assert_eq!(
        combination.lateral_reactions,
        Some([[1e306, 0.0], [0.0, 0.0]])
    );
    assert!(combination.support_moments.is_none());
    let displacement = combination.displacement.as_ref().unwrap();
    let ei = loaded.core.model.materials[0].young * loaded.core.model.sections[0].iy;
    let expected_mm = 1e306 * (3000.0_f64.powi(3) / (3.0 * ei));
    assert!((displacement.axes_mm[0].unwrap() / expected_mm - 1.0).abs() < 1e-12);
    assert_eq!(displacement.axes_mm[1], Some(0.0));
    assert!((displacement.resultant_mm.unwrap() / expected_mm - 1.0).abs() < 1e-12);

    loaded.core.model.materials[0].young = 1.025e-303;
    let input = &mut loaded.core.model.post_design_inputs[0];
    input.lateral_support = BeamSupport::Pinned;
    input.lateral_loads[0].load = normal_load;
    input.lateral_loads[0].direction = [0.01, 0.9999_f64.sqrt()];
    loaded.core.scoped.staleness.mark_edited();
    loaded.run_design_check();
    let (partial_displacement, displacement_path) = super::result_contract_tests::restore(
        &loaded,
        None,
        Some(version),
        "1577-partial-displacement",
    );
    let saved_checks = &partial_displacement
        .current_design_results()
        .unwrap()
        .beam_checks;
    assert_eq!(
        *saved_checks,
        loaded.current_design_results().unwrap().beam_checks
    );
    let combination = &saved_checks[0].2.post.as_ref().unwrap().combinations[0];
    let displacement = combination.displacement.as_ref().unwrap();
    assert!((displacement.axes_mm[0].unwrap() / 8.924_173_696_505_203e305 - 1.0).abs() < 1e-12);
    assert!(displacement.axes_mm[1].is_none());
    assert!(displacement.resultant_mm.is_none());
    assert!(saved_checks[0].2.deflection_span_ratio.is_finite());
    std::fs::remove_file(path).unwrap();
    std::fs::remove_file(old_path).unwrap();
    std::fs::remove_file(partial_path).unwrap();
    std::fs::remove_file(displacement_path).unwrap();
}

#[test]
fn post_large_finite_displacement_roundtrips() {
    let mut app = calculated();
    app.core.model.materials[0].young = 2.05e-303;
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    let version = sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
    let (loaded, path) =
        super::result_contract_tests::restore(&app, None, Some(version), "1620-displacement");
    let checks = &loaded.current_design_results().unwrap().beam_checks;
    assert_eq!(*checks, app.current_design_results().unwrap().beam_checks);
    let c = &checks[0].2.post.as_ref().unwrap().combinations[0];
    let d = c.displacement.as_ref().unwrap();
    assert!((d.axes_mm[0].unwrap() / 4.462_086_848_252_602e307 - 1.0).abs() < 1e-12);
    assert_eq!(d.axes_mm[1], Some(0.0));
    assert_eq!(d.resultant_mm, d.axes_mm[0]);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn 検定記録は小梁と間柱の同番号を区別し入力変更後は開かない() {
    use sepika_design_jp::floor::BeamCheckTarget::{SecondaryBeam, SecondaryPost};
    let mut app = calculated();
    let member = app.core.model.posts().next().unwrap().id;
    let checks = app.recorded_floor_checks().unwrap();
    assert!(checks.member(SecondaryBeam { member }).is_none());
    assert!(checks
        .member(SecondaryPost { member })
        .unwrap()
        .post
        .as_ref()
        .unwrap()
        .complete());
    calculate_post_with_gravity_overflow(&mut app);
    let partial = app.recorded_floor_checks().unwrap();
    let r = partial.member(SecondaryPost { member }).unwrap();
    assert!(!r.forces_available());
    assert_eq!(r.post.as_ref().unwrap().verdict(), None);
    app.core.model.post_design_inputs[0].lateral_loads.clear();
    assert!(app.recorded_floor_checks().is_err());
}

#[test]
fn 検定記録は選択した小梁と床板の算定値だけを返す() {
    use sepika_design_jp::floor::BeamCheckTarget::SecondaryBeam;
    let mut app = super::result_contract_tests::direct_secondary_beam_app();
    assert!(app.recorded_floor_checks().is_err());
    app.run_design_check();
    let r = app.recorded_floor_checks().unwrap();
    let member = app.core.model.beams().next().unwrap().id;
    let beam = r.member(SecondaryBeam { member }).unwrap();
    assert_eq!(beam.deflection_limit_denom, Some(300.));
    assert!(beam.post.is_none());
    let slab = r.slab(app.core.model.slabs[0].id).unwrap();
    assert!(slab.basis.as_ref().unwrap().reinforcement_available);
    assert!(r.slab(sepika_core::ids::SlabId(999)).is_none());
}
