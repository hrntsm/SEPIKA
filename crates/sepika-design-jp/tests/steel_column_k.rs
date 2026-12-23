use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::{
    run_member_design_checks, CheckKind, CheckOutcome, LoadTerm, MemberDesignCheckOptions,
};
#[path = "fixtures/steel_column_k_model.rs"]
mod input;

#[test]
fn column_default_length_comes_from_the_nodes_even_with_material_end_offsets() {
    let mut model = input::portal(1.0);
    model.elements[0].end_offsets_mm[1][2] = 500.0;
    let element = &model.elements[0];
    let default = sepika_design_jp::steel::frame_buckling_lengths(
        &model,
        element,
        sepika_design_jp::MemberKind::Column,
        None,
    );
    assert!((default.0 - 6983.63027748).abs() < 1e-7);
    assert!((default.1 - 3000.).abs() < 1e-7);
    let direct = sepika_design_jp::steel::frame_buckling_lengths(
        &model,
        element,
        sepika_design_jp::MemberKind::Column,
        Some(&model.steel_design_attrs[0]),
    );
    assert_eq!(direct, (default.0, 3000.0));
}

#[test]
fn ideal_pin_portal_matches_the_independent_buckling_load() {
    for (direct, adopted_mm, load_scale, ratio, ok) in [
        (None, "6983.63", 1.0, 1.023_873_587_030_618_8, false),
        (Some(3600.), "3600", 1.0, 0.960_338_835_804_418_9, true),
        (
            Some(6983.630277482522),
            "6983.630277482522",
            1.0,
            1.023_873_587_030_618_8,
            false,
        ),
        (
            Some(6983.630277482522),
            "6983.630277482522",
            0.5,
            0.511_936_793_515_309_4,
            true,
        ),
    ] {
        let mut model = input::portal(1.0);
        for attr in &mut model.steel_design_attrs {
            attr.lk_y_direct = direct;
        }
        for load in &mut model.load_cases[0].nodal {
            load.values[2] *= load_scale;
        }
        let solved = sepika_solver::statics::linear::linear_static_once(
            &model,
            sepika_core::ids::LoadCaseId(0),
        )
        .unwrap();
        for (id, forces) in &solved.member_forces {
            if id.0 < 2 {
                for (_, force) in &forces.at {
                    assert!((force[0] + 4_057_200.0 * load_scale).abs() < 1e-7);
                    assert!(force[1..].iter().all(|v| v.abs() < 1e-7));
                }
            }
        }
        let report = run_member_design_checks(
            &model,
            &solved.member_forces,
            &solved.panel_moments,
            &MemberDesignCheckOptions {
                term: LoadTerm::Long,
                load: MemberLoadSource::Response(&[(model.load_cases[0].id, 1.0)]),
                ..Default::default()
            },
        )
        .unwrap();
        let columns: Vec<_> = report
            .member_checks
            .iter()
            .filter(|(id, _, _)| id.0 < 2)
            .collect();
        assert_eq!(columns.len(), 6);
        for (_, _, outcome) in columns {
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{outcome:?}")
            };
            let axial = result
                .components
                .iter()
                .find(|c| c.kind == CheckKind::AxialBending)
                .unwrap();
            assert!((axial.ratio - ratio).abs() < 1e-12, "{axial:?}");
            assert!(result.detail.contains(&format!("強軸 {adopted_mm}")));
            assert_eq!(result.ok(), ok, "{result:?}");
        }
    }
}

#[test]
fn 半剛柱脚は理想ピンと固定の間で張出し自由端を拘束に含めない() {
    use sepika_core::{
        dof::Dof6Mask,
        ids::{ElemId, NodeId},
        model::{EndCondition, Model},
    };
    use sepika_design_jp::steel::buckling_length::column_buckling_lengths_mm;
    let mut m = input::portal(1.);
    let lengths = |m: &Model| column_buckling_lengths_mm(m, &m.elements[0], [None, None]);
    let pin = lengths(&m)[0].unwrap();
    m.nodes[0].restraint = Dof6Mask::FIXED;
    let fixed = lengths(&m)[0].unwrap();
    m.elements[0].end_cond[0] = EndCondition::SemiRigid { k_theta: 40e9 };
    let semi = lengths(&m);
    assert!(fixed < semi[0].unwrap() && semi[0].unwrap() < pin);
    let mut tip = m.nodes[2].clone();
    tip.coord[0] = -1500.;
    tip.id = NodeId(4);
    tip.restraint = Dof6Mask::FREE;
    m.nodes.push(tip);
    let mut beam = m.elements[2].clone();
    beam.nodes[1] = NodeId(4);
    beam.id = ElemId(3);
    m.elements.push(beam);
    assert_eq!(lengths(&m), semi);
    m.nodes[4].coord[1] = 500.;
    m.nodes[2].restraint = Dof6Mask::FREE;
    assert_eq!(lengths(&m), [None, None]);
    assert_eq!(
        column_buckling_lengths_mm(&m, &m.elements[0], [Some(5800.), None]),
        [Some(5800.), None]
    );
}
