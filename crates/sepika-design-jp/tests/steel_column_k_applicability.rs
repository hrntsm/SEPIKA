use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::{run_member_design_checks, CheckOutcome, MemberDesignCheckOptions};
#[path = "fixtures/steel_column_k_model.rs"]
mod input;

#[test]
fn column_fills_each_missing_buckling_length_for_compression() {
    for (ly, lz, expected) in [
        (None, None, Some("強軸 6983.63")),
        (Some(3000.0), None, Some("強軸 3000 ／ 弱軸 3000")),
        (None, Some(3000.0), Some("強軸 6983.63")),
        (Some(4700.0), Some(6200.0), Some("強軸 4700 ／ 弱軸 6200")),
        (
            Some(1e-10),
            Some(1e-10),
            Some("強軸 0.0000000001 ／ 弱軸 0.0000000001"),
        ),
    ] {
        let mut model = input::portal(1.0);
        for attr in &mut model.steel_design_attrs {
            attr.lk_y_direct = ly;
            attr.lk_z_direct = lz;
        }
        let solved = sepika_solver::statics::linear::linear_static_once(
            &model,
            sepika_core::ids::LoadCaseId(0),
        )
        .unwrap();
        let report = run_member_design_checks(
            &model,
            &solved.member_forces,
            &solved.panel_moments,
            &MemberDesignCheckOptions {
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
            match expected {
                Some(expected) => assert!(
                    matches!(outcome, CheckOutcome::Checked(result) if result.detail.contains(expected) && !result.basis.contains("座屈長さ0")),
                    "{outcome:?}"
                ),
                None => assert!(
                    matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("座屈長さ")),
                    "{outcome:?}"
                ),
            }
        }
    }
}

#[test]
fn column_invalid_direct_axis_never_falls_back() {
    let mut model = input::portal(1.0);
    let solved =
        sepika_solver::statics::linear::linear_static_once(&model, sepika_core::ids::LoadCaseId(0))
            .unwrap();
    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        for axis in ["強軸", "弱軸"] {
            for attr in &mut model.steel_design_attrs {
                attr.lk_y_direct = (axis == "強軸").then_some(invalid);
                attr.lk_z_direct = (axis == "弱軸").then_some(invalid);
            }
            let report = run_member_design_checks(
                &model,
                &solved.member_forces,
                &solved.panel_moments,
                &MemberDesignCheckOptions {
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
            assert_eq!(columns.iter().filter(|(_,_,o)|matches!(o,CheckOutcome::Skipped{reason} if reason.contains("座屈長さ"))).count(),6);
            // 弱軸が未確定でも強軸だけで既に過大な圧縮力は残す。
            assert_eq!(
                columns
                    .iter()
                    .filter(|(_, _, o)| matches!(o,CheckOutcome::Checked(r) if !r.ok()))
                    .count(),
                if axis == "弱軸" { 6 } else { 0 }
            );
        }
    }
}

#[test]
fn column_default_direct_and_invalid_lengths_use_identical_face_positions() {
    let mut model = input::portal(1.0);
    for column in &mut model.elements[..2] {
        column.rigid_zone.face_i = Some(150.0);
        column.rigid_zone.face_j = Some(300.0);
    }
    let solved =
        sepika_solver::statics::linear::linear_static_once(&model, sepika_core::ids::LoadCaseId(0))
            .unwrap();
    for (id, forces) in &solved.member_forces {
        if id.0 < 2 {
            assert!(forces.at.iter().any(|(pos, _)| *pos == 0.0));
            assert!(forces.at.iter().any(|(pos, _)| *pos == 1.0));
        }
    }
    for (direct, checked) in [
        (None, true),
        (Some(6983.630277482522), true),
        (Some(0.0), false),
    ] {
        for attr in &mut model.steel_design_attrs {
            attr.lk_y_direct = direct;
        }
        let report = run_member_design_checks(
            &model,
            &solved.member_forces,
            &solved.panel_moments,
            &MemberDesignCheckOptions {
                load: MemberLoadSource::Response(&[(model.load_cases[0].id, 1.0)]),
                ..Default::default()
            },
        )
        .unwrap();
        for id in [0, 1] {
            let positions: Vec<_> = report
                .member_checks
                .iter()
                .filter(|(elem, _, _)| elem.0 == id)
                .map(|(_, pos, outcome)| {
                    assert_eq!(matches!(outcome, CheckOutcome::Checked(_)), checked);
                    *pos
                })
                .collect();
            assert_eq!(positions, vec![0.05, 0.5, 0.9]);
        }
    }
}
