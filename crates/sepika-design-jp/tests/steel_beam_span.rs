use sepika_design_jp::design_load::MemberLoadSource;
#[path = "fixtures/steel_h_column_combined_model.rs"]
mod combined_column;

#[path = "fixtures/steel_beam_span_model.rs"]
mod input;

use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::model::{MemberLoad, MemberLoadKind, Model};
use sepika_design_jp::{
    run_member_design_checks, CheckKind, CheckOutcome, CheckResult, LoadTerm,
    MemberDesignCheckOptions,
};
use sepika_solver::common::member_response::ConfirmedLoadState;
use sepika_solver::statics::{
    analysis::{Analysis, ConfirmedStaticSource},
    linear::StaticOnce,
};

fn check(
    model: &Model,
    solved: &StaticOnce,
    term: LoadTerm,
    terms: Option<&[(LoadCaseId, f64)]>,
) -> Vec<(f64, CheckOutcome)> {
    check_member(model, solved, term, terms, input::BEAM)
}

fn check_member(
    model: &Model,
    solved: &StaticOnce,
    term: LoadTerm,
    terms: Option<&[(LoadCaseId, f64)]>,
    member: ElemId,
) -> Vec<(f64, CheckOutcome)> {
    checked_member(
        model,
        solved,
        &MemberDesignCheckOptions {
            term,
            load: terms.map_or(MemberLoadSource::Unknown, MemberLoadSource::Response),
            ..Default::default()
        },
        member,
    )
}

fn checked_member(
    model: &Model,
    solved: &StaticOnce,
    options: &MemberDesignCheckOptions<'_>,
    member: ElemId,
) -> Vec<(f64, CheckOutcome)> {
    run_member_design_checks(model, &solved.member_forces, &solved.panel_moments, options)
        .unwrap()
        .member_checks
        .into_iter()
        .filter(|(id, _, _)| *id == member)
        .map(|(_, pos, result)| (pos, result))
        .collect()
}

fn at(outcomes: &[(f64, CheckOutcome)], xi: f64) -> &CheckResult {
    outcomes
        .iter()
        .find_map(|(pos, outcome)| match outcome {
            CheckOutcome::Checked(result) if (pos - xi).abs() < 1e-12 => Some(result),
            _ => None,
        })
        .unwrap_or_else(|| panic!("ξ={xi}: {outcomes:?}"))
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} != {expected}");
}

#[test]
fn connected_beams_use_their_own_section_for_bending() {
    use sepika_core::ids::SectionId;
    use sepika_core::section_shape::SectionShape;

    let mut model = input::split_cantilever(input::cantilever(0.0, 25e6, None), input::SPLIT_MM);
    let mut second = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 10.0,
        flange_thick: 15.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(1), "別の大梁断面".into());
    second.frame_use = model.sections[0].frame_use;
    second.material = model.sections[0].material;
    model.sections.push(second);
    model.elements[1].section = Some(SectionId(1));
    let solved = sepika_solver::statics::linear::linear_static_once(&model, input::DEAD).unwrap();
    let rows = |id| {
        check_member(
            &model,
            &solved,
            LoadTerm::Short,
            Some(&[(input::DEAD, 1.0)]),
            id,
        )
    };
    let a = rows(input::BEAM);
    let b = rows(input::SECOND_BEAM);
    assert_design_positions(&a, &[0.0, 0.5, 1.0]);
    assert_design_positions(&b, &[0.0, 0.5, 1.0]);
    let bending = |r: &[(f64, CheckOutcome)]| {
        at(r, 0.5)
            .components
            .iter()
            .find(|part| part.kind == CheckKind::Bending)
            .unwrap()
            .ratio
    };
    assert!((bending(&a) - bending(&b)).abs() > 0.01);
}

fn check_bending(result: &CheckResult, ratio: f64, detail: &str) {
    let bend = result
        .components
        .iter()
        .find(|c| c.kind == CheckKind::Bending)
        .unwrap();
    near(bend.ratio, ratio);
    assert!(bend.detail.contains(detail), "{}", bend.detail);
}

fn assert_design_positions(rows: &[(f64, CheckOutcome)], xs: &[f64]) {
    let mut positions: Vec<_> = rows.iter().map(|(pos, _)| *pos).collect();
    positions.sort_by(f64::total_cmp);
    positions.dedup();
    assert_eq!(positions, xs);
}

#[test]
fn confirmed_static_check_keeps_its_own_nodal_case_and_effective_combination() {
    let model = input::nodal_only_cases();
    let analysis = Analysis::prepare(&model).unwrap();
    let a = analysis.confirmed_linear_static(input::DEAD).unwrap();
    let b = analysis.confirmed_linear_static(input::UNLOADED).unwrap();
    let combo = sepika_core::model::LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "節点荷重の線形和".into(),
        terms: vec![
            (input::DEAD, 1e16),
            (input::DEAD, 1.5),
            (input::DEAD, -1e16),
            (input::UNLOADED, 1.0),
        ],
    };
    let combined = analysis.confirmed_linear_combination(&combo).unwrap();
    assert_eq!(a.source(), &ConfirmedStaticSource::Case(input::DEAD));
    assert_eq!(b.source(), &ConfirmedStaticSource::Case(input::UNLOADED));
    assert_eq!(
        combined.source(),
        &ConfirmedStaticSource::Combination(combo.id)
    );
    assert_eq!(
        combined.effective_terms(),
        [(input::DEAD, 1.5), (input::UNLOADED, 1.0)]
    );

    for (solved, mz_knm) in [(&a, 100.0), (&b, 0.0), (&combined, 150.0)] {
        let bound = solved.member_responses().unwrap();
        let beam = bound.member(input::BEAM).unwrap();
        let extent = [0.0, input::LENGTH_MM];
        let section = beam.recorded_section_forces(0.0).unwrap();
        near(section[5].abs() / 1e6, mz_knm);
        let span = beam.strong_bending_span(extent, extent).unwrap();
        near(span.end_moments_nmm[0].abs() / 1e6, mz_knm);
        if mz_knm == 0.0 {
            assert_eq!(section, [0.0; 6]);
            assert_eq!(span.end_moments_nmm, [0.0; 2]);
        }

        let rows = sepika_design_jp::run_confirmed_static_member_design_checks(
            solved,
            &MemberDesignCheckOptions {
                term: LoadTerm::Long,
                load: MemberLoadSource::Response(&[(input::UNLOADED, 1.0)]),
                ..Default::default()
            },
        )
        .unwrap()
        .member_checks
        .into_iter()
        .filter_map(|(id, xi, row)| (id == input::BEAM).then_some((xi, row)))
        .collect::<Vec<_>>();
        let reference = check(
            &model,
            solved.result(),
            LoadTerm::Long,
            Some(solved.effective_terms()),
        );
        let bending = |rows: &[(f64, CheckOutcome)]| {
            at(rows, 0.0)
                .components
                .iter()
                .find(|row| row.kind == CheckKind::Bending)
                .map(|row| (row.ratio, row.detail.clone()))
        };
        let actual = bending(&rows);
        assert_eq!(actual, bending(&reference));
        if mz_knm != 0.0 {
            assert!(actual.unwrap().0 > 0.0);
        }
    }
}

#[test]
fn middle_brace_checks_both_intervals_against_their_own_long_and_short_allowables() {
    let model = input::simply_supported_with_middle_brace(2_000.0, 150_000.0);
    let confirmed = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(input::DEAD)
        .unwrap();
    let solved = confirmed.result();
    let terms = [(input::DEAD, 1.0)];
    let raw = &solved.member_forces[0].1.at;
    assert_eq!(raw.len(), 3);
    assert!(raw.iter().all(|(xi, _)| *xi != 0.25));
    near(raw[1].1[5].abs() / 1e6, 150.0);

    let responses = confirmed.member_responses().unwrap();
    let beam = responses.member(input::BEAM).unwrap();
    assert_eq!(beam.member_id(), input::BEAM);
    assert_eq!(beam.load_state(), ConfirmedLoadState::LinearStatic(&terms));
    assert_eq!(beam.recorded_section_forces(0.0).unwrap(), raw[0].1);
    assert_eq!(
        beam.recorded_section_forces(0.25),
        Err("指定した評価位置の解析断面力がありません")
    );
    let spans = beam
        .strong_bending_intervals(&[0.0, 4000.0, 8000.0], [0.0, 8000.0])
        .unwrap();
    let [left, right] = spans.as_slice() else {
        panic!("補剛区間は2つ");
    };
    assert!(left.interior_maximum && right.monotonic);
    near(right.end_moments_nmm[0].abs() / 1e6, 150.0);
    near(right.end_moments_nmm[1] / 1e6, 0.0);

    // M(L/4)=3PL/16=225 kN·m、M(L/2)=PL/8=150 kN·m。
    // 左は区間内最大、右は単調で端部比0。Z=1,148,243.4133 mm³。
    for (term, left_fb, right_fb, left_end, right_end) in [
        (
            LoadTerm::Long,
            "fb=112.3707",
            "fb=144.5830",
            1.162_530_486,
            0.903_524_681,
        ),
        (
            LoadTerm::Short,
            "fb=168.5560",
            "fb=216.8745",
            0.775_020_324,
            0.602_349_787,
        ),
    ] {
        let rows = sepika_design_jp::run_confirmed_static_member_design_checks(
            &confirmed,
            &MemberDesignCheckOptions {
                term,
                ..Default::default()
            },
        )
        .unwrap()
        .member_checks
        .into_iter()
        .filter_map(|(id, xi, row)| (id == input::BEAM).then_some((xi, row)))
        .collect::<Vec<_>>();
        assert!(
            rows.iter()
                .all(|(_, row)| matches!(row, CheckOutcome::Checked(_))),
            "{rows:?}"
        );
        assert_design_positions(&rows, &[0.0, 0.5, 1.0]);
        for (pos, interval, count, ratio, fb) in [
            (0.0, "[0.000, 4000.000]", 1, 0.0, left_fb),
            (0.5, "[0.000, 4000.000]", 1, left_end, left_fb),
            (0.5, "[4000.000, 8000.000]", 1, right_end, right_fb),
            (1.0, "[4000.000, 8000.000]", 1, 0.0, right_fb),
        ] {
            let matching = rows
                .iter()
                .filter_map(|(xi, row)| match row {
                    CheckOutcome::Checked(result)
                        if *xi == pos && result.detail.contains(interval) =>
                    {
                        Some(result)
                    }
                    _ => None,
                })
                .collect::<Vec<_>>();
            assert_eq!(matching.len(), count, "{rows:?}");
            for result in matching {
                check_bending(result, ratio, fb);
                check_bending(result, ratio, "lb=4000 mm");
            }
        }
    }
}

#[test]
fn unverified_middle_bracing_retains_only_independently_proven_bending_failure() {
    let terms = [(input::DEAD, 1.0)];
    for (point_load, expect_ng) in [(150_000.0, false), (320_000.0, true)] {
        let model = input::simply_supported_with_middle_brace(2_000.0, point_load);
        let solved = Analysis::prepare(&model)
            .unwrap()
            .linear_static(input::DEAD)
            .unwrap();
        let mut no_end_support = model.clone();
        no_end_support.nodes[1].restraint = sepika_core::dof::Dof6Mask::FREE;
        for (input, load_terms, reason) in [
            (&model, None, "荷重組合せの由来が未確認"),
            (
                &no_end_support,
                Some(&terms[..]),
                "j端に柱・梁との接合または横移動・ねじれの拘束を確認できません",
            ),
        ] {
            let rows = check(input, &solved, LoadTerm::Short, load_terms);
            assert!(
                rows.iter().any(|(_, row)| matches!(row,
                CheckOutcome::Skipped { reason: detail } if detail.contains(reason))),
                "{rows:?}"
            );
            assert!(!rows.iter().any(|(xi, _)| *xi == 0.25), "{rows:?}");
            let bending_ng = rows
                .iter()
                .filter_map(|(xi, row)| match row {
                    CheckOutcome::Checked(result) if *xi == 0.5 => Some(result),
                    _ => None,
                })
                .collect::<Vec<_>>();
            assert_eq!(bending_ng.len(), usize::from(expect_ng), "{rows:?}");
            if let Some(result) = bending_ng.first() {
                check_bending(result, 1.185_900_230, "fb上限=235.0000");
            }
        }
    }
}

#[test]
fn same_position_braces_and_per_end_exclusion_change_only_the_adopted_intervals() {
    let mut model = input::simply_supported_with_middle_brace(2_000.0, 80_000.0);
    input::add_brace(&mut model, 0.5);
    if let sepika_core::model::SecondaryMemberEnds::Cantilever {
        free_end_vector, ..
    } = &mut model.unassigned_beams[1].ends
    {
        *free_end_vector = [0.0, -1000.0];
    }
    for excluded in [0, 1, 2] {
        for (index, beam) in model.unassigned_beams.iter_mut().enumerate() {
            beam.lateral_bracing_exclusions = Some([index < excluded, false]);
        }
        let solved = Analysis::prepare(&model)
            .unwrap()
            .confirmed_linear_static(input::DEAD)
            .unwrap();
        let rows = sepika_design_jp::run_confirmed_static_member_design_checks(
            &solved,
            &MemberDesignCheckOptions::default(),
        )
        .unwrap()
        .member_checks;
        let center = rows
            .iter()
            .filter_map(|(_, xi, row)| match row {
                CheckOutcome::Checked(result) if *xi == 0.5 => Some(result),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(center.len(), if excluded == 2 { 1 } else { 2 }, "{rows:?}");
        assert!(
            center.iter().all(
                |row| row.components.iter().any(|c| c.kind == CheckKind::Bending
                    && c.detail.contains(if excluded == 2 {
                        "lb=8000 mm"
                    } else {
                        "lb=4000 mm"
                    }))
            ),
            "{rows:?}"
        );
    }
}

#[test]
fn uniform_load_checks_both_intervals_at_the_zero_shear_brace() {
    let mut model = input::simply_supported_with_middle_brace(4_000.0, 1.0);
    model.load_cases[0].member[0].kind = MemberLoadKind::Distributed {
        a: 0.0,
        b: input::LENGTH_MM,
        w1: -8.0,
        w2: -8.0,
    };
    let terms = [(input::DEAD, 1.0)];
    let report = |shear_residual_n: f64, saved_center_qy_n: Option<f64>| {
        use sepika_element::frame::beam::MemberForces;

        // R=wL/2=32 kN、Q(L/2)=0、M(L/2)=wL²/8=64 kN·m。
        let forces = [
            (0.0, 32_000.0, 0.0),
            (0.5, 0.0, 64e6),
            (1.0, -32_000.0, 0.0),
        ];
        let raw = MemberForces {
            at: forces
                .into_iter()
                .filter(|(xi, _, _)| *xi != 0.5 || saved_center_qy_n.is_some())
                .map(|(xi, q, m)| {
                    (
                        xi,
                        [
                            0.0,
                            if xi == 0.5 {
                                saved_center_qy_n.unwrap()
                            } else {
                                q + shear_residual_n
                            },
                            0.0,
                            0.0,
                            0.0,
                            m + shear_residual_n * xi * input::LENGTH_MM,
                        ],
                    )
                })
                .collect(),
        };
        run_member_design_checks(
            &model,
            &[(input::BEAM, raw)],
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Long,
                load: MemberLoadSource::Response(&terms),
                ..Default::default()
            },
        )
        .unwrap()
        .member_checks
        .into_iter()
        .map(|(_, xi, row)| (xi, row))
        .collect::<Vec<_>>()
    };
    let results = report(0.0, Some(0.0));
    assert!(
        results
            .iter()
            .all(|(_, row)| matches!(row, CheckOutcome::Checked(_))),
        "{results:?}"
    );
    let brace = results
        .iter()
        .filter_map(|(pos, row)| match row {
            CheckOutcome::Checked(result) if *pos == 0.5 => Some(result),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert_eq!(brace.len(), 2, "{results:?}");
    for (row, interval) in brace
        .iter()
        .zip(["[0.000, 4000.000]", "[4000.000, 8000.000]"])
    {
        assert!(row.detail.contains(interval));
        check_bending(row, 0.385_503_863_825, "fb=144.5830");
    }

    let ambiguous = report(-1e-11, Some(-1e-11));
    assert!(
        ambiguous
            .iter()
            .any(|(_, row)| matches!(row, CheckOutcome::Skipped { reason }
        if reason.contains("[0.000, 4000.000]") && reason.contains("強軸曲げ分布を確認できず"))),
        "{ambiguous:?}"
    );

    let exact_without_saved_center = report(0.0, None);
    assert!(exact_without_saved_center.iter().any(|(xi, row)| *xi == 0.5
        && matches!(row, CheckOutcome::Skipped { reason } if reason.contains("解析断面力がありません"))));
    assert!(!exact_without_saved_center
        .iter()
        .any(|(xi, row)| *xi == 0.5 && matches!(row, CheckOutcome::Checked(_))));

    for (recovered, saved) in [
        (0.0, -1e-11),
        (-1e-11, 0.0),
        (-1e-11, 1e-11),
        (1e-11, -1e-11),
    ] {
        let contradictory = report(recovered, Some(saved));
        for interval in ["[0.000, 4000.000]", "[4000.000, 8000.000]"] {
            assert!(
                contradictory.iter().any(|(xi, row)| *xi == 0.5
                    && matches!(row, CheckOutcome::Skipped { reason } if reason.contains(interval))),
                "{contradictory:?}"
            );
        }
        assert!(
            !contradictory.iter().any(|(xi, row)| *xi == 0.5
                && matches!(row, CheckOutcome::Checked(result) if result.ok())),
            "{contradictory:?}"
        );
    }
}

#[test]
fn point_load_at_the_brace_uses_each_intervals_inner_cut() {
    let mut model = input::simply_supported_with_middle_brace(4_000.0, 100_000.0);
    input::add_brace(&mut model, 0.25);
    model.load_cases[0]
        .member
        .push(sepika_core::model::MemberLoad::manual(
            input::BEAM,
            [0.0, 0.0, 1.0],
            MemberLoadKind::Point {
                a: 6_000.0,
                p: -20_000.0,
            },
        ));
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    let rows = check(&model, &solved, LoadTerm::Short, Some(&terms));
    let brace = rows.iter().filter(|(xi, _)| *xi == 0.5).collect::<Vec<_>>();
    let [(_, CheckOutcome::Checked(left)), (_, CheckOutcome::Checked(right))] = brace.as_slice()
    else {
        panic!("{rows:?}");
    };
    // 中央は左側Q=55 kN、右側Q=-45 kN、M=220 kN·m。長い右側の区間が曲げで支配する。
    assert!(
        right.detail.contains("[4000.000, 8000.000]") && right.detail.contains("集中荷重の右側"),
        "{right:?}"
    );
    assert!(
        left.detail.contains("[2000.000, 4000.000]") && left.detail.contains("集中荷重の左側"),
        "{left:?}"
    );
    assert!(
        matches!(right.components.as_slice(),[c] if c.kind==CheckKind::Bending && c.detail.contains("fb=216.8745")),
        "{right:?}"
    );
    assert!(
        matches!(left.components.as_slice(),[c] if c.kind==CheckKind::Shear && c.detail.contains("τ=17.1875")),
        "{left:?}"
    );
}

#[test]
fn between_sections_peak_changes_the_allowable_but_is_not_a_check() {
    let model = input::short_point_combination();
    let combo = &model.combinations[0];
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_combination(combo)
        .unwrap();
    let sampled = &solved.member_forces[0].1.at;
    for (&(pos, forces), (xi, mz_knm)) in
        sampled.iter().zip([(0.0, 100.0), (0.5, 90.0), (1.0, 0.0)])
    {
        assert_eq!(pos, xi);
        near(forces[5] / 1e6, mz_knm);
    }
    assert_eq!(sampled.len(), 3);
    for (term, ratio, fb) in [
        (LoadTerm::Long, 1.328_771_773, "fb=65.5414"),
        (LoadTerm::Short, 0.885_847_849, "fb=98.3121"),
    ] {
        let result = check(&model, &solved, term, Some(&combo.terms));
        assert_design_positions(&result, &[0.0, 0.5, 1.0]);
        let end = at(&result, 0.0);
        check_bending(end, ratio, fb);
        assert_eq!(end.ok(), term == LoadTerm::Short);
        check_bending(end, ratio, "C=1.0000");
        assert!(
            result
                .iter()
                .all(|(_, row)| matches!(row, CheckOutcome::Checked(_))),
            "{result:?}"
        );
    }
}

#[test]
fn unsampled_shear_zero_still_governs_the_bending_allowable() {
    let model = input::cantilever(
        20_000.0,
        0.0,
        Some(MemberLoadKind::Distributed {
            a: 0.0,
            b: input::LENGTH_MM,
            w1: -12.5,
            w2: 0.0,
        }),
    );
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    for (term, expected) in [
        (LoadTerm::Long, 0.841_555_456),
        (LoadTerm::Short, 0.561_036_971),
    ] {
        let results = check(&model, &solved, term, Some(&terms));
        assert_design_positions(&results, &[0.0, 0.5, 1.0]);
        let peak = at(&results, 0.5);
        check_bending(peak, expected, "C=1.0000, 塑性限界細長比=0.3000");
        assert!(peak.ok());
    }
}

#[test]
fn monotonic_reverse_curvature_uses_the_positive_end_ratio() {
    let model = input::cantilever(12_500.0, 25e6, None);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    for (term, expected, fb) in [
        (LoadTerm::Long, 0.572_558_725, "fb=114.0794"),
        (LoadTerm::Short, 0.381_705_817, "fb=171.1191"),
    ] {
        let results = check(&model, &solved, term, Some(&terms));
        let start = at(&results, 0.0);
        check_bending(start, expected, fb);
        check_bending(start, expected, "C=2.1333, 塑性限界細長比=0.7000");
        assert!(start.ok());
    }
}

#[test]
fn nonmonotonic_with_largest_absolute_moment_at_end_has_no_verified_coefficient() {
    let model = input::cantilever(
        20_000.0,
        0.0,
        Some(MemberLoadKind::Distributed {
            a: 0.0,
            b: input::LENGTH_MM,
            w1: 0.0,
            w2: -12.5,
        }),
    );
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    let results = check(&model, &solved, LoadTerm::Short, Some(&terms));
    assert!(results.iter().any(|(_, result)| matches!(result,
        CheckOutcome::Skipped { reason } if reason.contains("単調性または区間内部の絶対値最大を確認できない"))), "{results:?}");
    assert!(results.iter().all(|(_, result)| !matches!(result, CheckOutcome::Checked(row) if row.components.iter().any(|c| c.kind == CheckKind::Bending))));
}

#[test]
fn unverified_missing_and_inconsistent_responses_do_not_erase_independent_failure() {
    let model = input::cantilever(50_000.0, 0.0, None);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    let unknown = check(&model, &solved, LoadTerm::Short, None);
    let start = at(&unknown, 0.0);
    assert!(!start.ok());
    check_bending(start, 1.482_375_287, "fb上限=235.0000");
    assert!(unknown.iter().any(|(_, result)| matches!(result, CheckOutcome::Skipped { reason } if reason.contains("荷重組合せの由来が未確認"))));

    let mut missing = solved.clone();
    missing.member_forces[0].1.at.retain(|(xi, _)| *xi == 0.5);
    let results = check(&model, &missing, LoadTerm::Short, Some(&terms));
    assert!(results.iter().any(|(_, result)| matches!(result, CheckOutcome::Skipped { reason } if reason.contains("i端の解析断面力がありません"))));

    let mut mismatch = solved;
    mismatch.member_forces[0].1.at[1].1[5] += 1e6;
    let results = check(&model, &mismatch, LoadTerm::Short, Some(&terms));
    assert!(results.iter().any(|(_, result)| matches!(result, CheckOutcome::Skipped { reason } if reason.contains("釣合いを確認できません"))));
    assert!(!at(&results, 0.0).ok());
}

#[test]
fn interior_plateau_equal_to_an_endpoint_uses_the_interior_maximum_coefficients() {
    let model = input::cantilever(
        0.0,
        -75e6,
        Some(MemberLoadKind::Point {
            a: input::LENGTH_MM / 4.0,
            p: -10_000.0,
        }),
    );
    let mut solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    solved.member_forces[0].1.at = vec![
        (0.0, [0.0, 10_000.0, 0.0, 0.0, 0.0, 55e6]),
        (0.5, [0.0, 0.0, 0.0, 0.0, 0.0, 75e6]),
        (1.0, [0.0, 0.0, 0.0, 0.0, 0.0, 75e6]),
    ];
    let terms = [(input::DEAD, 1.0)];
    let results = check(&model, &solved, LoadTerm::Short, Some(&terms));
    check_bending(
        at(&results, 0.5),
        0.664_385_887,
        "C=1.0000, 塑性限界細長比=0.3000",
    );
}

#[test]
fn steel_girder_checks_actual_axis_ends_instead_of_nominal_faces() {
    let mut model = input::cantilever(
        22_500.0,
        0.0,
        Some(MemberLoadKind::Point {
            a: input::LENGTH_MM / 4.0,
            p: -40_000.0,
        }),
    );
    model.elements[0].rigid_zone.face_i = Some(3000.0);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    let results = check(&model, &solved, LoadTerm::Short, Some(&terms));
    let face = at(&results, 0.0);
    check_bending(face, 0.885_847_849, "C=1.0000, 塑性限界細長比=0.3000");
    assert!(face.ok());
    assert_design_positions(&results, &[0.0, 0.5, 1.0]);
}

#[test]
fn missing_and_duplicate_member_rows_have_distinct_unavailable_outcomes() {
    let model = input::short_point_combination();
    let combo = &model.combinations[0];
    let mut solved = Analysis::prepare(&model)
        .unwrap()
        .linear_combination(combo)
        .unwrap();
    let mut duplicate = solved.clone();
    duplicate
        .member_forces
        .push(solved.member_forces[0].clone());
    solved.member_forces.clear();
    for (response, expected) in [
        (solved.clone(), "鋼梁の解析断面力がありません"),
        (duplicate, "鋼梁の解析断面力が重複"),
    ] {
        let rows = check(&model, &response, LoadTerm::Short, Some(&combo.terms));
        assert!(
            matches!(&rows[..], [(_, CheckOutcome::Skipped { reason })]
            if reason.contains(expected)),
            "{rows:?}"
        );
    }

    let mut partial = model;
    input::add_brace(&mut partial, 0.4);
    assert!(matches!(
        &check(&partial, &solved, LoadTerm::Short, None)[..],
        [(_, CheckOutcome::Skipped { reason })] if reason.contains("鋼梁の解析断面力がありません")
    ));
}

#[test]
fn conflicting_same_position_does_not_erase_an_independent_failure_at_a_unique_section() {
    let model = input::cantilever(100_000.0, 0.0, None);
    let mut solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    solved.member_forces[0]
        .1
        .at
        .insert(1, (0.0, [0.0, 0.0, 0.0, 0.0, 0.0, -500e6]));
    let terms = [(input::DEAD, 1.0)];
    let rows = check(&model, &solved, LoadTerm::Short, Some(&terms));
    assert!(
        rows.iter().any(
            |(_, outcome)| matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("同一の評価位置で解析断面力が重複"))
        ),
        "{rows:?}"
    );
    assert!(
        rows.iter()
            .all(|(xi, outcome)| *xi != 0.0 || !matches!(outcome, CheckOutcome::Checked(_))),
        "{rows:?}"
    );
    let center = at(&rows, 0.5);
    check_bending(center, 1.482_375_287, "fb上限=235.0000");
    assert!(!center.ok());
}

#[test]
fn strong_bending_at_an_interior_point_load_reports_only_the_governing_side() {
    let mut model = input::cantilever(
        12_000.0,
        0.0,
        Some(MemberLoadKind::Point {
            a: input::LENGTH_MM / 2.0,
            p: -20_000.0,
        }),
    );
    model.load_cases[0].nodal[0].values[0] = -150_000.0;
    model.load_cases[0].member.push(MemberLoad::manual(
        input::BEAM,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: input::LENGTH_MM / 2.0,
            p: 150_000.0,
        },
    ));
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    let rows = check(&model, &solved, LoadTerm::Short, Some(&terms));
    let sides: Vec<_> = rows
        .iter()
        .filter(|(xi, _)| *xi == 0.5)
        .map(|(_, row)| row)
        .collect();
    let [CheckOutcome::Checked(right)] = sides.as_slice() else {
        panic!("{rows:?}");
    };
    assert!(right.detail.contains("集中荷重の右側"));
    fn bending(row: &CheckResult) -> &sepika_design_jp::CheckComponent {
        row.components
            .iter()
            .find(|part| part.kind == CheckKind::Bending)
            .unwrap()
    }
    assert!(bending(right).detail.contains("σax=18.3105"));
}

#[test]
fn girder_uses_the_whole_axis_regardless_of_nominal_faces() {
    let mut model = input::cantilever(
        22_500.0,
        0.0,
        Some(MemberLoadKind::Point {
            a: 4_500.0,
            p: -40_000.0,
        }),
    );
    model.elements[0].rigid_zone.face_i = Some(5_000.0);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .linear_static(input::DEAD)
        .unwrap();
    let terms = [(input::DEAD, 1.0)];
    let rows = check(&model, &solved, LoadTerm::Short, Some(&terms));
    let center = at(&rows, 0.5);
    assert!(center
        .components
        .iter()
        .any(|c| c.detail.contains("C=1.0000")));
    assert_design_positions(&rows, &[0.0, 0.5, 1.0]);

    for face in [None, Some(8_000.0)] {
        model.elements[0].rigid_zone.face_i = face;
        let rows = check(&model, &solved, LoadTerm::Short, Some(&terms));
        assert!(
            at(&rows, 0.5)
                .components
                .iter()
                .any(|c| c.detail.contains("C=1.0000")),
            "{rows:?}"
        );
    }
}

#[test]
fn confirmed_midspan_keeps_its_check_before_a_nearby_point_load() {
    let mut model = input::cantilever(20_000.0, 0.0, None);
    model.load_cases[0].member.push(MemberLoad::manual(
        input::BEAM,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: 4_000.000_000_000_01,
            p: -150e3,
        },
    ));
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(input::DEAD)
        .unwrap();
    let responses = solved.member_responses().unwrap();
    let midspan = responses
        .member(input::BEAM)
        .unwrap()
        .recorded_section_forces(0.5)
        .unwrap();
    near(midspan[0], -150e3);

    let reference = check(
        &model,
        solved.result(),
        LoadTerm::Short,
        Some(solved.effective_terms()),
    );
    let confirmed = sepika_design_jp::run_confirmed_static_member_design_checks(
        &solved,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap()
    .member_checks
    .into_iter()
    .filter_map(|(id, xi, outcome)| (id == input::BEAM).then_some((xi, outcome)))
    .collect::<Vec<_>>();
    assert_eq!(at(&confirmed, 0.5), at(&reference, 0.5));
}

#[test]
fn confirmed_beam_reports_no_result_at_an_unspecified_j_face() {
    let model = input::cantilever_with_axial_point_at_j_face();
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(input::DEAD)
        .unwrap();
    let length_mm = 8_395.6;
    let face_xi = 1.0 - 498.3 / length_mm;
    assert_eq!(face_xi, 7_897.3 / length_mm);
    assert!(face_xi * length_mm > 7_897.3);
    let forces = &solved.result().member_forces[0].1;
    near(
        forces.at.iter().find(|(xi, _)| *xi == face_xi).unwrap().1[0],
        0.0,
    );
    let peak = solved
        .member_responses()
        .unwrap()
        .member(input::BEAM)
        .unwrap()
        .strong_bending_span([0.0, length_mm], [0.0, 7_897.3])
        .unwrap();
    assert_eq!(peak.demand_peaks[0].xi, 0.0);
    assert!(!peak.demand_peaks.iter().any(|cut| cut.is_j_face));
    near(peak.demand_peaks[0].left[0].abs(), 150_000.0);

    let report = sepika_design_jp::run_confirmed_static_member_design_checks(
        &solved,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    let rows: Vec<_> = report
        .member_checks
        .into_iter()
        .map(|(_, xi, outcome)| (xi, outcome))
        .collect();
    assert_design_positions(&rows, &[0.0, 0.5, 1.0]);
    assert!(at(&rows, 0.0)
        .components
        .iter()
        .any(|component| component.kind == CheckKind::Bending
            && component.detail.contains("σax=18.3105")));
    assert!(at(&rows, 0.5)
        .components
        .iter()
        .any(|component| component.kind == CheckKind::Bending && component.ratio > 0.0));
}

#[test]
fn span_can_resolve_a_j_face_cut_without_adding_it_to_the_design_check() {
    for face_j_mm in [498.3, 499.1] {
        assert_j_face_inside_cut(face_j_mm);
    }
}

fn assert_j_face_inside_cut(face_j_mm: f64) {
    const LENGTH: f64 = 8_395.6;
    let point_mm = LENGTH - face_j_mm;
    let tip_moment_nmm = 72e6 - face_j_mm * 20_000.0;
    let mut model = input::cantilever(
        20_000.0,
        -tip_moment_nmm,
        Some(MemberLoadKind::Point {
            a: point_mm,
            p: -30_000.0,
        }),
    );
    model.nodes[1].coord[0] = LENGTH;
    model.elements[0].rigid_zone.face_j = Some(face_j_mm);
    model.load_cases[0].member.push(MemberLoad::manual(
        input::BEAM,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: point_mm,
            p: -150_000.0,
        },
    ));
    let confirmed = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(input::DEAD)
        .unwrap();
    let solved = confirmed.result();
    let xi = point_mm / LENGTH;
    let sampled_xi = 1.0 - face_j_mm / LENGTH;
    if face_j_mm == 498.3 {
        assert_eq!(xi, sampled_xi);
    }
    assert!(sampled_xi * LENGTH > point_mm);
    let sample = solved.member_forces[0]
        .1
        .at
        .iter()
        .find(|(pos, _)| *pos == sampled_xi)
        .unwrap();
    near(sample.1[0], 0.0);
    let terms = [(input::DEAD, 1.0)];
    let responses = confirmed.member_responses().unwrap();
    let beam = responses.member(input::BEAM).unwrap();
    assert!(matches!(
        beam.recorded_section_forces(sampled_xi),
        Err(reason) if reason.contains("切断側を確定できません")
    ));
    let span = beam
        .strong_bending_span([0.0, LENGTH], [0.0, point_mm])
        .unwrap();
    let face = span
        .demand_peaks
        .iter()
        .find(|peak| peak.is_j_face)
        .unwrap();
    assert_eq!(face.x_mm, point_mm);
    near(face.left[0].abs(), 150_000.0);

    let rows = check(&model, solved, LoadTerm::Short, Some(&terms));
    assert_design_positions(&rows, &[0.0, 0.5, 1.0]);
}

#[test]
fn only_specified_sections_are_checked_with_multiple_intermediate_braces() {
    let mut model = input::simply_supported_with_middle_brace(1_000.0, 100_000.0);
    input::add_brace(&mut model, 0.25);
    input::add_brace(&mut model, 0.75);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(input::DEAD)
        .unwrap();
    let report = sepika_design_jp::run_confirmed_static_member_design_checks(
        &solved,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    let rows = report
        .member_checks
        .into_iter()
        .map(|(_, xi, row)| (xi, row))
        .collect::<Vec<_>>();
    assert_design_positions(&rows, &[0.0, 0.5, 1.0]);
    // R_j = 12.5 kN。補剛端 2, 4, 6 m の曲げは 75, 50, 25 kN·m。
    let center = rows
        .iter()
        .filter_map(|(xi, row)| match row {
            CheckOutcome::Checked(row) if *xi == 0.5 => Some(row),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert_eq!(center.len(), 2, "{rows:?}");
    for (row, interval, c, fb, ratio) in [
        (
            center[0],
            "[2000.000, 4000.000]",
            "C=1.1833",
            "fb=227.1922",
            0.191_664_941,
        ),
        (
            center[1],
            "[4000.000, 6000.000]",
            "C=1.3000",
            "fb=227.8716",
            0.191_093_451,
        ),
    ] {
        assert!(row.detail.contains(interval), "{row:?}");
        check_bending(row, ratio, c);
        check_bending(row, ratio, fb);
    }
}

#[test]
fn unequal_xyz_offsets_check_actual_sections_without_transferring_moments_to_nodes() {
    let mut model = input::cantilever(-1_000.0, 0.0, None);
    model.nodes[1].coord = [8000.0, -520.0, -300.0];
    model.nodes[1]
        .restraint
        .set_fixed(sepika_core::dof::Dof::Rz);
    let elem = &mut model.elements[0];
    elem.end_offsets_mm = [[200.0, -520.0, 150.0], [-300.0, 0.0, 450.0]];
    input::add_brace(&mut model, 0.4);
    let ends = model
        .primary_frame_axis_ends(&model.elements[0])
        .unwrap()
        .unwrap();
    assert_eq!(ends, [[200.0, -520.0, 150.0], [7700.0, -520.0, 150.0]]);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(input::DEAD)
        .unwrap();
    let report = sepika_design_jp::run_confirmed_static_member_design_checks(
        &solved,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    let rows = report
        .member_checks
        .into_iter()
        .map(|(_, xi, row)| (xi, row))
        .collect::<Vec<_>>();
    assert_design_positions(&rows, &[0.0, 0.5, 1.0]);
    let responses = solved.member_responses().unwrap();
    let beam = responses.member(input::BEAM).unwrap();
    // j節点の鉛直点荷重の釣合い。節点のまわりは 0 だが、実材端のまわりは非零。
    for (xi, [x, _y, _z]) in [
        (0.0, [200.0, -520.0, 150.0]),
        (0.5, [3950.0, -520.0, 150.0]),
        (1.0, [7700.0, -520.0, 150.0]),
    ] {
        let mz: f64 = (8000.0 - x) * 1000.0;
        let forces = beam.recorded_section_forces(xi).unwrap();
        near(forces[0], 0.0);
        near(forces[1].abs(), 1000.0);
        near(forces[5].abs() / 1e6, mz.abs() / 1e6);
        let result = at(&rows, xi);
        let stress = format!("σby={:.4}", mz.abs() / 1_148_243.413_333_333_3);
        assert!(
            result.components.iter().any(|c| c.detail.contains(&stress)),
            "{result:?}"
        );
        let interval = if xi == 0.0 {
            "[0.000, 3000.000]"
        } else {
            "[3000.000, 7500.000]"
        };
        assert!(result.detail.contains(interval), "{result:?}");
        if xi == 1.0 {
            assert!(forces[5].abs() > 250_000.0);
        }
    }
}
