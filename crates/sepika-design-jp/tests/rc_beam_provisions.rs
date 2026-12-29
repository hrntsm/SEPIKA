use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, SectionId};
use sepika_core::model::{MemberLoad, MemberLoadKind, Model};
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::{
    run_member_design_checks, run_member_design_checks_from_saved_response, CheckKind,
    CheckOutcome, LoadTerm, MemberDesignCheckOptions, MemberDesignCheckReport,
};
use sepika_element::frame::beam::MemberForces;

#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod input;

fn two_top_bars() -> Model {
    let mut model = input::model(false);
    model.sections[0] = input::section(600.0, 600.0, 13.0, &[2], &[4]);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!();
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D13);
    rebar.cover = 37.;
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D13);
    model
}

#[test]
fn 長期の最小引張鉄筋量は最大曲げとなる端部の指定強度で照査する() {
    let mut model = two_top_bars();
    let mut main = model.materials[1].clone();
    main.id = MaterialId(2);
    main.name = "USD590".into();
    main.approved_rebar.long_term_n_mm2 = Some(345.);
    model.sections[0].rebar_material = Some(main.id);
    model.materials.push(main.clone());
    main.id = MaterialId(3);
    main.name = "USD685B".into();
    main.approved_rebar.long_term_n_mm2 = Some(292.5);
    let mut end = model.sections[0].clone();
    end.id = SectionId(1);
    end.name = "G1端部".into();
    end.rebar_material = Some(main.id);
    model.materials.push(main);
    model.set_member_end_sections(ElemId(0), [Some(end.id), None]);
    model.sections.push(end);
    let check = |model: &Model| {
        run_member_design_checks(
            model,
            &moments(&[(0., -23e6), (0.5, 0.), (1., 0.)]),
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Long,
                ..Default::default()
            },
        )
        .unwrap()
    };
    let report = check(&model);
    // d=540.5 mm、ft=195 N/mm²。必要量の4/3は332.528 mm²、上端2-D13は253.4 mm²。
    assert!(report.member_checks.iter().any(|(_, pos, row)| {
        *pos == 0. && matches!(row, CheckOutcome::Checked(r) if r.components.iter().any(|c|
            c.kind == CheckKind::Provision && c.detail.contains("負曲げ") && (c.ratio - 1.312_265_162).abs() < 1e-8))
    }), "{:?}", report.member_checks);
    let mut concrete = model.materials[0].clone();
    concrete.id = MaterialId(4);
    concrete.fc = None;
    model.sections[1].material = Some(concrete.id);
    model.materials.push(concrete);
    assert!(has_minimum_hold(&check(&model), "設計基準強度"));
    model.sections[1].material = Some(MaterialId(0));
    model.materials[3].approved_rebar.long_term_n_mm2 = None;
    assert!(has_minimum_hold(&check(&model), "長期許容引張応力度"));
}

#[test]
fn 長期負曲げの最大位置では曲げが適合しても引張鉄筋量不足を示す() {
    let model = two_top_bars();
    let moments = [(0.0, -23e6), (0.25, -40e6), (0.5, 20e6), (1.0, -10e6)];
    let forces = MemberForces {
        at: moments
            .into_iter()
            .map(|(pos, mz)| (pos, [0.0, 0.0, 0.0, 0.0, 0.0, mz]))
            .collect(),
    };
    let report = run_member_design_checks(
        &model,
        &[(ElemId(0), forces)],
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Long,
            ..Default::default()
        },
    )
    .unwrap();
    let components_at = |wanted| {
        report
            .member_checks
            .iter()
            .filter(move |(_, pos, _)| *pos == wanted)
            .filter_map(|(_, _, outcome)| match outcome {
                CheckOutcome::Checked(result) => Some(&result.components),
                CheckOutcome::Skipped { .. } => None,
            })
            .flatten()
    };
    let mut start = components_at(0.0);
    assert!(start
        .clone()
        .any(|component| { component.kind == CheckKind::Bending && component.ratio < 1.0 }));
    let provision = start
        .find(|component| component.kind == CheckKind::Provision)
        .expect("長期の最小引張鉄筋量の不足");
    // 上端2-D13は253.4 mm²、23 kN·mを負担する長期所要量の4/3は約301.60 mm²。
    assert!(provision.detail.contains("負曲げ") && provision.detail.contains("253.4 mm²"));
    assert!(
        (provision.ratio - 1.190_193_984).abs() < 1e-8,
        "{provision:?}"
    );
    assert!(![0.25, 0.5, 1.0]
        .into_iter()
        .any(|pos| components_at(pos).any(|component| component.kind == CheckKind::Provision)));
}

#[test]
fn 反対側の段も引張となる梁では段別応力度から必要鉄筋量を求める() {
    let mut model = input::model(false);
    model.sections[0] = input::section(600.0, 180.0, 13.0, &[4], &[1]);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!();
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D13);
    rebar.cover = 37.;
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D13);
    rebar.stirrup.pitch = 70.0;
    let moments = [(0.0, 0.0), (0.5, 4e6), (1.0, 0.0)];
    let forces = MemberForces {
        at: moments
            .into_iter()
            .map(|(pos, mz)| (pos, [0.0, 0.0, 0.0, 0.0, 0.0, mz]))
            .collect(),
    };
    let report = run_member_design_checks(
        &model,
        &[(ElemId(0), forces)],
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Long,
            ..Default::default()
        },
    )
    .unwrap();
    // 上下両段を引張とした釣合いの二次方程式から、長期の所要量は約102.77628 mm²。
    let expected = 1.081_570_981;
    assert!(
        report.member_checks.iter().any(|(_, pos, outcome)| {
            *pos == 0.5
                && matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
                    |component| component.kind == CheckKind::Provision
                        && (component.ratio - expected).abs() < 1e-6
                        && component.detail.contains("正曲げ")
                ))
        }),
        "{:?}",
        report.member_checks
    );
}

#[test]
fn 数値径の未判定があっても確認済みのあばら筋間隔超過を示す() {
    let mut model = input::model(false);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!();
    };
    rebar.stirrup.pitch = 200.0;
    let forces = MemberForces {
        at: [0.0, 0.5, 1.0]
            .into_iter()
            .map(|pos| (pos, [0.0; 6]))
            .collect(),
    };
    let report = run_member_design_checks(
        &model,
        &[(ElemId(0), forces)],
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(report.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
                |component| component.kind == CheckKind::Provision && component.ratio > 1.0
                    && component.detail.contains("175.0 mm（RC規準")
            ))
    }));
    assert!(report.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("構造規定は一部未判定") && reason.contains("入力径"))
    }));
}

fn standard_beam() -> Model {
    let mut model = input::model(false);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!();
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    model
}

fn moments(input: &[(f64, f64)]) -> [(ElemId, MemberForces); 1] {
    [(
        ElemId(0),
        MemberForces {
            at: input
                .iter()
                .map(|&(pos, mz)| (pos, [0.0, 0.0, 0.0, 0.0, 0.0, mz]))
                .collect(),
        },
    )]
}

fn has_minimum_hold(report: &MemberDesignCheckReport, detail: &str) -> bool {
    report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("長期の最小引張鉄筋量が未判定") && reason.contains(detail))
    })
}

#[test]
fn 不明なフェースで最大曲げを保留し中央が適用外なら確認済みフェースで判定する() {
    let mut model = standard_beam();
    model.elements[0].rigid_zone.face_i = None;
    model.elements[0].rigid_zone.face_j = Some(300.0);
    let source_errors = Default::default();
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Long,
        steel_beam_span_source_error: Some(Ok(&source_errors)),
        ..Default::default()
    };
    let check = |model: &Model, start| {
        run_member_design_checks_from_saved_response(
            model,
            &moments(&[(start, 500e6), (0.9, 0.0)]),
            &[],
            &options,
        )
        .unwrap()
    };
    let unconfirmed = check(&model, 0.5);
    assert!(has_minimum_hold(&unconfirmed, "材端フェース位置"));
    assert!(unconfirmed.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
                |component| component.kind == CheckKind::Bending && component.ratio > 1.0
            ))
    }));

    model.elements[0].rigid_zone.face_i = Some(1_800.0);
    let outside_center = check(&model, 0.6);
    assert!(!has_minimum_hold(&outside_center, ""), "{outside_center:?}");
    assert!(outside_center
        .member_checks
        .iter()
        .any(|(_, pos, outcome)| {
            *pos == 0.6
                && matches!(outcome, CheckOutcome::Checked(result)
            if result.detail.contains("長期の最小引張鉄筋量"))
        }));
}

#[test]
fn 集中荷重点の片側が未復元なら最大曲げ位置を保留して左側の不適合を保持する() {
    let mut model = standard_beam();
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [0.0, 1.0, 0.0],
        MemberLoadKind::Point {
            a: 1_500.0,
            p: 1e308,
        },
    ));
    let mut response = moments(&[(0.0, 0.0), (0.5, 500e6), (1.0, 0.0)]);
    response[0].1.at[1].1[1] = 1e308;
    let terms = [(LoadCaseId(0), 1.0)];
    let report = run_member_design_checks(
        &model,
        &response,
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Long,
            load: MemberLoadSource::Response(&terms),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        has_minimum_hold(&report, "集中荷重点の必要な切断側"),
        "{report:?}"
    );
    assert!(report.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
                |component| component.kind == CheckKind::Bending && component.ratio > 1.0
            ))
    }));
}

#[test]
fn 長期許容引張応力度が不明でも幾何条件から最小引張鉄筋量の適合を示す() {
    let mut model = standard_beam();
    model.materials[1].name = "USD590".into();
    model.materials[1].fy = Some(590.0);
    let report = run_member_design_checks(
        &model,
        &moments(&[(0.0, 0.0), (0.5, 10e6), (1.0, 0.0)]),
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Long,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(!has_minimum_hold(&report, ""), "{report:?}");
    assert!(report.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("許容応力度を確認できません"))
    }));
    assert!(report.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
                |c| c.kind == CheckKind::Provision && c.ratio <= 1.0
                    && c.detail.contains("幾何の照査値 0.004bd") && !c.detail.contains("下限")
            ))
    }));
}

#[test]
fn 荷重項が未照合で指定断面に集中荷重があり得る場合は最大曲げ位置を保留する() {
    let mut model = standard_beam();
    let check = |model: &Model| {
        run_member_design_checks(
            model,
            &moments(&[(0.0, 0.0), (0.5, 30e6), (1.0, 0.0)]),
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Long,
                ..Default::default()
            },
        )
        .unwrap()
    };
    for position in [1_000.0, 1_500.0] {
        model.load_cases[0].member = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 1.0, 0.0],
            MemberLoadKind::Point {
                a: position,
                p: 1_000.0,
            },
        )];
        let result = check(&model);
        assert_eq!(
            has_minimum_hold(&result, "荷重項を照合できず"),
            position == 1_500.0,
            "{result:?}"
        );
    }
}

#[test]
fn 解析荷重項の無効や選択した保存応答との不一致は最小引張鉄筋量を未判定とする() {
    let mut model = standard_beam();
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    let saved_mismatch = "選択した長期荷重状態の保存応答と検定断面力が一致しません";
    let beam_errors = HashMap::from([(ElemId(0), saved_mismatch)]);
    let invalid_terms = [(LoadCaseId(99), 1.0)];
    let terms = [(LoadCaseId(0), 1.0)];
    let baseline = MemberDesignCheckOptions {
        term: LoadTerm::Long,
        load: MemberLoadSource::Response(&terms),
        ..Default::default()
    };
    for (options, issue) in [
        (
            MemberDesignCheckOptions {
                rc_long_term_source_error: Some(saved_mismatch),
                ..baseline.clone()
            },
            saved_mismatch,
        ),
        (
            MemberDesignCheckOptions {
                steel_beam_span_source_error: Some(Err(saved_mismatch)),
                ..baseline.clone()
            },
            saved_mismatch,
        ),
        (
            MemberDesignCheckOptions {
                steel_beam_span_source_error: Some(Ok(&beam_errors)),
                ..baseline.clone()
            },
            saved_mismatch,
        ),
        (
            MemberDesignCheckOptions {
                load: MemberLoadSource::Response(&invalid_terms),
                ..baseline.clone()
            },
            "荷重項を照合できず",
        ),
    ] {
        let result = run_member_design_checks_from_saved_response(
            &model,
            &moments(&[(0.0, 0.0), (0.5, 30e6), (1.0, 0.0)]),
            &[],
            &options,
        )
        .unwrap();
        assert!(has_minimum_hold(&result, issue), "{result:?}");
    }
}

#[test]
fn 断面力と間隔が不明でも明示された無補強とかぶり不足は不適合を残す() {
    let mut model = standard_beam();
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!();
    };
    rebar.cover = 20.0;
    rebar.stirrup.legs = 0;
    rebar.stirrup.pitch = f64::NAN;
    let report = run_member_design_checks(
        &model,
        &[],
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Long,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(has_minimum_hold(&report, "部材の解析断面力がありません"));
    assert!(report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("あばら筋間隔") && reason.contains("構造規定は一部未判定"))
    }));
    assert!(report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
            |c| c.kind == CheckKind::Provision && c.ratio > 1.0
                && c.detail.contains("かぶり厚") && c.detail.contains("pw=0.0000%")
        ))
    }));
}

#[test]
fn 荷重状態が不明になっても既知のかぶり不足だけを保持する() {
    let mut model = standard_beam();
    model.sections[0] = input::section(600.0, 600.0, 13.0, &[2], &[4]);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!();
    };
    rebar.cover = 20.0;
    rebar.main_dia = RebarSize::Standard(StandardRebar::D13);
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D13);
    let mut report = run_member_design_checks(
        &model,
        &moments(&[(0.0, -23e6), (0.5, 0.0), (1.0, 0.0)]),
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Long,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
            |c| c.kind == CheckKind::Provision && c.ratio > 1.0 && c.detail.contains("最小引張鉄筋量")
        ))
    }));
    report.skip_for_load_state("荷重状態が判別できません");
    assert!(report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("荷重状態が判別"))
    }));
    let components: Vec<_> = report
        .member_checks
        .iter()
        .filter_map(|(_, _, outcome)| match outcome {
            CheckOutcome::Checked(result) => Some(result.components.iter()),
            CheckOutcome::Skipped { .. } => None,
        })
        .flatten()
        .collect();
    assert_eq!(components.len(), 1, "{components:?}");
    assert!(
        components[0].kind == CheckKind::Provision && components[0].detail.contains("かぶり厚")
    );
}
use std::collections::HashMap;
