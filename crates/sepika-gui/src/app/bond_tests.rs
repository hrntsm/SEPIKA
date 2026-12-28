use super::*;
use crate::app::rc_wall_side_column_tests::{fixture::input_model, wall_app};
use sepika_app::app::rc_bond::*;
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::ultimate::RcBondAdoption;
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
use sepika_solver::nonlinear::pushover::PushoverSign;
use PushoverSign::{Negative, Positive};
use RcBondAdoption::{Confirmed, Failed, Pending};
use SeismicDir::{X, Y};

include!("../../../sepika-app/tests/support/rc_bond_fixtures.rs");

fn edit_bond_tab(app: &mut App, actions: &[(&str, Option<&str>)]) -> Vec<String> {
    use egui::{Event, PointerButton, Shape};
    let ctx = egui::Context::default();
    ctx.global_style_mut(|style| style.animation_time = 0.);
    let mut draw = |events| {
        ctx.run_ui(
            egui::RawInput {
                events,
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1800., 1800.),
                )),
                ..Default::default()
            },
            |ui| crate::ultimate_view::ultimate_table(ui, app),
        )
        .shapes
    };
    for &(label, text) in actions {
        draw(vec![]);
        let pos = draw(vec![])
            .into_iter()
            .find_map(|shape| match shape.shape {
                Shape::Text(t) if t.galley.text() == label => {
                    Some(t.galley.rect.translate(t.pos.to_vec2()).center())
                }
                _ => None,
            })
            .unwrap_or_else(|| panic!("{label} が見つかりません"));
        let click = |pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        draw(vec![Event::PointerMoved(pos), click(true)]);
        draw(vec![click(false)]);
        if let Some(value) = text {
            draw(vec![Event::Text(value.into())]);
        }
    }
    draw(vec![])
        .into_iter()
        .filter_map(|s| match s.shape {
            Shape::Text(t) => Some(t.galley.text().to_owned()),
            _ => None,
        })
        .collect()
}

#[test]
fn recording_a_negative_direction_exemption_in_the_design_tab_is_visible_in_the_report() {
    let mut app = wall_app(input_model());
    edit_bond_tab(
        &mut app,
        &[
            ("RC梁・柱の付着照査と設計採用", None),
            ("負加力", None),
            ("省略", None),
            ("検討範囲と判断根拠", Some("付着割裂なしを全段で確認")),
            ("照査表や配筋図の出典", Some("S-15 改訂3")),
            ("この条件で記録", None),
        ],
    );
    let app = reopen(app);
    let csv = crate::summary::build_report_csv(&app);
    assert!(
        csv.contains(
            "X軸 負加力　付着による制約なし　省略（付着割裂なしを全段で確認、参照資料 S-15 改訂3）"
        ),
        "{csv}"
    );
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(ElemId(0)),
        Pending(_)
    ));
}

const BEAM: ElemId = ElemId(2);

#[test]
fn second_layer_cutoff_preserves_evidence_and_failure_across_reopening() {
    use sepika_design_jp::ultimate::{
        RcBondIntersection,
        RcSecondLayerBar::{Cutoff, Through},
        RcSecondLayerCutoff,
    };
    let mut app = beam_app();
    for node in &mut app.session.core.model.nodes {
        if node.coord[0] == 2400. {
            node.coord[0] = 3000.;
        }
    }
    for i in 0..app.core.model.load_cases.len() {
        app.run_linear_static(sepika_core::ids::LoadCaseId(i as u32));
        assert_eq!(app.session.core.scoped.last_error, None);
    }
    let mut input = BeamInput {
        through: false,
        mz_kn_m: 80.,
        cutoff: Some(RcSecondLayerCutoff {
            bars: vec![Cutoff { length_mm: 1200. }, Through],
            single_stage_confirmed: true,
            toward_j: Some(true),
            common_plane_confirmed: false,
            intersections: [None, None],
        }),
        ..through()
    };
    app.session
        .save_beam_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    let mut app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Pending(_)
    ));
    input.cutoff.as_mut().unwrap().common_plane_confirmed = true;
    {
        let labels = edit_bond_tab(
            &mut app,
            &[
                ("RC梁・柱の付着照査と設計採用", None),
                ("部材 ID 0 S0", None),
                ("部材 ID 2 S1", None),
                ("曲げ降伏梁の段別付着照査", None),
                ("二段目の通し筋・打切り筋に共通の最不利面を確認", None),
                ("段別照査を記録", None),
            ],
        );
        assert!(
            labels.iter().any(|s| s.contains("記録済みの段別照査")),
            "{labels:?}"
        );
        assert_eq!(
            app.rc_bond_adoptions(X, Positive).beam_input(BEAM),
            Some(&input)
        );
    }
    let mut app = reopen(app);
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Confirmed
    );
    let checks = app.session.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|c| c.elem == BEAM).unwrap();
    assert_eq!(beam.bond_adoption(), Confirmed);
    assert!(!beam.bond_cutoff_absent && beam.bond_development_length_ok == Some(true));
    input.cutoff.as_mut().unwrap().intersections[1] = Some(RcBondIntersection {
        position_mm: 600.,
        allowable_kn_m: 60.,
        moment_kn_m: 60.,
        reference: "検証用曲げ分布M-09".into(),
        same_conditions: true,
    });
    app.session
        .save_beam_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    let mut app = reopen(reopen(app));
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).beam_input(BEAM),
        Some(&input)
    );
    let checks = app.session.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|c| c.elem == BEAM).unwrap();
    assert!((beam.bond_margin - 0.970421).abs() < 5e-7);
    assert!(matches!(beam.bond_adoption(), Failed(_)));
    let csv = crate::summary::build_report_csv(&app);
    for key in [
        "検証用曲げ分布M-09",
        "許容曲げ 60",
        "打切り筋1番",
        "面積比式 300",
        "曲げ分布 600",
        "必要延長 863.5",
        "外周側",
        "設計上FD",
        "Qu採用保留",
    ] {
        assert!(csv.contains(key), "{key}");
    }
    assert!(matches!(
        app.rc_bond_adoptions(X, Negative).for_member(BEAM),
        Pending(_)
    ));
    assert!(app
        .session
        .save_beam_bond(BEAM, X, Positive, through())
        .is_err());
    app.session.core.ultimate_include_bond = false;
    let mut app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
    app.session.core.model.materials[0].fc = Some(27.);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Pending(_)
    ));
}

#[test]
fn editing_yield_in_the_beam_panel_shows_and_records_inner_failure() {
    let mut app = beam_app();
    edit_bond_tab(&mut app, &[]);
    let mut input = through();
    input.both_ends = Some(false);
    app.session
        .save_beam_bond(BEAM, X, Positive, input)
        .unwrap();
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Confirmed
    );
    let labels = record_both_ends_yielding(&mut app);
    for expected in [
        "記録済みの段別照査",
        "1段目（その他の鉄筋） OK",
        "2段目（その他の鉄筋） NG",
        "余裕度 0.970421",
    ] {
        assert!(
            labels.iter().any(|label| label.contains(expected)),
            "{expected}: {labels:?}"
        );
    }
    let mut app = reopen(app);
    edit_bond_tab(&mut app, &[]);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
}

#[test]
fn signed_bond_preview_requires_current_evidence_and_keeps_length_failure_after_reopen() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    use sepika_design_jp::ultimate::{RcBeamBondLayout, RcUltimateBondMomentDistribution};
    let mut app = beam_app();
    let model = &mut app.session.core.model;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.top = vec![2];
    rebar.bottom = vec![2];
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member.push(MemberLoad::manual(
        BEAM,
        [0., 0., -1.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 2400.,
            w1: 10.,
            w2: 10.,
        },
    ));
    let mut input = ElasticInput {
        nonyielding: true,
        basis: "S-11 非降伏・配筋詳細・荷重表".into(),
        representative: true,
        yield_mpa: 380.,
        factor: 1.5,
        distribution: Some(RcUltimateBondMomentDistribution::NearAntisymmetric),
        layouts: std::array::from_fn(|_| [RcBeamBondLayout::Through, RcBeamBondLayout::Through]),
        layers: [through().layers; 3],
    };
    {
        let labels = edit_bond_tab(
            &mut app,
            &[
                ("RC梁・柱の付着照査と設計採用", None),
                ("部材 ID 0 S0", None),
                ("部材 ID 2 S1", None),
                ("非降伏梁の主筋別付着照査", None),
                ("この加力方向で曲げ非降伏を確認済み", None),
                ("逆対称に近い", None),
            ],
        );
        assert!(
            labels.iter().any(|l| l.contains("材中央　上端筋 2本")),
            "{labels:?}"
        );
    }
    let old = app
        .session
        .preview_elastic_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    assert!(old.details.iter().any(|s| s.contains("σL=")), "{old:?}");
    assert!(app
        .session
        .save_elastic_bond(BEAM, X, Negative, old.clone())
        .is_err());
    app.session.core.model.load_cases[0].member.clear();
    assert!(app
        .session
        .save_elastic_bond(BEAM, X, Positive, old)
        .is_err());
    for row in &mut input.layouts {
        for layout in row {
            *layout = RcBeamBondLayout::Mixed {
                cutoff: vec![2],
                toward_j: true,
                unnecessary_mm: [None, Some(20.)],
                development_mm: Some(100.),
                common_plane: false,
                lengths_confirmed: false,
            };
        }
    }
    let pending = app
        .session
        .preview_elastic_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    assert!(matches!(pending.summary.bond_adoption(), Pending(_)));
    for layout in input.layouts.iter_mut().flatten() {
        if let RcBeamBondLayout::Mixed {
            lengths_confirmed, ..
        } = layout
        {
            *lengths_confirmed = true;
        }
    }
    let record = app
        .session
        .preview_elastic_bond(BEAM, X, Positive, input)
        .unwrap();
    assert_eq!(
        record.summary.development_length_ok(),
        Some(false),
        "{record:?}"
    );
    app.session
        .save_elastic_bond(BEAM, X, Positive, record)
        .unwrap();
    let mut app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
    assert!(matches!(
        app.rc_bond_adoptions(X, Negative).for_member(BEAM),
        Pending(_)
    ));
    assert!(crate::summary::build_report_csv(&app).contains("S-11 非降伏"));
    app.session.core.ultimate_include_bond = false;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
}

fn record_both_ends_yielding(app: &mut App) -> Vec<String> {
    edit_bond_tab(
        app,
        &[
            ("RC梁・柱の付着照査と設計採用", None),
            ("部材 ID 0 S0", None),
            ("部材 ID 2 S1", None),
            ("曲げ降伏梁の段別付着照査", None),
            ("両端降伏", None),
            ("段別照査を記録", None),
        ],
    )
}

#[test]
fn slab_frame_preserves_directional_bond_rank_and_capacity_holds_after_reopening() {
    use sepika_design_jp::ultimate::{RcBeamBondLayout, RcUltimateBondMomentDistribution};
    let mut app = slab_frame(false);
    let input = ElasticInput {
        nonyielding: true,
        basis: "試験用一段通し筋・代表性未確認".into(),
        representative: false,
        yield_mpa: 380.,
        factor: 1.5,
        distribution: Some(RcUltimateBondMomentDistribution::NearAntisymmetric),
        layouts: std::array::from_fn(|_| [RcBeamBondLayout::Through, RcBeamBondLayout::Through]),
        layers: [through().layers; 3],
    };
    for sign in [Positive, Negative] {
        let record = app
            .session
            .preview_elastic_bond(BEAM, X, sign, input.clone())
            .unwrap();
        assert!(matches!(record.summary.bond_adoption(), Pending(_)));
        app.session
            .save_elastic_bond(BEAM, X, sign, record)
            .unwrap();
    }
    let verify = |app: &mut App, expected: &str| {
        let report = crate::summary::build_report_csv(app);
        assert!(
            report.contains(&format!("部材 ID 2 S1 X軸 正加力　{expected}")),
            "{expected}"
        );
        assert!(app
            .rc_bond_adoptions(X, Negative)
            .elastic_record(BEAM)
            .is_some());
        assert!(report.contains("部材 ID 2 S1 X軸 負加力　付着未確認・部材種別とQu採用保留"));
        let po = app.displayed_pushover().unwrap();
        let step = po.capacity_curve.last().unwrap().step;
        assert!(step > 0);
        for purpose in [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity] {
            let point = po
                .evaluation_point(purpose, X, step, "確定ステップ".into())
                .unwrap();
            let error = sepika_design_jp::secondary::holding_capacity::confirmed_response(
                po, &point, purpose,
            )
            .unwrap_err();
            assert_eq!(error.member, Some(BEAM));
            assert!(error.reason.contains("RC梁に軸力が作用"), "{error:?}");
        }
        assert!(po
            .analysis_diagnostics(&app.core.model)
            .iter()
            .any(|d| d.code == "D06065"));
        assert!(app.session.compute_holding_capacity().is_err());
    };
    let round_trip = |mut app: App, expected: &str| {
        verify(&mut app, expected);
        let mut loaded = reopen(app);
        verify(&mut loaded, expected);
        loaded
    };
    let mut app = round_trip(app, "付着未確認・部材種別とQu採用保留");
    let mut bars = through();
    bars.fy_mpa = 500.;
    bars.both_ends = Some(false);
    app.session
        .save_beam_bond(BEAM, X, Positive, bars.clone())
        .unwrap();
    let mut app = round_trip(app, "付着による制約なし");
    record_both_ends_yielding(&mut app);
    round_trip(app, "付着不適合・設計上FD、破壊時点未確認のためQu採用保留");
}
