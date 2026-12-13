use super::*;
use crate::app::rc_beam_asymmetric_tests::input;
use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::{MaterialCategory, MemberLoad, MemberLoadKind};
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
use sepika_element::behavior::RcBeamEndState::{BeforeYield, BottomYield, TopYield};
use sepika_solver::nonlinear::pushover::{RcBeamFaceState, ShearYieldEvent};

const BEAM: ElemId = ElemId(2);

fn frame() -> App {
    let mut model = crate::sample::portal_frame();
    for node in [1, 3] {
        model.nodes[node].coord[0] = 4300.0;
    }
    model.load_cases[0].member = vec![MemberLoad::manual(
        BEAM,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Point {
            a: 3150.0,
            p: 120_000.0,
        },
    )];
    for (index, name, category) in [
        (1, "Fc30", MaterialCategory::Concrete),
        (2, "SD345", MaterialCategory::Rebar),
    ] {
        let mut material = input::material(name, category);
        material.id = MaterialId(index);
        model.materials.push(material);
    }
    let mut section = input::section(400., 600., 19., &[3], &[2]);
    section.id = SectionId(1);
    section.material = Some(MaterialId(1));
    section.rebar_material = Some(MaterialId(2));
    section.shear_rebar_material = Some(MaterialId(2));
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    model.sections[1] = section;
    let mut app = App::default();
    assert!(app.load_model(crate::app::tests::with_explicit_pushover_gravity(model)));
    app.core.analysis_cfg.threads = 1;
    app.core.analysis_cfg.push_steps = 3;
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    for sign in [PushoverSign::Positive, PushoverSign::Negative] {
        app.core.analysis_cfg.push_sign = sign;
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        // 実解析の評価点に照合用の仮想断面応答を与え、両端の採否を検証する。
        let history = run
            .member_history
            .iter_mut()
            .find(|h| h.elem == BEAM)
            .unwrap();
        let (mi, mj, si, sj) = if sign == PushoverSign::Positive {
            (-200e6, 180e6, TopYield, BottomYield)
        } else {
            (170e6, -190e6, BottomYield, TopYield)
        };
        for step in [0, 1] {
            let face = |position_mm, mz, state| {
                Ok(RcBeamFaceState {
                    step,
                    position_mm,
                    mz: if step == 0 { 0. } else { mz },
                    my: 0.,
                    n: 0.,
                    state: if step == 0 { BeforeYield } else { state },
                })
            };
            history.records[step as usize].rc_beam_faces =
                [face(150., mi, si), face(4150., mj, sj)];
        }
    }
    app
}

fn positive_run(app: &mut App) -> &mut PushoverResult {
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_opposite_runs[0]
        .as_deref_mut()
        .unwrap()
}

fn confirmed() -> App {
    let mut app = frame();
    let mut beam = RcBeamConfirmation {
        q0_kn: ["30".into(), "-90".into()],
        envelope: true,
        ..Default::default()
    };
    for (side, sign, bounds_kn_m) in [
        (0, PushoverSign::Positive, ["250", "190"]),
        (1, PushoverSign::Negative, ["190", "210"]),
    ] {
        let input = DirectionInput {
            step: 1,
            i_top: Some(side == 0),
            bounds_kn_m: bounds_kn_m.map(str::to_string),
            bars_and_anchorage: true,
            support_transfer: true,
            mechanism: true,
            reference: "設計資料 G1 第3版".into(),
        };
        let evidence = app.beam_evidence(BEAM, SeismicDir::X, sign, 1).unwrap();
        let (_, digest) = evidence.evaluate(&app.core.model, &beam, &input).unwrap();
        beam.by_axis[0][side] = Direction {
            input,
            confirmed: Some(digest),
        };
    }
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_confirmations
        .insert(BEAM, beam);
    app
}

fn check(app: &App, sign: PushoverSign) -> Result<RcUltimateBeamHingeShear, String> {
    let beam = &app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .rc_beam_confirmations[&BEAM];
    let direction = &beam.by_axis[0][usize::from(sign == PushoverSign::Negative)];
    let evidence = app.beam_evidence(BEAM, SeismicDir::X, sign, direction.input.step)?;
    direction.checked(evidence.evaluate(&app.core.model, beam, &direction.input))
}

fn reopen(mut app: App) -> App {
    let path = std::env::temp_dir().join(format!("beam-qd2-{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    loaded
}

#[test]
fn directional_beam_confirmation_rechecks_each_referenced_run_after_two_saves() {
    use PushoverSign::*;
    let mut app = reopen(reopen(confirmed()));
    let pos = check(&app, Positive).unwrap();
    let neg = check(&app, Negative).unwrap();
    assert_eq!(pos.clear_span_mm, 4000.);
    assert_eq!(pos.qy_at_upper_bound_n, 110_000.);
    assert_eq!(pos.qd2_at_upper_bound_n, [140_000., 20_000.]);
    assert_eq!(pos.max_abs_qd2_bound_n, 140_000.);
    assert_eq!(neg.qy_at_upper_bound_n, -100_000.);
    assert_eq!(neg.qd2_at_upper_bound_n, [-70_000., -190_000.]);
    assert_eq!(neg.max_abs_qd2_bound_n, 190_000.);
    let h = positive_run(&mut app)
        .member_history
        .iter_mut()
        .find(|h| h.elem == BEAM)
        .unwrap();
    h.records[1].rc_beam_faces[1].as_mut().unwrap().mz += 1.;
    let mut app = reopen(app);
    assert!(check(&app, Positive).unwrap_err().contains("確認時"));
    assert_eq!(check(&app, Negative).unwrap(), neg);
    app.core.model.ultimate_gravity_combination = None;
    assert!(check(&app, Negative).is_err());
}

#[test]
fn rerunning_one_sign_expires_only_that_direction() {
    use PushoverSign::*;
    let mut app = confirmed();
    let negative = check(&app, Negative).unwrap();
    app.core.analysis_cfg.push_sign = Positive;
    app.run_pushover();
    assert!(app.core.scoped.last_error.is_none());
    assert!(check(&app, Positive).is_err());
    assert_eq!(check(&app, Negative).unwrap(), negative);
}

#[test]
fn beam_yield_requires_both_faces_in_one_step_within_confirmed_bounds() {
    use PushoverSign::*;
    let mut app = confirmed();
    fn history(app: &mut App) -> &mut MemberHistory {
        positive_run(app)
            .member_history
            .iter_mut()
            .find(|h| h.elem == BEAM)
            .unwrap()
    }
    let original = history(&mut app).records[1].rc_beam_faces[1].unwrap();
    for (face, reason) in [
        (
            RcBeamFaceState {
                state: BeforeYield,
                ..original
            },
            "全主筋",
        ),
        (
            RcBeamFaceState {
                step: 2,
                ..original
            },
            "同じ確定ステップ",
        ),
        (
            RcBeamFaceState {
                position_mm: 4200.,
                ..original
            },
            "両実柱面",
        ),
        (
            RcBeamFaceState {
                mz: -180e6,
                ..original
            },
            "引張側",
        ),
        (
            RcBeamFaceState {
                mz: 191e6,
                ..original
            },
            "上限",
        ),
    ] {
        history(&mut app).records[1].rc_beam_faces[1] = Ok(face);
        let issue = check(&app, Positive).unwrap_err();
        assert!(issue.contains(reason), "{issue}");
        assert!(check(&app, Negative).is_ok());
    }
    history(&mut app).records[1].rc_beam_faces[1] = Ok(original);
    positive_run(&mut app).shear_yields.push(ShearYieldEvent {
        step: 1,
        elem: BEAM,
        detail: None,
    });
    assert!(check(&app, Positive).unwrap_err().contains("せん断降伏"));
    positive_run(&mut app).shear_yields.clear();
    positive_run(&mut app)
        .wall_run
        .as_mut()
        .unwrap()
        .run_id
        .push('x');
    assert!(check(&app, Positive).is_err());
    assert!(check(&app, Negative).is_ok());
}

#[test]
fn beam_confirmation_expires_on_model_or_evidence_changes_without_replacing_total_response() {
    use PushoverSign::*;
    let mut app = confirmed();
    app.core.ultimate_use_pushover = true;
    app.core.ultimate_upper_factor = 1.;
    let prior = app.compute_ultimate_checks().unwrap_err();
    assert!(app
        .pushover_for(SeismicDir::X)
        .unwrap()
        .evaluation_point(
            sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::HoldingCapacity,
            SeismicDir::X,
            1,
            "既存の採用制限".into()
        )
        .unwrap_err()
        .contains("荒川mean"));
    let bundle = app.core.scoped.results.as_mut().unwrap();
    let beam = bundle.rc_beam_confirmations.get_mut(&BEAM).unwrap();
    beam.by_axis[0][0].input.reference.push('改');
    assert!(check(&app, Positive).unwrap_err().contains("確認時"));
    assert!(check(&app, Negative).is_ok());
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_confirmations
        .clear();
    assert_eq!(prior, app.compute_ultimate_checks().unwrap_err());
    let mut app = confirmed();
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut app.core.model.sections[1].shape else {
        unreachable!();
    };
    rebar.top = vec![4];
    assert!(check(&app, Positive).is_err());
    assert!(check(&app, Negative).is_err());
}

#[cfg(feature = "gui")]
#[test]
fn confirmation_button_shows_signed_values_and_separate_absolute_envelope() {
    use egui::{Event, PointerButton, Shape};
    let mut app = confirmed();
    let diagnostics = &mut positive_run(&mut app).shear_diagnostics;
    let mut other = diagnostics[0].clone();
    diagnostics[0].reason.push_str("（正加力）");
    other.elem = ElemId(0);
    other.reason = "別部材の先行診断".into();
    diagnostics.insert(0, other);
    let beam = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_confirmations
        .get_mut(&BEAM)
        .unwrap();
    beam.q0_kn[1] = "-200".into();
    let ctx = egui::Context::default();
    let mut draw = |events| {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1800.0, 1800.0),
                )),
                events,
                ..Default::default()
            },
            |ui| app.beam_inputs(ui),
        )
        .shapes
        .into_iter()
        .filter_map(|s| match s.shape {
            Shape::Text(t) => Some((
                t.galley.text().to_owned(),
                t.galley.rect.translate(t.pos.to_vec2()).center(),
            )),
            _ => None,
        })
        .collect::<Vec<_>>()
    };
    draw(vec![]);
    let (_, pos) = draw(vec![])
        .into_iter()
        .find(|(s, _)| s == "この方向を確認")
        .unwrap();
    let click = |pressed| Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    draw(vec![Event::PointerMoved(pos), click(true)]);
    let labels = draw(vec![click(false)]);
    assert!(labels.iter().any(|(s, _)| s.contains("別部材の先行診断")));
    assert!(labels.iter().any(|(s, _)| s.contains("選択梁 ID 2 i端")
        && s.contains("荒川mean式")
        && s.contains("正加力")));
    assert!(
        labels.iter().any(|(s, _)| s.contains("Qy = 110.000")
            && s.contains("QD2(i/j) = 140.000 / -90.000")
            && s.contains("200000 N")),
        "{labels:?}"
    );
    assert!(labels.iter().any(|(s, _)| s.contains("未算定：確認時")));
}
