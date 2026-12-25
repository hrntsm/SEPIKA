use super::*;
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
include!("../../../sepika-app/tests/support/result_validity_fixtures.rs");

#[test]
fn 拒否した層力の数値と採用識別を共通入口csvとguiへ保持する() {
    use sepika_solver::nonlinear::pushover::story_response::{CutForce, ForceGroup};
    for (wall, brace, frame, external, reason, beta, residual) in [
        (90.0, 0.0, 60.0, 120.0, "釣合い残差", "0.6", "30"),
        (
            160.0,
            0.0,
            -10.0,
            150.0,
            "範囲外",
            "1.0666666666666667",
            "0",
        ),
        (0.0, 0.0, 0.0, 0.0, "分母", "未定義", "0"),
        (
            90.0,
            -10.0,
            70.0,
            150.0,
            "負の負担寄与",
            "0.5333333333333333",
            "0",
        ),
    ] {
        let mut app = ready();
        crate::app::tests::select_holding_points(&mut app);
        let po = app
            .session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let point = po.ds_evaluation.as_ref().unwrap().clone();
        let cut = &mut po
            .confirmed_history
            .as_mut()
            .unwrap()
            .iter_mut()
            .find(|r| r.step == point.step)
            .unwrap()
            .cuts[0];
        cut.forces = [
            (0, ForceGroup::Wall, wall),
            (1, ForceGroup::Brace, brace),
            (2, ForceGroup::Frame, frame),
        ]
        .into_iter()
        .map(|(id, group, force_n)| CutForce {
            elem: sepika_core::ids::ElemId(id),
            group,
            force_n,
        })
        .collect();
        cut.external_n = external;
        cut.reference_n = 100.0;
        cut.support_n = 2.0;
        cut.tolerance_n = 1e-6;
        let expected = [
            reason.to_string(),
            "purpose=Ds".into(),
            format!("run={}", point.run_id),
            "direction=X".into(),
            format!("step={}", point.step),
            format!("Wall={wall} N"),
            format!("Brace={brace} N"),
            format!("Frame={frame} N"),
            format!("上層外力={external} N"),
            "基準外力=100 N".into(),
            "上側支持抵抗=2 N".into(),
            format!("残差={residual} N"),
            "許容差=0.000001 N".into(),
            format!("βu={beta} [-]"),
            format!("Qu={} N", wall + brace + frame),
        ];
        let review = app.session.holding_review();
        let error = review.calculation.err().unwrap();
        assert!(
            error.contains("層 1") && error.contains("許容差"),
            "{error}"
        );
        let output = egui::Context::default().run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(4000.0, 10000.0),
                )),
                ..Default::default()
            },
            |ui| crate::design_view::design_table(ui, &mut app),
        );
        let text = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        assert!(text.contains(reason), "{text}");
        assert!(!text.contains("purpose=Ds"), "{text}");
        assert!(!text.contains("採用方向:"), "{text}");
        let panel = {
            let output = egui::Context::default().run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(4000.0, 10000.0),
                    )),
                    ..Default::default()
                },
                |ui| app.pushover_results_panel(ui),
            );
            output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                    _ => None,
                })
                .collect::<Vec<_>>()
                .join("\n")
        };
        for fragment in &expected {
            assert!(
                !text.lines().any(|line| line.trim() == fragment),
                "{fragment}: {text}"
            );
            assert!(
                !panel.lines().any(|line| line.trim() == fragment),
                "{fragment}: {panel}"
            );
            assert!(
                !error.lines().any(|line| line == fragment),
                "{fragment}: {error}"
            );
        }
    }
}

#[test]
fn 検証不能な層力は採用表示に残さず生の数値を確認できる() {
    use sepika_solver::nonlinear::pushover::story_response::{CutForce, ForceGroup};
    let mut app = ready();
    crate::app::tests::select_holding_points(&mut app);
    let po = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    let step = po.ds_evaluation.as_ref().unwrap().step;
    let raw = &mut po
        .confirmed_history
        .as_mut()
        .unwrap()
        .iter_mut()
        .find(|record| record.step == step)
        .unwrap()
        .cuts[0];
    raw.forces = [(0, ForceGroup::Wall, 90.0), (1, ForceGroup::Frame, 60.0)]
        .into_iter()
        .map(|(id, group, force_n)| CutForce {
            elem: sepika_core::ids::ElemId(id),
            group,
            force_n,
        })
        .collect();
    raw.external_n = 120.0;
    raw.reference_n = 100.0;
    raw.support_n = 2.0;
    raw.tolerance_n = 1e-6;
    assert!(app.session.compute_holding_capacity().is_err());
    let csv = crate::summary::build_report_csv(&app);
    let ctx = egui::Context::default();
    let output = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(4000.0, 10000.0),
            )),
            ..Default::default()
        },
        |ui| crate::design_view::design_table(ui, &mut app),
    );
    let text = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
            _ => None,
        })
        .collect::<Vec<_>>()
        .join("\n");
    let panel = {
        let output = egui::Context::default().run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(4000.0, 10000.0),
                )),
                ..Default::default()
            },
            |ui| app.pushover_results_panel(ui),
        );
        output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n")
    };
    for raw in ["Wall=90 N", "Frame=60 N", "残差=30 N", "βu=0.6"] {
        assert!(csv.contains(raw), "{raw}: {csv}");
        assert!(
            !text.lines().any(|line| line.trim() == raw),
            "{raw}: {text}"
        );
        assert!(
            !panel.lines().any(|line| line.trim() == raw),
            "{raw}: {panel}"
        );
    }
    assert!(text.contains("層切断面力と上層外力の釣合い残差"));
    assert!(!text.contains("採用方向:"));
    assert!(!panel.contains("採用方向:"));
}

#[test]
fn 範囲外の保存値は検定表と評価点の閲覧で補正しない() {
    let mut app = ready();
    crate::app::tests::select_holding_points(&mut app);
    app.session.core.ultimate_upper_factor = 2.5;
    let run = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    run.ds_evaluation.as_mut().unwrap().step = 99999;
    app.session.core.scoped.staleness.unsaved_changes = false;
    let before = app.session.diagnostic_csv();
    let ctx = egui::Context::default();
    let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
        crate::ultimate_view::ultimate_table(ui, &mut app);
        crate::design_view::holding_evaluation_inputs(ui, &mut app);
    });
    assert_eq!(app.session.state().ultimate_upper_factor, 2.5);
    assert_eq!(
        app.pushover_for(SeismicDir::X)
            .unwrap()
            .ds_evaluation
            .as_ref()
            .unwrap()
            .step,
        99999
    );
    assert!(!app.session.core.scoped.staleness.unsaved_changes);
    assert_eq!(app.session.diagnostic_csv(), before);
}

#[test]
fn gui未採用のピーク表示と手動切替はds条件保留と両立する() {
    let mut app = ready();
    let bundle = app.session.core.scoped.results.as_mut().unwrap();
    let po = bundle.pushover_x.as_mut().unwrap();
    po.qu = 150_000.0;
    for point in &mut po.capacity_curve {
        point.story_shear.fill(120_000.0);
    }
    po.capacity_curve
        .first_mut()
        .unwrap()
        .story_shear
        .fill(150_000.0);
    let step = po.capacity_evaluation.as_ref().unwrap().step;
    let response = po
        .confirmed_history
        .as_mut()
        .unwrap()
        .iter_mut()
        .find(|r| r.step == step)
        .unwrap();
    for cut in &mut response.cuts {
        let count = cut.forces.len() as f64;
        for force in &mut cut.forces {
            force.force_n = 120_000.0 / count;
        }
        cut.external_n = 120_000.0;
        cut.reference_n = 120_000.0;
        cut.support_n = 0.0;
    }
    let ctx = egui::Context::default();
    ctx.global_style_mut(|style| style.animation_time = 0.0);
    let output = ctx.run_ui(egui::RawInput::default(), |ui| {
        app.pushover_results_panel(ui)
    });
    let labels: Vec<_> = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
            _ => None,
        })
        .collect();
    assert!(labels.contains(&"解析経過の最大ベースシア = 150.0 kN"));
    assert!(!labels.iter().any(|text| text.contains("保有水平耐力 Qu")));
    assert!(labels.iter().any(|text| text
        .starts_with("解析経過の層別最大せん断力（各層のピーク）:")
        && text.contains("150.0 kN")));
    assert!(!labels.iter().any(|text| text.contains("層別 Qu:")));
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("解析経過の最大ベースシア[kN],150.00"));
    assert!(!csv.contains("保有水平耐力Qu[kN]"));
    crate::app::tests::select_holding_points(&mut app);
    assert_eq!(
        app.session
            .compute_unconfirmed_holding_capacity()
            .unwrap()
            .0
            .stories[0]
            .qu,
        120_000.0
    );
    let output = ctx.run_ui(egui::RawInput::default(), |ui| {
        app.pushover_results_panel(ui)
    });
    let labels: Vec<_> = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
            _ => None,
        })
        .collect();
    assert!(labels.iter().any(|text| text
        .starts_with("解析経過の層別最大せん断力（各層のピーク）:")
        && text.contains("150.0 kN")));
    assert!(!labels.iter().any(|text| text.contains("層別 Qu:")));
    let before = app.session.diagnostic_csv();
    let output = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(2000.0, 10000.0),
            )),
            ..Default::default()
        },
        |ui| crate::design_view::design_table(ui, &mut app),
    );
    assert!(output.shapes.iter().any(|shape| matches!(&shape.shape, egui::Shape::Text(text) if text.galley.job.text.contains("Ds判定保留"))));
    assert!(!output.shapes.iter().any(
        |shape| matches!(&shape.shape, egui::Shape::Text(text) if text.galley.job.text == "120.0")
    ));
    let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
        crate::ultimate_view::ultimate_table(ui, &mut app)
    });
    assert_eq!(app.session.diagnostic_csv(), before);
    app.session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap()
        .ds_evaluation
        .as_mut()
        .unwrap()
        .member_capacities_n
        .clear();
    app.session.core.design_rank_auto = true;
    app.session.core.scoped.staleness.unsaved_changes = false;
    let output = ctx.run_ui(egui::RawInput::default(), |ui| {
        crate::design_view::holding_evaluation_inputs(ui, &mut app);
    });
    let editor_pos = output
        .shapes
        .iter()
        .find_map(|shape| match &shape.shape {
            egui::Shape::Text(text)
                if text.galley.job.text == "部材群の耐力入力 [N]（負担力とは別）" =>
            {
                Some(text.visual_bounding_rect().center())
            }
            _ => None,
        })
        .unwrap();
    for pressed in [true, false] {
        let raw = egui::RawInput {
            events: vec![
                egui::Event::PointerMoved(editor_pos),
                egui::Event::PointerButton {
                    pos: editor_pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
            ..Default::default()
        };
        let _ = ctx.run_ui(raw, |ui| {
            crate::design_view::holding_evaluation_inputs(ui, &mut app)
        });
    }
    assert!(app
        .pushover_for(SeismicDir::X)
        .unwrap()
        .ds_evaluation
        .as_ref()
        .unwrap()
        .member_capacities_n
        .is_empty());
    assert!(!app.session.core.scoped.staleness.unsaved_changes);
    let missing = app.session.compute_holding_capacity().err().unwrap();
    assert!(missing.contains("耐力入力がありません"), "{missing}");
    let sepika_app::app::HoldingInputs::Available(view) = app.session.holding_inputs().unwrap()
    else {
        panic!("正加力の評価点")
    };
    let (elem, shown) = view.ds_capacities_n()[0];
    assert_eq!(shown, 0.);
    app.session.set_holding_ds_capacity_n(elem, 100.);
    app.session.set_holding_ds_capacity_n(elem, 0.);
    assert!(app.session.core.scoped.staleness.unsaved_changes);
    assert!(app
        .session
        .compute_holding_capacity()
        .err()
        .unwrap()
        .contains("非正"));
    let output = ctx.run_ui(egui::RawInput::default(), |ui| {
        crate::design_view::holding_rank_mode_input(ui, &mut app)
    });
    let pos = output
        .shapes
        .iter()
        .find_map(|shape| match &shape.shape {
            egui::Shape::Text(text)
                if text.galley.job.text == "自動判定（鋼=幅厚比・RC矩形=Qsu/Qmu）" =>
            {
                Some(text.visual_bounding_rect().center())
            }
            _ => None,
        })
        .unwrap();
    for pressed in [true, false] {
        let raw = egui::RawInput {
            events: vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
            ..Default::default()
        };
        let _ = ctx.run_ui(raw, |ui| {
            crate::design_view::holding_rank_mode_input(ui, &mut app)
        });
    }
    assert!(!app.session.core.design_rank_auto);
    assert!(app.session.compute_unconfirmed_holding_capacity().is_ok());
}

#[test]
fn guiは目的別候補点を維持しても条件未確認のds値を表示しない() {
    use sepika_design_jp::secondary::holding_capacity::{FrameType, MemberRank};
    use sepika_solver::nonlinear::pushover::story_response::{CutForce, ForceGroup};
    let mut app = ready();
    app.session.core.design_rank_auto = false;
    app.session.core.design_frame = FrameType::RcFrame;
    app.session.core.design_rank = MemberRank::FA;
    let po = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    let ds_step = po.capacity_curve.first().unwrap().step;
    let capacity_step = po.capacity_evaluation.as_ref().unwrap().step;
    let last = po.capacity_curve.last().unwrap();
    assert_eq!(capacity_step, last.step);
    assert!((0.9999..=1.0).contains(&last.roof_disp));
    assert_ne!(ds_step, capacity_step);
    po.ds_evaluation = Some(
        po.evaluation_point(
            EvaluationPurpose::Ds,
            SeismicDir::X,
            ds_step,
            "Ds部材応答を初回確定点から採用".into(),
        )
        .unwrap(),
    );
    let response = po
        .confirmed_history
        .as_mut()
        .unwrap()
        .iter_mut()
        .find(|r| r.step == ds_step)
        .unwrap();
    let cut = &mut response.cuts[0];
    cut.forces = vec![
        CutForce {
            elem: sepika_core::ids::ElemId(0),
            group: ForceGroup::Wall,
            force_n: 77_000.0,
        },
        CutForce {
            elem: sepika_core::ids::ElemId(1),
            group: ForceGroup::Frame,
            force_n: 23_000.0,
        },
    ];
    cut.external_n = 100_000.0;
    cut.reference_n = 100_000.0;
    cut.support_n = 0.0;
    let (result, _) = app.session.compute_unconfirmed_holding_capacity().unwrap();
    assert_eq!(result.stories[0].ds, 0.40);
    let source = app
        .session
        .core
        .scoped
        .holding_capacity_source
        .as_ref()
        .unwrap();
    assert_eq!(source.ds_forces[0].beta_u, 0.77);
    assert_eq!(source.ds_point.step, ds_step);
    assert_eq!(source.capacity_point.step, capacity_step);
    let ctx = egui::Context::default();
    let output = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(2000.0, 10000.0),
            )),
            ..Default::default()
        },
        |ui| crate::design_view::design_table(ui, &mut app),
    );
    let labels: Vec<_> = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
            _ => None,
        })
        .collect();
    assert!(!labels.contains(&"0.40"));
    assert!(labels.iter().any(|text| text.contains("Ds判定保留")));
    assert!(labels.contains(&"Ds判定"));
    assert!(labels.iter().any(|text| text
        .starts_with(&format!("保有耐力比較 step {capacity_step}"))
        && text.contains(&format!(
            "終了目標の許容差内（step {capacity_step} 頂部変位"
        ))));
    assert!(!labels
        .iter()
        .any(|text| text.contains("採用方向: X、Ds部材応答の採用ステップ")));
    assert_eq!(
        app.session
            .core
            .scoped
            .holding_capacity_source
            .as_ref()
            .unwrap()
            .ds_point
            .step,
        ds_step
    );
}
