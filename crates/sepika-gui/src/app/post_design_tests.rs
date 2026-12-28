use super::*;
use sepika_core::model::BeamSupport;
use sepika_core::model::SecondaryMemberKind;
mod fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-core/tests/support/steel_secondary_post_model.rs"
    ));
}

include!("../../../sepika-app/tests/support/post_design_fixtures.rs");

#[test]
fn production_post_input_and_design_button_pointer_events() {
    let mut app = calculated();
    let normal_load = app.session.core.model.post_design_inputs[0].lateral_loads[0]
        .load
        .clone();
    let ctx = egui::Context::default();
    ctx.global_style_mut(|style| style.animation_time = 0.);
    fn draw(
        ctx: &egui::Context,
        app: &mut App,
        input: bool,
        events: Vec<egui::Event>,
    ) -> egui::FullOutput {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(2600.0, 5000.0),
                )),
                events,
                ..Default::default()
            },
            |ui| {
                if input {
                    crate::tables::secondary::secondary_member_list(
                        app,
                        ui,
                        SecondaryMemberKind::Post,
                    );
                } else {
                    crate::design_view::design_table(ui, app);
                }
            },
        )
    }
    fn pos(out: &egui::FullOutput, text: &str) -> egui::Pos2 {
        for exact in [true, false] {
            if let Some(p) = out.shapes.iter().find_map(|s| match &s.shape {
                egui::Shape::Text(t)
                    if if exact {
                        t.galley.job.text == text
                    } else {
                        t.galley.job.text.contains(text)
                    } =>
                {
                    Some(t.pos + t.galley.size() / 2.0)
                }
                _ => None,
            }) {
                return p;
            }
        }
        panic!("表示なし: {text}")
    }
    fn click(ctx: &egui::Context, app: &mut App, input: bool, p: egui::Pos2) {
        for pressed in [true, false] {
            draw(
                ctx,
                app,
                input,
                vec![
                    egui::Event::PointerMoved(p),
                    egui::Event::PointerButton {
                        pos: p,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
    }
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "SM0 検定入力"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(
        &ctx,
        &mut app,
        true,
        pos(&out, "間柱端部の高力ボルトを検定"),
    );
    assert_eq!(
        app.session.core.model.post_design_inputs[0]
            .web_bolts
            .as_ref()
            .unwrap()
            .count,
        0
    );
    let out = draw(&ctx, &mut app, true, vec![]);
    pos(&out, "鉛直反力と強軸方向の横反力");
    click(&ctx, &mut app, true, pos(&out, "始端固定・終端自由"));
    assert_eq!(
        app.session.core.model.post_design_inputs[0].lateral_support,
        BeamSupport::FixedStart
    );
    assert!(app.current_design_results().is_none());
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    click(&ctx, &mut app, false, pos(&out, "検定を再実行"));
    assert!(
        app.current_design_results().is_some(),
        "error={:?}, validity={:?}",
        app.session.core.scoped.last_error,
        app.require_design_input()
    );
    let out = draw(&ctx, &mut app, false, vec![]);
    let p = pos(&out, "間柱 間柱P1");
    click(&ctx, &mut app, false, p);
    let out = draw(&ctx, &mut app, false, vec![]);
    assert!(out.shapes.iter().any(|s|matches!(&s.shape,egui::Shape::Text(t) if t.galley.job.text.contains("自動転送しません"))));

    pos(&out, "高力ボルトは片端1本以上");
    let model = &mut app.session.core.model;
    model.post_design_inputs[0].web_bolts = None;
    let dead = model.post_design_inputs[0].lateral_loads[0].case;
    model.combinations[0].name = "係数を算定できない組合せ".into();
    model.combinations[0].terms = vec![(dead, f64::MAX); 2];
    app.session.core.scoped.staleness.mark_edited();
    app.run_design_check();
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "係数を算定できない組合せ");
    pos(&out, "荷重組合せ係数の合計が非有限です");
    assert_eq!(
        out.shapes
            .iter()
            .filter(|s| matches!(&s.shape, egui::Shape::Text(t)
        if t.galley.job.text == "未算定"))
            .count(),
        3
    );
    assert!(!out.shapes.iter().any(|s| matches!(&s.shape, egui::Shape::Text(t)
        if t.galley.job.text.contains("鉛直端部反力") || t.galley.job.text.contains("同位置合成最大"))));

    let model = &mut app.session.core.model;
    model.combinations[0].name = "等厚角形鋼管の組合せ".into();
    model.combinations[0].terms = vec![(dead, 1.0)];
    model.materials[0].young = 2.05e155;
    model.post_design_inputs[0].lateral_loads[0].load =
        sepika_core::model::MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1e155,
            w2: 1e155,
        };
    app.session.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "等厚角形鋼管の組合せ");
    pos(&out, "鉛直端部反力");
    pos(&out, "同位置合成最大");

    let model = &mut app.session.core.model;
    model.combinations[0].name = "横荷重応答を算定できない組合せ".into();
    model.post_design_inputs[0].lateral_loads[0].load =
        sepika_core::model::MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1e305,
            w2: 1e305,
        };
    app.session.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "横荷重応答を算定できない組合せ");
    pos(&out, "鉛直端部反力 始 1.070 / 終 0.000 kN");
    assert!(!out
        .shapes
        .iter()
        .any(|s| matches!(&s.shape, egui::Shape::Text(t)
        if t.galley.job.text.contains("横反力 X"))));
    pos(&out, "同位置合成最大 未算定");

    let model = &mut app.session.core.model;
    model.combinations[0].name = "固定端曲げを算定できない組合せ".into();
    model.post_design_inputs[0].lateral_loads[0].load = sepika_core::model::MemberLoadKind::Point {
        a: 3000.0,
        p: 1e306,
    };
    app.session.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "固定端曲げを算定できない組合せ");
    pos(&out, "固定端曲げの計算で非有限値が発生しました");
    pos(&out, "横反力 X");
    pos(&out, "固定端曲げ 未算定");

    let model = &mut app.session.core.model;
    model.combinations[0].name = "弱軸方向の変位を算定できない組合せ".into();
    model.materials[0].young = 2.05e-303;
    let input = &mut model.post_design_inputs[0];
    input.lateral_support = BeamSupport::Pinned;
    input.lateral_loads[0].load = normal_load;
    input.lateral_loads[0].direction = [0.01, 0.9999_f64.sqrt()];
    app.session.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "強軸方向 4.4621e305 mm");
    pos(&out, "弱軸方向 未算定");
    pos(&out, "同位置合成最大 未算定");

    calculate_post_with_deflection_ratio_overflow(&mut app);
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "たわみ限界超過の組合せ");
    pos(&out, "たわみ検定比の乗算で非有限値が発生しました");
    pos(&out, "たわみ検定比 NG（限界超過、比は未算定）");

    calculate_post_with_gravity_overflow(&mut app);
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "鉛直端部反力を有限値で算定できません");
    pos(&out, "軸力と曲げの組合せ検定比は未算定");
    pos(&out, "未検定（軸力未算定）");
    for value in ["3.0000", "2.2500", "-3.0000"] {
        pos(&out, value);
    }

    app.session.core.model.combinations[0].terms[0].1 = 1.;
    app.session.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "-0.5351");
    pos(&out, "2.2500");
}

#[test]
fn section_editor_shows_missing_corner_radius_before_commit() {
    let mut app = App::default();
    app.ui.scoped.section_draft.kind = crate::section_editor::ShapeKind::SteelBox;
    let ctx = egui::Context::default();
    let before = app.session.core.model.clone();
    let revision = app.session.core.scoped.undo.revision();
    let out = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(2600.0, 4000.0),
            )),
            ..Default::default()
        },
        |ui| crate::section_editor::section_editor_panel(ui, &mut app),
    );
    assert!(out.shapes.iter().any(
        |s| matches!(&s.shape,egui::Shape::Text(t) if t.galley.job.text.contains("角部外半径"))
    ));
    assert!(app.session.core.model.eq_ignoring_dofmap(&before));
    assert_eq!(app.session.core.scoped.undo.revision(), revision);
}
