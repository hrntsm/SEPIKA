use super::*;
use sepika_core::ids::SectionId;
use sepika_core::model::{HighStrengthBolt, SecondaryBeamBoltConnection};

include!("../../../sepika-app/tests/support/beam_bolt_fixtures.rs");

#[test]
fn production_bolt_input_and_recheck_pointer_events_show_each_end_and_unchecked_reason() {
    let mut app = super::result_contract_tests::direct_secondary_beam_app();
    app.ui.scoped.nav.focus_section = Some(SectionId(0));
    app.session.core.model.secondary_beam_bolts.clear();
    app.run_design_check();
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("高力ボルト"));
    let ctx = egui::Context::default();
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
                    crate::section_editor::secondary_beam_bolt_panel(ui, app);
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
                    if (exact && t.galley.job.text == text)
                        || (!exact && t.galley.job.text.contains(text)) =>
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
                        modifiers: Default::default(),
                    },
                ],
            );
        }
    }
    assert!(app.current_design_results().is_none());
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "小梁端部の高力ボルト"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "接合条件を設定"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "F10T"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "F8T（溶融亜鉛めっき）"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "1面摩擦"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "2面摩擦"));
    let out = draw(&ctx, &mut app, true, vec![]);
    pos(&out, "溶融亜鉛めっき接合（すべり係数0.4以上）");
    click(&ctx, &mut app, true, pos(&out, "外力によるボルト引張なし"));
    let out = draw(&ctx, &mut app, true, vec![]);
    let p = pos(&out, "0");
    draw(
        &ctx,
        &mut app,
        true,
        vec![
            egui::Event::PointerMoved(p),
            egui::Event::PointerButton {
                pos: p,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: Default::default(),
            },
        ],
    );
    let end = p + egui::vec2(8.0, 0.0);
    draw(&ctx, &mut app, true, vec![egui::Event::PointerMoved(end)]);
    draw(
        &ctx,
        &mut app,
        true,
        vec![egui::Event::PointerButton {
            pos: end,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: Default::default(),
        }],
    );
    let symbol = app.session.core.model.sections[0].name.clone();
    let i = &app.session.core.model.secondary_beam_bolts[&symbol];
    assert_eq!(i.bolt, HighStrengthBolt::F8TGalvanized);
    assert_eq!(i.friction_surfaces, 2);
    assert!(i.count > 0, "{i:?}");
    assert!(!i.nonstandard_friction_surface && i.concentric_shear_only_confirmed);
    assert!(app.current_design_results().is_none());
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    click(&ctx, &mut app, false, pos(&out, "検定を再実行"));
    assert!(
        app.current_design_results().is_some(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let out = draw(&ctx, &mut app, false, vec![]);
    for text in [
        "始端 Q=",
        "終端 Q=",
        "F8T（溶融亜鉛めっき） M20・2面摩擦",
        "溶融亜鉛めっき接合（すべり係数0.4以上）",
        "曲げ比",
        "小梁本体のウェブせん断",
        "せん断伝達OK",
        "接合部全体の安全性を示しません",
    ] {
        pos(&out, text);
    }
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "F8T（溶融亜鉛めっき）"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "F10T"));
    let out = draw(&ctx, &mut app, true, vec![]);
    pos(&out, "一般の摩擦接合（すべり係数0.45以上）");
    click(&ctx, &mut app, true, pos(&out, "標準外の摩擦面を使用"));
    assert!(app.session.core.model.secondary_beam_bolts[&symbol].nonstandard_friction_surface);
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "F10T"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "F8T（溶融亜鉛めっき）"));
    let i = &app.session.core.model.secondary_beam_bolts[&symbol];
    assert_eq!(i.bolt, HighStrengthBolt::F8TGalvanized);
    assert!(i.nonstandard_friction_surface);
    app.run_design_check();
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "標準外の摩擦面です");
}
