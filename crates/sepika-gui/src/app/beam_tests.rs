use super::*;
use rc_beam_confirmations::fixture::*;
#[test]
fn confirmation_button_shows_signed_values_and_separate_absolute_envelope() {
    use egui::{Event, PointerButton, Shape};
    let mut app = App {
        session: confirmed(),
        ..Default::default()
    };
    let diagnostics = &mut positive_run(&mut app.session).shear_diagnostics;
    let mut other = diagnostics[0].clone();
    diagnostics[0].reason.push_str("（正加力）");
    other.elem = ElemId(0);
    other.reason = "別部材の先行診断".into();
    diagnostics.insert(0, other);
    let beam = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_confirmations
        .get_mut(&BEAM)
        .unwrap();
    set_shear(beam, "-200".into());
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
