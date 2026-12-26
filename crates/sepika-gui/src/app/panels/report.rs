use super::ReportRequirement;

pub(super) fn preview(ui: &mut egui::Ui, rows: &[ReportRequirement]) {
    ui.label("確認時点の記録です。入力・結果の変更後は再度確認してください。保存には保存時点の記録を使います。");
    let missing = rows
        .iter()
        .filter(|r| !r.x.gaps.is_empty() || !r.y.gaps.is_empty())
        .count();
    ui.label(format!(
        "記載事項 {} 項目　不足・要確認 {missing} 項目（適用条件は設計者確認待ち）",
        rows.len()
    ));
    egui::ScrollArea::vertical()
        .id_salt("report_requirements")
        .max_height(280.)
        .show(ui, |ui| {
            for item in rows {
                let title = format!(
                    "{}　X {} ／ Y {}　{}",
                    item.id, item.x.status, item.y.status, item.description
                );
                egui::CollapsingHeader::new(title)
                    .id_salt(item.id)
                    .show(ui, |ui| {
                        for (dir, row) in [("X", &item.x), ("Y", &item.y)] {
                            let route = if row.in_route.is_none() {
                                "適用未確認　"
                            } else {
                                ""
                            };
                            ui.strong(format!("{dir}方向　{route}{}", row.status));
                            for gap in &row.gaps {
                                ui.label(gap);
                            }
                            for d in &row.details {
                                ui.label(format!(
                                    "{}　{}　{}　{}",
                                    d.status, d.target, d.element, d.reason
                                ));
                            }
                        }
                    });
            }
        });
}

#[test]
fn 記載状況を確認しても未実行のモデルに解析結果を作らない() {
    let mut app = super::App::default();
    let ctx = egui::Context::default();
    let mut draw = |events| {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1200., 900.),
                )),
                events,
                ..Default::default()
            },
            |ui| app.report_tab_panel(ui),
        )
    };
    let output = draw(vec![]);
    let pos = output
        .shapes
        .iter()
        .find_map(|s| match &s.shape {
            egui::Shape::Text(t) if t.galley.job.text == "記載状況を確認・更新" => {
                Some(t.pos + t.galley.size() / 2.)
            }
            _ => None,
        })
        .unwrap();
    for pressed in [true, false] {
        draw(vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: Default::default(),
            },
        ]);
    }
    let rows = app.ui.scoped.report_preview.as_ref().unwrap();
    assert_eq!(rows.len(), 65);
    assert_eq!(
        rows.iter().find(|r| r.id == "C32").unwrap().x.details[0].status,
        "未検定"
    );
    assert!(app.session.state().scoped.results.is_none());
}
