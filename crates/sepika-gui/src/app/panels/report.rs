use super::*;
use std::sync::Arc;
use std::thread::JoinHandle;

#[derive(Default)]
pub(in crate::app) struct Export {
    format: ReportFormat,
    print: PrintOptions,
    requirement: String,
    task: Option<JoinHandle<Result<Option<Preview>, String>>>,
    preview: Option<Preview>,
}

struct Preview {
    output: Arc<ReportOutput>,
    zip: bool,
    page: usize,
    image: Option<(usize, egui::TextureHandle)>,
}

fn edit_info(ui: &mut egui::Ui, session: &mut Session, selected: &mut String) {
    ui.collapsing("表紙・設計者記述・別途資料", |ui| {
        ui.label("プロジェクトと一緒に保存します。計算結果の有効性は変わりません。");
        let mut info = session.calculation_report_info().clone();
        egui::Grid::new("report_cover")
            .num_columns(2)
            .show(ui, |ui| {
                for (name, value) in [
                    ("工事名称", &mut info.project),
                    ("建物・棟名称", &mut info.building),
                    ("建設地", &mut info.site),
                    ("構造設計者", &mut info.designer),
                    ("設計事務所", &mut info.office),
                    ("作成年月日", &mut info.date),
                    ("対象範囲", &mut info.scope),
                ] {
                    ui.label(name);
                    ui.text_edit_singleline(value);
                    ui.end_row();
                }
                ui.label("改訂番号");
                ui.add(egui::DragValue::new(&mut info.revision).range(1..=u32::MAX));
                ui.end_row();
            });
        ui.collapsing("建築物概要・計算方針・検討根拠", |ui| {
            for &(id, key, label) in sepika_app::app::ReportInfo::FIELDS {
                ui.label(format!("{id}　{label}"));
                let field = info.outline.entry(key.into()).or_default();
                ui.add(
                    egui::TextEdit::multiline(field)
                        .desired_rows(1)
                        .desired_width(f32::INFINITY),
                );
                if field.is_empty() {
                    info.outline.remove(key);
                }
            }
        });
        ui.strong("設計者記述");
        if selected.is_empty() {
            *selected = "C01".into();
        }
        egui::ComboBox::from_id_salt("report_requirement")
            .selected_text(selected.as_str())
            .show_ui(ui, |ui| {
                for (id, label) in
                    ReportRequirement::catalog().filter(|(id, _)| ReportRequirement::in_scope(id))
                {
                    let mark = if info.notes.contains_key(id) {
                        "記入済み　"
                    } else {
                        ""
                    };
                    ui.selectable_value(selected, id.to_string(), format!("{mark}{id}　{label}"));
                }
            });
        if let Some((_, description)) = ReportRequirement::catalog().find(|(id, _)| id == selected)
        {
            ui.label(description);
        }
        let note = info.notes.entry(selected.clone()).or_default();
        ui.add(
            egui::TextEdit::multiline(note)
                .desired_rows(3)
                .desired_width(f32::INFINITY),
        );
        if note.is_empty() {
            info.notes.remove(selected);
        }
        ui.strong("適用条件の確認記録");
        ui.label(
            "適用条件の判断だけを記録します。入力・結果・ルートの変更後は再確認してください。",
        );
        let reviews = info.reviews.entry(selected.clone()).or_default();
        for (axis, v) in ["X", "Y"].into_iter().zip(reviews.iter_mut()) {
            ui.push_id((selected.as_str(), axis), |ui| {
                ui.strong(format!("{axis}方向"));
                let before = v.clone();
                ui.checkbox(&mut v.outside, "この計画では該当なし");
                for (name, field) in [
                    ("判断根拠", &mut v.reason),
                    ("確認者", &mut v.reviewer),
                    ("確認日", &mut v.date),
                ] {
                    ui.horizontal(|ui| {
                        ui.label(name);
                        ui.text_edit_singleline(field);
                    });
                }
                if *v != before {
                    v.revision = None;
                }
                let mut checked = v.revision == Some(info.revision) && v.complete();
                if ui
                    .add_enabled(
                        v.complete(),
                        egui::Checkbox::new(&mut checked, "この改訂の適用条件を確認"),
                    )
                    .changed()
                {
                    v.revision = checked.then_some(info.revision);
                }
            });
        }
        if reviews.iter().all(|r| *r == RequirementReview::default()) {
            info.reviews.remove(selected);
        }
        ui.collapsing("荷重ケース別の採用根拠", |ui| {
            use sepika_app::app::LoadBasis;
            let cases = &session.state().model.load_cases;
            for case in cases {
                let id = case.id.0;
                ui.push_id(id, |ui| {
                    ui.strong(format!("#{} {}", id, case.name));
                    let mut b = info.load_bases.get(&id).cloned().unwrap_or_default();
                    let stale = !b.case_digest.is_empty() && !b.matches(case);
                    ui.horizontal_wrapped(|ui| {
                        for (label, field, choices) in [
                            ("由来", &mut b.origin, LoadBasis::ORIGINS),
                            ("その他荷重の区分", &mut b.category, LoadBasis::CATEGORIES),
                        ] {
                            egui::ComboBox::from_label(label)
                                .selected_text(field.as_str())
                                .show_ui(ui, |ui| {
                                    for &choice in choices {
                                        ui.selectable_value(
                                            field,
                                            choice.into(),
                                            if choice.is_empty() {
                                                "未指定"
                                            } else {
                                                choice
                                            },
                                        );
                                    }
                                });
                        }
                    });
                    ui.label("採用条件・算出方法");
                    ui.text_edit_multiline(&mut b.condition);
                    ui.label("出典・資料名・参照箇所");
                    ui.text_edit_singleline(&mut b.source);
                    if b.origin.is_empty()
                        && b.category.is_empty()
                        && b.condition.is_empty()
                        && b.source.is_empty()
                    {
                        info.load_bases.remove(&id);
                    } else {
                        if !stale
                            || ui
                                .button("荷重変更あり・現在の明細で根拠を再確認")
                                .clicked()
                        {
                            b.confirm(case);
                        }
                        info.load_bases.insert(id, b);
                    }
                });
            }
            info.load_bases.retain(|id, b| {
                cases.iter().any(|l| l.id.0 == *id)
                    || !ui
                        .button(format!("対応ケースなし #{} {} の記述を削除", id, b.source))
                        .clicked()
            });
        });
        ui.strong("別途資料索引");
        ui.label("資料本体は添付されません。確認済みは資料の確認状況だけを示します。");
        let mut remove = None;
        for (i, m) in info.materials.iter_mut().enumerate() {
            let before = m.clone();
            ui.push_id(i, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(format!("資料 {}", i + 1));
                    egui::ComboBox::from_id_salt("requirement")
                        .selected_text(if m.requirement.is_empty() {
                            "共通"
                        } else {
                            m.requirement.as_str()
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut m.requirement, String::new(), "共通");
                            for (id, label) in ReportRequirement::catalog()
                                .filter(|(id, _)| ReportRequirement::in_scope(id))
                            {
                                ui.selectable_value(
                                    &mut m.requirement,
                                    id.to_string(),
                                    format!("{id}　{label}"),
                                );
                            }
                        });
                    if ui.button("索引から削除").clicked() {
                        remove = Some(i);
                    }
                });
                egui::Grid::new(("report_material", i))
                    .num_columns(2)
                    .show(ui, |ui| {
                        for (label, field) in [
                            ("資料名", &mut m.title),
                            ("版", &mut m.edition),
                            ("担当者", &mut m.author),
                            ("掲載先", &mut m.location),
                            ("対象部位・荷重・方向", &mut m.target),
                            ("確認者", &mut m.reviewer),
                            ("確認日", &mut m.reviewed_on),
                        ] {
                            ui.label(label);
                            ui.text_edit_singleline(field);
                            ui.end_row();
                        }
                    });
                if before != *m {
                    m.reviewed = false;
                }
                ui.checkbox(&mut m.reviewed, "確認済み");
            });
        }
        if let Some(i) = remove {
            info.materials.remove(i);
        }
        if ui.button("別途資料を追加").clicked() {
            info.materials.push(ReportMaterial::default());
        }
        if &info != session.calculation_report_info() {
            if let Err(e) = session.set_calculation_report_info(info) {
                session.report_error(e);
            }
        }
    });
}

fn destination(zip: bool) -> Option<std::path::PathBuf> {
    let ext = if zip { "zip" } else { "pdf" };
    rfd::FileDialog::new()
        .add_filter("計算書", &[ext])
        .set_file_name(format!("calculation-report.{ext}"))
        .save_file()
}

impl Export {
    fn start(
        &mut self,
        session: &mut Session,
        job: impl FnOnce() -> Result<Option<Preview>, String> + Send + 'static,
    ) {
        match std::thread::Builder::new()
            .name("report".into())
            .stack_size(8 * 1024 * 1024)
            .spawn(job)
        {
            Ok(handle) => self.task = Some(handle),
            Err(e) => session.report_error(format!("計算書の生成を開始できません　{e}")),
        }
    }

    pub(in crate::app) fn poll(&mut self, session: &mut Session, ctx: &egui::Context) {
        if let Some(handle) = self.task.take() {
            if handle.is_finished() {
                match handle
                    .join()
                    .unwrap_or_else(|_| Err("計算書の生成が中断されました".into()))
                {
                    Ok(Some(p)) => self.preview = Some(p),
                    Ok(None) => session.report_info("計算書を保存しました"),
                    Err(e) => session.report_error(format!("計算書を出力できません　{e}")),
                }
            } else {
                self.task = Some(handle);
                ctx.request_repaint_after(std::time::Duration::from_millis(100));
            }
        }
        let Some(p) = self.preview.as_mut() else {
            return;
        };
        let mut open = true;
        let mut save = None;
        egui::Window::new("PDF プレビュー")
            .open(&mut open)
            .default_size([660., 760.])
            .resizable(true)
            .show(ctx, |ui| {
                ui.label("生成開始時点の紙面です。その後の変更を反映するには再生成してください。");
                let count = p.output.page_count();
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(p.page > 1, egui::Button::new("前頁"))
                        .clicked()
                    {
                        p.page -= 1;
                    }
                    ui.add(egui::DragValue::new(&mut p.page).range(1..=count));
                    ui.label(format!("/ {count} 頁"));
                    if ui
                        .add_enabled(p.page < count, egui::Button::new("次頁"))
                        .clicked()
                    {
                        p.page += 1;
                    }
                    if ui
                        .add_enabled(self.task.is_none(), egui::Button::new("この版を保存…"))
                        .clicked()
                    {
                        if let Some(path) = destination(p.zip) {
                            save = Some((p.output.clone(), path));
                        }
                    }
                });
                if !matches!(&p.image,Some((n,_)) if *n==p.page) {
                    match page_image(&p.output, p.page) {
                        Ok(image) => {
                            p.image = Some((
                                p.page,
                                ctx.load_texture("report-page", image, Default::default()),
                            ))
                        }
                        Err(e) => {
                            ui.label(e);
                            return;
                        }
                    }
                }
                if let Some((_, texture)) = &p.image {
                    egui::ScrollArea::both()
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            let width = ui.available_width().max(510.);
                            let size = texture.size_vec2() * (width / texture.size_vec2().x);
                            ui.image((texture.id(), size));
                        });
                }
            });
        if !open {
            self.preview = None;
        }
        if let Some((output, path)) = save {
            self.start(session, move || {
                output.save(&path)?;
                Ok(None)
            });
        }
    }

    pub(super) fn controls(
        &mut self,
        ui: &mut egui::Ui,
        session: &mut Session,
        options: ReportOptions,
    ) {
        edit_info(ui, session, &mut self.requirement);
        ui.horizontal_wrapped(|ui| {
            ui.label("出力形式");
            for (v, name) in [
                (ReportFormat::Electronic, "電子計算書"),
                (ReportFormat::Pdf, "PDF"),
                (ReportFormat::Combined, "電子計算書＋PDF"),
            ] {
                ui.selectable_value(&mut self.format, v, name);
            }
        });
        let pdf = self.format != ReportFormat::Electronic;
        if pdf {
            ui.horizontal_wrapped(|ui| {
                ui.label("用紙");
                ui.selectable_value(&mut self.print.a3, false, "A4");
                ui.selectable_value(&mut self.print.a3, true, "A3");
                ui.checkbox(&mut self.print.binding_margin, "左余白を広げる");
                let mut split = self.print.pages_per_volume.is_some();
                if ui.checkbox(&mut split, "分冊").changed() {
                    self.print.pages_per_volume = if split {
                        std::num::NonZeroUsize::new(100)
                    } else {
                        None
                    };
                }
                if let Some(n) = self.print.pages_per_volume {
                    let mut limit = n.get();
                    ui.add(
                        egui::DragValue::new(&mut limit)
                            .range(1..=10000)
                            .suffix(" 頁／巻"),
                    );
                    self.print.pages_per_volume = std::num::NonZeroUsize::new(limit);
                }
            });
        }
        let zip = self.format.is_zip(self.print);
        ui.label(if !zip {
            "確認用の抜粋を PDF に保存します。"
        } else if self.format == ReportFormat::Pdf {
            "各巻の PDF と掲載ページ索引を ZIP に保存します。"
        } else {
            "ZIP を展開後に index.html を開いてください。"
        });
        ui.label("未算定・未検定の項目は補いません。");
        if self.task.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("計算書を出力中です");
            });
            return;
        }
        ui.horizontal_wrapped(|ui| {
            let preview = pdf && ui.button("PDF プレビュー").clicked();
            let path = if preview {
                None
            } else if ui
                .button(if zip {
                    "計算書を保存…（ZIP）"
                } else {
                    "計算書を保存…（PDF）"
                })
                .clicked()
            {
                destination(zip)
            } else {
                None
            };
            if !preview && path.is_none() {
                return;
            }
            match session.report_snapshot(options, self.format, self.print) {
                Ok(snapshot) => {
                    self.start(session, move || {
                        let output = snapshot.generate()?;
                        if let Some(path) = path {
                            output.save(&path)?;
                            Ok(None)
                        } else {
                            Ok(Some(Preview {
                                output: Arc::new(output),
                                zip,
                                page: 1,
                                image: None,
                            }))
                        }
                    });
                    ui.ctx().request_repaint();
                }
                Err(e) => session.report_error(format!("計算書の準備に失敗しました　{e}")),
            }
        });
    }
}

fn page_image(output: &ReportOutput, page: usize) -> Result<egui::ColorImage, String> {
    let svg = output.preview_svg(page).ok_or("該当する頁がありません")?;
    egui_extras::image::load_svg_bytes_with_size(
        svg.as_bytes(),
        egui::load::SizeHint::Size {
            width: 1440,
            height: 2048,
            maintain_aspect_ratio: true,
        },
        &Default::default(),
    )
    .map_err(|e| format!("紙面を表示できません　{e}"))
}

pub(super) fn preview(ui: &mut egui::Ui, rows: &[ReportRequirement]) {
    ui.label("確認時点の記録です。入力・結果の変更後は再度確認してください。保存には保存時点の記録を使います。");
    let missing = rows.iter().filter(|r| r.needs_review()).count();
    ui.label(format!(
        "記載事項 {} 項目　不足・判定NG・要確認 {missing} 項目",
        rows.iter().filter(|r| r.in_scope).count()
    ));
    egui::ScrollArea::vertical()
        .id_salt("report_requirements")
        .max_height(280.)
        .show(ui, |ui| {
            for item in rows.iter().filter(|r| r.in_scope) {
                let title = format!(
                    "{}　X {} ／ Y {}　{}",
                    item.id,
                    item.x.description(),
                    item.y.description(),
                    item.description
                );
                egui::CollapsingHeader::new(title)
                    .id_salt(item.id)
                    .show(ui, |ui| {
                        ui.label(item.review);
                        for (dir, row) in [("X", &item.x), ("Y", &item.y)] {
                            let route = if row.in_route.is_none() {
                                "適用未確認　"
                            } else {
                                ""
                            };
                            ui.strong(format!("{dir}方向　{route}{}", row.description()));
                            for gap in &row.gaps {
                                ui.label(gap);
                            }
                            for d in &row.details {
                                ui.label(format!(
                                    "{}　{}　{}　{}",
                                    d.status,
                                    d.target,
                                    d.element,
                                    d.description()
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
        rows.iter()
            .find(|r| r.id == "C32")
            .unwrap()
            .x
            .details
            .iter()
            .find(|d| d.element == "断面検定比図")
            .unwrap()
            .status,
        "未検定"
    );
    assert!(app.session.state().scoped.results.is_none());
}

#[test]
fn 未実行の入力でプレビューの先頭頁を表示し電子版を単独で選べる() {
    let session = Session::default();
    let output = session
        .report_snapshot(
            ReportOptions::default(),
            ReportFormat::Pdf,
            PrintOptions::default(),
        )
        .unwrap()
        .generate()
        .unwrap();
    let image = page_image(&output, 1).unwrap();
    assert!(image.width() > 800 && image.height() > image.width());
    assert!(image.pixels.iter().any(|p| p.r() < 100 && p.a() > 200));
    assert!(session.state().scoped.results.is_none());
    let print = PrintOptions::default();
    assert!(ReportFormat::Electronic.is_zip(print));
    assert!(!ReportFormat::Pdf.is_zip(print));
    assert!(ReportFormat::Combined.is_zip(print));
    assert!(ReportFormat::Pdf.is_zip(PrintOptions {
        pages_per_volume: std::num::NonZeroUsize::new(100),
        ..print
    }));
}
