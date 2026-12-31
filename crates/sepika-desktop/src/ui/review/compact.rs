use super::*;
use sepika_app::app::frame_review::{PreparedSeismic, drift_target};

const PER_PAGE: usize = 8;

impl Panel {
    pub(in crate::ui) fn compact_scroll_key(&self) -> (&'static str, usize) {
        if let Some(weights) = &self.weights {
            ("mobile-weight", weights.view as usize)
        } else if self.seismic.is_some() {
            ("mobile-seismic", self.page as usize)
        } else {
            ("mobile-diagnostics", self.offset)
        }
    }
}

impl Controls<'_, '_> {
    fn review_button(&self, label: &str, cmd: Cmd, on: bool) -> Div {
        self.panel_button(label, Action::Review(cmd), on)
            .when(!on, |d| d.bg(rgb(self.c.rail)))
    }
    pub(in crate::ui) fn compact_review(&self, sh: &Shell, h: f32) -> Div {
        let panel = &sh.review;
        let report = self.s.project.review.as_ref();
        let mm = report.map_or(1., |r| r.search_mm);
        let mut area = div().flex().flex_col().gap(px(7.));
        if sh.loading {
            return area.child("処理中…");
        }
        if let Some(form) = &panel.conditions {
            return self.condition_rows(form);
        }
        if let Some(index) = &panel.weights
            && let Some(result) = report.and_then(|r| r.weights.as_ref())
        {
            return self.weight_rows(result, index, h);
        }
        if let Some(dir) = panel.seismic
            && let Some(result) = report.and_then(|r| r.seismic.as_ref())
        {
            area = area.child(
                row()
                    .gap(px(6.))
                    .child(self.review_button("診断に戻る", Cmd::Seismic(None), false))
                    .child(self.review_button("地震力条件", Cmd::Conditions, false)),
            );
            return match result {
                Ok(data) => area.child(self.compact_stories(data, panel, dir)),
                Err(reason) => area
                    .child(bold("標準 EX・EY　未算定").text_color(rgb(HOT)))
                    .child(reason.clone()),
            };
        }
        area = area.child(bold("モデル診断・層応答")).child(
            row()
                .flex_wrap()
                .gap(px(4.))
                .child(self.review_button("全体チェック", Cmd::All(mm), false))
                .child(self.review_button("選択材", Cmd::Selected(mm), false))
                .child(self.review_button("準備計算", Cmd::Prepare(mm), false))
                .child(self.review_button("層応答", Cmd::Response, false)),
        );
        let Some(report) = report else {
            return area.child("全体または選択した柱・梁・ブレースの接続を確認します。準備計算後に階重量・地震力を表示できます。");
        };
        area = area.child(
            div()
                .bg(rgb(self.c.mint))
                .p(px(6.))
                .child(panel.summary.clone()),
        );
        if self.s.project.prepared().is_some() {
            let on = self.s.prepared().is_some();
            area = area.child(
                row()
                    .flex_wrap()
                    .child(self.panel_button(
                        "準備後のモデル",
                        Action::Layer(if on { Layer::Input } else { Layer::Prepared }),
                        on,
                    ))
                    .when(report.weights.is_some(), |d| {
                        d.child(self.review_button(
                            "重量内訳",
                            Cmd::Weights(WeightView::Floors),
                            false,
                        ))
                    })
                    .when(report.seismic.is_some(), |d| {
                        d.child(self.review_button(
                            "階重量・地震力",
                            Cmd::Seismic(Some(SeismicDir::X)),
                            false,
                        ))
                    }),
            );
        }
        let mut stages = row().flex_wrap().child(self.review_button(
            "全工程",
            Cmd::Stage(None),
            panel.stage.is_none(),
        ));
        for stage in [Stage::Input, Stage::Connection, Stage::Preparation] {
            stages = stages.child(self.review_button(
                stage_label(stage),
                Cmd::Stage(Some(stage)),
                panel.stage == Some(stage),
            ));
        }
        let mut levels = row().flex_wrap().child(self.review_button(
            "全件",
            Cmd::Level(None),
            panel.level.is_none(),
        ));
        for severity in [
            DiagSeverity::Error,
            DiagSeverity::Warning,
            DiagSeverity::Info,
        ] {
            levels = levels.child(self.review_button(
                severity_label(severity),
                Cmd::Level(Some(severity)),
                panel.level == Some(severity),
            ));
        }
        area = area.child(stages).child(levels);
        if panel.rows.is_empty() {
            return area.child("表示する診断はありません");
        }
        let page = || {
            let mut nav = row().gap(px(6.)).child(format!(
                "{}～{} / {} 件",
                panel.offset + 1,
                (panel.offset + PER_PAGE).min(panel.rows.len()),
                panel.rows.len()
            ));
            for (label, offset) in [
                ("前へ", panel.offset.checked_sub(PER_PAGE)),
                ("次へ", Some(panel.offset + PER_PAGE)),
            ] {
                if let Some(offset) = offset.filter(|&i| i < panel.rows.len()) {
                    nav = nav.child(
                        row()
                            .h(px(42.))
                            .px(px(10.))
                            .bg(rgb(self.c.rail))
                            .child(label)
                            .on_mouse_down(
                                MouseButton::Left,
                                self.cx.listener(move |sh, _: &MouseDownEvent, _, cx| {
                                    if offset < sh.review.rows.len() {
                                        sh.review.offset = offset;
                                        cx.notify();
                                    }
                                }),
                            ),
                    );
                }
            }
            nav
        };
        area = area.child(page());
        for &index in panel.rows.iter().skip(panel.offset).take(PER_PAGE) {
            let f = &report.findings[index];
            let active = panel.active == Some(index);
            let mut card = div()
                .p(px(8.))
                .bg(rgb(if active { self.c.mint } else { self.c.rail }))
                .child(
                    bold(format!(
                        "{}　{}",
                        severity_label(f.severity),
                        stage_label(f.stage)
                    ))
                    .text_color(rgb(if f.severity == DiagSeverity::Info {
                        self.c.accent
                    } else {
                        HOT
                    })),
                )
                .child(f.message.clone());
            if let Some(m) = f.members.first().and_then(|id| {
                self.s
                    .project
                    .members
                    .iter()
                    .find(|m| m.element == Some(id.index()))
            }) {
                card = card.child(format!(
                    "{}　{}　{}",
                    self.s.project.story(m),
                    self.s.project.grid(m),
                    self.s.project.member_label(m)
                ));
            }
            area = area.child(
                card.child(
                    row()
                        .flex_wrap()
                        .when(
                            !f.members.is_empty() || f.wall.is_some() || f.node.is_some(),
                            |d| d.child(self.review_button("図で確認", Cmd::Locate(index), active)),
                        )
                        .child(self.panel_button(
                            "問合せ",
                            Action::Contact(contact::Source::Diagnostic(index)),
                            false,
                        )),
                ),
            );
        }
        area.when(panel.rows.len() > PER_PAGE, |d| d.child(page()))
    }

    fn compact_stories(&self, data: &PreparedSeismic, panel: &Panel, dir: SeismicDir) -> Div {
        let response = panel.show_response();
        let mut area = div()
            .flex()
            .flex_col()
            .gap(px(6.))
            .child(
                row()
                    .flex_wrap()
                    .child(self.review_button("階重量・地震力", Cmd::Page(Page::Layers), !response))
                    .child(self.review_button("層応答", Cmd::Response, response))
                    .child(self.review_button(
                        "EX",
                        Cmd::Seismic(Some(SeismicDir::X)),
                        dir == SeismicDir::X,
                    ))
                    .child(self.review_button(
                        "EY",
                        Cmd::Seismic(Some(SeismicDir::Y)),
                        dir == SeismicDir::Y,
                    )),
            )
            .child(format!("標準 E{dir:?}　{}", seismic::summary(data)));
        let rows = if response {
            match data.response(dir) {
                Some(Ok(rows)) => Some(rows),
                Some(Err(reason)) => {
                    return area
                        .child(bold("層応答　未算定").text_color(rgb(HOT)))
                        .child(reason.to_owned());
                }
                None => return area.child("層応答　未計算"),
            }
        } else {
            None
        };
        area = area.child(if response {
            "層を選ぶと最大層間変位の位置を伏図に表示します。"
        } else {
            "上端床を選ぶと載荷位置を伏図に表示します。手は階重量の直接指定です。"
        });
        for (i, floor) in data.floors.iter().enumerate().rev() {
            let level = floor.top.index();
            let active = level == self.s.level;
            let [
                story,
                name,
                auto,
                weight,
                total,
                alpha,
                ai,
                ci,
                qi,
                pi,
                coord,
            ] = seismic::values(data, i, dir);
            let mut card = div()
                .p(px(8.))
                .bg(rgb(if active { self.c.mint } else { self.c.rail }))
                .child(bold(format!("{story}　上端床 {name}")))
                .child(format!("Qi {qi} kN　Pi {pi} kN"));
            let target = if let Some(rows) = rows {
                let r = &rows[i];
                if let Ok(Some(d)) = &r.record.drift {
                    card = card.child(bold(format!(
                        "層間変形角　{}",
                        response::angle_text(d.angle)
                    )));
                }
                card = card
                    .child(format!("階高 {} mm", seismic::numeric(r.record.height_mm)))
                    .child(response::detail("", r));
                drift_target(r).map(|(_, target)| target)
            } else {
                let axis = if dir == SeismicDir::X { "Y" } else { "X" };
                card = card
                    .child(format!(
                        "重量（kN） 自動 {auto} ／ 採用 {weight} ／ 累積 {total}"
                    ))
                    .child(format!("α {alpha}　Ai {ai}　Ci / K {ci}"))
                    .child(format!("合力 {axis}（m） {coord}"));
                if let Err(reason) = &floor.resultants[usize::from(dir == SeismicDir::Y)] {
                    card = card.child(div().text_color(rgb(HOT)).child(reason.clone()));
                }
                None
            };
            area = area.child(card.cursor_pointer().on_mouse_down(
                MouseButton::Left,
                self.cx.listener(move |sh, _: &MouseDownEvent, _, cx| {
                    if !sh.loading {
                        sh.show_drift_target(level, target, cx);
                    }
                }),
            ));
        }
        area
    }
}
