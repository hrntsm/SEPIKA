use super::*;
use sepika_app::analysis::SeismicDir;
#[cfg(target_arch = "wasm32")]
mod compact;
mod conditions;
pub(super) use conditions::Change;
mod response;
pub(super) mod seismic;
use seismic::Page;
mod weights;
use sepika_app::app::frame_review::{Correction, Finding, FrameReview, ReviewMode, Stage};
use std::collections::BTreeSet;
use weights::WeightView;

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Cmd {
    All(f64),
    Selected(f64),
    Prepare(f64),
    Stage(Option<Stage>),
    Level(Option<DiagSeverity>),
    Locate(usize),
    Fix(usize),
    Batch,
    Seismic(Option<SeismicDir>),
    Response,
    Conditions,
    Change(Change),
    Page(Page),
    Weights(WeightView),
}

pub(super) fn parse_command(raw: &str) -> Option<Cmd> {
    let mut words = raw.split_whitespace();
    let op = words.next()?.to_lowercase();
    if matches!(op.as_str(), "seismic" | "地震力条件") {
        return words.next().is_none().then_some(Cmd::Conditions);
    }
    if matches!(op.as_str(), "response" | "層応答") {
        return words.next().is_none().then_some(Cmd::Response);
    }
    let mm = words.next().unwrap_or("1").parse::<f64>().ok()?;
    if !mm.is_finite() || mm <= 0. || words.next().is_some() {
        return None;
    }
    match op.as_str() {
        "inspect" | "全体チェック" => Some(Cmd::All(mm)),
        "inspectsel" | "接続確認" => Some(Cmd::Selected(mm)),
        "prepare" | "準備計算" => Some(Cmd::Prepare(mm)),
        _ => None,
    }
}

#[derive(Default)]
pub(super) struct Panel {
    stage: Option<Stage>,
    level: Option<DiagSeverity>,
    active: Option<usize>,
    rows: Vec<usize>,
    #[cfg(target_arch = "wasm32")]
    offset: usize,
    summary: String,
    pub(super) seismic: Option<SeismicDir>,
    conditions: Option<conditions::Form>,
    before: Option<seismic::Before>,
    page: Page,
    weights: Option<weights::Index>,
    scroll: gpui::UniformListScrollHandle,
}

impl Panel {
    pub(super) fn editing_conditions(&self) -> bool {
        self.conditions.is_some()
    }
    fn filter(&mut self, r: &FrameReview) {
        #[cfg(target_arch = "wasm32")]
        {
            self.offset = 0;
        }
        self.active = None;
        self.scroll = Default::default();
        self.rows = r
            .findings
            .iter()
            .enumerate()
            .filter_map(|(i, f)| {
                (self.stage.is_none_or(|x| x == f.stage)
                    && self.level.is_none_or(|x| x == f.severity))
                .then_some(i)
            })
            .collect();
    }

    pub(super) fn show_findings(&mut self) {
        self.weights = None;
        self.seismic = None;
        self.active = None;
        self.page = Page::Layers;
    }
    pub(super) fn show_response(&self) -> bool {
        self.page == Page::Response
    }

    pub(super) fn marker(&self, s: &State, view: View) -> Option<[f64; 3]> {
        let p = &s.project;
        let f = p.review.as_ref()?.findings.get(self.active?)?;
        if view != View::Orbit && !s.selection.iter().any(|&i| s.visible(&p.members[i], view)) {
            return None;
        }
        p.topology.nodes_mm.get(f.node?.index()).copied()
    }
}

fn targets(p: &Project, f: &Finding) -> Vec<usize> {
    p.members
        .iter()
        .enumerate()
        .filter_map(|(i, m)| {
            let related = m.element.is_some_and(|j| {
                f.members.iter().any(|id| id.index() == j)
                    || f.members.is_empty()
                        && f.node
                            .is_some_and(|n| p.model().elements[j].nodes.contains(&n))
            });
            (related || m.wall.is_some() && m.wall == f.wall).then_some(i)
        })
        .collect()
}

impl Shell {
    fn start_review(
        &mut self,
        cmd: Cmd,
        mm: f64,
        recheck: Option<(SeismicDir, Option<seismic::Before>)>,
        cx: &mut Context<Self>,
    ) {
        let s = &mut self.state;
        s.dock = Dock::Review;
        s.expanded = false;
        let selected = matches!(cmd, Cmd::Selected(_));
        let scope = selected.then(|| {
            s.selection
                .iter()
                .filter_map(|&i| {
                    let j = s.project.members[i].element?;
                    Some(s.project.model().elements[j].id)
                })
                .collect::<BTreeSet<_>>()
        });
        if scope.as_ref().is_some_and(BTreeSet::is_empty) {
            self.log("柱・梁・ブレースを選択してください".into());
            return;
        }
        let revision = crate::editing::batch::revision(s);
        let solving = cmd == Cmd::Response;
        let mode = match cmd {
            Cmd::Prepare(_) => ReviewMode::Prepare,
            Cmd::Response => ReviewMode::StoryResponse,
            _ => ReviewMode::Inspect,
        };
        let work = s.project.session.review_task(scope, mm, mode);
        self.loading = true;
        self.log(
            if solving {
                "標準 EX・EY の層応答を計算中…"
            } else {
                "モデルの接続を確認中…"
            }
            .into(),
        );
        let task = cx.background_executor().spawn(async move { work() });
        cx.spawn(async move |this, cx| {
            let report = task.await;
            let _ = this.update(cx, |shell, cx| {
                shell.loading = false;
                if revision != crate::editing::batch::revision(&shell.state) {
                    shell.log("入力変更のため再確認してください".into());
                } else {
                    let label = if selected { "選択材" } else { "全体" };
                    let [e, w, i] = report.counts();
                    let prep = match &report.prepared {
                        Some(Ok(frame)) => {
                            let (n, k) = frame.mesh_counts();
                            let note = if solving { "" } else { "（未求解）" };
                            format!("準備完了　{n} 節点・{k} 区間{note}")
                        }
                        Some(Err(_)) => "準備計算停止".into(),
                        None => format!(
                            "生成 {} 節点・{} 区間（準備計算未実行）",
                            report.nodes, report.segments
                        ),
                    };
                    let summary =
                        format!("{label}　探索 {mm} mm　Error {e}　Warn {w}　Info {i}　{prep}");
                    shell.log(summary.clone());
                    shell.review = Panel {
                        summary,
                        ..Default::default()
                    };
                    shell.review.filter(&report);
                    shell.state.commit_pick();
                    shell.state.mpc = None;
                    shell.state.project.review = Some(report);
                    shell.sheets.clear();
                    if let Some((dir, before)) = recheck
                        && let Some(result) = shell
                            .state
                            .project
                            .review
                            .as_ref()
                            .and_then(|r| r.seismic.as_ref())
                    {
                        match result {
                            Ok(current) => {
                                shell.review.before = before.filter(|old| old.matches(current));
                                if solving {
                                    shell.review.page = Page::Response;
                                } else if shell.review.before.is_some() {
                                    shell.review.page = Page::Compare;
                                }
                            }
                            Err(reason) => shell.log(format!("標準 EX・EY　未算定　{reason}")),
                        }
                        shell.review_action(Cmd::Seismic(Some(dir)), cx);
                    }
                }
                shell.dirty = true;
                cx.notify();
            });
        })
        .detach();
    }

    fn view_seismic_floor(&mut self, level: usize, cx: &mut Context<Self>) {
        #[cfg(target_arch = "wasm32")]
        if self.mobile.active {
            self.state.view = View::Plan;
        }
        self.run(Action::Layer(Layer::Prepared), cx);
        self.run(Action::Level(level), cx);
    }

    pub(super) fn review_action(&mut self, cmd: Cmd, cx: &mut Context<Self>) {
        if self.editor.in_progress() {
            self.log("編集中の操作を確定または取消してから確認してください".into());
            cx.notify();
            return;
        }
        self.editor = Editor::default();
        self.command.clear();
        self.state.commit_pick();
        self.dirty = true;
        cx.notify();
        if let Cmd::All(mm) | Cmd::Selected(mm) | Cmd::Prepare(mm) = cmd {
            self.start_review(cmd, mm, None, cx);
            return;
        }
        if cmd == Cmd::Response {
            let report = self.state.project.review.as_ref();
            let dir = self.review.seismic.unwrap_or(SeismicDir::X);
            let data = report.and_then(|r| r.seismic.as_ref()?.as_ref().ok());
            if data.and_then(|d| d.response(dir)).is_some() {
                self.review.page = Page::Response;
                self.state.dock = Dock::Review;
                self.review_action(Cmd::Seismic(Some(dir)), cx);
            } else {
                let mm = report.map_or(1., |r| r.search_mm);
                let before = data.and_then(|_| self.review.before.take());
                self.start_review(cmd, mm, Some((dir, before)), cx);
            }
            return;
        }
        if cmd == Cmd::Conditions {
            self.open_conditions();
            return;
        }
        let s = &mut self.state;
        let Some(report) = &s.project.review else {
            return;
        };
        if let Cmd::Weights(view) = cmd {
            self.review.seismic = None;
            self.review.page = Page::Layers;
            self.review.active = None;
            self.review
                .weights
                .get_or_insert_with(|| weights::Index::new(&s.project))
                .view = view;
            if report.weights.as_ref().is_some_and(Result::is_ok) {
                let level = s.level;
                self.view_seismic_floor(level, cx);
            }
            return;
        }
        if let Cmd::Seismic(dir) = cmd {
            if dir.is_none() {
                self.review.show_findings();
                return;
            }
            self.review.weights = None;
            self.review.seismic = dir;
            self.review.active = None;
            if let Some(dir) = dir
                && let Some(Ok(data)) = &report.seismic
            {
                let current = data
                    .floors
                    .iter()
                    .find(|f| f.top.index() == s.level)
                    .or_else(|| data.floors.first());
                if let Some(floor) = current {
                    let level = floor.top.index();
                    let hint = if self.review.show_response() {
                        match data.response(dir) {
                            Some(Ok(_)) => {
                                "層を選ぶと最大層間変位の位置を伏図に表示します".to_owned()
                            }
                            Some(Err(reason)) => format!("層応答を算定できません　{reason}"),
                            None => "層応答　未計算".to_owned(),
                        }
                    } else {
                        "層を選ぶと上端床の載荷先を伏図に表示します".to_owned()
                    };
                    self.view_seismic_floor(level, cx);
                    self.log(format!("標準 E{dir:?}　{hint}"));
                }
            }
            return;
        }
        if let Cmd::Page(page) = cmd {
            self.review.page = page;
            return;
        }
        let mm = report.search_mm;
        let mut ends = BTreeSet::new();
        if cmd == Cmd::Batch {
            let mut sources = BTreeSet::new();
            for &index in &self.review.rows {
                let f = &report.findings[index];
                if let Some(Correction::End(node)) = f.correction {
                    sources.insert(f.members[0].index());
                    ends.insert(node);
                }
            }
            if ends.is_empty() {
                self.log("表示中の行に一括修正できる未接続端がありません".into());
                return;
            }
            let ids = s
                .project
                .members
                .iter()
                .enumerate()
                .filter_map(|(i, m)| m.element.filter(|j| sources.contains(j)).map(|_| i))
                .collect::<Vec<_>>();
            s.select(ids, Selection::Replace);
        } else if let Cmd::Locate(index) | Cmd::Fix(index) = cmd {
            let Some(f) = report.findings.get(index) else {
                return;
            };
            let ids = targets(&s.project, f);
            let correction = f.correction;
            let text = diagnostic_text(f.severity, &f.message);
            self.review.active = Some(index);
            s.select(ids, Selection::Replace);
            s.hover = None;
            if let Some(i) = s.selected {
                s.locate(i);
                s.inspect = true;
                s.layer = Layer::Overlay;
                #[cfg(target_arch = "wasm32")]
                if self.mobile.active {
                    s.stage = 2;
                }
                s.expanded = false;
                if let Some(([w, h], _)) = self.last {
                    let panes = s.frame(w, h).panes;
                    #[cfg(target_arch = "wasm32")]
                    let panes = if self.mobile.active {
                        self.mobile.panes().to_vec()
                    } else {
                        panes
                    };
                    for (view, rect) in panes {
                        crate::scene::focus_selection(s, view, rect);
                    }
                }
            }
            self.sheets.clear();
            self.log(text);
            if cmd == Cmd::Locate(index) {
                return;
            }
            match correction {
                Some(Correction::End(node)) => {
                    ends.insert(node);
                }
                Some(other) => {
                    let tool = if let Correction::Position(i) = other {
                        Tool::Attachment(i)
                    } else {
                        Tool::Crossing
                    };
                    self.run(Action::Build(Build::Begin(tool)), cx);
                    return;
                }
                None => return,
            }
        } else {
            if let Cmd::Level(v) = cmd {
                self.review.level = v;
            }
            if let Cmd::Stage(v) = cmd {
                self.review.stage = v;
            }
            self.review.filter(report);
            return;
        }
        self.run(Action::Build(Build::Begin(Tool::Repair)), cx);
        self.command = mm.to_string();
        self.run(Action::Build(Build::Apply), cx);
        self.editor.repairs.retain(|r| ends.contains(&r.end.node));
        for r in &mut self.editor.repairs {
            r.checked = cmd != Cmd::Batch;
        }
    }
}

pub(super) fn stage_label(s: Stage) -> &'static str {
    match s {
        Stage::Input => "入力",
        Stage::Connection => "接続",
        Stage::Preparation => "準備計算",
    }
}

impl Controls<'_, '_> {
    pub(super) fn review_rows(&self, shell: &Shell, h: f32) -> Div {
        let panel = &shell.review;
        if let Some(form) = &panel.conditions {
            return self.condition_rows(form);
        }
        let button = |label, cmd, on| self.button(label, Action::Review(cmd), on);
        let report = self.s.project.review.as_ref();
        let mm = report.map_or(1., |r| r.search_mm);
        if let Some(index) = &panel.weights
            && let Some(data) = report.and_then(|r| r.weights.as_ref())
        {
            return self.weight_rows(data, index, h);
        }
        if let Some(dir) = panel.seismic
            && let Some(data) = report.and_then(|r| r.seismic.as_ref())
        {
            return self.seismic_rows(data, dir, panel, h);
        }
        let top = row()
            .h(px(30.))
            .child(button("全体チェック", Cmd::All(mm), false))
            .child(button("選択材", Cmd::Selected(mm), false))
            .child(button("準備計算", Cmd::Prepare(mm), false))
            .child(button("地震力条件", Cmd::Conditions, false))
            .when(self.s.project.prepared().is_some(), |d| {
                let on = self.s.prepared().is_some();
                d.child(self.button(
                    "準備後のモデル",
                    Action::Layer(if on { Layer::Input } else { Layer::Prepared }),
                    on,
                ))
                .child(button("重量内訳", Cmd::Weights(WeightView::Floors), false))
                .child(button(
                    "階重量・地震力",
                    Cmd::Seismic(Some(SeismicDir::X)),
                    false,
                ))
            })
            .child(div().flex_1().truncate().text_color(rgb(self.c.bar)).child(
                if report.is_some() {
                    panel.summary.clone()
                } else {
                    "未確認　inspect 5 で探索距離を 5 mm に変更".into()
                },
            ));
        let mut area = div().text_size(px(12.)).child(top);
        let Some(_) = report else {
            return area;
        };
        let mut filters =
            row()
                .h(px(30.))
                .child(button("全工程", Cmd::Stage(None), panel.stage.is_none()));
        for stage in [Stage::Input, Stage::Connection, Stage::Preparation] {
            filters = filters.child(button(
                stage_label(stage),
                Cmd::Stage(Some(stage)),
                panel.stage == Some(stage),
            ));
        }
        filters =
            filters
                .child("　")
                .child(button("全件", Cmd::Level(None), panel.level.is_none()));
        for (level, label) in [
            (DiagSeverity::Error, "Error"),
            (DiagSeverity::Warning, "Warn"),
            (DiagSeverity::Info, "Info"),
        ] {
            filters = filters.child(button(
                label,
                Cmd::Level(Some(level)),
                panel.level == Some(level),
            ));
        }
        area = area.child(
            filters
                .child(format!("　{} 件", panel.rows.len()))
                .child(spacer())
                .child(button("まとめて修正", Cmd::Batch, false)),
        );
        if panel.rows.is_empty() {
            return area.child("表示する診断はありません");
        }
        let owner = self.cx.entity();
        let c = self.c;
        area.child(
            gpui::uniform_list("frame-review", panel.rows.len(), move |range, _, cx| {
                let sh = owner.read(cx);
                range
                    .filter_map(|r| {
                        let index = *sh.review.rows.get(r)?;
                        let p = &sh.state.project;
                        let f = p.review.as_ref()?.findings.get(index)?;
                        let (label, color) = match f.severity {
                            DiagSeverity::Error => ("Error", 0xb82a21),
                            DiagSeverity::Warning => ("Warn", 0x985110),
                            DiagSeverity::Info => ("Info", c.accent),
                        };
                        let item = |a| {
                            let o = owner.clone();
                            row()
                                .h(px(26.))
                                .cursor_pointer()
                                .hover(move |d| d.bg(rgb(c.mint)))
                                .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                    o.update(cx, |sh, cx| sh.run(a, cx))
                                })
                        };
                        let location = f
                            .members
                            .first()
                            .and_then(|id| {
                                p.members
                                    .get(id.index())
                                    .filter(|m| m.element == Some(id.index()))
                                    .or_else(|| {
                                        p.members.iter().find(|m| m.element == Some(id.index()))
                                    })
                            })
                            .map(|m| format!("{} {}", p.story(m), p.grid(m)))
                            .unwrap_or_default();
                        let mut line = row()
                            .h(px(27.))
                            .w_full()
                            .border_b_1()
                            .border_color(rgb(c.line))
                            .when(sh.review.active == Some(index), |d| d.bg(rgb(c.mint)))
                            .child(
                                item(Action::Review(Cmd::Locate(index)))
                                    .flex_1()
                                    .overflow_hidden()
                                    .child(div().w(px(52.)).text_color(rgb(color)).child(label))
                                    .child(div().w(px(78.)).child(stage_label(f.stage)))
                                    .child(div().w(px(114.)).truncate().child(location))
                                    .child(div().flex_1().truncate().child(f.message.clone())),
                            );
                        line = line.child(
                            item(Action::Contact(contact::Source::Diagnostic(index)))
                                .px(px(8.))
                                .text_color(rgb(c.accent))
                                .child("問合せ"),
                        );
                        if f.correction.is_some() {
                            line = line.child(
                                item(Action::Review(Cmd::Fix(index)))
                                    .px(px(12.))
                                    .text_color(rgb(c.accent))
                                    .child("修正"),
                            );
                        }
                        Some(line)
                    })
                    .collect()
            })
            .track_scroll(&panel.scroll)
            .h(px((h - 62.).max(26.)))
            .w_full(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::editing::{frame, line, point_at};
    use sepika_app::ids::SectionId;

    #[test]
    fn 診断コマンドの探索距離は正の有限値だけを受け付ける() {
        assert!(parse_command("response") == Some(Cmd::Response));
        assert!(parse_command("層応答") == Some(Cmd::Response));
        assert!(parse_command("response 5").is_none());
        assert!(parse_command("準備計算") == Some(Cmd::Prepare(1.)));
        assert!(parse_command("inspect 4") == Some(Cmd::All(4.)));
        assert!(parse_command("inspectsel 0.5") == Some(Cmd::Selected(0.5)));
        for raw in [
            "inspect -1",
            "inspect inf",
            "inspect NaN",
            "prepare 0",
            "inspect 2 3",
        ] {
            assert!(parse_command(raw).is_none());
        }
    }

    #[test]
    fn 診断の絞込と図上の選択は該当する取付先と取付材をたどる() {
        let mut s = State::default();
        s.load(frame("9000 / 6000 / 3500", 0).unwrap());
        let m = s.project.model();
        let a = point_at(m, [2400., 0., 3500.]).unwrap();
        let b = point_at(m, [2400., 5997., 3500.]).unwrap();
        let d = line(&s.project, Tool::Girder, a, b, Some(SectionId(0))).unwrap();
        assert!(d.text.contains("2400.0 mm・2 区間"));
        s.project.commit(d.ops, "取付").unwrap();
        let child = s.project.model().elements.last().unwrap().id;
        let report = s
            .project
            .session
            .frame_review_task(Some([child].into()), 4., false)();
        let mut panel = Panel {
            stage: Some(Stage::Connection),
            level: Some(DiagSeverity::Warning),
            ..Default::default()
        };
        panel.filter(&report);
        assert_eq!(panel.rows.len(), 1);
        let row = &report.findings[panel.rows[0]];
        assert!(matches!(row.correction, Some(Correction::End(_))));
        assert_eq!(targets(&s.project, row).len(), 2);
        panel.level = Some(DiagSeverity::Info);
        panel.filter(&report);
        assert_eq!(panel.rows.len(), 1);
        panel.active = Some(panel.rows[0]);
        let ids = targets(&s.project, &report.findings[panel.rows[0]]);
        assert_eq!(ids.len(), 2);
        s.select(ids, Selection::Replace);
        s.project.review = Some(report);
        assert_eq!(panel.marker(&s, View::Orbit), Some(a.mm));
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 450.,
            h: 280.,
        };
        s.cameras[View::Orbit as usize].pan = [900., -300.];
        crate::scene::focus_selection(&mut s, View::Orbit, rect);
        let sheet = Sheet::new(&s, Key::new(&s, View::Orbit, rect, 0), 0);
        assert!(rect.contains(sheet.map(a.mm)) && rect.contains(sheet.map(b.mm)));
    }
}
