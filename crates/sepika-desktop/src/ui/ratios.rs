use super::*;
use crate::scene::results::{ratio_ink, ratio_text};
use sepika_app::app::ratio_preview::{MemberRatios, Reading, Station};

impl Shell {
    pub(super) fn check_members(&mut self, cx: &mut Context<Self>) {
        let s = &mut self.state;
        s.stage = 4;
        s.inspect = true;
        s.detail = true;
        s.dock = Dock::Command;
        s.expanded = false;
        let cancelled = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        self.sheets.clear();
        self.dirty = true;
        let task = match super::calculation::preview(&s.project.session, cx) {
            Ok(task) => task,
            Err(e) => {
                self.log(format!("Error　断面算定　{e}"));
                cx.notify();
                return;
            }
        };
        self.loading = true;
        self.calculation.running = Some(cancelled.clone());
        self.log("断面算定　静的解析・全組合せを検定中　Esc で中断".into());
        cx.spawn(async move |this, cx| {
            let result = task.await;
            let _ = this.update(cx, |shell, cx| {
                shell.loading = false;
                shell.calculation.running = None;
                if cancelled.load(std::sync::atomic::Ordering::Acquire) {
                    shell.log("一括検定を中断しました。計算記録は変更していません".into());
                    cx.notify();
                    return;
                }
                let result = result.and_then(|response| response.complete(&shell.state.project.session));
                match &result {
                    Err(e) => shell.log(format!("Error　断面算定　{e}")),
                    Ok(v) => {
                        shell.lesson.capture(&shell.state.project, v);
                        for (level, msg) in &v.notices {
                            shell.log(diagnostic_text(*level, msg));
                        }
                        for (name, period) in [("長期", &v.long), ("短期", &v.short)] {
                            if let Some(reason) = period.failures.first() {
                                let count = period.failures.len();
                                shell.log(format!("Error　{name}　未検定の組合せ {count} 件　{reason}"));
                            }
                            let count = period.members.values().filter(|m| m.peak.incomplete).count();
                            if count > 0 {
                                shell.log(format!(
                                    "Error　{name}　未検定項目を含む部材 {count} 本　部材詳細で確認してください"
                                ));
                            }
                        }
                        shell.log(format!(
                            "断面算定　長期 {}組・短期 {}組　部材を選択して検定位置を確認",
                            v.long.combinations.len(),
                            v.short.combinations.len()
                        ));
                    }
                }
                shell.state.project.ratios = Some(result);
                shell.sheets.clear();
                shell.dirty = true;
                cx.notify();
            });
        })
        .detach();
        cx.notify();
    }
}

fn chosen(m: &MemberRatios, cursor: Option<f64>) -> Option<&Station> {
    let xi = cursor.or(m.peak.xi).unwrap_or(0.5);
    m.stations
        .iter()
        .min_by(|a, b| (a.xi - xi).abs().total_cmp(&(b.xi - xi).abs()))
}

fn side_rows(case: &Reading, brace: bool) -> Vec<(&'static str, [String; 3])> {
    let Some(sides) = case.force_sides_n else {
        return vec![];
    };
    if brace {
        return vec![
            ("N (kN)", ["i端側".into(), "j端側".into(), String::new()]),
            (
                "割増前",
                [
                    detail::reading(sides[0][0] / 1e3),
                    detail::reading(sides[1][0] / 1e3),
                    String::new(),
                ],
            ),
        ];
    }
    let mut rows = vec![("割増前 kN", ["N", "Qy", "Qz"].map(String::from))];
    for (label, forces) in ["i端側", "j端側"].into_iter().zip(sides) {
        rows.push((label, forces.map(|n| detail::reading(n / 1e3))));
    }
    if let Some(sides) = case.moment_sides_nmm {
        rows.push(("割増前 kN·m", ["Mx ねじり", "My", "Mz"].map(String::from)));
        for (label, moments) in ["i端側", "j端側"].into_iter().zip(sides) {
            rows.push((label, moments.map(|m| detail::reading(m / 1e6))));
        }
    }
    rows
}

pub(super) fn report(s: &State, index: usize) -> Option<String> {
    use std::fmt::Write as _;
    let checks = s.member_ratios(index)?;
    let point = chosen(checks, s.ratio_xi)?;
    let brace = s.project.members[index].kind == "ブレース";
    let peak = &point.peak;
    let mut text = format!(
        "{}　ξ={:.4}　{}",
        point.label,
        point.xi,
        if peak.incomplete {
            "支配未確定"
        } else {
            "支配組合せ・検定項目"
        }
    );
    let _ = write!(
        text,
        "　{}　{}　{}",
        peak.combination,
        peak.item,
        ratio_text(peak)
    );
    for case in &point.cases {
        let _ = write!(
            text,
            "\n{}　{}　{}　{}　{}",
            case.combination,
            case.item,
            ratio_text(case),
            case.verdict,
            case.detail
        );
        for (label, values) in side_rows(case, brace) {
            let _ = write!(text, "\n{label}　{}", values.join("　").trim_end());
        }
    }
    Some(text)
}

#[derive(Clone, Copy, Default, PartialEq)]
pub(super) enum RankFilter {
    #[default]
    All,
    Exceeded,
    Incomplete,
}

pub(super) struct Ranking {
    pub(super) ids: Vec<usize>,
    pub(super) exceeded: usize,
    pub(super) incomplete: usize,
}

fn exceeded(r: &Reading) -> bool {
    use sepika_app::check_view::RatioBand;
    matches!(r.ratio.map(RatioBand::for_ratio), Some(RatioBand::Exceeded))
}

impl Ranking {
    pub(super) fn new(s: &State, filter: RankFilter) -> Self {
        let mut list = Vec::new();
        let mut over = 0;
        let mut incomplete = 0;
        for i in 0..s.project.members.len() {
            let Some(member) = s.member_ratios(i) else {
                continue;
            };
            let peak = &member.peak;
            let is_over = exceeded(peak);
            over += usize::from(is_over);
            incomplete += usize::from(peak.incomplete);
            if filter == RankFilter::All
                || (filter == RankFilter::Exceeded && is_over)
                || (filter == RankFilter::Incomplete && peak.incomplete)
            {
                list.push((i, peak.ratio));
            }
        }
        list.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
        Self {
            exceeded: over,
            incomplete,
            ids: list.into_iter().map(|(i, _)| i).collect(),
        }
    }
    pub(super) fn summary(&self) -> String {
        format!(
            "対象 {} 本　超過 {} 本　未検定あり {} 本",
            self.ids.len(),
            self.exceeded,
            self.incomplete
        )
    }
}

pub(super) fn value(r: &Reading) -> Div {
    bold(ratio_text(r)).text_color(rgb(ratio_ink(r)))
}

impl Controls<'_, '_> {
    fn station_chart(&self, m: &MemberRatios, current: &Station, w: f32) -> Div {
        let c = self.c;
        let peak = m
            .stations
            .iter()
            .filter_map(|p| p.peak.ratio)
            .fold(0.1, f64::max);
        let reference = if peak < 0.8 {
            (peak * 10.).ceil() / 10.
        } else {
            1.0
        };
        let ceiling = peak.max(reference);
        let h = 76.;
        let y = |r: f64| h - (r / ceiling) as f32 * 55.;
        let mut chart = div()
            .relative()
            .h(px(102.))
            .flex_none()
            .bg(rgb(c.rail))
            .rounded(px(7.))
            .child(at(12., h, w, 1.).bg(rgb(c.bar)))
            .child(at(12., y(reference), w, 1.).bg(rgb(if reference == 1. {
                0xdba586
            } else {
                c.line
            })))
            .child(
                at(32., y(reference) - 16., 42., 15.)
                    .text_size(px(10.))
                    .text_color(rgb(if reference == 1. { HOT } else { c.accent }))
                    .child(format!("{reference:.2}")),
            )
            .child(at(6., h + 4., 36., 20.).child("i端"))
            .child(at(w - 8., h + 4., 26., 20.).child("j端"));
        let positions = m.stations.iter().map(|p| p.xi).collect::<Vec<_>>();
        for station in &m.stations {
            let x = 12. + w * station.xi as f32;
            let ink = ratio_ink(&station.peak);
            let top = y(station.peak.ratio.unwrap_or(0.));
            if station.xi == current.xi {
                chart = chart.child(
                    at(x - 6., 5., 12., h - 1.)
                        .rounded(px(4.))
                        .bg(rgb(0xf8d5b6)),
                );
            }
            if station.peak.ratio.is_some() {
                chart = chart
                    .child(at(x - 2., top, 4., h - top).bg(rgb(ink)))
                    .child(at(x - 4., top - 4., 8., 8.).rounded_full().bg(rgb(ink)));
            } else {
                chart = chart.child(at(x - 6., h - 20., 12., 18.).text_center().child("—"));
            }
        }
        let select = move |shell: &mut Shell, x: f32, window: &Window, cx: &mut Context<Shell>| {
            let origin = f32::from(window.viewport_size().width) - w - 22.;
            let xi = f64::from((x - origin) / w);
            if let Some(&x) = positions
                .iter()
                .min_by(|a, b| (**a - xi).abs().total_cmp(&(**b - xi).abs()))
                && shell.state.ratio_xi != Some(x)
            {
                shell.state.ratio_xi = Some(x);
                cx.notify();
            }
        };
        let tap = select.clone();
        chart
            .child(
                at(12., h + 4., w, 20.)
                    .text_center()
                    .text_color(rgb(c.accent))
                    .child("検定位置にスナップ"),
            )
            .cursor(gpui::CursorStyle::Crosshair)
            .on_mouse_down(
                MouseButton::Left,
                self.cx
                    .listener(move |shell, e: &MouseDownEvent, window, cx| {
                        tap(shell, xy(e.position)[0], window, cx)
                    }),
            )
            .on_mouse_move(
                self.cx
                    .listener(move |shell, e: &MouseMoveEvent, window, cx| {
                        select(shell, xy(e.position)[0], window, cx)
                    }),
            )
    }

    pub(super) fn ratio_detail(&self, f: &Frame, w: f32) -> impl IntoElement + use<> {
        let s = self.s;
        let c = self.c;
        let selected = s.selected.map(|i| &s.project.members[i]);
        let title = selected.map_or_else(
            || "主架構部材".to_string(),
            |m| format!("部材詳細図　{}  {}", s.project.mark(m), m.key),
        );
        let mut panel = at(w - f.inspector, f.top, f.inspector, f.bottom - f.top)
            .id("ratio-detail")
            .overflow_y_scroll()
            .bg(rgb(WHITE))
            .text_size(px(13.))
            .px(px(10.))
            .border_l_1()
            .border_color(rgb(c.line))
            .child(
                row()
                    .bg(rgb(c.mint))
                    .h(px(if self.compact { 44. } else { 36. }))
                    .px(px(6.))
                    .child(bold(title).truncate().flex_1())
                    .child(self.panel_button(
                        "問合せ",
                        Action::Contact(contact::Source::Screen),
                        false,
                    ))
                    .child(self.panel_button("部材情報", Action::Detail(false), false))
                    .child(self.panel_button("閉じる", Action::Inspector, false)),
            );
        if let Some(m) = selected {
            panel = panel.child(
                div()
                    .px(px(6.))
                    .py(px(5.))
                    .text_size(px(12.))
                    .child(s.project.section_summary(m)),
            );
        }
        if let Some(m) = selected.filter(|_| super::floor_checks::is_floor_selection(s)) {
            return panel.child(super::floor_checks::records(&s.project, m, c));
        }
        let Some(period) = s.ratios() else {
            let reason = match &s.project.ratios {
                Some(Err(msg)) => format!("検定停止　{msg}"),
                _ => "一括検定で現在の建物と荷重組合せを確認します".into(),
            };
            return panel.child(
                div()
                    .my(px(10.))
                    .p(px(10.))
                    .bg(rgb(PEACH))
                    .text_color(rgb(HOT))
                    .child(reason),
            );
        };
        panel = panel.child(
            row()
                .my(px(8.))
                .when(!self.compact, |d| {
                    d.child(bold(format!("{}　検定比", s.check_period())).text_size(px(16.)))
                })
                .when(self.compact, |d| {
                    d.child(self.panel_button("長期", Action::Period(false), !s.short_checks))
                        .child(self.panel_button("短期", Action::Period(true), s.short_checks))
                })
                .child(spacer())
                .child(format!("{} 組合せ", period.combinations.len())),
        );
        if !period.failures.is_empty() {
            panel = panel.child(div().bg(rgb(PEACH)).p(px(6.)).text_color(rgb(HOT)).child(
                format!(
                    "Error　未検定あり　{}　{}",
                    period.failures[0],
                    if self.compact {
                        "計算の「検定の診断」を確認してください"
                    } else {
                        "詳細は診断欄"
                    }
                ),
            ));
        }
        if period.combinations.is_empty() {
            return panel.child("対象となる荷重組合せがありません");
        }
        let Some(index) = s.selected else {
            let ranking = Ranking::new(s, RankFilter::All);
            panel = panel
                .child(div().p(px(7.)).bg(rgb(c.rail)).child(ranking.summary()))
                .child(
                    div()
                        .my(px(8.))
                        .child("部材を選んで各断面を確認　検定比上位20本"),
                );
            for &i in ranking.ids.iter().take(20) {
                let m = &s.project.members[i];
                let r = &s.member_ratios(i).unwrap().peak;
                panel = panel.child(
                    self.button("", Action::Select(i), false)
                        .w_full()
                        .h(px(if self.compact { 42. } else { 30. }))
                        .child(format!(
                            "{}　{} {}",
                            s.project.story(m),
                            s.project.mark(m),
                            m.key
                        ))
                        .child(spacer())
                        .child(r.item.to_string())
                        .child(value(r)),
                );
            }
            return panel.child(div().mt(px(8.)).child(period.combinations.join(" ／ ")));
        };
        let Some(m) = s.member_ratios(index) else {
            return panel.child(if period.failures.is_empty() {
                "この部材の検定記録はありません"
            } else {
                if self.compact {
                    "未検定　計算の「検定の診断」を確認してください"
                } else {
                    "未検定　診断欄を確認してください"
                }
            });
        };
        let peak = &m.peak;
        panel = panel.child(
            row()
                .py(px(6.))
                .px(px(8.))
                .bg(rgb(c.rail))
                .child(if peak.incomplete {
                    "支配未確定"
                } else {
                    "部材最大"
                })
                .child(value(peak).text_size(px(18.)))
                .child(spacer())
                .child(bold(peak.verdict.to_string()).text_color(rgb(ratio_ink(peak)))),
        );
        let Some(current) = chosen(m, s.ratio_xi) else {
            return panel.child("検定位置が記録されていません");
        };
        panel = panel
            .child(self.station_chart(m, current, f.inspector - 44.))
            .child(
                row()
                    .px(px(8.))
                    .py(px(5.))
                    .text_color(rgb(c.accent))
                    .child("検定位置")
                    .child(spacer())
                    .child("組合せ")
                    .child(div().w(px(62.)).text_center().child("項目"))
                    .child(div().w(px(66.)).text_right().child("検定比")),
            );
        for p in &m.stations {
            let r = &p.peak;
            panel = panel.child(
                self.button("", Action::CheckPosition(p.xi), false)
                    .w_full()
                    .h(px(if self.compact { 42. } else { 29. }))
                    .when(p.xi == current.xi, |d| d.bg(rgb(c.mint)))
                    .child(bold(p.label.clone()))
                    .child(
                        div()
                            .flex_1()
                            .text_right()
                            .truncate()
                            .child(r.combination.clone()),
                    )
                    .child(div().w(px(62.)).text_center().child(r.item.to_string()))
                    .child(value(r).w(px(66.)).text_right()),
            );
        }
        let r = &current.peak;
        let title = if r.incomplete {
            "支配未確定"
        } else {
            "支配組合せ・検定項目"
        };
        panel = panel.child(
            div()
                .mt(px(8.))
                .p(px(8.))
                .bg(rgb(c.rail))
                .child(
                    row()
                        .child(bold(format!("{}　ξ={:.4}", current.label, current.xi)))
                        .child(spacer())
                        .child(title),
                )
                .child(
                    row()
                        .mt(px(5.))
                        .child(bold(r.combination.clone()))
                        .child(bold(r.item.to_string()))
                        .child(spacer())
                        .child(value(r)),
                )
                .child(div().text_size(px(12.)).mt(px(4.)).child(r.detail.clone())),
        );
        for case in &current.cases {
            panel = panel.child(
                row()
                    .px(px(6.))
                    .py(px(4.))
                    .child(div().flex_1().child(case.combination.clone()))
                    .child(case.item.to_string())
                    .child(value(case).w(px(66.)).text_right()),
            );
            for (label, values) in side_rows(case, s.project.members[index].kind == "ブレース")
            {
                panel = panel.child(
                    row()
                        .px(px(6.))
                        .text_size(px(12.))
                        .child(div().w(px(82.)).child(label))
                        .children(values.map(|v| div().flex_1().text_right().child(v))),
                );
            }
            if case.incomplete && !case.detail.is_empty() {
                panel = panel.child(
                    div()
                        .text_size(px(12.))
                        .text_color(rgb(HOT))
                        .child(format!("Error　{}", case.detail)),
                );
            }
        }
        if peak.incomplete {
            panel = panel.child(
                div()
                    .bg(rgb(PEACH))
                    .p(px(6.))
                    .child("※ 未検定を含む場合は確認済みの超過のみ表示"),
            );
        }
        panel.child(
            div()
                .py(px(8.))
                .text_size(px(12.))
                .text_color(rgb(c.accent))
                .child("ξ は i 端からの材軸比。記録された検定位置のみ表示"),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 検定比順と超過件数は未検定を含む部材も保持して荷重期間ごとに切り替える() {
        use sepika_app::app::ratio_preview::{PeriodChecks, RatioPreview};
        let mut s = State::default();
        s.load(Project::office().unwrap());
        let period = |values: [(Option<f64>, bool); 3]| PeriodChecks {
            combinations: vec!["荷重組合せ".into()],
            failures: vec![],
            members: values
                .into_iter()
                .enumerate()
                .map(|(i, (ratio, incomplete))| {
                    let id = s.project.model().elements[s.project.members[i].element.unwrap()].id;
                    (
                        id,
                        MemberRatios {
                            peak: Reading {
                                ratio,
                                incomplete,
                                verdict: "".into(),
                                combination: String::new(),
                                item: "".into(),
                                detail: String::new(),
                                xi: None,
                                force_sides_n: None,
                                moment_sides_nmm: None,
                            },
                            stations: vec![],
                        },
                    )
                })
                .collect(),
        };
        s.project.ratios = Some(Ok(RatioPreview {
            long: period([(None, true), (Some(1.01), true), (Some(1.), false)]),
            short: period([(Some(1.5), false), (Some(0.4), false), (Some(1.2), false)]),
            notices: vec![],
        }));
        s.stage = 4;
        s.short_checks = false;
        let long = Ranking::new(&s, RankFilter::All);
        assert_eq!(long.ids, [1, 2, 0]);
        assert_eq!((long.exceeded, long.incomplete), (1, 2));
        let over = Ranking::new(&s, RankFilter::Exceeded);
        assert_eq!(over.ids, [1]);
        assert_eq!((over.exceeded, over.incomplete), (1, 2));
        assert_eq!(Ranking::new(&s, RankFilter::Incomplete).ids, [1, 0]);
        s.short_checks = true;
        let short = Ranking::new(&s, RankFilter::All);
        assert_eq!(short.ids, [0, 2, 1]);
        assert_eq!((short.exceeded, short.incomplete), (2, 0));
        assert_eq!(Ranking::new(&s, RankFilter::Exceeded).ids, [0, 2]);
        assert!(Ranking::new(&s, RankFilter::Incomplete).ids.is_empty());
        s.project.ratios = None;
        assert!(Ranking::new(&s, RankFilter::All).ids.is_empty());
    }

    #[test]
    fn ブレースは取付点の両側で軸力だけを表示し梁はせん断と曲げも表示する() {
        let case = Reading {
            ratio: None,
            verdict: "".into(),
            incomplete: false,
            combination: String::new(),
            item: "".into(),
            detail: String::new(),
            xi: Some(0.5),
            force_sides_n: Some([[1500., 100., 200.], [-2000., 50., 300.]]),
            moment_sides_nmm: Some([[1e6, 2e6, 3e6]; 2]),
        };
        let brace = side_rows(&case, true);
        assert_eq!(brace.len(), 2);
        assert_eq!(brace[1].1, ["1.500", "-2.000", ""]);
        let beam = side_rows(&case, false);
        assert_eq!(beam[1].1, ["1.500", "0.100", "0.200"]);
        assert_eq!(beam[5].1, ["1.000", "2.000", "3.000"]);
    }
}
