//! 開いた時点の表示内容を固定する。部材や診断を特定できる値は同意するまで本文に含めない。
use super::super::*;
use super::{Draft, Source};
use std::fmt::Write as _;

impl Draft {
    pub(super) fn capture(shell: &Shell, source: Source) -> Self {
        let mut draft = Self::default();
        let platform = if cfg!(windows) {
            "Windows版"
        } else {
            "Web版"
        };
        let version = env!("CARGO_PKG_VERSION");
        let revision = option_env!("GITHUB_SHA")
            .map(|s| s.chars().take(9).collect::<String>())
            .unwrap_or_else(|| "ローカルビルド".into());
        draft.add(
            "実行環境",
            format!(
                "SEPIKA {version}　{revision}　{platform}　{}",
                std::env::consts::ARCH
            ),
            true,
        );
        if shell.start.visible {
            draft.kind = 2;
            draft.add("対象画面", "スタート", true);
            #[cfg(windows)]
            if matches!(shell.editor.guard, Some(Guard::Recover(_))) {
                draft.kind = 4;
                draft.add("復元", "起動時に前回の作業の復元を提示", true);
            }
            draft.add("起動時のメッセージ", shell.start.message.clone(), false);
            return draft;
        }
        let s = &shell.state;
        draft.add(
            "対象画面",
            format!(
                "{} ／ {} ／ {}",
                STAGES[s.stage],
                s.view.title(),
                s.view_layer().label()
            ),
            true,
        );
        draft.kind = match source {
            Source::Message(_) | Source::Diagnostic(_) => 4,
            _ if s.prepared().is_some() => 1,
            _ if s.stage < 2 => 2,
            _ => 0,
        };
        match source {
            Source::Message(i) => {
                if let Some(line) = shell.history.get(i) {
                    draft.add("選択したメッセージ", line.clone(), false);
                    return draft;
                }
            }
            Source::Diagnostic(i) => {
                if let Some(f) = s.project.review.as_ref().and_then(|r| r.findings.get(i)) {
                    draft.add(
                        "選択した診断",
                        format!(
                            "{}　{}",
                            review::stage_label(f.stage),
                            diagnostic_text(f.severity, &f.message)
                        ),
                        false,
                    );
                    // 診断行と現在選択中の部材は一致するとは限らない。
                    return draft;
                }
            }
            _ => {}
        }
        if s.dock == Dock::Review
            && let Some(dir) = shell.review.seismic
            && let Some(Ok(data)) = s.project.review.as_ref().and_then(|r| r.seismic.as_ref())
        {
            draft.add(
                "地震力の算定条件と採用値",
                review::seismic::report(data, s.level, dir),
                false,
            );
            return draft;
        }
        draft.selection(s, source);
        draft
    }

    fn selection(&mut self, s: &State, source: Source) {
        let p = &s.project;
        if s.stage == 5 {
            self.add("出力条件", p.output.description(), false);
            return;
        }
        if let Some(plot) = s.active_plot() {
            self.add(
                "表示結果",
                format!("{}　{} ({})", s.result_label(), plot.label(), plot.unit()),
                false,
            );
        }
        if s.stage == 4 {
            self.add(
                "検定期間",
                if s.short_checks { "短期" } else { "長期" },
                true,
            );
            if let Some(Err(reason)) = &p.ratios {
                self.add("検定停止の理由", reason.clone(), false);
            } else if let Some(period) = s.ratios() {
                self.add("未検定の組合せ", period.failures.join("\n"), false);
            }
        }
        let Some((i, m)) = s.selected.and_then(|i| p.members.get(i).map(|m| (i, m))) else {
            return;
        };
        self.add(
            "部材の位置・符号",
            format!("{}　{}　{}　{}", p.story(m), p.grid(m), p.mark(m), m.key),
            false,
        );
        let mut input = format!("{}　材料 {}", m.kind, p.material(m));
        if m.plate() {
            let _ = write!(input, "　板厚 {}", p.size(m, 1));
        } else {
            let _ = write!(
                input,
                "　長さ {} mm\ni端／中央／j端（mm）　{}",
                m.length(),
                [0, 1, 2].map(|n| p.size(m, n)).join(" ／ ")
            );
        }
        self.add("部材の入力条件", input, false);
        if let (Some(frame), Some(parts)) = (s.prepared(), s.prepared_parts(m)) {
            let j = match source {
                Source::Segment(j) => Some(j),
                _ if s.segment => Some(s.part),
                _ if parts.len() == 1 => Some(0),
                _ => None,
            };
            if let Some((j, part)) = j.and_then(|j| parts.get(j).map(|part| (j, part))) {
                let [a, b] = part.segment.range_mm;
                let lines = sidebars::beam::details(frame, part, p.model());
                self.add(
                    "準備計算の採用条件",
                    format!(
                        "区間 {}　i端から {a:.1} ～ {b:.1} mm\n{}",
                        j + 1,
                        lines.join("\n")
                    ),
                    false,
                );
                if let Some(k) = s.rigidity {
                    self.add(
                        "部材剛性の算定根拠",
                        sidebars::rigidity::report(part, p.model(), k),
                        false,
                    );
                }
            }
        }
        if s.stage == 4 {
            self.checks(s, i);
        }
        let mm = if let Source::Cut(x) = source {
            Some(x)
        } else {
            s.cursor_mm
        };
        if s.show_detail()
            && let (Some(mm), Some(elem)) = (mm, m.element)
        {
            self.cut(s, elem, mm);
        }
    }

    fn checks(&mut self, s: &State, i: usize) {
        if let Some(checks) = s.member_ratios(i)
            && let Some(point) = ratios::chosen(
                &checks.stations,
                s.ratio_xi.or(checks.peak.xi).unwrap_or(0.5),
            )
        {
            let mut text = format!(
                "{}　{}",
                point.label,
                if point.peak.incomplete {
                    "支配未確定"
                } else {
                    "組合せ別の検定"
                }
            );
            for case in &point.cases {
                let _ = write!(
                    text,
                    "\n{}　{}　{}　{}　{}",
                    case.combination,
                    case.item,
                    crate::scene::results::ratio_text(case),
                    case.verdict,
                    case.detail
                );
                if let Some(sides) = case.force_sides_n {
                    for (side, v) in ["i端側", "j端側"].into_iter().zip(sides) {
                        let _ = write!(
                            text,
                            "\n{side} 割増前 N/Qy/Qz (kN)　{}",
                            v.map(|x| detail::reading(x / 1e3)).join(" / ")
                        );
                    }
                }
                if let Some(sides) = case.moment_sides_nmm {
                    for (side, v) in ["i端側", "j端側"].into_iter().zip(sides) {
                        let _ = write!(
                            text,
                            "\n{side} 割増前 Mx/My/Mz (kN·m)　{}",
                            v.map(|x| detail::reading(x / 1e6)).join(" / ")
                        );
                    }
                }
            }
            self.add("検定位置と判定", text, false);
        }
    }

    fn cut(&mut self, s: &State, elem: usize, mm: f64) {
        let p = &s.project;
        if let Some(preview) = &p.linear {
            let id = p.model().elements[elem].id;
            let mut text = format!("{}　i端から {mm:.2} mm", s.result_label());
            if let Some(env) = &preview.envelope {
                match env.cut_mm(id, mm) {
                    Ok(bounds) => {
                        for c in detail::components(s.weak_axis) {
                            let pair = &bounds[c.force_index()];
                            for (label, side) in ["i端側", "j端側"]
                                .into_iter()
                                .zip(std::iter::once(&pair.i).chain(pair.j.as_ref()))
                            {
                                for (kind, ex) in ["最大", "最小"].into_iter().zip(side) {
                                    let _ = write!(
                                        text,
                                        "\n{label} {kind} {} {} {}　{}",
                                        c.label(),
                                        detail::reading(ex.value * c.display_scale()),
                                        c.unit(),
                                        ex.names.join("・")
                                    );
                                }
                            }
                        }
                    }
                    Err(e) => {
                        let _ = write!(text, "\n{e}");
                    }
                }
            } else if let Ok(cut) = preview.single.response.member_cut_mm(id, mm) {
                for (label, v) in ["i端側", "j端側"]
                    .into_iter()
                    .zip(std::iter::once(cut.forces).chain(cut.j_side))
                {
                    for c in detail::components(s.weak_axis) {
                        let _ = write!(
                            text,
                            "\n{label} {} {} {}",
                            c.label(),
                            detail::reading(v[c.force_index()] * c.display_scale()),
                            c.unit()
                        );
                    }
                }
            }
            self.add("部材詳細図の断面力", text, false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 選択した部材の入力値と検定を別々に選択し物件名を含めない() {
        let mut s = State::default();
        s.project.title = "非公開の建物".into();
        let app = &mut s.project.session;
        let report = app.checked_ratio_task().unwrap()()
            .unwrap()
            .complete(app)
            .unwrap();
        s.project.ratios = Some(Ok(report));
        s.stage = 4;
        s.selected = s
            .project
            .members
            .iter()
            .enumerate()
            .find(|(i, m)| {
                m.kind == "大梁" && s.member_ratios(*i).is_some_and(|r| !r.stations.is_empty())
            })
            .map(|(i, _)| i);
        s.ratio_xi = Some(0.);
        let mut draft = Draft::default();
        draft.selection(&s, Source::Screen);
        assert_eq!(
            draft
                .evidence
                .iter()
                .filter(|v| v.included)
                .map(|v| v.label)
                .collect::<Vec<_>>(),
            ["検定期間"]
        );
        assert!(!draft.issue().body.contains("i端"));
        let check = draft
            .evidence
            .iter_mut()
            .find(|e| e.label == "検定位置と判定")
            .unwrap();
        assert!(!check.text.is_empty());
        check.included = true;
        let body = draft.issue().body;
        assert!(body.contains("検定位置と判定") && body.contains("長期"));
        assert!(!body.contains("非公開の建物") && !body.contains("部材の入力条件"));
        s.short_checks = true;
        let mut d = Draft::default();
        d.selection(&s, Source::Screen);
        assert!(d.issue().body.contains("短期"));
        assert!(draft.issue().body.contains("長期"));
    }

    #[test]
    fn 準備計算で指定した区間と剛性成分の根拠は任意で添えられる() {
        let mut s = State::default();
        s.project.review = Some(s.project.session.frame_review_task(None, 1., true)());
        s.stage = 2;
        s.layer = Layer::Prepared;
        s.rigidity = Some(0);
        s.selected =
            s.project.members.iter().position(|m| {
                m.kind == "大梁" && s.prepared_parts(m).is_some_and(|x| !x.is_empty())
            });
        let mut draft = Draft::default();
        draft.selection(&s, Source::Segment(0));
        let basis = draft
            .evidence
            .iter_mut()
            .find(|e| e.label == "部材剛性の算定根拠")
            .unwrap();
        assert!(basis.text.contains("EIz") && basis.text.contains("N·mm²"));
        assert!(!basis.included);
        assert!(!draft.issue().body.contains("個別倍率"));
    }
}
