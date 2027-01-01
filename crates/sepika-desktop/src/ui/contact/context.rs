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
        let model = s.project.model();
        draft.add(
            "モデルの規模",
            format!(
                "階定義 {} 件　節点 {} 件　要素 {} 件　荷重ケース {} 件",
                model.stories.len(),
                model.nodes.len(),
                model.elements.len(),
                model.load_cases.len()
            ),
            false,
        );
        if !matches!(source, Source::Message(_)) {
            draft.recent_messages(&shell.history);
        }
        if let Some(reason) = &s.project.analysis_stop {
            draft.add("解析停止の理由", reason, false);
        }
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

    fn recent_messages(&mut self, history: &[String]) {
        let labels = [
            "直近のメッセージ（最新）",
            "直近のメッセージ（1 件前）",
            "直近のメッセージ（2 件前）",
        ];
        for (label, line) in labels.into_iter().zip(history) {
            self.add(label, line, false);
        }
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
            self.add("検定期間", s.check_period(), true);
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
        if let Some(report) = ratios::report(s, i) {
            self.add("検定位置と判定", report, false);
        }
        if let Some(report) = detail::report(s) {
            self.add("部材詳細図の断面力", report, false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 直近の三件から選んだ行だけを公開用の本文に含める() {
        let mut d = Draft::default();
        d.recent_messages(&[
            "非公開の物件名".into(),
            "計算が停止しました".into(),
            "保存先".into(),
            "対象外".into(),
        ]);
        assert_eq!(d.evidence.len(), 3);
        assert!(d.evidence.iter().all(|item| !item.included));
        d.evidence[1].included = true;
        assert_eq!(
            d.issue().body.trim(),
            "【計算結果の相違】\n\n\n### 直近のメッセージ（1 件前）\n\n    計算が停止しました"
        );
    }

    #[test]
    fn 部材詳細の初期表示とカーソル移動後の断面力を選べる() {
        let mut s = State::default();
        s.project.linear = Some(s.project.session.linear_preview_task("DL".into())().unwrap());
        s.stage = 3;
        s.detail = true;
        s.selected = s.project.members.iter().position(|m| m.kind == "大梁");
        let mut draft = Draft::default();
        draft.selection(&s, Source::Screen);
        let item = draft
            .evidence
            .iter()
            .find(|e| e.label == "部材詳細図の断面力")
            .unwrap();
        assert!(item.text.contains("i端から") && item.text.contains("kN"));
        assert!(!item.included);
        s.cursor_mm = Some(123.25);
        let moved = detail::report(&s).unwrap();
        assert!(moved.contains("i端から 123.25 mm"));
        assert!(!item.text.contains("123.25 mm"));
        assert!(!moved.contains("i端側") && !moved.contains("j端側"));
    }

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
