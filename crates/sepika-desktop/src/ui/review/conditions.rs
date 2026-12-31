use super::*;
use sepika_app::analysis::{AiMode, AnalysisSettings, SoilClass};

#[derive(Clone, Copy, PartialEq)]
pub(in crate::ui) enum Change {
    Z,
    C0,
    Soil(SoilClass),
    Period(AiMode),
    Input(&'static str),
    Apply,
    Cancel,
}

pub(super) struct Form {
    z: String,
    c0: String,
    soil: SoilClass,
    mode: AiMode,
    focus: Change,
    replace: bool,
    error: Option<String>,
}

impl Form {
    fn new(cfg: AnalysisSettings) -> Self {
        Self {
            z: cfg.z.to_string(),
            c0: cfg.c0.to_string(),
            soil: cfg.soil,
            mode: cfg.ai_mode,
            focus: Change::Z,
            replace: true,
            error: None,
        }
    }

    fn input(&mut self, text: &str) {
        let field = if self.focus == Change::Z {
            &mut self.z
        } else {
            &mut self.c0
        };
        if self.replace {
            field.clear();
        }
        self.replace = false;
        self.error = None;
        if text.is_empty() {
            field.pop();
        } else if field.len() + text.len() > 64 {
            field.clear();
            self.error = Some("数値が長すぎます。入力し直してください".into());
        } else {
            field.push_str(text);
        }
    }

    fn settings(&self, current: AnalysisSettings) -> Result<AnalysisSettings, String> {
        let value = |raw: &str, name: &str, min: f64| {
            raw.trim()
                .parse::<f64>()
                .ok()
                .filter(|v| (min..=1.).contains(v))
                .ok_or_else(|| format!("{name} は {min} ～ 1.0 の数値で入力してください"))
        };
        Ok(AnalysisSettings {
            z: value(&self.z, "地域係数 Z", 0.7)?,
            c0: value(&self.c0, "標準せん断力係数 C0", 0.05)?,
            ai_mode: self.mode,
            soil: self.soil,
            ..current
        })
    }
}

impl Project {
    fn set_seismic_conditions(&mut self, form: &Form) -> Result<bool, String> {
        let next = form.settings(self.session.state().analysis_cfg)?;
        let changed = self.session.commit_analysis_settings(next);
        if changed {
            self.clear_analysis_views();
        }
        Ok(changed)
    }
}

impl Shell {
    pub(in crate::ui) fn conditions_key(&mut self, e: &KeyDownEvent, cx: &mut Context<Self>) {
        let Some(form) = &mut self.review.conditions else {
            return;
        };
        let k = &e.keystroke;
        if k.modifiers.control {
            match k.key.as_str() {
                "a" => form.replace = true,
                "v" => {
                    if let Some(s) = cx.read_from_clipboard().and_then(|item| item.text())
                        && !s.trim().is_empty()
                    {
                        form.input(s.trim());
                    }
                }
                _ => {}
            }
        } else {
            match k.key.as_str() {
                "enter" => return self.condition_change(Change::Apply, cx),
                "escape" => return self.condition_change(Change::Cancel, cx),
                "tab" => {
                    form.focus = if form.focus == Change::Z {
                        Change::C0
                    } else {
                        Change::Z
                    };
                    form.replace = true;
                }
                "backspace" | "delete" => form.input(""),
                _ => {
                    if let Some(text) = k
                        .key_char
                        .as_deref()
                        .or_else(|| (k.key.len() == 1).then_some(k.key.as_str()))
                        && !text.chars().any(char::is_control)
                    {
                        form.input(text);
                    }
                }
            }
        }
        cx.notify();
    }

    pub(super) fn open_conditions(&mut self) {
        self.state.dock = Dock::Review;
        self.state.expanded = false;
        self.state.sources_open = false;
        self.review.conditions = Some(Form::new(self.state.project.session.state().analysis_cfg));
        self.log(
            if self.compact() {
                "地域係数と標準せん断力係数は入力欄を選んで数字キーで変更します。"
            } else {
                "地震力条件　数値を入力し Tab で項目切替、Enter で適用・再計算、Esc で取消"
            }
            .into(),
        );
    }

    pub(in crate::ui) fn condition_change(&mut self, action: Change, cx: &mut Context<Self>) {
        let Some(form) = &mut self.review.conditions else {
            return;
        };
        cx.notify();
        match action {
            Change::Z | Change::C0 => {
                form.focus = action;
                form.replace = true;
            }
            Change::Soil(v) => form.soil = v,
            Change::Input(text) => form.input(text),
            Change::Period(v) => form.mode = v,
            Change::Cancel => {
                self.review.conditions = None;
                self.log("地震力条件の変更を取り消しました".into());
            }
            Change::Apply => {
                let s = &mut self.state;
                let report = s.project.review.as_ref();
                let mm = report.map_or(1., |r| r.search_mm);
                let prior = report
                    .and_then(|r| r.seismic.as_ref()?.as_ref().ok())
                    .map(seismic::Before::new);
                match s.project.set_seismic_conditions(form) {
                    Err(error) => form.error = Some(error),
                    Ok(changed) => {
                        let dir = self.review.seismic.unwrap_or(SeismicDir::X);
                        let before = if changed { prior } else { None };
                        self.review = Panel::default();
                        #[cfg(target_arch = "wasm32")]
                        if self.mobile.active {
                            self.mobile.show_review();
                        }
                        s.stage = 2;
                        s.layer = Layer::Building;
                        s.cursor_mm = None;
                        s.ratio_xi = None;
                        s.mpc = None;
                        self.sheets.clear();
                        self.dirty = true;
                        self.start_review(Cmd::Prepare(mm), mm, Some((dir, before)), cx);
                    }
                }
            }
        }
    }
}

impl Controls<'_, '_> {
    pub(super) fn condition_rows(&self, form: &Form) -> Div {
        let button = |label: &str, change, on| {
            self.panel_button(label, Action::Review(Cmd::Change(change)), on)
        };
        let field = |name: &str, value: &str, focus| {
            let active = form.focus == focus;
            let caret = if active && !form.replace { "│" } else { "" };
            row().child(name.to_owned()).child(
                button(&format!("{value}{caret}"), focus, active)
                    .w(px(104.))
                    .overflow_hidden()
                    .border_1()
                    .border_color(rgb(self.c.line)),
            )
        };
        let mut soils = row()
            .when(!self.compact, |d| d.h(px(30.)))
            .child("地盤種別");
        for (name, soil) in [
            ("第1種", SoilClass::I),
            ("第2種", SoilClass::II),
            ("第3種", SoilClass::III),
        ] {
            soils = soils.child(button(name, Change::Soil(soil), form.soil == soil));
        }
        let approx = form.mode == AiMode::Approx;
        let detail = if approx {
            "地域係数と地盤種別は建設地に合わせてください。通常の地震力で C0 が 0.2 未満の場合は未算定です。"
        } else {
            "固有値周期による標準 EX・EY は未対応です。適用すると地震力は未算定になります。"
        };
        let mut area = div()
            .text_size(px(12.))
            .when(!self.compact, |d| {
                d.child(
                    row()
                        .h(px(30.))
                        .child(bold("地震力条件　標準 EX・EY 共通"))
                        .child(spacer())
                        .child(button("取消", Change::Cancel, false))
                        .child(button("適用・再計算", Change::Apply, true)),
                )
            })
            .child(
                row()
                    .when(!self.compact, |d| d.h(px(32.)))
                    .when(self.compact, |d| d.flex_wrap().gap(px(6.)))
                    .child(field("地域係数 Z", &form.z, Change::Z))
                    .child(field("標準せん断力係数 C0", &form.c0, Change::C0))
                    .child(soils),
            )
            .child(
                row()
                    .when(!self.compact, |d| d.h(px(30.)))
                    .when(self.compact, |d| d.flex_wrap().my(px(6.)))
                    .child("周期 T")
                    .child(button("略算", Change::Period(AiMode::Approx), approx))
                    .child(button(
                        "固有値（地震力未対応）",
                        Change::Period(AiMode::SemiPrecise),
                        !approx,
                    )),
            )
            .child(
                div()
                    .when(!self.compact, |d| d.h(px(23.)))
                    .text_color(rgb(if approx { self.c.bar } else { HOT }))
                    .child(detail),
            )
            .when(!self.compact, |d| {
                d.child("数値を選んで入力　Tab で切替　Enter で適用・再計算　Esc で取消")
            });
        if self.compact {
            for keys in [
                ["7", "8", "9", ""],
                ["4", "5", "6", "."],
                ["1", "2", "3", "0"],
            ] {
                area = area.child(row().mt(px(5.)).gap(px(5.)).children(keys.map(|key| {
                    button(
                        if key.is_empty() { "一字消去" } else { key },
                        Change::Input(key),
                        false,
                    )
                    .flex_1()
                    .bg(rgb(self.c.rail))
                })));
            }
        }
        if let Some(error) = &form.error {
            area = area.child(bold(error.clone()).text_color(rgb(HOT)));
        }
        area
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_app::{edit::SetStoryWeight, ids::StoryId};

    #[test]
    fn 係数変更後の標準地震力を同じ上端床で比較し保存後も新条件で求める() {
        let mut p = Project::example();
        for i in 1..=3 {
            p.commit(
                vec![Box::new(SetStoryWeight {
                    story: StoryId(i),
                    weight: Some(1_000_000.),
                })],
                "階重量",
            )
            .unwrap();
        }
        let path =
            std::env::temp_dir().join(format!("sepika-seismic-{}.ovika", std::process::id()));
        p.save(path.clone()).unwrap();
        assert!(!p.unsaved());
        let cases = p.model().load_cases.clone();
        let original = p.session.state().analysis_cfg;
        let initial = p.session.frame_review_task(None, 1., true)();
        let old = initial.seismic.as_ref().unwrap().as_ref().unwrap();
        let prior = seismic::Before::new(old);
        let prior_pi = old.table.rows.iter().map(|r| r.pi).collect::<Vec<_>>();
        assert_eq!(old.table.base_shear, 600000.);
        p.review = Some(initial);
        p.linear = Some(p.session.linear_preview_task("DL".into())().unwrap());
        p.ratios = Some(Err("旧条件での検定".into()));
        let mut form = Form::new(original);
        assert!(!p.set_seismic_conditions(&form).unwrap());
        assert!(p.review.is_some() && p.linear.is_some() && p.ratios.is_some());
        assert!(!p.unsaved());
        form.input("0.8");
        form.c0 = "0.5".into();
        form.soil = SoilClass::III;
        assert!(p.set_seismic_conditions(&form).unwrap());
        assert!(p.review.is_none() && p.linear.is_none() && p.ratios.is_none());
        assert!(p.unsaved());
        assert_eq!(p.model().load_cases, cases);
        assert_eq!(
            p.session.state().analysis_cfg.mass_method,
            original.mass_method
        );
        p.save(path.clone()).unwrap();
        let reopened = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        for project in [&p, &reopened] {
            let report = project.session.frame_review_task(None, 1., true)();
            let data = report.seismic.unwrap().unwrap();
            let t = &data.table;
            assert_eq!((t.z, t.c0, t.soil, t.tc), (0.8, 0.5, SoilClass::III, 0.8));
            assert!(prior.matches(&data));
            assert_eq!(
                &prior.values(&data, 0)[..6],
                ["1階", "2階", "0.200", "0.400", "600.000", "1200.000"]
            );
            for ((row, floor), old_pi) in t.rows.iter().zip(&data.floors).zip(&prior_pi) {
                assert!((row.pi - 2. * old_pi).abs() < 1e-7);
                assert!((floor.loads_n.iter().map(|(_, n)| n).sum::<f64>() - row.pi).abs() < 1e-7);
            }
        }
    }

    #[test]
    fn 範囲外と非有限値では入力や前回の準備結果を変更しない() {
        assert!(parse_command("seismic") == Some(Cmd::Conditions));
        assert!(parse_command("地震力条件") == Some(Cmd::Conditions));
        assert!(parse_command("seismic 2").is_none());
        let mut p = Project::example();
        p.review = Some(p.session.frame_review_task(None, 1., true)());
        let initial = p.session.state().analysis_cfg;
        for (z, c0) in [
            ("0.69", "0.2"),
            ("1.1", "0.2"),
            ("1", "NaN"),
            ("inf", "0.2"),
            ("0.8", "0.049"),
            ("0.7", "1.1"),
            ("", "0.3"),
        ] {
            let mut form = Form::new(initial);
            form.z = z.into();
            form.c0 = c0.into();
            assert!(p.set_seismic_conditions(&form).is_err());
            assert!(p.review.is_some());
            assert_eq!(p.session.state().analysis_cfg.z, initial.z);
            assert_eq!(p.session.state().analysis_cfg.c0, initial.c0);
        }
    }

    #[test]
    fn 未対応の周期と通常の下限未満では旧地震力を表示せず重量だけを確認できる() {
        let mut p = Project::example();
        for (mode, c0, reason) in [
            (AiMode::SemiPrecise, "0.2", "固有値"),
            (AiMode::Approx, "0.05", "0.2"),
        ] {
            let mut form = Form::new(p.session.state().analysis_cfg);
            form.mode = mode;
            form.c0 = c0.into();
            assert!(p.set_seismic_conditions(&form).unwrap());
            let report = p.session.frame_review_task(None, 1., true)();
            assert!(report.weights.unwrap().is_ok());
            let error = report.seismic.unwrap().unwrap_err();
            assert!(error.contains(reason), "{error}");
        }
    }
}
