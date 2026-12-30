use super::*;
mod view;
#[derive(Default)]
pub(super) struct Start {
    pub(super) visible: bool,
    pub(super) message: String,
    pub(super) recent: Vec<Recent>,
    page: Page,
    focus: usize,
    returning: bool,
    scroll: gpui::ScrollHandle,
}
#[derive(Default, Clone, Copy, PartialEq)]
enum Page {
    #[default]
    Home,
    New(usize),
    Help,
}

#[derive(serde::Deserialize)]
pub(super) struct Recent {
    name: String,
    detail: String,
    #[cfg(windows)]
    path: PathBuf,
    #[cfg(target_arch = "wasm32")]
    id: String,
}

impl Start {
    fn choices(&self, command: &str) -> Vec<Choice> {
        use Choice::*;
        let mut items = match self.page {
            Page::Home => {
                if self.recent.is_empty() {
                    vec![Sample, New, Open, Help]
                } else {
                    let query = command.trim().to_lowercase();
                    let mut hits: Vec<_> = self
                        .recent
                        .iter()
                        .enumerate()
                        .filter(|(_, r)| r.name.to_lowercase().contains(&query))
                        .map(|(i, _)| File(i))
                        .collect();
                    if query.is_empty() {
                        hits.extend([New, Open, Sample, Help]);
                    }
                    hits
                }
            }
            Page::Help => vec![Back],
            Page::New(_) => vec![Create, Mode(0), Mode(1), Mode(2), Mode(3), Back],
        };
        if self.page == Page::Home && self.returning && command.is_empty() {
            items.push(Back)
        }
        items
    }

    #[cfg(windows)]
    pub(super) fn load_recent(&mut self) {
        match sepika_app::app::App::recent_projects() {
            Ok(paths) => {
                self.recent = paths
                    .into_iter()
                    .map(|path| Recent {
                        name: path
                            .file_stem()
                            .unwrap_or_default()
                            .to_string_lossy()
                            .into_owned(),
                        detail: path.display().to_string(),
                        path,
                    })
                    .collect()
            }
            Err(e) => self.message = format!("履歴を読み込めません　{e}"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Choice {
    Sample,
    New,
    Open,
    Help,
    File(usize),
    Mode(usize),
    Create,
    Back,
    Theme,
    #[cfg(windows)]
    Recover,
    #[cfg(windows)]
    Later,
}

impl Shell {
    pub(super) fn show_start(&mut self, cx: &mut Context<Self>) {
        if self.editor.tool.is_some()
            || self.editor.in_progress()
            || self.detached
            || self.autosave.needs_confirmation(&self.state.project)
        {
            self.log("編集を終了し、物件を保存してからスタートに戻ってください。別ウィンドウは閉じてください".into());
            cx.notify();
            return;
        }
        self.start = Start {
            visible: true,
            returning: true,
            ..Start::default()
        };
        #[cfg(windows)]
        self.start.load_recent();
        #[cfg(target_arch = "wasm32")]
        storage::refresh_start();
        self.command.clear();
        self.drag = None;
        self.picking = None;
        self.sheets.clear();
        self.dirty = true;
        cx.notify();
    }

    fn choices(&self) -> Vec<Choice> {
        #[cfg(windows)]
        if matches!(self.editor.guard, Some(Guard::Recover(_))) {
            return vec![Choice::Recover, Choice::Later];
        }
        self.start.choices(&self.command)
    }

    fn activate(&mut self, choice: Choice, cx: &mut Context<Self>) -> anyhow::Result<()> {
        use Choice::*;
        match choice {
            Theme => {
                self.state.theme = (self.state.theme + 1) % THEMES.len();
                return Ok(());
            }
            Back if self.start.page == Page::Home => {
                self.start.visible = false;
                self.dirty = true;
            }
            Back => self.start.page = Page::Home,
            Help => self.start.page = Page::Help,
            Sample => {
                let p = Project::office()?;
                self.install_project(p, false);
                #[cfg(target_arch = "wasm32")]
                storage::new_project(true);
                self.begin_lesson();
            }
            Open => self.choose_file(cx),
            File(i) => {
                if let Some(item) = self.start.recent.get(i) {
                    #[cfg(windows)]
                    self.open(item.path.clone(), cx);
                    #[cfg(target_arch = "wasm32")]
                    storage::open_recent(&item.id);
                }
            }
            New => {
                self.start.page = Page::New(0);
                self.command = super::build::FRAME_DEFAULT.into();
                return Ok(());
            }
            Mode(i) => {
                self.start.page = Page::New(i);
                return Ok(());
            }
            Create => {
                if let Page::New(i) = self.start.page {
                    let p = crate::editing::frame(&self.command, i)?;
                    self.install_project(p, true);
                    self.log("新規物件を作成しました。伏図で入力を始めてください".into());
                }
            }
            #[cfg(windows)]
            Recover => {
                self.build_action(Build::Proceed, cx)?;
            }
            #[cfg(windows)]
            Later => {
                self.build_action(Build::Cancel, cx)?;
            }
        }
        self.command.clear();
        Ok(())
    }

    fn start_choice(&mut self, choice: Choice, cx: &mut Context<Self>) {
        if self.loading || self.preedit.is_some() {
            return;
        }
        #[cfg(windows)]
        if self.editor.guard.is_some() && !matches!(choice, Choice::Recover | Choice::Later) {
            return;
        }
        self.reset_start_search();
        self.start.message.clear();
        if let Err(e) = self.activate(choice, cx) {
            self.start.message = format!("Error　{e}")
        }
        cx.notify();
    }

    pub(super) fn start_key(&mut self, e: &KeyDownEvent, cx: &mut Context<Self>) {
        use Choice::*;
        let k = &e.keystroke;
        let choices = self.choices();
        let n = choices.len().max(1);
        if self.loading {
            return;
        }
        match k.key.as_str() {
            "escape" if self.editor.guard.is_some() => {
                #[cfg(windows)]
                self.start_choice(Later, cx);
            }
            "escape" if self.start.page != Page::Home => self.start_choice(Back, cx),
            "escape" if self.command.is_empty() && self.start.returning => {
                self.start_choice(Back, cx)
            }
            "escape" => {
                self.command.clear();
                self.reset_start_search();
            }
            "tab" | "up" | "down" => {
                self.start.focus = (self.start.focus
                    + if k.key == "up" || k.modifiers.shift {
                        n - 1
                    } else {
                        1
                    })
                    % n;
                if matches!(choices.get(self.start.focus), Some(File(_))) {
                    self.start.scroll.scroll_to_item(self.start.focus);
                }
            }
            "enter" => {
                if let Some(&item) = choices.get(self.start.focus % n) {
                    self.start_choice(item, cx)
                }
            }
            "f1" => self.start_choice(Help, cx),
            "o" if k.modifiers.control => self.start_choice(Open, cx),
            "n" if k.modifiers.control => self.start_choice(New, cx),
            "a" if k.modifiers.control && matches!(self.start.page, Page::New(_)) => {
                self.command.clear()
            }
            "backspace" => {
                self.command.pop();
                self.reset_start_search();
            }
            #[cfg(target_arch = "wasm32")]
            _ if !k.modifiers.control && !k.modifiers.alt => {
                if let Some(text) = k
                    .key_char
                    .as_ref()
                    .or_else(|| (k.key.len() == 1).then_some(&k.key))
                {
                    self.commit_text(None, text);
                }
            }
            _ => {}
        }
        cx.notify();
    }

    pub(super) fn reset_start_search(&mut self) {
        self.start.focus = 0;
        self.start.scroll.scroll_to_item(0);
    }

    pub(super) fn start_accepts_text(&self) -> bool {
        self.start.page != Page::Home || !self.start.recent.is_empty()
    }
}

#[cfg(all(test, windows))]
mod tests {
    use super::*;
    #[test]
    fn 初回は例題を選び履歴があれば直近の物件を選ぶ() {
        use Choice::*;
        let mut s = Start::default();
        assert_eq!(s.choices(""), [Sample, New, Open, Help]);
        for name in ["中央ビル", "南棟B"] {
            s.recent.push(Recent {
                name: name.into(),
                detail: String::new(),
                path: name.into(),
            });
        }
        assert_eq!(s.choices(""), [File(0), File(1), New, Open, Sample, Help]);
        assert_eq!(s.choices("棟b"), [File(1)]);
        assert!(s.choices("別棟").is_empty());
    }
}
