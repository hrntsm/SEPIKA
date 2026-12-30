use super::*;
use anyhow::{Result, anyhow};

impl start::Start {
    pub(super) fn load_recent(&mut self) {
        match sepika_app::app::App::recent_projects() {
            Ok(paths) => {
                self.recent = paths
                    .into_iter()
                    .map(|path| start::Recent {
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

impl Shell {
    pub(super) fn open_recent(&mut self, i: usize, cx: &mut Context<Self>) {
        if let Some(item) = self.start.recent.get(i) {
            self.open(item.path.clone(), cx);
        }
    }
    pub(super) fn choose_file(&mut self, cx: &mut Context<Self>) {
        let paths = cx.prompt_for_paths(gpui::PathPromptOptions {
            files: true,
            directories: false,
            multiple: false,
            prompt: Some("SEPIKA 物件（.ovika）を開く".into()),
        });
        cx.spawn(async move |this, cx| {
            let result = paths.await;
            let _ = this.update(cx, |shell, cx| match result {
                Ok(Ok(Some(mut paths))) => {
                    if let Some(path) = paths.pop() {
                        shell.open(path, cx)
                    }
                }
                Ok(Ok(None)) => {}
                _ => {
                    shell.log("Error　ファイル選択に失敗しました".into());
                    cx.notify()
                }
            });
        })
        .detach();
    }
    pub(super) fn open(&mut self, path: PathBuf, cx: &mut Context<Self>) {
        if self.loading {
            return;
        }
        self.loading = true;
        let name = path
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        self.log(format!("読込中　{}", path.display()));
        let task = cx
            .background_executor()
            .spawn(async move { Project::open(path) });
        cx.spawn(async move |this, cx| {
            let result = task.await;
            let _ = this.update(cx, |shell, cx| {
                shell.loading = false;
                match result {
                    Ok(p) => {
                        shell.log(format!(
                            "{}　{} 件を読み込みました",
                            p.title,
                            p.members.len()
                        ));
                        shell.install_project(p, ProjectOrigin::Opened);
                        shell.remember_project();
                    }
                    Err(e) => {
                        shell.state.dock = Dock::Command;
                        shell.dirty = true;
                        shell.start.message = format!("読込失敗　{name}　{e}");
                        shell.log(format!("Error　{name}　{e}"))
                    }
                }
                cx.notify();
            });
        })
        .detach();
        cx.notify();
    }
    pub(super) fn persist(&mut self, path: PathBuf) -> Result<String> {
        self.state.project.save(path)?;
        self.remember_project();
        self.discard_recovery();
        self.autosave.reset(&self.state.project, false);
        crate::prefs::save(&self.state)?;
        Ok(format!("保存しました　{}", self.state.project.title))
    }
    pub(super) fn request_save(&mut self, as_new: bool, cx: &mut Context<Self>) -> Result<String> {
        let path = self.state.project.path.clone();
        if !as_new && let Some(p) = path {
            self.ask(Guard::Overwrite(p), cx);
            return Ok(String::new());
        }
        let dir = path
            .as_ref()
            .and_then(|p| p.parent())
            .map(PathBuf::from)
            .unwrap_or_else(|| std::env::current_dir().unwrap_or_default());
        let prompt = cx.prompt_for_new_path(&dir, Some("建物.ovika"));
        self.loading = true;
        cx.spawn(async move |this, cx| {
            let result = prompt.await;
            let _ = this.update(cx, |shell, cx| {
                shell.loading = false;
                let msg = match result {
                    Ok(Ok(Some(mut path))) => {
                        if !path
                            .extension()
                            .is_some_and(|s| s.eq_ignore_ascii_case("ovika"))
                        {
                            path.as_mut_os_string().push(".ovika")
                        }
                        if path.exists() {
                            shell.ask(Guard::Overwrite(path), cx);
                            Ok(String::new())
                        } else {
                            shell.persist(path)
                        }
                    }
                    Ok(Ok(None)) => Ok("保存を取り消しました".into()),
                    _ => Err(anyhow!("保存先を選択できません")),
                };
                shell.note_build(msg, cx)
            });
        })
        .detach();
        Ok(String::new())
    }
}
impl Shell {
    fn remember_project(&mut self) {
        if let Some(path) = &self.state.project.path
            && let Err(e) = sepika_app::app::App::remember_project(path)
        {
            self.log(format!("Warn　物件履歴を保存できません　{e}"));
        }
    }

    pub(super) fn offer_recovery(&mut self, cx: &mut Context<Self>) {
        match sepika_app::app::Recovery::latest() {
            Ok(Some(copy)) => self.ask(super::Guard::Recover(copy), cx),
            Ok(None) => {}
            Err(e) => self.log(format!("Warn　復元用コピーを確認できません　{e}")),
        }
    }
    pub(super) fn discard_recovery(&mut self) {
        if let Some(copy) = self.recovery.take()
            && let Err(e) = copy.discard()
        {
            self.log(format!("Warn　復元用コピーが残っています　{e}"));
        }
    }
    pub(super) fn save_recovery(&mut self, serial: u32) -> anyhow::Result<()> {
        let project = &mut self.state.project;
        let data = project.session.ovika_bytes().map_err(anyhow::Error::msg)?;
        if self.recovery.is_none() {
            self.recovery = Some(sepika_app::app::Recovery::create(&project.title)?);
        }
        self.recovery.as_ref().unwrap().write(&data)?;
        self.autosave.finish(serial, true);
        Ok(())
    }
}
