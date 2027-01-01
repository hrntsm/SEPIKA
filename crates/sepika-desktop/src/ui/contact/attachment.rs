use super::*;
#[cfg(windows)]
use std::io::Write;

const NAME: &str = "SEPIKA-model.zip";

impl Shell {
    pub(super) fn can_export_contact_model(&self) -> bool {
        !self.start.visible
            && !self.loading
            && !self.editor.in_progress()
            && self.editor.guard.is_none()
            && !self.review.editing_conditions()
    }

    pub(super) fn export_contact_model(&mut self, _cx: &mut Context<Self>) {
        if !self.can_export_contact_model() {
            return;
        }
        let Some(form) = &mut self.contact else {
            return;
        };
        if !form.preview || !form.share_model {
            form.note = "公開できる架空モデルであることを確認してください。".into();
            return;
        }
        let data = match self.state.project.session.ovika_attachment() {
            Ok(data) if data.len() <= 25 * 1024 * 1024 => data,
            Ok(_) => {
                form.note = "添付上限の 25 MB を超えます。モデルを小さくしてください。".into();
                return;
            }
            Err(e) => {
                form.note = format!("添付用 ZIP を作成できません。{e}");
                return;
            }
        };
        #[cfg(target_arch = "wasm32")]
        {
            output::download_zip(&data, NAME);
            form.note =
                "ZIP のダウンロードを開始しました。GitHub で手動で添付してください。".into();
        }
        #[cfg(windows)]
        {
            let token = Arc::new(());
            form.pending = Some(token.clone());
            let dir = std::env::current_dir().unwrap_or_default();
            let prompt = _cx.prompt_for_new_path(&dir, Some(NAME));
            _cx.spawn(async move |this, cx| {
                let result = match prompt.await {
                    Ok(Ok(Some(path))) => output::destination(path, "zip").and_then(|path| {
                        let mut file = std::fs::File::create_new(path)
                            .map_err(|e| format!("新しい保存先を指定してください。{e}"))?;
                        file.write_all(&data)
                            .map_err(|e| format!("保存失敗　{e}"))?;
                        Ok("ZIP を保存しました。GitHub で手動で添付してください。")
                    }),
                    Ok(Ok(None)) => Ok("保存を取り消しました。"),
                    _ => Err("保存先を選択できません。".into()),
                };
                let _ = this.update(cx, |sh, cx| {
                    if let Some(form) = &mut sh.contact
                        && form
                            .pending
                            .as_ref()
                            .is_some_and(|v| Arc::ptr_eq(v, &token))
                    {
                        form.pending = None;
                        form.note = result.map(String::from).unwrap_or_else(|e| e);
                        cx.notify();
                    }
                });
            })
            .detach();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Cursor, Read};

    #[test]
    fn 保存先を変更せず現在の物件だけを固定名でまとめて再読込できる() {
        let mut p = Project::example();
        p.path = Some("非公開の名前.ovika".into());
        let mut settings = p.session.state().analysis_cfg;
        settings.z = 0.9;
        assert!(p.session.commit_analysis_settings(settings));
        let before = p.session.save_revision();
        let data = p.session.ovika_attachment().unwrap();
        assert_eq!(p.path, Some("非公開の名前.ovika".into()));
        assert_eq!(p.session.save_revision(), before);
        let mut zip = zip::ZipArchive::new(Cursor::new(data)).unwrap();
        assert_eq!(zip.len(), 1);
        let mut bytes = Vec::new();
        zip.by_name("model.ovika")
            .unwrap()
            .read_to_end(&mut bytes)
            .unwrap();
        let restored = Project::from_ovika("model.ovika".into(), &bytes).unwrap();
        assert_eq!(restored.session.state().analysis_cfg.z, 0.9);
        assert_eq!(restored.members.len(), p.members.len());
        assert!(p.session.state().scoped.staleness.unsaved_changes);
    }
}
