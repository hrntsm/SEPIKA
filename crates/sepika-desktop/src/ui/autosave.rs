use super::{Context, Project, Shell};
use std::time::Duration;

#[derive(Debug, PartialEq, Eq, Default)]
enum Status {
    #[default]
    Idle,
    Waiting,
    Saving,
    Saved,
    Failed,
}

#[derive(Default)]
pub(super) struct Autosave {
    observed: Option<(u64, u64)>,
    serial: u32,
    status: Status,
    timer: Option<gpui::Task<()>>,
    #[cfg(any(target_arch = "wasm32", test))]
    archive: Option<((u64, u64), Vec<u8>)>,
}

impl Autosave {
    pub(super) fn opened(project: &Project) -> Self {
        Self {
            observed: Some(project.session.save_revision()),
            ..Self::default()
        }
    }

    pub(super) fn reset(&mut self, project: &Project, new: bool) {
        self.serial = self.serial.wrapping_add(1);
        self.observed = (!new).then(|| project.session.save_revision());
        self.timer = None;
        #[cfg(any(target_arch = "wasm32", test))]
        {
            self.archive = None;
        }
        self.status = Status::Idle;
    }

    // 読み込んだファイルには失効済みの記録が残り得るため、アプリで再生成した出力だけを再利用する。
    #[cfg(any(target_arch = "wasm32", test))]
    pub(super) fn archive(&mut self, project: &mut Project) -> anyhow::Result<&[u8]> {
        let revision = project.session.save_revision();
        if self
            .archive
            .as_ref()
            .is_none_or(|(saved, _)| *saved != revision)
        {
            self.archive = None;
            let bytes = project.session.ovika_bytes().map_err(anyhow::Error::msg)?;
            self.archive = Some((revision, bytes));
        }
        Ok(&self.archive.as_ref().unwrap().1)
    }

    fn observe(&mut self, project: &Project) -> Option<u32> {
        let revision = project.session.save_revision();
        if self.observed == Some(revision) {
            return None;
        }
        self.observed = Some(revision);
        #[cfg(any(target_arch = "wasm32", test))]
        if self
            .archive
            .as_ref()
            .is_some_and(|(saved, _)| *saved != revision)
        {
            self.archive = None;
        }
        self.serial = self.serial.wrapping_add(1);
        self.status = Status::Waiting;
        Some(self.serial)
    }

    pub(super) fn finish(&mut self, serial: u32, ok: bool) {
        if self.serial == serial && self.status == Status::Saving {
            self.status = if ok { Status::Saved } else { Status::Failed };
        }
    }

    pub(super) fn failed(&self) -> bool {
        self.status == Status::Failed
    }
    pub(super) fn needs_confirmation(&self, project: &Project) -> bool {
        if cfg!(windows) {
            project.unsaved()
        } else {
            matches!(
                self.status,
                Status::Failed | Status::Waiting | Status::Saving
            ) || (self.status == Status::Idle && project.unsaved())
        }
    }
    #[cfg(target_arch = "wasm32")]
    pub(super) fn importing(&mut self) -> u32 {
        self.status = Status::Saving;
        self.serial
    }
    pub(super) fn retry(&mut self) {
        if self.failed() {
            self.observed = None;
        }
    }
    pub(super) fn label(&self) -> Option<&'static str> {
        match self.status {
            Status::Idle => None,
            Status::Waiting => Some("保存待ち"),
            Status::Saving => Some("保存中"),
            Status::Saved if cfg!(windows) => Some("復元用に保存"),
            Status::Saved => Some("自動保存済み"),
            Status::Failed => Some("保存失敗"),
        }
    }
}

impl Shell {
    pub(super) fn observe_changes(&mut self, cx: &mut Context<Self>) {
        let Some(serial) = self.autosave.observe(&self.state.project) else {
            return;
        };
        #[cfg(target_arch = "wasm32")]
        super::storage::changed();
        self.autosave.timer = Some(cx.spawn(async move |this, cx| {
            cx.background_executor()
                .timer(Duration::from_millis(350))
                .await;
            let _ = this.update(cx, |shell, cx| {
                if serial != shell.autosave.serial || shell.autosave.status != Status::Waiting {
                    return;
                }
                if shell.autosave.observed != Some(shell.state.project.session.save_revision()) {
                    cx.notify();
                    return;
                }
                shell.autosave.status = Status::Saving;
                if let Err(e) = shell.save_recovery(serial) {
                    shell.autosave.finish(serial, false);
                    #[cfg(target_arch = "wasm32")]
                    super::storage::error(&e.to_string());
                    shell.log(format!("Error　自動保存に失敗しました　{e}"));
                }
                cx.notify();
            });
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_app::app::calculation::CalculationScope;

    #[test]
    fn 小梁の追加と取消とやり直しの各確定で保存し表示の変更では保存しない() {
        use crate::{
            editing,
            state::{State, View},
        };
        use sepika_app::ids::SectionId;
        let mut state = State::default();
        state.load(editing::frame("9000 / 6000 / 3500", 0).unwrap());
        let mut save = Autosave::opened(&state.project);
        state.stage = 2;
        assert_eq!(save.observe(&state.project), None);
        let region = &editing::regions(&state, View::Plan)[0];
        let draft = editing::divide(&state.project, region, Some(SectionId(2)), 3, false).unwrap();
        assert_eq!(save.observe(&state.project), None);
        state.project.commit(draft.ops, "小梁").unwrap();
        assert!(save.observe(&state.project).is_some());
        for redo in [false, true] {
            state.project.history(redo).unwrap();
            assert!(save.observe(&state.project).is_some());
            assert_eq!(save.observe(&state.project), None);
        }
        save.status = Status::Saving;
        save.finish(save.serial, false);
        assert!(save.failed());
        save.retry();
        assert!(save.observe(&state.project).is_some());
    }

    #[test]
    fn 出力は入力と計算記録の両方が同じ間だけ再利用し物件切替で破棄する() {
        let mut p = Project::example();
        let mut a = Autosave::opened(&p);
        let original = a.archive(&mut p).unwrap().to_vec();
        let mut cfg = p.session.state().analysis_cfg;
        cfg.z = 0.9;
        assert!(p.session.commit_analysis_settings(cfg));
        let changed = a.archive(&mut p).unwrap().to_vec();
        assert_ne!(original, changed);
        let read = Project::from_ovika("条件.ovika".into(), &changed).unwrap();
        assert_eq!(read.session.state().analysis_cfg.z, 0.9);
        let run = p
            .session
            .calculation_task(CalculationScope::Preparation, |_| Ok(()))()
        .unwrap();
        p.session.apply_calculation(run).unwrap();
        let updated = a.archive(&mut p).unwrap();
        let read = Project::from_ovika("記録.ovika".into(), updated).unwrap();
        assert!(read.session.state().scoped.preparation.is_some());
        assert_ne!(updated, changed);
        let cached = updated.as_ptr();
        assert_eq!(a.archive(&mut p).unwrap().as_ptr(), cached);
        a.reset(&Project::example(), false);
        assert!(a.archive.is_none());
    }

    #[test]
    fn 自動保存は地震力条件と計算記録を検知し遅れた完了は新しい版に適用しない() {
        let mut p = Project::example();
        let mut a = Autosave::opened(&p);
        assert_eq!(a.observe(&p), None);
        let mut settings = p.session.state().analysis_cfg;
        settings.z = 0.9;
        assert!(p.session.commit_analysis_settings(settings));
        let changed = a.observe(&p).unwrap();
        a.status = Status::Saving;
        assert!(!p.session.commit_analysis_settings(settings));
        assert_eq!(a.observe(&p), None);
        let run = p
            .session
            .calculation_task(CalculationScope::Preparation, |_| Ok(()))()
        .unwrap();
        p.session.apply_calculation(run).unwrap();
        let record = a.observe(&p).unwrap();
        a.status = Status::Saving;
        a.finish(changed, true);
        assert_eq!(a.status, Status::Saving);
        a.finish(record, true);
        assert_eq!(a.status, Status::Saved);
        a.reset(&p, true);
        assert!(a.observe(&p).is_some());
        a.reset(&p, false);
        assert_eq!(a.observe(&p), None);
    }
}
