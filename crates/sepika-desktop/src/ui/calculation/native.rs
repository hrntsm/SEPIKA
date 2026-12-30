use super::{Arc, AtomicBool, Calculation, Context, Ordering, Scope, Shell, Stage, progress};
use sepika_app::app::App;
use std::sync::mpsc::{Receiver, TryRecvError};

pub(super) struct Run {
    rx: Receiver<Stage>,
    task: gpui::Task<Result<Calculation, String>>,
    executor: gpui::BackgroundExecutor,
}
impl Run {
    pub(super) fn start(
        app: &App,
        scope: Scope,
        cancelled: Arc<AtomicBool>,
        cx: &mut Context<Shell>,
    ) -> Result<Self, String> {
        let (tx, rx) = std::sync::mpsc::channel();
        let work = app.calculation_task(scope, move |stage| {
            if cancelled.load(Ordering::Acquire) {
                return Err("計算を停止しました".into());
            }
            tx.send(stage)
                .map_err(|_| "画面を閉じたため計算を停止しました".to_string())
        });
        let task = cx.background_executor().spawn(async move {
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(work))
                .unwrap_or_else(|_| Err("計算を完了できませんでした".into()))
        });

        Ok(Self {
            rx,
            task,
            executor: cx.background_executor().clone(),
        })
    }
    pub(super) async fn wait(
        self,
        mut update: impl FnMut(String) -> bool,
    ) -> Result<Calculation, String> {
        loop {
            match self.rx.try_recv() {
                Ok(stage) => {
                    if !update(progress(stage).into()) {
                        return Err("画面を閉じたため計算を停止しました".into());
                    }
                }
                Err(TryRecvError::Empty) => {
                    self.executor
                        .timer(std::time::Duration::from_millis(80))
                        .await
                }
                Err(TryRecvError::Disconnected) => return self.task.await,
            }
        }
    }
}

pub(in crate::ui) fn preview(
    app: &App,
    cx: &mut Context<Shell>,
) -> Result<gpui::Task<super::PreviewResult>, String> {
    let compute = app.checked_ratio_task()?;
    Ok(cx.background_executor().spawn(async move {
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(compute))
            .unwrap_or_else(|_| Err("一括検定を完了できませんでした".into()))
    }))
}
