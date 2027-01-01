use super::super::*;

impl App {
    /// 設計用固有周期 \[s\]。精算では現入力に一致する固有値解析結果を要求する。
    pub fn design_seismic_period(&self) -> Result<f64, String> {
        if self.core.analysis_cfg.ai_mode == AiMode::SemiPrecise {
            self.require_result_input(ResultInputKey::Modal)?;
        }
        let period = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.modal.as_ref())
            .and_then(|m| m.period.first().copied());
        self.core
            .analysis_cfg
            .seismic_period_s(&self.core.model, period)
            .ok_or_else(|| {
                "固有値解析の有効な一次周期がありません。固有値解析を再実行してください。".into()
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn precise_period_requires_existing_modal_input_record() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        app.core.analysis_cfg.ai_mode = AiMode::SemiPrecise;
        assert!(app
            .design_seismic_period()
            .unwrap_err()
            .contains("入力識別情報"));
        app.run_eigen(1);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        assert!(app.design_seismic_period().unwrap() > 0.0);
        app.core.model.materials[0].density *= 0.9;
        assert!(app
            .design_seismic_period()
            .unwrap_err()
            .contains("一致しません"));
        app.core.model.materials[0].density /= 0.9;
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .input_records
            .clear();
        assert!(app
            .design_seismic_period()
            .unwrap_err()
            .contains("入力識別情報"));
    }
}
