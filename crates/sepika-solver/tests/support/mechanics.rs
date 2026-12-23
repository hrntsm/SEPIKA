//! 力学応答だけを検証する試験用。鋼材の採否と打切りを含む試験は設計側で行う。
use sepika_core::model::Model;
use sepika_element::behavior::{ElementBehavior, LoadedFrameResponse};
use sepika_solver::nonlinear::pushover::{SteelEvaluation, SteelLimitCheck};

pub struct Mechanics;
impl SteelEvaluation for Mechanics {
    fn new(_: &Model) -> Self {
        Self
    }
    fn needs_responses(&self) -> bool {
        false
    }
    fn initial_checks(&self) -> &[SteelLimitCheck] {
        &[]
    }
    fn material_issue(&self, _: &Model) -> Option<String> {
        None
    }
    fn evaluate_step(
        &self,
        _: &Model,
        _: &[Option<LoadedFrameResponse>],
        _: &[Box<dyn ElementBehavior>],
    ) -> Vec<SteelLimitCheck> {
        vec![]
    }
    fn stop_reason(&self, _: &[Box<dyn ElementBehavior>], _: &[SteelLimitCheck]) -> Option<String> {
        None
    }
    fn prevents_adoption(&self, _: &SteelLimitCheck) -> bool {
        unreachable!()
    }
}
