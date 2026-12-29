//! 保有水平耐力と設計用 Ds の採用に必要な確認事項。

use super::HoldingModel;
use sepika_design_jp::secondary::steel_ds::SteelDsChecks;
use sepika_solver::nonlinear::pushover::PushoverResult;
use sepika_solver::statics::analysis::SeismicDir;

impl HoldingModel<'_> {
    /// 解析入力を照合した壁せん断破壊時の run と、初回崩壊時の Ds 採用状況に対応する保留理由。
    pub fn adoption_reasons(
        &self,
        direction: SeismicDir,
        wall_failure_run: Option<&PushoverResult>,
        first_collapse_ds: bool,
        steel_checks: Option<&SteelDsChecks>,
        noncollapsed: &[super::NoncollapsedStoryDs],
        output: Option<&super::HoldingOutput>,
    ) -> Vec<String> {
        sepika_design_jp::secondary::adoption::evaluated_reasons(
            self.original,
            self.expanded(),
            direction,
            wall_failure_run,
            first_collapse_ds,
            steel_checks,
            noncollapsed,
            output.and_then(|o| o.adoption_status.as_ref()),
        )
    }
}
