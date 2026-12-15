//! 指定RC梁・柱の初到達と対象層の保有水平耐力。
use sepika_core::model::Model;
use sepika_solver::nonlinear::pushover::PushoverResult;
use sepika_solver::statics::analysis::SeismicDir;

/// 同じ解析の指定部材の初到達と層せん断力 [N]。採用保留理由があれば参考値に限る。
pub fn brittle_qu(
    model: &Model,
    run: &PushoverResult,
    dir: SeismicDir,
) -> Result<Option<sepika_solver::nonlinear::pushover::BrittleQu>, String> {
    run.brittle_qu(model, dir, sepika_design_jp::ultimate::brittle_shear_ratios)
}
