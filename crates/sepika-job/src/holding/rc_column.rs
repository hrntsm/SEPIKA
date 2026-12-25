use super::confirmation::ColumnInputs;
use sepika_core::{ids::ElemId, model::Model};
use sepika_design_jp::secondary::holding_capacity as design;
use sepika_design_jp::secondary::rc_column_evaluation::{self, ColumnResponses};
pub use sepika_design_jp::secondary::rc_column_evaluation::{primary_column_faces, ColumnChecks};
use sepika_design_jp::ultimate::RcBondAdoption;
use sepika_solver::nonlinear::pushover::{
    story_response::{ConfirmedStepResponse, EvaluationPoint, EvaluationPurpose},
    PushoverResult,
};
use std::collections::HashMap;

/// Ds、Qu の順で、各採用点の確定応答と柱の確認入力を与える。
pub fn rc_column_bond_checks(
    model: &Model,
    sources: [Option<(&PushoverResult, &EvaluationPoint, &ColumnInputs)>; 2],
) -> HashMap<ElemId, RcBondAdoption> {
    if sources.iter().all(Option::is_none) {
        return HashMap::new();
    }
    let expanded = sepika_core::wall_expand::with_wall_elements(model);

    let [ds, qu] = sources;
    fn confirmed<'a>(
        source: Option<(&'a PushoverResult, &'a EvaluationPoint, &'a ColumnInputs)>,
        purpose: EvaluationPurpose,
    ) -> Option<(
        &'a ConfirmedStepResponse,
        &'a EvaluationPoint,
        &'a ColumnInputs,
    )> {
        let (run, point, inputs) = source?;
        Some((
            design::confirmed_response(run, point, purpose).ok()?,
            point,
            inputs,
        ))
    }
    rc_column_evaluation::rc_column_bond_checks(
        &expanded,
        [
            confirmed(ds, EvaluationPurpose::Ds),
            confirmed(qu, EvaluationPurpose::HoldingCapacity),
        ],
    )
}

/// 壁展開後のモデルと評価点に対応する柱を照査する。採用前の評価点では候補を返す。
pub fn evaluate_columns(
    model: &Model,
    run: &PushoverResult,
    point: &EvaluationPoint,
    adopted: Option<&ColumnInputs>,
    long_term_applied: bool,
    primary: Option<&sepika_solver::statics::linear::StaticOnce>,
    bond_for: &dyn Fn(ElemId) -> RcBondAdoption,
) -> Result<ColumnChecks, String> {
    let record = design::confirmed_response(run, point, point.purpose).map_err(|e| e.reason)?;
    let sign = match super::points::holding_run_sign(run) {
        sepika_solver::nonlinear::pushover::PushoverSign::Positive => 1.,
        sepika_solver::nonlinear::pushover::PushoverSign::Negative => -1.,
    };
    let gravity_record = long_term_applied
        .then(|| gravity_record(run, point))
        .flatten();

    rc_column_evaluation::evaluate_columns(
        model,
        point,
        adopted,
        ColumnResponses {
            record,
            gravity_record,
            primary,
            sign,
            long_term_applied,
        },
        bond_for,
    )
}

fn gravity_record<'a>(
    run: &'a PushoverResult,
    point: &EvaluationPoint,
) -> Option<&'a ConfirmedStepResponse> {
    if run.steps.first()?.load_factor != 0.0 {
        return None;
    }
    let mut gravity = point.clone();
    gravity.step = 0;
    design::confirmed_response(run, &gravity, point.purpose).ok()
}
