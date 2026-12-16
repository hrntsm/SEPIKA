use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::model::{LoadCombination, Model};
use sepika_design_jp::steel_route_two::{route_two_cases, SteelRouteTwoDemand};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::StaticOnce;

/// 保存した長期・地震のケース応答から、割増しと軸力伝達後の断面力を求める。
pub fn steel_route_two_demand<'r>(
    model: &Model,
    combination: &LoadCombination,
    total: &[(ElemId, MemberForces)],
    gravity: &[(ElemId, MemberForces)],
    case_response: impl FnOnce(LoadCaseId) -> Option<&'r StaticOnce>,
) -> Result<SteelRouteTwoDemand, String> {
    let cases = route_two_cases(model, combination)?;
    let layers = model.layers();
    cases.validate_analysis(&layers)?;
    let earthquake =
        case_response(cases.earthquake.id).ok_or("地震ケースの保存応答がありません")?;
    let forces = earthquake
        .seismic_forces
        .as_ref()
        .ok_or("地震ケースの層切断力と鉛直端力がありません")?;
    let stories = cases.story_factors(model, &layers, &forces.story_cuts)?;
    sepika_design_jp::steel_route_two::amplified_demand(
        model, stories, total, gravity, earthquake, cases.sign,
    )
}
