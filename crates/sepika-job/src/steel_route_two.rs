use sepika_core::ids::LoadCaseId;
use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, Model};
use sepika_design_jp::steel_route_two::{route_two_cases, RouteTwoCases, SteelRouteTwoDemand};
use sepika_solver::statics::analysis::Analysis;
use sepika_solver::statics::linear::{ShortTermComponentSolution, StaticOnce};

pub(crate) fn unamplified_response(
    model: &Model,
    combination: &LoadCombination,
    analysis: &Analysis<'_>,
) -> Option<Result<StaticOnce, String>> {
    let cases = route_two_cases(model, combination).ok()?;
    Some(
        solve_route_two_components(model, combination, &cases, analysis)
            .map(|response| response.total),
    )
}

fn solve_route_two_components(
    model: &Model,
    combination: &LoadCombination,
    cases: &RouteTwoCases<'_>,
    analysis: &Analysis<'_>,
) -> Result<ShortTermComponentSolution, String> {
    let mut gravity = component_case("S造ルート2の長期荷重");
    for (id, factor) in crate::design_gravity_terms(model, &cases.terms) {
        let source = model
            .load_cases
            .iter()
            .find(|case| case.id == id)
            .ok_or_else(|| format!("重力荷重ケース {} がありません", id.0))?;
        gravity.append_scaled_loads(source, factor);
    }
    let mut earthquake = component_case("S造ルート2の地震荷重");
    earthquake.append_scaled_loads(cases.earthquake, cases.sign);
    analysis
        .short_term_load_components(&combination.name, &[gravity, earthquake])
        .map_err(|e| e.to_string())
}

/// 前処理済みのモデルで、選択した正・負いずれかの標準 EX/EY 組合せの応力を求める。
pub fn steel_route_two_demand(
    model: &Model,
    combination: &LoadCombination,
) -> Result<SteelRouteTwoDemand, String> {
    let cases = route_two_cases(model, combination)?;
    let layers = model.layers();
    cases.validate_analysis(model, &layers)?;
    let analysis = Analysis::prepare(model).map_err(|e| e.to_string())?;
    let seismic_only = analysis
        .signed_ai_story_element_forces(cases.earthquake, cases.sign < 0.0)
        .map_err(|e| e.to_string())?;
    let stories = cases.story_factors(model, &layers, seismic_only)?;
    let solution = solve_route_two_components(model, combination, &cases, &analysis)?;
    sepika_design_jp::steel_route_two::amplified_demand(model, stories, solution)
}

fn component_case(name: &str) -> LoadCase {
    LoadCase {
        id: LoadCaseId(0),
        name: name.into(),
        kind: LoadCaseKind::Seismic,
        origin: Default::default(),
        nodal: Vec::new(),
        member: Vec::new(),
    }
}
