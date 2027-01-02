//! 非線形（漸増）静的解析。
//!
//! - [`pushover`] —   荷重増分プッシュオーバー解析
pub(crate) mod equilibrium;
pub mod pushover;
pub(crate) mod wall_reference;

use crate::statics::analysis::{
    approximate_period_s, build_seismic_load_case_from_model, standard_seismic_cases, SeismicCfg,
    SeismicDir,
};
use sepika_core::model::{LoadCase, Model};
pub use wall_reference::needs_wall_reference;

/// 有効な長期架構用の項だけを節点荷重・部材荷重に展開する。空なら初期載荷なし。
pub(crate) fn gravity_case(
    model: &Model,
    terms: &[(sepika_core::ids::LoadCaseId, f64)],
) -> Result<LoadCase, String> {
    let mut gravity = LoadCase {
        origin: Default::default(),
        id: sepika_core::ids::LoadCaseId(0),
        name: "長期架構用".into(),
        nodal: Vec::new(),
        member: Vec::new(),
        kind: sepika_core::model::LoadCaseKind::Dead,
    };
    let mut active = Vec::with_capacity(terms.len());
    for &(id, factor) in terms {
        if !factor.is_finite() || factor == 0.0 || active.contains(&id) {
            return Err(format!(
                "長期架構用の荷重ケース {} の係数が無効か、項が重複しています",
                id.0
            ));
        }
        let source = model
            .load_cases
            .iter()
            .find(|case| case.id == id)
            .ok_or_else(|| format!("長期架構用の荷重ケース {} がありません", id.0))?;
        active.push(id);
        gravity.append_scaled_loads(source, factor);
    }
    sepika_element::factory::ensure_rc_beam_reference_loads(model, &active)?;
    Ok(gravity)
}

fn seismic_cases(model: &Model) -> Result<[LoadCase; 2], String> {
    if let Some(cases) = standard_seismic_cases(model)? {
        return Ok(cases.map(Clone::clone));
    }
    // ソルバー単体では標準ケースを持たず副剛床のCiを直接指定するモデルも扱う。
    let t = approximate_period_s(model);
    let generate = |dir| {
        build_seismic_load_case_from_model(
            model,
            SeismicCfg {
                dir,
                ..Default::default()
            },
            t,
        )
        .map_err(|e| format!("E{dir:?}: {e}"))
    };
    Ok([generate(SeismicDir::X)?, generate(SeismicDir::Y)?])
}
