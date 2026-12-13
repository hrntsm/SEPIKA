//! 非線形（漸増）静的解析。
//!
//! - [`pushover`] —   荷重増分プッシュオーバー解析
pub mod pushover;
pub(crate) mod wall_reference;

use crate::statics::analysis::{
    approximate_period_s, build_seismic_load_case_from_model, standard_seismic_cases, SeismicCfg,
    SeismicDir,
};
use sepika_core::model::{LoadCase, Model};
pub use wall_reference::needs_wall_reference;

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
