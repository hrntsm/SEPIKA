//! 解析ジョブ（モデルの解析前処理・解析条件・各解析の純粋計算）。
//!
//! - [`auto_loads`] — 荷重ケースの自動生成（DL/LL/EX/EY。モデルは書き換えない）
//! - [`prepare`] — 解析前処理（剛域・仕口パネル・荷重ケースの自動同期）
//! - [`settings`] — 解析条件（[`settings::AnalysisSettings`]）
//! - [`compute`] — 各解析の純粋計算（所有モデル＋解析条件 → 結果）
//! - [`holding`] — 保有水平耐力の評価点、部材種別と層別判定
//! - [`sample_wave`] — 正弦減衰のサンプル地震波（[`sample_wave::sample_ground_motion`]）
//! - [`ultimate_demand`] — 終局検定用の部材需要組み立て（[`ultimate_demand::member_demand_from_static_forces`] 等）
//! - [`error`] — ジョブのエラー型（[`error::JobError`]）

pub mod auto_loads;
pub mod brittle;
pub mod calculation;
pub mod cmq;
pub mod compute;
pub mod design_q0;
pub mod error;
pub mod holding;
pub mod lumped_mass;
pub mod member_design;
mod parallel_seismic;
pub use parallel_seismic::compute_story_metrics;
pub mod preparation_result;
pub mod prepare;
pub mod sample_wave;
pub mod segment_analysis;
pub mod settings;
pub mod static_analysis;
pub mod steel_route_two;
pub mod ultimate_demand;
pub mod weight_preparation;

pub use auto_loads::{
    apply_auto_load_cases, compute_auto_load_cases, compute_dl_beam_loads,
    compute_gravity_auto_load_cases, compute_seismic_auto_load_cases, wall_support_ratios,
    AutoLoadCaseContent, AutoLoadComputeResult,
};
pub use design_q0::{
    gravity_case_ids_for_design, gravity_case_ids_for_seismic_weight,
    simple_beam_q0_by_gravity_cases,
};
pub use error::{JobError, JobResult};
pub use lumped_mass::{build_lumped_mass, LumpedMassBuildInput};
pub use prepare::{apply_rigid_zones_and_panels, prepare_model_for_analysis, PrepareReport};
pub use sample_wave::{
    build_ground_motion, build_xy_ground_motion, lumped_accel_from_wave, sample_ground_motion,
    sample_lumped_ground_motion,
};
pub use settings::AnalysisSettings;
pub use ultimate_demand::{
    complete_ultimate_static_demand, member_demand_from_static_forces,
    q_long_map_from_member_forces,
};

/// OVIKA の記録には両環境で標準ライブラリの時刻型を使用する。
pub fn record_time() -> std::time::SystemTime {
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::time::SystemTime::now()
    }
    #[cfg(target_arch = "wasm32")]
    {
        use web_time::SystemTime;
        std::time::UNIX_EPOCH
            + SystemTime::now()
                .duration_since(SystemTime::UNIX_EPOCH)
                .unwrap_or_default()
    }
}

#[cfg(test)]
#[path = "../../sepika-core/tests/support/frame_members.rs"]
mod frame_members;
