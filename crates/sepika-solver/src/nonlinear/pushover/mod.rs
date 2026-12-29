//! プッシュオーバー解析。責務ごとにサブモジュールへ分割する。
//!
//! - `types` — 解析結果・イベントの型定義
//! - `diagnosis` — 接線剛性が特異・非正定値になったときの診断メッセージ
//! - `response` — ベースシア・層せん断・層間変位・屋根変位の算定
//! - `driver` — 長期荷重の初期載荷と荷重増分解析
//! - `hinge` — 曲げヒンジの閾値算定と発生追跡
//! - `ductility` — 部材塑性率の追跡
//! - `shear_yield` — せん断降伏耐力 Qy の算定と降伏イベント追跡
//! - `member_response` — 終局時の部材別応答の算定
//! - `mechanism` — 崩壊機構の判定
//! - `step_record` — 確定ステップの記録（性能曲線・ヒンジ・部材履歴）
//! - `geom` — 幾何ヘルパ（内積・軸圧縮力）

mod capacity_response;
mod diagnosis;
mod driver;
mod ductility;
mod geom;
mod hinge;
pub use hinge::{aggregate_hinges_at, EndHinge};
mod loads;
mod mechanism;
mod member_history;
pub(crate) mod member_response;
pub(crate) mod physical_response;
mod rc_beam_faces;
mod rc_beam_shear;
mod rc_wall_shear;
mod response;
mod shear_yield;
mod steel_limits;
mod step_record;
pub mod story_response;
mod types;
pub mod wall_response;

pub use driver::{
    brittle_index, pushover_analysis, pushover_analysis_recording,
    pushover_analysis_recording_signed, pushover_with_brittle_check, BrittleCheck, PushoverError,
};
pub use rc_wall_shear::{
    BrittleQu, RcWallShearBreak, RcWallShearCheck, RcWallShearHistory, RcWallShearStep,
    RcWallShearUpper, RcWallSideColumnFaces, WallShearExtension,
};
pub use response::{story_drifts_by, story_reference_node};
pub use steel_limits::{SteelEvaluation, SteelLimitCheck, SteelLimitKind};
pub use types::{
    CapacityPoint, DistinctFaceForces, DuctilityMethod, HingeEvent, HingeLevel, MechanismType,
    MemberHistory, MemberShearDiagnostic, MemberShearYield, MemberStepState,
    PushoverMemberResponse, PushoverResult, PushoverSign, PushoverStep, PushoverTarget,
    PushoverTermination, RcBeamFaceIssue, RcBeamFaceState, RcColumnConfirmedActions,
    RcColumnForceIssue, ShearYieldEvent, SteelLimitRecord,
};

#[cfg(test)]
use crate::statics::analysis::SeismicDir;
#[cfg(test)]
use geom::{axial_compression, axial_force_signed};
#[cfg(test)]
use hinge::compute_hinge_thresholds;
#[cfg(test)]
use mechanism::{compute_static_indeterminacy, determine_mechanism};
#[cfg(test)]
use sepika_core::model::{Model, RigidZone};
#[cfg(test)]
use sepika_element::behavior::{Ctx, ElementBehavior, LocalVec};
#[cfg(test)]
use sepika_section::rc_capacity::{rc_qsu_simple, RcCapacityInput};
#[cfg(test)]
use shear_yield::{
    build_shear_yield_thresholds, compute_shear_yield_qy, track_shear_yield, DirThreshold,
    SecMaterials, ShearDir,
};
#[cfg(test)]
use smallvec::SmallVec;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod force_balance_tests;
