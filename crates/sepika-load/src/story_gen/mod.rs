//! 階(Story)への節点・剛床・地震用重量の割り付け。
//!
//! **階そのもの（階名・階レベル・階種別）は利用者が定義するデータであり、本
//! モジュールは書き換えない**（`sepika_core::model::story` のモジュール
//! ドキュメント参照）。ここが決めるのは、その階定義に対して
//!
//! - どの節点がどの階に属するか（**区間**による帰属）
//! - どの節点が剛床に拘束されるか（**床面**による帰属）
//! - 各階の地震用重量と剛床代表節点の質点質量
//!
//! である。地震静的解析(Ai分布)・プッシュオーバー・偏心率計算の前提データを
//! 1 操作で用意する。FL・ΔSL は明示入力を要求し、SL を構造基準に使う。
//!
//! 重量は「自重(線材: ρ·A·L·g、壁: ρ·t·A·g) + 指定荷重ケースの
//! 鉛直下向き荷重」を節点に配分し、階ごとに合計する簡易法(節点支配)による。
//! 柱（2 節点の鉛直梁）は上下節点へ 1/2 ずつ配分し、下階柱なしの RC 柱は
//! 基礎梁下面までの設計重量を下端節点のみへ加算する。梁・ブレースの自重は等分布
//! 荷重の両端 1/2 ずつ、指定荷重ケースの部材荷重は単純支持梁の静定反力
//! （`static_reactions`）で両端に配分する（令88条の地震用重量算定における
//! CMoQo による梁せん断力 Q0 の実務的取扱いに相当。対称荷重では結果的に
//! 自重と同じ 1/2-1/2 になる）。
//!
//! 剛床代表節点は、剛床に含まれる節点の慣性力重心（重量重み付き重心）に
//! 専用の仮想節点として自動生成する（既存節点の流用ではない）。
//! 剛床（剛体ダイアフラム）の取扱いは構造力学（剛体運動の縮約）による。
//! 並進慣性重量は ΣiW、回転慣性重量は ΣiW·ir² となり、スレーブ節点の面内応答は
//! `crates/sepika-solver/src/constraint.rs` の RigidDiaphragm 縮約で
//! ix = Gx − iry·Gθz, iy = Gy + irx·Gθz として復元される。
//!
//! 代表節点の `mass`（[`sepika_core::model::Node::mass`]）は質量方式
//! （[`MassMethod`]、`Model::mass_method`）に従って設定する。
//! `CorrectedLumped`（既定）は、要素・節点側に残った分布質量が Reducer の
//! TᵀMT 縮約（`eigen.rs`）で自動的にマスターへ集約されることを踏まえ、
//! 代表節点へは「物理質量相当重量のうち分布質量として計上されない分」
//! （主架構線材・壁エレメント以外＝床・仕上げ・積載・二次部材・雑壁など）を
//! 補正質点として与える（二重計上を避ける）。`LumpedOnly` は分布質量を
//! 質量行列に算入しないため、代表節点へ物理質量相当重量の全量を与える。
//! 要素負担控除後の差が非負で、同じ物理全量を過不足なく配分した場合、
//! 両方式の公称並進総動的質量は一致する（地震用重量とは一致しない。設計重量は
//! 鋼材 78.5 kN/m³、動的質量は物理密度 7.85 t/m³ で別の値のため）。
//!
//! 責務ごとに以下のサブモジュールへ分割している。
//!
//! - `geom` — 幾何ユーティリティ（距離・鉛直判定）
//! - `self_weight_calc` — 自重（線材・壁・ダンパー）の列挙と算定
//! - `generate` — 階生成の本体（[`generate_stories_multi`] ほか）

use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::geom::LEVEL_TOL_MM;
use sepika_core::ids::{LoadCaseId, NodeId, StoryId};
use sepika_core::model::{
    Constraint, ElementData, ElementKind, KBraceWeightRule, LoadCfg, MassMethod, Model, Node,
    Story, StoryDynamicMass, DIAPHRAGM_LEVEL_TOL_MM,
};

/// 重力加速度 [mm/s²]（内部単位系 N-mm-s、質量 ton）。
/// 値は `sepika-core` の定数を単一情報源とし、クレートごとに再定義しない。
#[cfg(test)]
use sepika_core::units::GRAVITY_MM_S2;

mod breakdown;
pub use breakdown::{StoryWeightBreakdown, WeightPair, WeightReceiver, WeightSource};
mod generate;
mod geom;
mod self_weight_calc;

pub use generate::{
    generate_stories, generate_stories_multi, generate_stories_with_opts,
    generate_stories_with_record, generate_stories_with_synced_self_weight, SelfWeightMode,
    StoryGenResult,
};
pub(crate) use self_weight_calc::{enumerate_self_weight, finish_perimeter, SelfWeightItem};

#[cfg(test)]
use crate::simple_beam::static_reactions;

#[cfg(test)]
mod tests;
