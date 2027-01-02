//! 時刻歴応答解析の結果型。
//!
//! - [`ResponseResult`] — 解析結果
//! - [`ResponseHistory`] — UI 描画用の代表応答時刻歴
//! - [`ThRecording`] / [`StoryResponse`] — 3D アニメーション・層応答グラフ・
//!   部材履歴用の詳細記録（間引きあり）

use sepika_element::frame::beam::MemberForces;

/// 時刻歴応答解析の結果。
/// 時系列の全量は結果I/Oへストリーミングし、メモリに全保持しない。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ResponseResult {
    /// 非線形runで初期ばねに採用した壁別の局所正負Qu `[N]`。線形解析は空。
    pub wall_capacities: Vec<(sepika_core::ids::ElemId, [f64; 2])>,
    /// 開始時Modelで固定したRC壁終局せん断耐力方式。
    pub rc_wall_shear_method: sepika_core::model::RcWallShearMethod,
    pub time: Vec<f64>,
    pub peak_disp: Vec<[f64; 6]>,
    pub story_drift_angle: Vec<f64>,
    /// 増分解析と同じ階代表節点の全層間変位の最大絶対値 [mm]。長期解からの増分を全確定点で集計。X・Y 順、下層から。
    #[serde(default)]
    pub peak_reference_drift_mm: [Vec<f64>; 2],
    pub history: ResponseHistory,
    /// 3D アニメーション・層応答グラフ・部材履歴用の詳細記録（間引きあり）。
    /// 読込時は `None` で補う。
    #[serde(default)]
    pub recording: Option<ThRecording>,
    /// 非線形時刻歴（各部材の復元力特性を考慮した Newton 反復）で解析したか。
    /// 読込時は false で補う。
    #[serde(default)]
    pub nonlinear: bool,
    /// 初期載荷に用いた長期架構用組合せの有効項（ケース番号、係数）。
    #[serde(default)]
    pub gravity_terms: Vec<(sepika_core::ids::LoadCaseId, f64)>,
    /// 長期架構用組合せの初期載荷を指定したか。
    /// 読込時は false で補う。
    #[serde(default)]
    pub applied_long_term: bool,
    /// Newton 反復が上限内に収束しなかった時刻ステップ数。
    /// 骨組非線形解析は未収束時にエラーとなり、成功結果では 0。
    /// 読込時は 0 で補う。
    #[serde(default)]
    pub non_converged_steps: usize,
}

/// UI 描画用の代表応答時刻歴（`time` と同じ長さ）。
/// 記録方向は入力加速度の絶対値和が大きい方向を解析開始時に自動選択する。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct ResponseHistory {
    /// 記録節点（最も標高が高い、記録方向の自由度を持つ節点）。
    pub node: Option<sepika_core::ids::NodeId>,
    /// 記録方向が Y なら true（X なら false）。
    pub record_dir_y: bool,
    /// 記録節点の記録方向相対変位 `[mm]`。
    pub node_disp: Vec<f64>,
    /// ベースシア(記録方向) `[N]`（全慣性力の合計、符号付き）。
    pub base_shear: Vec<f64>,
    /// 最上階の層間変形角 `[rad]`（符号付き。階が未定義なら 0）。
    pub top_drift_angle: Vec<f64>,
}

/// 代表応答時刻歴の記録量。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HistoryChannel {
    NodeDisp,
    StoryShear,
    StoryDriftAngle,
}

impl ResponseHistory {
    /// 記録系列と最大絶対値を返す。系列が空の場合は 0 とする。
    pub fn series(&self, channel: HistoryChannel) -> (&[f64], f64) {
        let values = match channel {
            HistoryChannel::NodeDisp => &self.node_disp,
            HistoryChannel::StoryShear => &self.base_shear,
            HistoryChannel::StoryDriftAngle => &self.top_drift_angle,
        };
        (
            values,
            values
                .iter()
                .fold(0.0_f64, |max, value| max.max(value.abs())),
        )
    }
}

#[test]
fn representative_response_preserves_signed_values_and_absolute_peak() {
    let history = ResponseHistory {
        node_disp: vec![-4.0, 2.0],
        base_shear: vec![1.0, 7.0],
        ..Default::default()
    };
    let (values, peak) = history.series(HistoryChannel::NodeDisp);
    assert_eq!(values, [-4.0, 2.0]);
    assert_eq!(peak, 4.0);
    assert_eq!(history.series(HistoryChannel::StoryShear).1, 7.0);
    assert_eq!(history.series(HistoryChannel::StoryDriftAngle).1, 0.0);
}

/// 時刻歴応答の詳細記録（3D アニメーション・層応答グラフ・部材履歴用）。
///
/// 開始確定点・絶対 step の `record_every` 倍・最終確定点を記録する。
/// ピーク系の各フィールドは全ステップで更新し、間引かない。
///
/// 節点順・要素順は、それぞれ解析時の `model.nodes` / `model.elements` の添字順に一致する。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct ThRecording {
    /// 記録間引き係数（`record_every` ステップごとに 1 フレーム記録）。
    pub record_every: usize,
    /// 記録フレームの時刻 `[s]`。
    pub frame_time: Vec<f64>,
    /// フレームごとの全節点変位（展開後の全自由度、node 順 `[ux,uy,uz,rx,ry,rz]`。
    /// 拘束・剛床従属自由度を含む相対変位、単位 mm・rad）。`[frame][node_idx]`。
    pub node_disp: Vec<Vec<[f64; 6]>>,
    /// X 方向（加振・応答の X 成分）の層応答。
    pub story_x: StoryResponse,
    /// Y 方向（加振・応答の Y 成分）の層応答。
    pub story_y: StoryResponse,
    /// フレームごとの部材端力分布（`model.elements` 順）。`[frame][elem_idx]`。
    /// 各要素の `MemberForces.at` は両端 2 点（最小 ξ・最大 ξ）のみに間引いて保持する。
    pub member_forces: Vec<Vec<Option<sepika_element::frame::beam::MemberForces>>>,
    /// 全ステップ（間引きなし）での部材端力の包絡（各成分の絶対値最大値。
    /// 符号は極値そのものの符号を保持する）。`[elem_idx]`。
    pub peak_member_forces: Vec<Option<sepika_element::frame::beam::MemberForces>>,
    /// 全確定ステップで軸力の引張・圧縮極値が生じた時刻の記録（要素順）。
    /// 旧結果では空。
    #[serde(default)]
    pub axial_force_peaks: Vec<AxialForcePeaks>,
}

/// 各評価位置で引張・圧縮軸力が極値となった確定時刻の部材内力。
pub type AxialForcePeaks = SignedForcePeaks<0>;
pub type AxialForcePeakSnapshot = ForcePeakSnapshot;

/// 各評価位置・成分符号で絶対値最大となった確定時刻の部材内力。
/// 同値は最初の時刻を採用し、対象成分が 0 の時刻は対象外。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SignedForcePeaks<const COMPONENT: usize> {
    /// 確定時刻順。同じ時刻に極値を取る位置は一つの内力分布を共有する。
    pub snapshots: Vec<ForcePeakSnapshot>,
}

/// 極値が生じた時刻の分布と、その時刻を採用する評価位置。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ForcePeakSnapshot {
    /// 確定時刻 \[s\]。
    pub time: f64,
    /// 同時刻の全評価位置の内力分布。
    pub forces: MemberForces,
    /// 成分が極値となった評価位置の `forces.at` 内の添字（昇順）。
    pub positions: Vec<usize>,
}

impl<const COMPONENT: usize> SignedForcePeaks<COMPONENT> {
    pub(crate) fn record(&mut self, time: f64, forces: &MemberForces) {
        let mut wins = forces
            .at
            .iter()
            .map(|(_, f)| {
                let value = f[COMPONENT];
                value.is_finite() && value != 0.0
            })
            .collect::<Vec<_>>();
        if !wins.iter().any(|&wins| wins) {
            return;
        }
        self.snapshots.retain_mut(|snapshot| {
            snapshot.positions.retain(|&i| {
                let Some(wins) = wins.get_mut(i).filter(|wins| **wins) else {
                    return true;
                };
                let previous = snapshot.forces.at[i].1[COMPONENT];
                let value = forces.at[i].1[COMPONENT];
                if previous.is_sign_negative() != value.is_sign_negative() {
                    return true;
                }
                if value.abs() > previous.abs() {
                    false
                } else {
                    *wins = false;
                    true
                }
            });
            !snapshot.positions.is_empty()
        });
        let positions: Vec<_> = wins
            .into_iter()
            .enumerate()
            .filter_map(|(i, wins)| wins.then_some(i))
            .collect();
        if !positions.is_empty() {
            self.snapshots.push(ForcePeakSnapshot {
                time,
                forces: forces.clone(),
                positions,
            });
        }
    }
}

/// 1 方向（X または Y）の層応答時刻歴（[`ThRecording`] 参照）。
///
/// 階の並びは `model.stories` の並び順（下層→上層、他の層別集計関数と同じ前提）。
/// `Node.story` が未設定の節点（基礎節点等）は集計対象外。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct StoryResponse {
    /// 階リスト（記録対象、下→上。`model.stories` と同じ並び）。
    pub stories: Vec<sepika_core::ids::StoryId>,
    /// 階ごとの地震用重量 `[N]`（`Story::seismic_weight`。層せん断力係数 Ci の
    /// 分母 ΣWj に用いる）。
    pub story_weight: Vec<f64>,
    /// フレームごとの層せん断力 `[N]`（慣性力ベース: 当該層以上に属する節点の
    /// Σ質量·(相対加速度＋地動加速度)、符号は加振方向の符号規約に合わせ
    /// `ResponseHistory::base_shear` と同じ）。`[frame][story]`。
    pub story_shear: Vec<Vec<f64>>,
    /// フレームごとの階絶対加速度 [mm/s²]（相対加速度＋地動加速度、階に属する
    /// 節点の質量加重平均。質量ゼロの階は単純平均）。`[frame][story]`。
    pub floor_accel: Vec<Vec<f64>>,
    /// フレームごとの階速度（相対）[mm/s]。`[frame][story]`。
    pub floor_vel: Vec<Vec<f64>>,
    /// フレームごとの階変位（相対）`[mm]`。`[frame][story]`。
    pub floor_disp: Vec<Vec<f64>>,
    /// 層せん断力係数の最大値 `Ci = max|Qi| / Σ(j≧i) Wj`（全ステップの最大値、
    /// 間引きなし）。`[story]`。
    pub peak_shear_coeff: Vec<f64>,
    /// 層せん断力の絶対値最大（全ステップ、間引きなし）。`[story]`。
    #[serde(default)]
    pub peak_story_shear: Vec<f64>,
    /// 階絶対加速度の絶対値最大（全ステップ、間引きなし）。`[story]`。
    #[serde(default)]
    pub peak_floor_accel: Vec<f64>,
    /// 階速度（相対）の絶対値最大（全ステップ、間引きなし）。`[story]`。
    #[serde(default)]
    pub peak_floor_vel: Vec<f64>,
    /// 階変位（相対）の絶対値最大（全ステップ、間引きなし）。`[story]`。
    #[serde(default)]
    pub peak_floor_disp: Vec<f64>,
}
