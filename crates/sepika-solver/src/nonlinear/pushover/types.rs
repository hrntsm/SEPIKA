//! プッシュオーバー解析の結果・イベント型。
//!
//! - [`CapacityPoint`] — 性能曲線の 1 点
//! - [`HingeEvent`] / [`HingeLevel`] — ヒンジ発生事象とレベル
//! - [`DuctilityMethod`] — 塑性率の算定方式
//! - [`MechanismType`] — 崩壊機構種別
//! - [`ShearYieldEvent`] — せん断降伏イベント
//! - [`PushoverMemberResponse`] — 終局時の部材別応答
//! - [`PushoverResult`] / [`PushoverStep`] — 解析結果とステップ記録

use sepika_core::ids::ElemId;

/// 増分解析の終了目標。いずれかの有効な目標へ達した確定ステップで終了する。
/// 両方 `None` の場合、荷重係数の上限は λ=1。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct PushoverTarget {
    /// 目標最大変位 `[mm]`（頂部＝最上階マスター節点の加力方向変位）。`None` は判定しない。
    pub max_disp: Option<f64>,
    /// 目標最大層間変形角 `[rad]`（全層の最大値、例: 1/150）。`None` は判定しない。
    pub max_drift_angle: Option<f64>,
    /// 初期に対する層の増分剛性比で停止する閾値（0より大きく1未満）。既定は無効。
    #[serde(default)]
    pub min_stiffness_ratio: Option<f64>,
}

impl Default for PushoverTarget {
    /// 既定は層間変形角 1/150 のみを有効とする。
    fn default() -> Self {
        Self {
            max_disp: None,
            max_drift_angle: Some(1.0 / 150.0),
            min_stiffness_ratio: None,
        }
    }
}

impl PushoverTarget {
    pub const fn default_load_factor_limit() -> u8 {
        10
    }

    /// 目標変位のみを指定する（0 以下は判定なし）。
    pub fn from_max_disp(max_disp: f64) -> Self {
        Self {
            max_disp: (max_disp > 0.0).then_some(max_disp),
            max_drift_angle: None,
            min_stiffness_ratio: None,
        }
    }

    /// いずれかの判定が有効か。
    pub fn is_enabled(&self) -> bool {
        self.max_disp.is_some() || self.max_drift_angle.is_some()
    }

    /// 現在の応答が目標に達したか（有効な判定の OR）。
    /// `max_drift_angle_now` は全層の最大層間変形角 [rad]
    /// （[`super::response::max_story_drift_angle`] で算定した値）。
    pub(crate) fn reached(&self, roof_disp: f64, max_drift_angle_now: f64) -> bool {
        if self.max_disp.is_some_and(|d| roof_disp >= d * (1.0 - 1e-4)) {
            return true;
        }
        self.max_drift_angle
            .is_some_and(|a| max_drift_angle_now >= a * (1.0 - 1e-4))
    }

    pub(super) fn exceeded(&self, roof_disp: f64, drift_angle: f64) -> bool {
        self.max_disp.is_some_and(|d| roof_disp > d)
            || self.max_drift_angle.is_some_and(|a| drift_angle > a)
    }
}

/// 増分解析の終了理由。崩壊機構の分類（[`MechanismType`]）とは独立。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize, Default)]
pub enum PushoverTermination {
    /// 終了目標（頂部変位・最大層間変形角）へ到達して終了した。
    TargetReached,
    /// 確定した層の増分剛性比で停止。層は下から0始まり。崩壊の確認は別途行う。
    StiffnessDrop {
        layer: usize,
        ratio: f64,
        threshold: f64,
        load_factor: f64,
    },
    /// 目標を超えた試行から許容範囲内の到達点を確定できなかった。
    TargetResolutionLimit { load_factor: f64 },
    /// 終了目標に達しないまま荷重係数上限まで載荷した。
    LambdaCap {
        /// 到達した荷重係数。
        lambda: f64,
    },
    /// 目標にも荷重係数上限にも達せず、水平荷重を載荷するステップ数の上限に達した。
    StepLimit {
        /// 確定した水平荷重ステップ数。長期荷重の初期載荷を除く。
        steps: usize,
        /// 最後に確定した荷重係数。
        load_factor: f64,
    },
    /// 増分半減を尽くしても釣合い反復が収束せず打ち切った。
    /// 性能曲線は確定済みの範囲に限られ、耐力ピークへの到達を意味しない。
    NonConvergence {
        /// 打ち切り時点の確定済み荷重係数。
        load_factor: f64,
    },
    /// 接線剛性の数値的な特異性・精度限界により打ち切った。
    /// この終了理由だけでは物理的な機構形成・耐力喪失を判定しない。
    TangentSingular {
        /// 打ち切り時点の確定済み荷重係数。
        load_factor: f64,
    },
    /// 圧縮強度時ひずみを超える試行があり、範囲内で釣合いを確認できずに打ち切った。
    ConcreteCompressionLimit {
        /// 打ち切り時点の確定済み荷重係数。
        load_factor: f64,
        /// 範囲を超えた要素と試行状態の診断。
        reason: String,
    },
    /// 鋼梁・柱の部材耐力または塑性回転の適用限界で打ち切った。
    SteelMemberLimit { load_factor: f64, reason: String },
    /// 鋼材端の塑性補正が収束せず、荷重増分を打ち切った。
    SteelPlasticNonConvergence { load_factor: f64, reason: String },
    /// 終了理由が未記録の場合。
    #[default]
    Unknown,
    /// RC壁の最初のせん断終局時点を確定した。
    RcWallShearBreak { load_factor: f64 },
    /// 指定RC梁・柱の終局せん断耐力への初到達。崩壊形は別途確認する。
    RcBrittleBreak { load_factor: f64 },
    /// RC壁のせん断終局時点を確定できず、直前の確定応答で停止した。
    RcWallShearLimit { load_factor: f64, reason: String },
}

impl PushoverTermination {
    pub fn diagnostic(&self) -> Option<sepika_core::diagnostic::Diagnostic> {
        use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
        let code = match self {
            Self::TargetReached => return None,
            Self::StiffnessDrop { .. } => "D06040",
            Self::TargetResolutionLimit { .. } => "D06041",
            Self::StepLimit { .. } => "D06042",
            Self::NonConvergence { .. } => "D06043",
            Self::TangentSingular { .. } => "D06044",
            Self::ConcreteCompressionLimit { .. } => "D06045",
            Self::SteelMemberLimit { .. } => "D06046",
            Self::SteelPlasticNonConvergence { .. } => "D06047",
            Self::RcWallShearLimit { .. } => "D06048",
            Self::LambdaCap { .. } => "D06052",
            Self::RcWallShearBreak { .. } => "D06053",
            Self::RcBrittleBreak { .. } => "D06054",
            Self::Unknown => "D06055",
        };
        let severity = if self.is_premature() || matches!(self, Self::Unknown) {
            DiagSeverity::Warning
        } else {
            DiagSeverity::Info
        };
        Some(Diagnostic::new(code, severity, self.describe()))
    }

    /// ステップ数上限または数値的な理由で途中で打ち切られたか。
    pub fn is_premature(&self) -> bool {
        matches!(
            self,
            PushoverTermination::StiffnessDrop { .. }
                | PushoverTermination::TargetResolutionLimit { .. }
                | PushoverTermination::StepLimit { .. }
                | PushoverTermination::NonConvergence { .. }
                | PushoverTermination::TangentSingular { .. }
                | PushoverTermination::ConcreteCompressionLimit { .. }
                | PushoverTermination::SteelMemberLimit { .. }
                | PushoverTermination::SteelPlasticNonConvergence { .. }
                | PushoverTermination::RcWallShearLimit { .. }
        )
    }

    /// 表示用の説明文（UI・レポート共通）。
    pub fn describe(&self) -> String {
        match self {
            PushoverTermination::TargetReached => "終了目標へ到達（目標以下・差0.01%以内）".into(),
            PushoverTermination::StiffnessDrop { layer, ratio, threshold, load_factor } => format!(
                "剛性低下で停止（下から{}層、増分剛性比 {ratio:.6} ≦ {threshold}、λ={load_factor:.8}）。崩壊機構の成立は別途確認",
                layer+1
            ),
            PushoverTermination::TargetResolutionLimit { load_factor } => format!(
                "終了目標の精度未達（目標以下・差0.01%以内の釣合い点なし、最終確定 λ={load_factor:.8}）"
            ),
            PushoverTermination::LambdaCap { lambda } => {
                format!("荷重係数上限 λ={:.2} まで載荷", lambda)
            }
            PushoverTermination::StepLimit { steps, load_factor } => {
                format!("水平荷重のステップ上限 {steps} に到達（最終確定 λ={load_factor:.3}）")
            }
            PushoverTermination::NonConvergence { load_factor } => {
                format!("荷重増分が収束せず打ち切り（最終確定 λ={load_factor:.3}）")
            }
            PushoverTermination::TangentSingular { load_factor } => format!(
                "接線剛性の数値的な特異性・精度限界により打ち切り（最終確定 λ={load_factor:.3}）"
            ),
            PushoverTermination::ConcreteCompressionLimit {
                load_factor,
                reason,
            } => {
                format!("コンクリートの圧縮ひずみの適用範囲で打切り（最終確定 λ={load_factor:.3}）: {reason}")
            }
            PushoverTermination::SteelMemberLimit {
                load_factor,
                reason,
            } => {
                format!("鋼部材の適用限界で打切り（最終確定 λ={load_factor:.5}）: {reason}")
            }
            PushoverTermination::SteelPlasticNonConvergence {
                load_factor,
                reason,
            } => {
                format!("鋼材端の塑性補正が収束せず打切り（最終確定 λ={load_factor:.5}）: {reason}")
            }
            PushoverTermination::Unknown => "終了理由未記録（旧形式の結果）".into(),
            PushoverTermination::RcBrittleBreak { load_factor } => {
                format!("指定RC梁・柱のせん断終局に到達（λ={load_factor:.6}）")
            }
            PushoverTermination::RcWallShearBreak { load_factor } => {
                format!("RC壁のせん断終局に到達（λ={load_factor:.5}）")
            }
            PushoverTermination::RcWallShearLimit {
                load_factor,
                reason,
            } => {
                format!("RC壁せん断終局の確定前に停止（最終確定 λ={load_factor:.5}）: {reason}")
            }
        }
    }
}

/// 性能曲線の1点
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CapacityPoint {
    pub step: u32,
    pub roof_disp: f64,
    pub base_shear: f64,
    pub story_shear: Vec<f64>,
    pub story_drift: Vec<f64>,
}

/// ヒンジ発生事象。
///
/// 確定ステップごとに閾値超過を記録する（同一材端が複数ステップで重複する）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HingeEvent {
    pub step: u32,
    pub elem: ElemId,
    pub pos: f64,
    pub level: HingeLevel,
    pub ductility: f64,
}

/// ヒンジレベル
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
pub enum HingeLevel {
    Crack,
    Yield,
    Ultimate,
}

/// 塑性率（ductility）の算定方式（ファイバーモデル（構造力学）の
/// 塑性率）。ユーザーが 3 方式から選択する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum DuctilityMethod {
    /// (1) 基点ひずみによる方法（既定）。評価断面でRC引張0.01・圧縮0.005、鉄骨0.01
    /// 以上となった確定ステップの曲率を基点とし、μ=最大応答曲率/基点曲率。
    #[default]
    ReferenceStrain,
    /// (2) 材料の基準応力・面積・|ε|を重みとするひずみ比の平均が1以上となった
    /// 確定ステップの曲率を基点とする。
    WeightedAverageJm,
    /// (3) 評価断面のいずれかのファイバーで |ε|/εref≧1 となった確定ステップを基点とする。
    /// εrefは鋼材・鉄筋の降伏ひずみ又はコンクリートの圧縮ピークひずみ。
    FirstYield,
}

/// 崩壊機構種別
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum MechanismType {
    Overall,
    /// 層崩壊。`layer` は [`sepika_core::model::Layer::index`]（下から 0 始まり）。
    StoryCollapse {
        layer: usize,
    },
    Partial,
}

/// せん断降伏イベント。
///
/// 曲げヒンジとは独立に判定する。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ShearYieldEvent {
    pub step: u32,
    pub elem: ElemId,
    #[serde(default)]
    pub detail: Option<MemberShearYield>,
}

/// 確定ステップで非線形せん断ばねが最初に到達した可撓端の応答。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberShearYield {
    pub at_i: bool,
    pub is_rc: bool,
    /// 符号付き局所せん断力 \[N\]（y、zの順）。
    pub shear_n: [f64; 2],
    /// 同じ載荷方向の降伏せん断力 \[N\]。
    pub limit_n: f64,
    /// 一方向が支配する場合はyが0、zが1。連成する場合はなし。
    pub governing_axis: Option<usize>,
    pub exactly_at_limit: bool,
}

/// 確定ステップで線材せん断の適用条件を確認できない理由。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberShearDiagnostic {
    pub step: u32,
    pub elem: ElemId,
    /// trueはi端、falseはj端、なしは可撓部の区間。
    pub at_i: Option<bool>,
    pub is_rc: bool,
    pub reason: String,
}

impl MemberShearDiagnostic {
    pub fn location(&self) -> &'static str {
        match self.at_i {
            Some(true) => "i端",
            Some(false) => "j端",
            None => "可撓部区間",
        }
    }
}

/// 確定ステップと同じ断面力による鋼部材の耐力・塑性回転の照査。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SteelLimitRecord {
    pub step: u32,
    pub check: super::steel_limits::SteelLimitCheck,
}

/// RC柱の実梁面間の確定内力と、断面を同定する実材軸の座標 \[mm\]。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct RcColumnConfirmedActions {
    pub face_positions_mm: [f64; 2],
    /// 圧縮正の軸力範囲 \[N\]。最小、最大の順。
    pub axial_range_n: [f64; 2],
    /// 確定載荷経路での最小圧縮軸力 \[N\]。同じ断面区間を連続して確認できない場合は `None`。
    pub path_min_axial_n: Option<f64>,
    /// 同じ実梁面間での確定経路最大圧縮軸力 \[N\]。連続性が不明なら None。
    #[serde(default)]
    pub path_max_axial_n: Option<f64>,
    /// 局所 y・z の最大絶対せん断力 \[N\] とそれぞれに対応する最大絶対曲げ [N·mm]。
    pub max_shear_n: [f64; 2],
    pub max_moment_nmm: [f64; 2],
    pub max_torsion_nmm: f64,
    /// 長期載荷直後から現在の確定点までの実梁面間の応力成分。未確認の場合は `None`。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path_directions: Option<RcColumnResponseDirections>,
    /// 解析の長期載荷成分がゼロなら true。
    pub gravity_absent: bool,
}

/// 許容丸め誤差を超える応力が確認された局所成分。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RcColumnResponseDirections {
    /// 局所 y・z 方向の曲げまたはせん断。
    pub bending_or_shear: [bool; 2],
    pub torsion: bool,
}

impl RcColumnResponseDirections {
    pub(super) fn from_step(shear_n: [f64; 2], moment_nmm: [f64; 2], torsion_nmm: f64) -> Self {
        let significant = |value, scale| value > 64.0 * f64::EPSILON * scale;
        Self {
            bending_or_shear: std::array::from_fn(|axis| {
                let other = 1 - axis;
                significant(shear_n[axis], shear_n[other])
                    || significant(moment_nmm[axis], moment_nmm[other])
            }),
            torsion: significant(torsion_nmm, moment_nmm[0].max(moment_nmm[1])),
        }
    }

    pub(super) fn combined(self, previous: Self) -> Self {
        Self {
            bending_or_shear: std::array::from_fn(|axis| {
                self.bending_or_shear[axis] || previous.bending_or_shear[axis]
            }),
            torsion: self.torsion || previous.torsion,
        }
    }
}

/// 終局時の部材別応答（設計用応力・部材変形角 Rp）。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct PushoverMemberResponse {
    /// 端部断面指定のあるRC柱・梁のi端・中央・j端における [N, Qy, Qz, Mx, My, Mz] [N, N·mm]。引張正。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub member_section_forces: Option<[[f64; 6]; 3]>,
    pub elem: ElemId,
    /// 強軸（局所 z 軸まわり Mz）の設計用曲げモーメント [N·mm]（両端の最大絶対値）。
    pub m_strong: f64,
    /// 弱軸（局所 y 軸まわり My）の設計用曲げモーメント [N·mm]（両端の最大絶対値）。
    pub m_weak: f64,
    /// 強軸曲げに伴う設計用せん断力 Vy `[N]`（局所 y 方向、両端の最大絶対値）。
    pub shear_strong: f64,
    /// 弱軸曲げに伴う設計用せん断力 Vz `[N]`（局所 z 方向、両端の最大絶対値）。
    pub shear_weak: f64,
    /// 部材軸力 `[N]`（**圧縮正**、両端のうち圧縮側の代表値）。
    pub axial: f64,
    /// 終局時の部材変形角 Rp `[rad]`（弦回転角＝層間変形角相当の近似）。
    pub rp: f64,
    /// 終局時に部材が負担する**加力方向の水平力** `[N]`（材端力の載荷方向成分の
    /// 両端最大絶対値）。告示の βu（耐力壁・筋かいの水平耐力の和を保有水平耐力で
    /// 除した数値）の分子を、耐力壁・筋かい部材について集計するために用いる。
    pub horizontal_force: f64,
    /// 壁下辺a→bを正とする壁の面内せん断力 `[N]`。壁以外はNone。
    pub wall_shear_signed: Option<f64>,
    /// 荷重のない内法区間で確認したRC終局せん断検定用内力。梁全体の内力を保証しない。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rc_ultimate_shear: Option<sepika_section::rc_capacity::RcUltimateShearActions>,
    /// 同一確定ステップの梁全体の終局せん断用内力または確認できない理由。対象外・未記録は `None`。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rc_beam_ultimate_shear: Option<sepika_section::rc_capacity::RcBeamUltimateShearResponse>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rc_column_actions: Option<RcColumnConfirmedActions>,
    /// 柱の実材軸での i・j 端の最大圧縮力 \[N\]。引張のみの場合は 0。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rc_column_table_compression_n: Option<f64>,
    /// 柱の全実材軸で一定と確認した局所 y・z の符号付き最大端せん断力 \[N\]。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rc_column_table_shear_n: Option<[Option<f64>; 2]>,
    /// 柱の実梁面間の断面力を記録できなかった理由。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rc_column_force_issue: Option<RcColumnForceIssue>,
}

#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub enum RcColumnForceIssue {
    PointLoadSideUnconfirmed,
    GirderFaceUnconfirmed,
}

/// RC矩形大梁の実柱面照合とヒンジ詳細図に用いる1部材分の履歴。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberHistory {
    pub elem: ElemId,
    /// 確定ステップごとの端応答（[`PushoverResult::steps`] と同じ並び・同じ長さ）。
    pub records: Vec<MemberStepState>,
}

/// RC矩形大梁の実柱面における同一確定ステップの断面力と材料応答。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcBeamFaceState {
    /// 初期荷重がある場合はその確定を0とする。
    pub step: u32,
    /// 実材軸のi端からの距離 \[mm\]。
    pub position_mm: f64,
    /// 軸力 \[N\]（引張正）。
    pub n: f64,
    /// 局所y軸まわりの曲げ [N·mm]（局所z正側引張が正）。
    pub my: f64,
    /// 局所z軸まわりの曲げ [N·mm]（局所y正側引張が負）。
    pub mz: f64,
    pub state: sepika_element::behavior::RcBeamEndState,
}

/// 実柱面で確定履歴を追えなくなった理由。以降のステップでも同じ理由を保持する。
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize, thiserror::Error,
)]
pub enum RcBeamFaceIssue {
    #[error("実柱面の断面応答を取得できません")]
    Unavailable,
    #[error("実柱面の位置を特定できません")]
    Position,
    #[error("実柱面の荷重込み断面力を一意に確認できません")]
    Forces,
    #[error("実柱面の軸力と二軸曲げに対する断面の釣合いを確認できません")]
    Equilibrium,
}

/// 強軸・弱軸で可撓端位置が異なるときの軸力（圧縮正）と直交方向の材端曲げ。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct DistinctFaceForces {
    pub weak_axial_n: f32,
    pub my_at_strong_nmm: f32,
    pub mz_at_weak_nmm: f32,
}

/// 1確定ステップの部材端応答。実柱面の照合用断面力と剛域端の描画用局所曲げを区別する。
/// 描画用成分はf32変換後に非有限となる場合、解析エラーとする。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberStepState {
    /// 材端別基準のRC梁の全荷重時の照査。対象外または断面力未確認なら None。
    #[serde(default)]
    pub beam_reference: Option<sepika_element::factory::beam_reference::Step>,
    /// RC矩形大梁の実柱面の断面応答（i・j順）。
    pub rc_beam_faces: [Result<RcBeamFaceState, RcBeamFaceIssue>; 2],
    /// RC矩形梁の可撓端の断面応答（i・j順）。
    #[serde(default)]
    pub rc_beam_ends: [sepika_element::behavior::RcBeamEndState; 2],
    /// 強軸可撓端の軸力 \[N\]。i端・j端の順、圧縮正・引張負。
    pub n_ends: [f32; 2],
    /// 方向別可撓端の同位置で相関図を描くための追加成分（i・j順）。位置が共通なら None。
    pub distinct_faces: [Option<DistinctFaceForces>; 2],
    /// i 端の局所曲げモーメント My（弱軸まわり）[N·mm]。
    pub my_i: f32,
    /// i 端の局所曲げモーメント Mz（強軸まわり）[N·mm]。
    pub mz_i: f32,
    /// j 端の局所曲げモーメント My [N·mm]。
    pub my_j: f32,
    /// j 端の局所曲げモーメント Mz [N·mm]。
    pub mz_j: f32,
    /// i 端の弦からの材端回転（局所 y まわり）`[rad]`。
    pub ry_i: f32,
    /// i 端の弦からの材端回転（局所 z まわり）`[rad]`。
    pub rz_i: f32,
    /// j 端の弦からの材端回転（局所 y まわり）`[rad]`。
    pub ry_j: f32,
    /// j 端の弦からの材端回転（局所 z まわり）`[rad]`。
    pub rz_j: f32,
    /// i 端の材端集中ばねのばね変形（局所 z まわり）`[rad]`。
    /// 端ばねを持たない要素は 0。
    pub spring_rz_i: f32,
    /// j 端の材端集中ばねのばね変形（局所 z まわり）`[rad]`。
    /// 端ばねを持たない要素は 0。
    pub spring_rz_j: f32,
}

impl MemberStepState {
    /// 集中ばねは強軸、それ以外は両端の最大絶対モーメントが大きい軸を選ぶ。同値は強軸。
    pub fn bend_axis_z(&self, model: sepika_element::factory::AnalysisHingeModel) -> bool {
        model == sepika_element::factory::AnalysisHingeModel::ConcentratedSpring
            || self.mz_i.abs().max(self.mz_j.abs()) >= self.my_i.abs().max(self.my_j.abs())
    }

    /// i・j 端の [回転角 (rad), モーメント (N·mm)]。強軸に限り集中ばねの変形を選択できる。
    pub fn moment_rotation(&self, axis_z: bool, spring: bool) -> [[f64; 2]; 2] {
        let ends = match (axis_z, spring) {
            (true, true) => [[self.spring_rz_i, self.mz_i], [self.spring_rz_j, self.mz_j]],
            (true, false) => [[self.rz_i, self.mz_i], [self.rz_j, self.mz_j]],
            (false, _) => [[self.ry_i, self.my_i], [self.ry_j, self.my_j]],
        };
        ends.map(|pair| pair.map(f64::from))
    }

    /// 指定端（i=0、j=1）の強軸（真）または弱軸可撓端の軸力 \[N\]（圧縮正）。
    pub fn end_axial_n(&self, axis_z: bool, end: usize) -> f64 {
        match (axis_z, self.distinct_faces[end]) {
            (false, Some(face)) => f64::from(face.weak_axial_n),
            _ => f64::from(self.n_ends[end]),
        }
    }

    pub(super) fn section_moment_nmm(end: usize, local_moment_nmm: impl Into<f64>) -> f64 {
        let moment_nmm = local_moment_nmm.into();
        if end == 0 {
            -moment_nmm
        } else {
            moment_nmm
        }
    }

    /// 選択端の [切断面の曲げ (N·mm), 軸力 (N、圧縮正)]。未指定は指定軸の絶対曲げが大きい端、同値はi端。
    pub fn n_m_point(&self, axis_z: bool, end: Option<usize>) -> [f64; 2] {
        let moments = if axis_z {
            [self.mz_i, self.mz_j]
        } else {
            [self.my_i, self.my_j]
        };
        let end = end.unwrap_or_else(|| usize::from(moments[1].abs() > moments[0].abs()));
        [
            Self::section_moment_nmm(end, moments[end]),
            self.end_axial_n(axis_z, end),
        ]
    }

    /// 選択端の [切断面のMy, Mz (N·mm), 軸力 (N、引張正)]。未指定は合成曲げが大きい端、同値はi端。
    pub fn mn_surface_point(&self, axis_z: bool, end: Option<usize>) -> [f64; 3] {
        let mut moments = [[self.my_i, self.mz_i], [self.my_j, self.mz_j]];
        for (pair, face) in moments.iter_mut().zip(self.distinct_faces) {
            if let Some(face) = face {
                if axis_z {
                    pair[0] = face.my_at_strong_nmm;
                } else {
                    pair[1] = face.mz_at_weak_nmm;
                }
            }
        }
        let end = end.unwrap_or_else(|| {
            let [i, j] = moments.map(|[my, mz]| f64::from(my).hypot(f64::from(mz)));
            usize::from(j > i)
        });
        let [my, mz] = moments[end].map(|m| Self::section_moment_nmm(end, m));
        [my, mz, -self.end_axial_n(axis_z, end)]
    }
}

impl Default for MemberStepState {
    fn default() -> Self {
        Self {
            rc_beam_faces: [Err(RcBeamFaceIssue::Unavailable); 2],
            beam_reference: None,
            rc_beam_ends: Default::default(),
            n_ends: [0.0; 2],
            distinct_faces: [None; 2],
            my_i: 0.0,
            mz_i: 0.0,
            my_j: 0.0,
            mz_j: 0.0,
            ry_i: 0.0,
            rz_i: 0.0,
            ry_j: 0.0,
            rz_j: 0.0,
            spring_rz_i: 0.0,
            spring_rz_j: 0.0,
        }
    }
}

/// プッシュオーバー解析結果
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PushoverResult {
    /// 元解析で指定した終了目標。未記録は同定上限を確定できない。
    pub target: Option<PushoverTarget>,
    /// このrunで初期ばねに採用した壁別の局所正負Qu `[N]`。
    pub wall_capacities: Vec<(ElemId, [f64; 2])>,
    /// 開始時Modelで固定したRC壁終局せん断耐力方式。
    pub rc_wall_shear_method: sepika_core::model::RcWallShearMethod,
    pub steps: Vec<PushoverStep>,
    /// 壁要素単体の確定ステップ応答。未記録の旧結果は None。
    #[serde(default)]
    pub wall_history: Option<Vec<super::wall_response::WallStepResponse>>,
    /// 同一解析実行の識別。未識別の旧結果は None。
    #[serde(default)]
    pub wall_run: Option<super::wall_response::WallRunIdentity>,
    #[serde(default)]
    pub confirmed_history: Option<Vec<super::story_response::ConfirmedStepResponse>>,
    #[serde(default)]
    pub ds_evaluation: Option<super::story_response::EvaluationPoint>,
    #[serde(default)]
    pub capacity_evaluation: Option<super::story_response::EvaluationPoint>,
    pub capacity_curve: Vec<CapacityPoint>,
    /// ヒンジ記録（確定ステップごとの閾値超過スナップショットの連なり。
    /// 同一材端が複数ステップで重複して並ぶ。[`HingeEvent`] の記録粒度参照）。
    pub hinges: Vec<HingeEvent>,
    /// せん断降伏イベント履歴。
    pub shear_yields: Vec<ShearYieldEvent>,
    /// 線材せん断ばねの適用条件を確認できなかった確定ステップ。
    #[serde(default)]
    pub shear_diagnostics: Vec<MemberShearDiagnostic>,
    /// 確定ステップごとの鋼部材の照査。設計採用の可否は記録に含めない。
    #[serde(default)]
    pub steel_limit_checks: Vec<SteelLimitRecord>,
    /// 材種・実板厚の確認により保有水平耐力や保証設計に採用できない場合の理由。
    #[serde(default)]
    pub steel_design_issue: Option<String>,
    pub mechanism: MechanismType,
    /// 性能曲線上の最大ベースシア `[N]`。保有耐力比較の採用点とは独立。
    pub qu: f64,
    /// 最終確定ステップの部材別応答。同じ確定履歴がある場合はその記録と同一。
    pub member_response: Vec<PushoverMemberResponse>,
    /// RC矩形大梁、ヒンジまたはせん断降伏が記録された部材の応答履歴。
    #[serde(default)]
    pub member_history: Vec<MemberHistory>,
    /// 終局時のファイバー断面状態（ヒンジ・せん断降伏が記録されたファイバー要素のみ）。
    #[serde(default)]
    pub fiber_states: Vec<(ElemId, Vec<sepika_element::behavior::FiberSectionState>)>,
    /// 解析がどのように終了したか（[`PushoverTermination`]）。
    #[serde(default)]
    pub termination: PushoverTermination,
    /// 確定応力によるRC壁のせん断照査。旧解析結果では未記録。
    #[serde(default)]
    pub rc_wall_shear: Option<super::rc_wall_shear::RcWallShearHistory>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PushoverStep {
    pub load_factor: f64,
    pub top_disp: f64,
    pub base_shear: f64,
    pub story_drifts: Vec<f64>,
    /// 各階代表節点の [Ux, Uy, θz] [mm, mm, rad]。モデルの階と同順。
    pub floor_disp: Vec<[f64; 3]>,
}
/// 水平加力の向き。同じ全体軸の正負は独立した解析runとする。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PushoverSign {
    #[default]
    Positive,
    Negative,
}

impl PushoverSign {
    pub fn factor(self) -> f64 {
        match self {
            Self::Positive => 1.0,
            Self::Negative => -1.0,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Positive => "正加力",
            Self::Negative => "負加力",
        }
    }
}

impl PushoverResult {
    /// RC梁の確定ステップ照査。部材別に警告と該当ステップの昇順リストを返す。
    pub fn beam_reference_diagnostics(
        &self,
        model: &sepika_core::model::Model,
    ) -> Vec<(sepika_core::diagnostic::Diagnostic, Vec<u32>)> {
        use sepika_element::factory::beam_reference;
        let model = sepika_core::wall_expand::with_wall_elements(model);
        let mut rows = Vec::new();
        for elem in model
            .elements
            .iter()
            .filter(|e| beam_reference::applies(&model, e))
        {
            let steps = self
                .member_history
                .iter()
                .find(|h| h.elem == elem.id)
                .into_iter()
                .flat_map(|h| &h.records)
                .map(|s| s.beam_reference);
            if let Some(row) = beam_reference::diagnostic(elem.id, steps, self.steps.len()) {
                rows.push(row);
            }
        }
        rows
    }

    /// 当該解析でのモデル化の前提と崩壊機構に関する注意。
    pub fn analysis_diagnostics(
        &self,
        model: &sepika_core::model::Model,
    ) -> Vec<sepika_core::diagnostic::Diagnostic> {
        use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
        let mut rows = Vec::new();
        rows.push(Diagnostic::warning("D06061", "P–Δによる二次効果は適用範囲外です。圧縮軸力による変形・応力の増大や安定性の低下を過小評価するおそれがあります。"));
        if self
            .confirmed_history
            .iter()
            .flatten()
            .any(|step| !step.roof_panels.is_empty())
        {
            rows.push(Diagnostic::warning("D06063", "屋上の二軸仕口パネルは下柱軸力全量を使い、主軸の全塑性耐力を半径とする円形降伏面・二次勾配ゼロを仮定しました。方向別の耐力や剛性を過大評価し、崩壊順序が変わるおそれがあります。柱頭の補剛・ブレース接合部は別途照査してください。"));
        }
        let model = sepika_core::wall_expand::with_wall_elements(model);
        let mut columns = std::collections::BTreeSet::new();
        let mut beams = 0;
        for elem in &model.elements {
            if model.is_rc_rect_girder(elem.id)
                && model.beam_has_slab(elem)
                && !sepika_element::frame::beam::is_elastic_wall_girder(&model, elem)
            {
                beams += 1;
            }
            if model.is_rc_column(elem) {
                columns.insert(elem.id.0);
            }
        }
        if beams > 0 {
            rows.push(Diagnostic::warning("D06065", format!("スラブ付きRC大梁{beams}本の強軸せん断は梁本体の幅・主筋・あばら筋を用いる設定です。スラブ筋による曲げ耐力の増大でせん断力を過小評価するおそれがあります。")));
        }
        let tension_columns = self
            .confirmed_history
            .iter()
            .flatten()
            .flat_map(|step| {
                step.rc_tension_columns
                    .iter()
                    .map(|id| id.0)
                    .chain(step.members.iter().filter_map(|m| {
                        (columns.contains(&m.elem.0) && m.rc_column_actions?.axial_range_n[0] < 0.)
                            .then_some(m.elem.0)
                    }))
            })
            .collect::<std::collections::BTreeSet<_>>();
        if !tension_columns.is_empty() {
            rows.push(Diagnostic::warning("D06066", format!("RC柱 ID {tension_columns:?} に引張軸力があります。せん断耐力に負の軸応力度を反映しました。引張域の適用性は未確認で、ひび割れや付着劣化により耐力を過大評価するおそれがあります。")));
        }
        if let Some(history) = &self.rc_wall_shear {
            let mut tension = std::collections::BTreeMap::new();
            for state in &history.checks {
                for check in &state.checks {
                    if check.compression_n < 0.0 {
                        let first = tension.entry(check.wall.0).or_insert((state.step, 0.0_f64));
                        first.1 = first.1.min(check.compression_n);
                    }
                }
            }
            if !tension.is_empty() {
                let walls = tension
                    .into_iter()
                    .map(|(id, (step, n))| {
                        format!(
                            "壁 #{id}（初回ステップ{step}、最小軸力{:.3} kN）",
                            n / 1000.0
                        )
                    })
                    .collect::<Vec<_>>()
                    .join("、");
                rows.push(Diagnostic::warning("D06064", format!("{walls}。壁脚全断面の引張軸力を負のまま終局せん断耐力に反映しました。引張域の適用性は未確認で、ひび割れや付着劣化により耐力を過大評価するおそれがあります。")));
            }
        }
        if self
            .wall_run
            .as_ref()
            .is_some_and(|r| r.gravity_bending_omitted)
        {
            rows.push(Diagnostic::warning("D06059", "柱・梁の曲げの復元力とヒンジ判定で長期曲げを省略しました。ひび割れや降伏による変形と局所応力を過小評価するおそれがあります。長期荷重の影響が大きい梁や断面切替部の先行降伏を確認してください。検定用の総応力は保持します。"));
        }
        rows.push(Diagnostic::new("D06060", DiagSeverity::Info, "荷重が低下する釣合い経路は追跡しません。非収束だけでは耐力ピークの到達を判断できません。"));
        if matches!(self.mechanism, MechanismType::Partial) {
            rows.push(Diagnostic::warning("D06058", "部分崩壊形（機構成立未確認）です。確定点の変形・部材性能・釣合いと崩壊形の成立を確認してください。"));
        }

        rows
    }
}
