//! 解析条件。

pub use sepika_load::ai::SoilClass;
use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};
use sepika_solver::statics::analysis::{AiMode, SeismicCfg, SeismicDir};

/// 解析の設定値。
///
/// `.ovika`（`sepika-io` の `OvikaExtras::analysis_settings`）へ同梱される。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct AnalysisSettings {
    /// 固有値解析のモード数
    pub n_modes: usize,
    /// 地震静的(Ai)の方向・Ai算定法・地域係数・地盤種別・標準せん断力係数
    pub seismic_dir: SeismicDir,
    pub ai_mode: AiMode,
    pub z: f64,
    pub soil: SoilClass,
    pub c0: f64,
    /// 増分解析（プッシュオーバー）: 方向・荷重係数1までの基準分割数・目標変位 `[mm]`
    pub push_dir: SeismicDir,
    pub push_steps: usize,
    /// 変形目標があるときの荷重係数上限。1以上、既定は10。
    #[serde(
        default = "sepika_solver::nonlinear::pushover::PushoverTarget::default_load_factor_limit"
    )]
    pub push_load_factor_limit: u8,
    pub push_max_disp: f64,
    /// 増分解析: 目標変位`[mm]`による終了判定を使うか。
    pub push_use_max_disp: bool,
    /// 増分解析: 目標最大層間変形角による終了判定を使うか。
    pub push_use_drift_angle: bool,
    /// 増分解析: 目標最大層間変形角の分母 n（角度は 1/n `[rad]`）。
    pub push_drift_denom: f64,
    /// 増分解析の層の増分剛性比による停止値。未指定時は停止しない。
    #[serde(default)]
    pub push_min_stiffness_ratio: Option<f64>,
    /// 増分解析: 塑性率（ductility）の算定方式（構造力学）。
    pub ductility_method: sepika_solver::nonlinear::pushover::DuctilityMethod,
    /// 増分解析: 選択した長期架構用組合せを水平力増分の前に初期載荷するか。
    pub push_apply_long_term: bool,
    /// 増分解析で全柱・梁の曲げの基準を長期釣合い時に置く。既定は長期曲げを考慮する。
    #[serde(default)]
    pub push_omit_gravity_bending: bool,
    /// 質点系モデル生成: モデル化タイプ（等価せん断型など）。
    pub lumped_mass_type: sepika_solver::dynamic::lumped_mass::LumpedMassType,
    /// 質点系モデル生成: 第1折点判定の割線剛性比（0..1、既定 0.75）。
    pub lumped_secant_ratio: f64,
    /// 等面積を評価する全層間変形角 `[rad]`。既定は1/200。
    pub lumped_target_drift_angle: f64,
    /// 時刻歴: 減衰比
    pub th_damping: f64,
    /// 立体時刻歴の入力間隔 `[s]`（CSV・サンプル波）。
    pub th_dt: f64,
    /// サンプル波の継続時間 `[s]`・周期 `[s]`・振幅 [mm/s²]
    pub th_duration: f64,
    pub th_period: f64,
    pub th_amp: f64,
    /// 時刻歴の入力方向
    pub th_dir: ThDir,
    /// 時刻歴の減衰モデル
    pub th_damping_model: ThDampingModel,
    /// Rayleigh の2次モード減衰比（1次は th_damping を使用）
    pub th_h2: f64,
    /// 時刻歴を非線形で解析するか。
    pub th_nonlinear: bool,
    /// 非線形時刻歴: 選択した長期架構用組合せを時刻歴開始前に静的載荷し初期条件とするか
    /// （既定 true。`th_nonlinear` が true のときのみ意味を持つ）。
    pub th_apply_long_term: bool,
    /// 非線形時刻歴: 各時刻ステップの Newton 反復の最大回数（既定 50）。
    pub th_max_iter: usize,
    /// 非線形時刻歴: Newton 収束判定の相対許容誤差。
    pub th_tol: f64,
    /// 時刻歴の詳細記録のフレーム間引き係数。0 は自動決定。
    pub th_record_every: usize,
    /// 荷重組合せ自動生成の多雪区域フラグ。
    pub heavy_snow_zone: bool,
    /// 多雪区域の積雪荷重低減係数 δ1（既定 0.7）。
    pub snow_delta1: f64,
    /// 同 δ3（既定 0.35）。
    pub snow_delta3: f64,
    /// RC短期せん断の検討目的。trueは損傷制御、falseは安全確保。
    pub rc_damage_control: bool,
    /// RC壁の短期安全性で使う適用ルートと地震せん断力の割増係数。
    pub rc_wall_safety: sepika_design_jp::wall_check::WallSafetySettings,
    /// 地震時短期の設計用せん断力 QD の決定方法（QD1/QD2/min）。
    pub qd_method: sepika_design_jp::QdMethod,
    /// RC柱・梁の安全性確保の地震時せん断力割増（X、Y）。
    #[serde(default)]
    pub rc_shear_amplification: [sepika_design_jp::RcShearAmplification; 2],
    #[serde(default)]
    pub rc_beam_checks: sepika_design_jp::RcBeamChecks,
    #[serde(default)]
    pub rc_column_checks: sepika_design_jp::RcColumnChecks,
    #[serde(default)]
    pub rc_attached_shear: bool,
    /// 鋼部材の許容圧縮応力度をモデルで共通に算定する方式。
    #[serde(default)]
    pub steel_compression_method: sepika_design_jp::SteelCompressionMethod,
    /// 選択した地震組合せの断面検定に S造ルート2の応力割増しを適用する。
    #[serde(default)]
    pub steel_route_two: bool,
    #[serde(default)]
    pub column_beam: sepika_design_jp::steel::column_beam::ColumnBeamSettings,
    /// 解析の並列スレッド数（0=自動(全コア)、1=単一スレッド(結果の完全再現性を保証)、n=固定）。
    pub threads: usize,
    /// 動的解析の質量モデルの方式（[`sepika_core::model::MassMethod`]）。
    pub mass_method: sepika_core::model::MassMethod,
    /// 質点系の次元（2 次元せん断串 / 3 次元 Ux,Uy,θz）。
    #[serde(default)]
    pub lumped_dim: StickDim,
    /// 三次元質点系の層並進剛性の定義（層 Q/δ または柱 ki）。
    #[serde(default, rename = "lumped_stiffness")]
    pub spatial_lumped_stiffness: LumpedStiffnessSource,
    /// 質点系を非線形で解くか。
    #[serde(default)]
    pub lumped_nonlinear: bool,
    /// 質点系の加振・解析方向。
    #[serde(default)]
    pub lumped_dir: SeismicDir,
    /// 質点系固有値のモード数（既定 3）。
    #[serde(default = "default_lumped_n_modes")]
    pub lumped_n_modes: usize,
    /// 質点系時刻歴の減衰比（既定 0.02）。
    #[serde(default = "default_lumped_th_damping")]
    pub lumped_th_damping: f64,
    /// 質点系時刻歴の入力間隔 `[s]`（CSV・サンプル波、既定 0.01）。
    #[serde(default = "default_lumped_th_dt")]
    pub lumped_th_dt: f64,
    /// 質点系時刻歴のサンプル波継続時間 `[s]`（既定 10）。
    #[serde(default = "default_lumped_th_duration")]
    pub lumped_th_duration: f64,
    /// 質点系時刻歴のサンプル波周期 `[s]`（既定 0.5）。
    #[serde(default = "default_lumped_th_period")]
    pub lumped_th_period: f64,
    /// 質点系時刻歴のサンプル波振幅 [mm/s²]（既定 1000）。
    #[serde(default = "default_lumped_th_amp")]
    pub lumped_th_amp: f64,
    /// 増分解析の水平加力の符号。
    #[serde(default)]
    pub push_sign: sepika_solver::nonlinear::pushover::PushoverSign,
    /// 質点系時刻歴の剛性比例減衰（既定は初期剛性比例）。
    #[serde(
        default,
        skip_serializing_if = "sepika_solver::dynamic::damping::StiffnessKind::is_initial"
    )]
    pub lumped_damping_basis: sepika_solver::dynamic::damping::StiffnessKind,
    /// 立体架構と質点系の時刻歴に共通の積分法。
    #[serde(
        default,
        skip_serializing_if = "sepika_solver::dynamic::timehistory::NewmarkMethod::is_average"
    )]
    pub th_method: sepika_solver::dynamic::timehistory::NewmarkMethod,
    /// 立体架構と質点系に共通の入力1区間あたりの積分回数（既定 1）。
    #[serde(default = "default_substeps", skip_serializing_if = "no_subdivision")]
    pub th_substeps: std::num::NonZeroU16,
}

fn default_substeps() -> std::num::NonZeroU16 {
    std::num::NonZeroU16::MIN
}

fn no_subdivision(n: &std::num::NonZeroU16) -> bool {
    *n == default_substeps()
}

impl AnalysisSettings {
    /// 入力間隔 \[s\] に対応する積分刻み \[s\]。
    pub fn integration_dt_s(&self, sample_dt_s: f64) -> f64 {
        sample_dt_s / f64::from(self.th_substeps.get())
    }
}

fn default_lumped_n_modes() -> usize {
    3
}
fn default_lumped_th_damping() -> f64 {
    0.02
}
fn default_lumped_th_dt() -> f64 {
    0.01
}
fn default_lumped_th_duration() -> f64 {
    10.0
}
fn default_lumped_th_period() -> f64 {
    0.5
}
fn default_lumped_th_amp() -> f64 {
    1000.0
}

/// 時刻歴の入力方向選択。X・Y に加え、同一波形を両方向へ同時入力する「X+Y」を持つ。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ThDir {
    X,
    Y,
    Xy,
}

/// 時刻歴の減衰モデル選択。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ThDampingModel {
    /// 長期載荷前の初期剛性比例（C=2h/ω1·Ke）。
    StiffnessProportional,
    /// Rayleigh 減衰（1次・2次で目標減衰比）。
    Rayleigh,
    /// モード別減衰（各モードに減衰比 h を与える。非線形では初期剛性モード）。
    Modal,
    /// 瞬間（接線）剛性比例・α1 一定（C=2h/ω1e·Kt を毎ステップ再構成）。
    TangentAlpha1,
    /// 瞬間（接線）剛性比例・h1 一定（ω1 を毎ステップ更新して減衰比 h1 を保つ）。
    TangentH1,
}

impl AnalysisSettings {
    /// 設計用固有周期 \[s\]。精算では呼び出し元が確認した一次周期だけを使う。
    pub fn seismic_period_s(
        &self,
        model: &sepika_core::model::Model,
        first_period_s: Option<f64>,
    ) -> Option<f64> {
        match self.ai_mode {
            AiMode::Approx => Some(sepika_solver::statics::analysis::approximate_period_s(
                model,
            )),
            AiMode::SemiPrecise => first_period_s.filter(|t| t.is_finite() && *t > 0.0),
        }
    }

    /// 解析開始前にスレッド数をプロセス全体に反映する。
    pub fn apply_parallelism(&self) {
        use sepika_math::parallelism::{set_parallelism, Parallelism};
        set_parallelism(Parallelism::from_threads(self.threads));
    }

    /// 指定方向の標準地震荷重に使う算定条件。
    pub fn seismic_cfg(&self, dir: SeismicDir) -> SeismicCfg {
        SeismicCfg {
            dir,
            mode: self.ai_mode,
            z: self.z,
            soil: self.soil,
            c0: self.c0,
        }
    }

    /// 手動同定を開始するときの区間 \[mm\]。未指定の層の自動選定には使わない。
    pub fn initial_lumped_interval_mm(&self, height_mm: f64) -> [f64; 2] {
        let target_mm = sepika_solver::dynamic::lumped_mass::reduction::target_drift_mm(
            self.lumped_target_drift_angle,
            height_mm,
        );
        [target_mm, target_mm * 1.5]
    }

    /// 二次元では層 Q/δ、三次元では指定された層並進剛性の定義を返す。
    pub fn lumped_stiffness_source(&self) -> LumpedStiffnessSource {
        match self.lumped_dim {
            StickDim::Planar => LumpedStiffnessSource::StoryQd,
            StickDim::Spatial => self.spatial_lumped_stiffness,
        }
    }
}

impl Default for AnalysisSettings {
    fn default() -> Self {
        let seismic = SeismicCfg::default();
        Self {
            n_modes: 3,
            seismic_dir: seismic.dir,
            ai_mode: seismic.mode,
            z: seismic.z,
            soil: seismic.soil,
            c0: seismic.c0,
            push_dir: SeismicDir::X,
            push_steps: 50,
            push_load_factor_limit:
                sepika_solver::nonlinear::pushover::PushoverTarget::default_load_factor_limit(),
            push_max_disp: 500.0,
            push_use_max_disp: false,
            push_use_drift_angle: true,
            push_drift_denom: 150.0,
            push_min_stiffness_ratio: None,
            ductility_method: sepika_solver::nonlinear::pushover::DuctilityMethod::default(),
            push_apply_long_term: true,
            push_omit_gravity_bending: false,
            lumped_mass_type: sepika_solver::dynamic::lumped_mass::LumpedMassType::default(),
            lumped_secant_ratio: 0.75,
            lumped_target_drift_angle: 1.0 / 200.0,
            th_damping: 0.02,
            th_dt: 0.01,
            th_duration: 10.0,
            th_period: 0.5,
            th_amp: 1000.0,
            th_dir: ThDir::X,
            th_damping_model: ThDampingModel::StiffnessProportional,
            th_h2: 0.02,
            th_nonlinear: false,
            th_apply_long_term: true,
            th_max_iter: 50,
            th_tol: 1e-6,
            th_record_every: 0,
            heavy_snow_zone: false,
            snow_delta1: sepika_design_jp::design_load::SnowFactors::default().delta1,
            snow_delta3: sepika_design_jp::design_load::SnowFactors::default().delta3,
            rc_damage_control: true,
            rc_wall_safety: Default::default(),
            qd_method: sepika_design_jp::QdMethod::Min,
            rc_shear_amplification: Default::default(),
            rc_beam_checks: Default::default(),
            rc_column_checks: Default::default(),
            rc_attached_shear: false,
            steel_compression_method: sepika_design_jp::SteelCompressionMethod::default(),
            steel_route_two: false,
            column_beam: Default::default(),
            threads: 0,
            mass_method: sepika_core::model::MassMethod::default(),
            lumped_dim: StickDim::default(),
            spatial_lumped_stiffness: LumpedStiffnessSource::default(),
            lumped_nonlinear: false,
            lumped_dir: SeismicDir::X,
            lumped_n_modes: 3,
            lumped_damping_basis: Default::default(),
            th_method: Default::default(),
            th_substeps: default_substeps(),
            lumped_th_damping: 0.02,
            lumped_th_dt: 0.01,
            lumped_th_duration: 10.0,
            lumped_th_period: 0.5,
            lumped_th_amp: 1000.0,
            push_sign: Default::default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manual_interval_starts_at_configured_total_drift() {
        let settings = AnalysisSettings {
            lumped_target_drift_angle: 0.004,
            ..Default::default()
        };
        assert_eq!(settings.initial_lumped_interval_mm(3000.0), [12.0, 18.0]);
    }

    #[test]
    fn time_history_defaults_to_initial_stiffness_damping() {
        let settings = AnalysisSettings::default();
        assert_eq!(
            settings.th_damping_model,
            ThDampingModel::StiffnessProportional
        );
        assert_eq!(settings.th_damping, 0.02);
    }
}
