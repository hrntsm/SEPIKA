use sepika_core::dof::{DofMap, DOF_PER_NODE, PANEL_DOF_PER_NODE};
use sepika_core::model::Model;
pub use sepika_core::panel_zone::PanelColumnSection;

/// 屋上の二軸仕口パネル。モーメントは柱の強軸・弱軸順。軸力は引張正。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct RoofPanelResponse {
    pub node: sepika_core::ids::NodeId,
    pub axial_n: f64,
    pub moment_n_mm: [f64; 2],
    pub yield_n_mm: f64,
    pub plastic_n_mm: f64,
    pub plastic_loading: bool,
}
use smallvec::SmallVec;
use std::any::Any;

/// 増分解析の矩形RC柱の材端ごとの到達状態。降伏時の合成回転角はrad。
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct RcColumnEnd {
    pub cracked: bool,
    pub yielded: bool,
    pub yield_rotation_rad: f64,
    pub ductility: f64,
}

/// チェックポイントからの要素状態復元に関するエラー。
#[derive(Debug, thiserror::Error)]
pub enum CheckpointError {
    /// 要素チェックポイント本体（bincode）の復号に失敗した。
    #[error("チェックポイントの復号に失敗しました: {0}")]
    Decode(String),
    /// 内包する材料状態の復元に失敗した。
    #[error(transparent)]
    MaterialState(#[from] sepika_material::MaterialStateError),
}

/// 要素の試行状態を更新できない理由。
#[derive(Debug, thiserror::Error)]
pub enum ElementUpdateError {
    #[error("{0}")]
    Other(String),
    #[error("{0}")]
    ConcreteCompressionLimit(String),
    #[error("{0}")]
    SteelPlasticConvergence(String),
}

impl From<String> for ElementUpdateError {
    fn from(reason: String) -> Self {
        Self::Other(reason)
    }
}

impl From<&str> for ElementUpdateError {
    fn from(reason: &str) -> Self {
        Self::Other(reason.into())
    }
}

impl ElementUpdateError {
    /// 失敗の種類を保ったまま、対象要素や解析段階を示す。
    pub fn with_context(self, context: impl std::fmt::Display) -> Self {
        match self {
            Self::Other(reason) => Self::Other(format!("{context}: {reason}")),
            Self::ConcreteCompressionLimit(reason) => {
                Self::ConcreteCompressionLimit(format!("{context}: {reason}"))
            }
            Self::SteelPlasticConvergence(reason) => {
                Self::SteelPlasticConvergence(format!("{context}: {reason}"))
            }
        }
    }
}

/// 変位増分の次元と有限性を、状態変更前に検証する。
pub fn validate_trial_increment(du: &LocalVec, n_dof: usize) -> Result<(), ElementUpdateError> {
    if du.data.len() != n_dof {
        return Err(ElementUpdateError::Other(format!(
            "変位増分の長さが自由度数と一致しません: expected={n_dof}, actual={}",
            du.data.len()
        )));
    }
    if !du.data.iter().all(|v| v.is_finite()) {
        return Err(ElementUpdateError::Other(
            "変位増分に非有限値があります".into(),
        ));
    }
    Ok(())
}

/// [`ElementBehavior::restore_state`] のスナップショット downcast（診断付き）。
///
/// スナップショットは同一実行内の巻き戻し専用。型不一致はプログラムエラーであり、
/// 要素種別と期待型を名指しして panic する。
pub fn downcast_snapshot<'a, T: 'static>(element: &str, state: &'a dyn Any) -> &'a T {
    state.downcast_ref::<T>().unwrap_or_else(|| {
        panic!(
            "{element}::restore_state: スナップショットの型が一致しません（期待: {}）。\
             snapshot_state と restore_state の実装対応が崩れています",
            std::any::type_name::<T>()
        )
    })
}

#[derive(Clone)]
pub struct LocalMat {
    pub n: usize,
    pub data: Vec<f64>,
}

pub struct LocalVec {
    pub data: SmallVec<[f64; 24]>,
}

/// 死荷重を含む同一試行状態の応答。力は [N, Nmm]、変位は [mm, rad]。
pub struct LoadedFrameResponse {
    /// 全体系の一般化残差。並びは外側要素の global_dofs と一致する。
    pub nodal_residual: LocalVec,
    /// 内側物理梁の実材軸端における全体系12成分端力。偏心移送モーメントと仕口パネル自由度を含まない。
    pub physical_frame_end_force_global: [f64; 12],
    /// 元材料局所軸の可撓フェイス12成分端力。剛域節点荷重を含まない。
    pub flex_face_force_local: [f64; 12],
    /// 元節点間の全長座標による荷重込み断面力。
    pub section: crate::frame::member_load::LoadedFrameSection,
}

/// 可撓端のせん断力 \[N\]、同じ加力方向の初降伏耐力 \[N\] と到達状況。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MemberShearEnd {
    pub shear_n: [f64; 2],
    pub limit_n: f64,
    pub utilization: f64,
    pub reached: bool,
    pub exactly_at_limit: bool,
    /// 独立した方向は局所 y=0、z=1。連成した方向は None。
    pub governing_axis: Option<usize>,
}

/// i端・j端の順。適用範囲外を理由付きで返す。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MemberShearStatus {
    pub is_rc: bool,
    /// RC柱の可撓端で負の軸応力度をせん断耐力に反映した場合に真。
    #[serde(default)]
    pub rc_column_tension: bool,
    pub ends: [Option<Result<MemberShearEnd, String>>; 2],
    /// 端部の一部の方向について、確認済みの降伏判定と併記する診断。
    pub end_issues: [Option<String>; 2],
    /// 可撓区間の内点を端部の判定で評価できない理由。
    pub span_issue: Option<String>,
}

/// 可撓端の塑性変形。各配列は軸伸縮 \[mm\]、局所 z・y 軸回転 \[rad\] の順。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SteelEndPlasticState {
    /// 試行状態までの符号付き塑性変形。
    pub deformation: [f64; 3],
    /// 今回の塑性変形増分。
    pub increment: [f64; 3],
    /// 符号付き塑性回転が相殺されても、過去に生じた曲げ塑性化を保持する。
    pub has_plastic_rotation: bool,
}

/// 鉄骨ファイバーの材端ごとの試行値。曲げは局所 y, z 軸まわりの順。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SteelFiberEnd {
    pub jm: [f64; 2],
    /// 積分点のうち絶対値最大の軸指標。引張正。
    pub jn: f64,
    pub rotation_rad: [f64; 2],
    pub increment_rad: [f64; 2],
}

impl SteelFiberEnd {
    /// 局所 y・z 軸の順に、基点到達後に同じ向きに回転が進んでいるかを返す。
    pub fn is_loading(&self, axis: usize) -> bool {
        self.jm[axis] >= 1.
            && self.increment_rad[axis].abs() > 1e-12
            && self.increment_rad[axis] * self.rotation_rad[axis] > 0.
    }
}

impl SteelEndPlasticState {
    pub const ROTATION_TOLERANCE_RAD: f64 = 1e-12;

    /// 今回の回転増分の二軸合成値が 10⁻¹² \[rad\] を超えたかを返す。
    pub fn has_plastic_rotation_increment(&self) -> bool {
        self.increment[1].hypot(self.increment[2]) > Self::ROTATION_TOLERANCE_RAD
    }
}

/// 可撓端の曲げ耐力に対するせん断力の影響。配列は強軸・弱軸の順。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteelEndShearBendingStatus {
    /// 指針の作用せん断力／上限値。円形中空断面の二方向合力は強軸欄に入る。
    pub guideline_ratio: [Option<f64>; 2],
    /// 軸力を考慮した全塑性モーメントに乗じる低減係数。
    pub reduction: [f64; 2],
    /// 中間荷重のあるH形大梁で短いシアスパンへの注意を要する場合。
    pub short_span_warning: bool,
    /// 同時作用条件で低減の適用を確認できない場合の理由。
    pub issue: Option<&'static str>,
}

pub struct Ctx<'a> {
    pub model: &'a Model,
}

#[derive(Clone, Copy)]
pub enum MassOption {
    Lumped,
    Consistent,
}

/// RC矩形梁の可撓端または実柱面の断面応答。上下は部材局所yの正側・負側。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RcBeamEndState {
    #[default]
    Unavailable,
    /// 圧縮縁はピーク前で、片側全数の引張降伏には未到達。
    BeforeYield,
    TopYield,
    BottomYield,
    /// 同一ステップでの主筋降伏を含む。
    CompressionLimit,
}

/// ヒンジ詳細表示用: 1 ガウス点断面のファイバー状態スナップショット。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct FiberSectionState {
    /// ガウス点の材軸位置 ξ ∈ [-1, 1]（-1 側が i 端、+1 側が j 端）。
    pub xi: f64,
    /// 断面内の全ファイバーの状態。
    pub fibers: Vec<FiberStateSample>,
}

/// ファイバー 1 本の状態（断面内位置・ひずみ・基準ひずみ比。[`FiberSectionState`] の要素）。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct FiberStateSample {
    /// 断面内位置（要素局所 y）`[mm]`。
    pub y: f64,
    /// 断面内位置（要素局所 z）`[mm]`。
    pub z: f64,
    /// ファイバー断面積 `[mm²]`。
    pub area: f64,
    /// 軸ひずみ（引張正）。
    pub strain: f64,
    /// 無次元の |ε|/εref。鋼材・鉄筋は降伏ひずみ、コンクリートは圧縮ピークひずみを基準とする。
    /// 基準ひずみを持たない材料は 0。
    pub yield_ratio: f64,
    /// 材料区分（0=コンクリート、1=主筋、2=鋼材、3=壁筋、4=付帯壁コンクリート）。
    pub material: usize,
}

/// ファイバーの基準ひずみ比と軸ひずみの符号による区分。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FiberYieldState {
    Elastic,
    Tension,
    Compression,
}

impl FiberStateSample {
    /// 基準ひずみ比が 1 以上のとき、引張側と圧縮側を区別する。
    pub fn yield_state(&self) -> FiberYieldState {
        if self.yield_ratio < 1.0 {
            FiberYieldState::Elastic
        } else if self.strain > 0.0 {
            FiberYieldState::Tension
        } else {
            FiberYieldState::Compression
        }
    }
}

impl FiberSectionState {
    /// 全積分点のコンクリートの最大圧縮ひずみ比。断面やコンクリートの欠落、不正なひずみ・基準ひずみ比は None。
    pub fn peak_concrete_compression_ratio(sections: &[Self]) -> Option<f64> {
        let mut peak = 0.0_f64;
        if sections.is_empty() {
            return None;
        }
        for section in sections {
            let mut concrete = false;
            for sample in section
                .fibers
                .iter()
                .filter(|f| matches!(f.material, 0 | 4))
            {
                concrete = true;
                if !sample.strain.is_finite()
                    || !sample.yield_ratio.is_finite()
                    || sample.yield_ratio < 0.
                {
                    return None;
                }
                if sample.strain < 0. {
                    if sample.yield_ratio == 0. {
                        return None;
                    }
                    peak = peak.max(sample.yield_ratio);
                }
            }
            if !concrete {
                return None;
            }
        }
        Some(peak)
    }

    /// i 端（end_j が真なら j 端）に最も近い積分点断面。断面がなければ None。
    pub fn nearest_end(sections: &[Self], end_j: bool) -> Option<&Self> {
        let by_xi =
            |a: &&Self, b: &&Self| a.xi.partial_cmp(&b.xi).unwrap_or(std::cmp::Ordering::Equal);
        if end_j {
            sections.iter().max_by(by_xi)
        } else {
            sections.iter().min_by(by_xi)
        }
    }

    /// 基準ひずみ比が 1 以上のファイバー数。
    pub fn yielded_count(&self) -> usize {
        self.fibers
            .iter()
            .filter(|fiber| fiber.yield_ratio >= 1.0)
            .count()
    }
}

#[test]
fn 圧縮履歴はコンクリートの圧縮側だけで全断面の最大を採る() {
    let fiber = |material, strain, yield_ratio| FiberStateSample {
        material,
        strain,
        yield_ratio,
        area: 1.,
        y: 0.,
        z: 0.,
    };
    let mut sections = [
        FiberSectionState {
            xi: 0.,
            fibers: vec![
                fiber(0, -0.001, 0.5),
                fiber(0, 0.003, 1.5),
                fiber(1, -0.004, 2.),
            ],
        },
        FiberSectionState {
            xi: 1.,
            fibers: vec![fiber(4, -0.0016, 0.8)],
        },
    ];
    assert_eq!(
        FiberSectionState::peak_concrete_compression_ratio(&sections),
        Some(0.8)
    );
    sections[1].fibers[0].yield_ratio = 0.4;
    assert_eq!(
        FiberSectionState::peak_concrete_compression_ratio(&sections),
        Some(0.5)
    );
    sections[0].fibers[0].strain = f64::NAN;
    assert_eq!(
        FiberSectionState::peak_concrete_compression_ratio(&sections),
        None
    );
    sections[0].fibers.clear();
    assert_eq!(
        FiberSectionState::peak_concrete_compression_ratio(&sections),
        None
    );
}

#[test]
fn fiber_yield_uses_reference_strain_and_loading_direction() {
    let sample = |strain: f64| FiberStateSample {
        y: 0.0,
        z: 0.0,
        area: 1.0,
        strain,
        yield_ratio: strain.abs() / 0.002,
        material: 2,
    };
    let section = FiberSectionState {
        xi: 1.0,
        fibers: vec![sample(0.001), sample(0.002), sample(-0.003)],
    };
    assert_eq!(section.fibers[0].yield_state(), FiberYieldState::Elastic);
    assert_eq!(section.fibers[1].yield_state(), FiberYieldState::Tension);
    assert_eq!(
        section.fibers[2].yield_state(),
        FiberYieldState::Compression
    );
    assert_eq!(section.yielded_count(), 2);
}

/// 塑性率評価用の危険断面プローブ。
#[derive(Clone, Copy, Debug, Default)]
pub struct DuctilityProbe {
    /// 危険断面の曲率の大きさ |κ| = √(κy²+κz²) [1/mm]。
    pub curvature: f64,
    /// 断面内の最大引張ひずみ（正）。
    pub max_tension_strain: f64,
    /// 断面内の最大圧縮ひずみの大きさ（正で返す）。
    pub max_compression_strain: f64,
    /// 各ファイバーの基準ひずみ比 μi=|ε|/εref の最大値（無次元）。
    pub max_yield_ratio: f64,
    /// 重み付け平均塑性率 Jm。
    pub jm: f64,
}

impl LocalMat {
    pub fn zeros(n: usize) -> Self {
        Self {
            n,
            data: vec![0.0; n * n],
        }
    }

    pub fn get(&self, i: usize, j: usize) -> f64 {
        self.data[i * self.n + j]
    }

    pub fn set(&mut self, i: usize, j: usize, v: f64) {
        self.data[i * self.n + j] = v;
    }

    pub fn to_triplets(&self, gdofs: &[usize]) -> Vec<sepika_math::sparse::Triplet> {
        let mut out = Vec::with_capacity(self.n * self.n);
        for i in 0..self.n {
            let gi = gdofs[i];
            if gi == usize::MAX {
                continue;
            }
            for (j, &gj) in gdofs.iter().enumerate().take(self.n) {
                if gj == usize::MAX {
                    continue;
                }
                let v = self.get(i, j);
                if v != 0.0 {
                    out.push(sepika_math::sparse::Triplet {
                        row: gi,
                        col: gj,
                        val: v,
                    });
                }
            }
        }
        out
    }
}

/// 節点列の並進・回転自由度を、[`ElementBehavior::global_dofs`] が返す並びへ収集する。
///
/// 節点 1 個あたり [`DOF_PER_NODE`] 成分を節点の順に並べ、拘束・従属で全体方程式から
/// 消えた自由度は `usize::MAX` を置く（[`LocalMat::to_triplets`] がこの番兵を見て
/// 当該行・列の散布を飛ばす）。
///
/// 節点自由度だけで構成される要素はこれをそのまま返せばよい。仕口パネルのように
/// 追加自由度を持つ要素は、[`push_node_global_dofs`] と [`push_panel_global_dofs`] を
/// 必要な順に呼んで並びを組み立てる。
pub fn node_global_dofs(nodes: &[sepika_core::ids::NodeId], dof: &DofMap) -> SmallVec<[usize; 24]> {
    let mut gdofs = SmallVec::new();
    push_node_global_dofs(&mut gdofs, nodes, dof);
    gdofs
}

/// [`node_global_dofs`] の並びを、既存の並びの末尾へ追加する。
pub fn push_node_global_dofs(
    out: &mut SmallVec<[usize; 24]>,
    nodes: &[sepika_core::ids::NodeId],
    dof: &DofMap,
) {
    for &nid in nodes {
        let ni = nid.index();
        for d in 0..DOF_PER_NODE {
            let g = ni * DOF_PER_NODE + d;
            out.push(dof.active(g).map_or(usize::MAX, |a| a as usize));
        }
    }
}

/// 仕口パネル節点の追加自由度（せん断変形角。[`PANEL_DOF_PER_NODE`] 成分）を
/// 既存の並びの末尾へ追加する。欠番の扱いは [`push_node_global_dofs`] と同じく
/// `usize::MAX` の番兵。
pub fn push_panel_global_dofs(out: &mut SmallVec<[usize; 24]>, node_idx: usize, dof: &DofMap) {
    for d in 0..PANEL_DOF_PER_NODE {
        out.push(
            dof.panel_dof(node_idx, d)
                .map_or(usize::MAX, |a| a as usize),
        );
    }
}

/// 全状態が変位だけで表せる線形弾性要素へ、
/// [`ElementBehavior`] の `internal_force` と状態管理 6 メソッドを実装する。
///
/// 要素側は `committed_disp: [f64; N]` と `trial_disp: [f64; N]` を持ち、
/// `tangent_stiffness` を実装していることが前提になる。
///
/// 第 2 引数 `N` は**変位配列の格納容量**であって、その要素が実際に使う自由度数ではない。
/// 剛性と変位を走査する範囲は `n_dof()` に追従する。
///
/// **材料履歴やばねの状態を併せ持つ要素はこれを使えない。**
///
/// `internal_force` は `tangent_stiffness` を呼んで `f = K_global · u_trial` を組む。
#[macro_export]
macro_rules! elastic_disp_behavior {
    ($ty:ident, $n:expr) => {
        fn internal_force(&self, ctx: &$crate::behavior::Ctx) -> $crate::behavior::LocalVec {
            let n_dof = <Self as $crate::behavior::ElementBehavior>::n_dof(self);
            let k = <Self as $crate::behavior::ElementBehavior>::tangent_stiffness(self, ctx);
            let mut f = $crate::behavior::LocalVec {
                data: ::smallvec::SmallVec::from_elem(0.0, n_dof),
            };
            for i in 0..n_dof {
                let mut s = 0.0;
                for j in 0..n_dof {
                    s += k.get(i, j) * self.trial_disp[j];
                }
                f.data[i] = s;
            }
            f
        }

        fn update_state(
            &mut self,
            du: &$crate::behavior::LocalVec,
            commit: bool,
            _ctx: &$crate::behavior::Ctx,
        ) -> Result<(), $crate::behavior::ElementUpdateError> {
            let n_dof = <Self as $crate::behavior::ElementBehavior>::n_dof(self);
            $crate::behavior::validate_trial_increment(du, n_dof)?;
            for i in 0..n_dof {
                self.trial_disp[i] += du.data[i];
            }
            if commit {
                self.committed_disp = self.trial_disp;
            }
            Ok(())
        }

        fn commit_state(&mut self) {
            self.committed_disp = self.trial_disp;
        }

        fn revert_state(&mut self) {
            self.trial_disp = self.committed_disp;
        }

        fn snapshot_state(&self) -> Box<dyn ::std::any::Any> {
            Box::new((self.committed_disp, self.trial_disp))
        }

        fn restore_state(&mut self, state: &dyn ::std::any::Any) {
            let (committed, trial) = $crate::behavior::downcast_snapshot::<([f64; $n], [f64; $n])>(
                stringify!($ty),
                state,
            );
            self.committed_disp = *committed;
            self.trial_disp = *trial;
        }

        fn serialize_checkpoint(&self) -> Vec<u8> {
            ::bincode::serialize(&(self.committed_disp, self.trial_disp))
                .expect("serialize checkpoint")
        }

        fn deserialize_checkpoint(
            &mut self,
            data: &[u8],
        ) -> Result<(), $crate::behavior::CheckpointError> {
            if data.is_empty() {
                return Ok(());
            }
            let (committed, trial): ([f64; $n], [f64; $n]) = ::bincode::deserialize(data)
                .map_err(|e| $crate::behavior::CheckpointError::Decode(e.to_string()))?;
            self.committed_disp = committed;
            self.trial_disp = trial;
            Ok(())
        }
    };
}

pub use crate::{elastic_disp_behavior, forward_element_behavior};

pub trait ElementBehavior: Send + Sync {
    fn n_dof(&self) -> usize;
    fn global_dofs(&self, dof: &DofMap) -> SmallVec<[usize; 24]>;
    fn tangent_stiffness(&self, ctx: &Ctx) -> LocalMat;
    fn internal_force(&self, ctx: &Ctx) -> LocalVec;
    /// 増分を trial に反映する。失敗時は呼出し前の trial・確定状態を保持する。
    fn update_state(
        &mut self,
        du: &LocalVec,
        _commit: bool,
        _ctx: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        validate_trial_increment(du, self.n_dof())
    }
    /// 絶対強度の部材荷重と変位増分を原子的に反映する。空列は荷重を消去する。
    /// 失敗時は呼出し前の trial・確定状態を保持する。
    fn update_state_with_member_loads(
        &mut self,
        du: &LocalVec,
        absolute_loads: &[sepika_core::model::MemberLoad],
        commit: bool,
        ctx: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        if !absolute_loads.is_empty() {
            return Err(ElementUpdateError::Other(
                "部材荷重を含む状態更新は未対応です".into(),
            ));
        }
        self.update_state(du, commit, ctx)
    }
    /// 質量行列を**全体系**で返す。
    /// 回転不変でない整合質量は `M_global = Rᵀ M_local R` の変換を済ませること。
    /// Beam/Fiber の共通質量特性が未解決なら両形式でpanicする。公開組立は要素ID付きエラーを返す。
    fn mass_matrix(&self, opt: MassOption) -> LocalMat;
    /// 質量行列を全体系で返す。壁側柱接続の縮約不成立は理由を返す。
    /// 既定実装は [`Self::mass_matrix`] の失敗契約を引き継ぐ。
    fn try_mass_matrix(&self, opt: MassOption) -> Result<LocalMat, String> {
        Ok(self.mass_matrix(opt))
    }
    /// 部材死荷重を要素内で扱える場合にtrue。対応応答はSomeまたはエラーを返す。
    fn owns_frame_member_loads(&self) -> bool {
        false
    }
    /// 絶対強度の死荷重と全体系変位から線形応答を返す。状態を変更しない。
    /// 非所有要素だけがNoneを返し、所有要素の不正入力・局所解失敗はエラーとする。
    fn frame_load_response(
        &self,
        _u_elem: &[f64],
        _absolute_loads: &[sepika_core::model::MemberLoad],
    ) -> Result<Option<LoadedFrameResponse>, String> {
        if self.owns_frame_member_loads() {
            Err("部材荷重所有要素に線形応答の実装がありません".into())
        } else {
            Ok(None)
        }
    }
    /// 現在の荷重・変位・材料試行状態に対応する応答を、再求解せず返す。
    /// 非所有要素だけが None を返し、所有要素の未対応・不成立はエラーとする。
    fn state_frame_load_response(&self) -> Result<Option<LoadedFrameResponse>, String> {
        if self.owns_frame_member_loads() {
            Err("部材荷重所有要素の状態応答は未対応です".into())
        } else {
            Ok(None)
        }
    }

    /// 増分解析用の無開口RC壁に、ひび割れ強度 \[N\] と終局割線剛性比を設定する。
    fn enable_coupled_rc_wall_shear(&mut self, _crack_n: f64, _beta_s: f64) -> Result<(), String> {
        Err("RC壁せん断復元力の連成に対応しない要素です".into())
    }

    /// 壁柱梁心の局所6成分から終局強度 \[N\] を評価し、同じ trial 状態のせん断復元力と整合させる。
    fn update_coupled_rc_wall_shear(
        &mut self,
        _ctx: &Ctx,
        _capacity: &mut dyn FnMut([f64; 6]) -> Result<f64, String>,
    ) -> Result<(), ElementUpdateError> {
        Err(ElementUpdateError::Other(
            "RC壁せん断復元力の連成に対応しない要素です".into(),
        ))
    }

    /// 次の試行でせん断塑性すべりを固定する。超過側の探索専用で、確定せずスナップショットを復元すること。
    fn begin_shear_predictor(&mut self) -> bool {
        false
    }

    /// 同一試行状態の線材せん断応答。増分解析で復元力を評価する要素だけが返す。
    fn member_shear_status(&self) -> Option<&MemberShearStatus> {
        None
    }

    /// 部材耐力の軸力や曲げ依存により非対称な接線を生じ得る。
    fn member_shear_uses_nonsymmetric_tangent(&self) -> bool {
        false
    }

    /// パネルの軸力試行に先行する柱の断面位置。
    fn panel_column_sections(&self) -> Option<&[PanelColumnSection]> {
        None
    }

    fn roof_panel_response(&self) -> Option<RoofPanelResponse> {
        None
    }

    /// 同一試行の上下柱から回収した引張正の平均軸力と、その自由変位微分を受け取る。
    fn update_panel_state(
        &mut self,
        _du: &LocalVec,
        _axial_n: f64,
        _axial_gradient: Vec<(usize, f64)>,
    ) -> Result<(), ElementUpdateError> {
        Err(ElementUpdateError::Other(
            "仕口パネルの試行応答は未対応です".into(),
        ))
    }

    /// パネルせん断力の、上下柱の応答を経由する接線項を返す。
    fn panel_coupled_tangent(&self, _dof: &DofMap) -> Vec<sepika_math::sparse::Triplet> {
        Vec::new()
    }
    /// 節点変位から部材内力分布を復元する（線形解析の内力回収）。
    ///
    /// 引数は要素の全体系節点変位で、剛性と内力が線形関係にある要素だけが実装できる。
    fn recover_forces(&self, _u_elem: &[f64]) -> Option<crate::frame::beam::MemberForces> {
        None
    }
    /// 現在の要素状態から部材内力分布を返す（非線形解析用）。
    fn state_member_forces(&self, _ctx: &Ctx) -> Option<crate::frame::beam::MemberForces> {
        None
    }

    fn snapshot_state(&self) -> Box<dyn Any> {
        Box::new(())
    }
    fn restore_state(&mut self, _state: &dyn Any) {}
    fn commit_state(&mut self) {}
    fn revert_state(&mut self) {}
    /// チェックポイント用: 要素の全状態をバイト列へ直列化
    fn serialize_checkpoint(&self) -> Vec<u8> {
        vec![]
    }
    /// チェックポイント用: バイト列から要素状態を復元。
    /// 復号や内包材料の復元に失敗した場合は [`CheckpointError`] を返す。
    fn deserialize_checkpoint(&mut self, _data: &[u8]) -> Result<(), CheckpointError> {
        Ok(())
    }
    /// 仕口パネル要素のせん断モーメント `{MSX, MSY}` [N·mm]（基準座標系）を返す。
    ///
    /// `u_elem` は [`Self::global_dofs`] と同じ並びの解ベクトル。
    fn panel_moments_from(&self, _u_elem: &[f64]) -> Option<[f64; 2]> {
        None
    }
    /// 塑性率評価用の危険断面プローブ（ファイバー要素のみ実装）。
    fn ductility_probe(&self) -> Option<DuctilityProbe> {
        None
    }
    /// i 端・j 端の順に塑性率の評価断面を返す。端の区別がない要素では共通の評価断面。
    fn end_ductility_probes(&self) -> [Option<DuctilityProbe>; 2] {
        [self.ductility_probe(); 2]
    }
    /// 各ガウス点断面のファイバー状態を現在の要素状態から返す（ファイバー要素のみ実装）。
    fn fiber_section_states(&self) -> Option<Vec<FiberSectionState>> {
        None
    }
    /// RC矩形梁の断面幅・せい \[mm\] に対応する i・j 端の現在の応答。断面を持たない要素は取得不能。
    fn rc_beam_end_states(&self, _width_mm: f64, _depth_mm: f64) -> [RcBeamEndState; 2] {
        [RcBeamEndState::Unavailable; 2]
    }
    /// 初期載荷前のRC矩形梁から実柱面の検定用断面を生成する（0: i端、1: j端）。
    /// 載荷済み、または対応するファイバー断面がない場合は `None`。
    fn rc_beam_face_section(&self, _end: usize) -> Option<crate::frame::fiber::RcBeamFaceSection> {
        None
    }
    /// 材端集中ばねの確定した端ばね変形 `[rad]`（[i端, j端]、局所 z まわり）。
    /// 端ばねを持たない要素は `None`。
    fn end_spring_rotations(&self) -> Option<[f64; 2]> {
        None
    }
    /// 一軸集中ばねの符号付き塑性回転 \[rad\]。i端、j端の順。
    fn spring_plastic_rotations_rad(&self) -> Option<[f64; 2]> {
        None
    }
    /// 鉄骨ファイバーの塑性化指標。両端の順に返す。
    fn steel_fiber_ends(&self) -> Option<[SteelFiberEnd; 2]> {
        None
    }
    fn rc_column_ends(&self) -> Option<[RcColumnEnd; 2]> {
        None
    }
    /// 鋼連成ばねの i/j 端試行状態。増分は直前の確定状態を基準とする。
    fn steel_end_plasticity(&self) -> Option<[SteelEndPlasticState; 2]> {
        None
    }
    /// 同一試行の鋼材端の曲げ耐力に対するせん断力の影響（i/j 端順）。
    fn steel_end_shear_bending(&self) -> Option<[SteelEndShearBendingStatus; 2]> {
        None
    }
    /// 時刻歴解析の時間刻み Δt `[s]` を要素へ通知する。
    /// `dt<=0` では減衰要素は不活性となる。対応しない要素は何もしない。
    fn set_time_step(&mut self, _dt: f64) {}
}

/// 内側の要素へ `ElementBehavior` を委譲するラッパ要素の実装を生成する。
///
/// 全メソッドについて `forward`（内側へ委譲）か `custom`（自前で実装）かを
/// **必ず明示する**。`custom` としたメソッドの本体は末尾の `custom { ... }` へ書く。
///
/// **[`ElementBehavior`] にメソッドを追加したら、このマクロにも追加すること。**
#[macro_export]
macro_rules! forward_element_behavior {
    (@opt forward $($body:tt)*) => { $($body)* };
    (@opt custom $($body:tt)*) => {};

    ($ty:ty, $inner:ident, {
        n_dof: $m_n_dof:ident,
        global_dofs: $m_global_dofs:ident,
        tangent_stiffness: $m_tangent_stiffness:ident,
        internal_force: $m_internal_force:ident,
        update_state: $m_update_state:ident,
        update_state_with_member_loads: $m_update_state_with_member_loads:ident,
        mass_matrix: $m_mass_matrix:ident,
        try_mass_matrix: $m_try_mass_matrix:ident,
        owns_frame_member_loads: $m_owns_frame_member_loads:ident,
        frame_load_response: $m_frame_load_response:ident,
        state_frame_load_response: $m_state_frame_load_response:ident,
        member_shear_status: $m_member_shear_status:ident,
        member_shear_uses_nonsymmetric_tangent: $m_member_shear_uses_nonsymmetric_tangent:ident,
        recover_forces: $m_recover_forces:ident,
        state_member_forces: $m_state_member_forces:ident,
        snapshot_state: $m_snapshot_state:ident,
        restore_state: $m_restore_state:ident,
        commit_state: $m_commit_state:ident,
        revert_state: $m_revert_state:ident,
        serialize_checkpoint: $m_serialize_checkpoint:ident,
        deserialize_checkpoint: $m_deserialize_checkpoint:ident,
        panel_moments_from: $m_panel_moments_from:ident,
        ductility_probe: $m_ductility_probe:ident,
        fiber_section_states: $m_fiber_section_states:ident,
        end_spring_rotations: $m_end_spring_rotations:ident,
        steel_end_plasticity: $m_steel_end_plasticity:ident,
        steel_end_shear_bending: $m_steel_end_shear_bending:ident,
        set_time_step: $m_set_time_step:ident $(,)?
    } $(, custom { $($custom:tt)* })? $(,)?) => {
        impl $crate::behavior::ElementBehavior for $ty {
            $($($custom)*)?

            $crate::forward_element_behavior!(@opt $m_n_dof
                fn n_dof(&self) -> usize {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.n_dof()
                }
            );
            $crate::forward_element_behavior!(@opt $m_global_dofs
                fn global_dofs(
                    &self,
                    dof: &::sepika_core::dof::DofMap,
                ) -> ::smallvec::SmallVec<[usize; 24]> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.global_dofs(dof)
                }
            );
            $crate::forward_element_behavior!(@opt $m_tangent_stiffness
                fn tangent_stiffness(
                    &self,
                    ctx: &$crate::behavior::Ctx,
                ) -> $crate::behavior::LocalMat {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.tangent_stiffness(ctx)
                }
            );
            $crate::forward_element_behavior!(@opt $m_internal_force
                fn internal_force(
                    &self,
                    ctx: &$crate::behavior::Ctx,
                ) -> $crate::behavior::LocalVec {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.internal_force(ctx)
                }
            );
            $crate::forward_element_behavior!(@opt $m_update_state
                fn update_state(
                    &mut self,
                    du: &$crate::behavior::LocalVec,
                    commit: bool,
                    ctx: &$crate::behavior::Ctx,
                ) -> Result<(), $crate::behavior::ElementUpdateError> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.update_state(du, commit, ctx)
                }
            );
            $crate::forward_element_behavior!(@opt $m_update_state_with_member_loads
                fn update_state_with_member_loads(
                    &mut self,
                    du: &$crate::behavior::LocalVec,
                    absolute_loads: &[::sepika_core::model::MemberLoad],
                    commit: bool,
                    ctx: &$crate::behavior::Ctx,
                ) -> Result<(), $crate::behavior::ElementUpdateError> {
                    self.$inner.update_state_with_member_loads(du, absolute_loads, commit, ctx)
                }
            );
            $crate::forward_element_behavior!(@opt $m_mass_matrix
                fn mass_matrix(
                    &self,
                    opt: $crate::behavior::MassOption,
                ) -> $crate::behavior::LocalMat {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.mass_matrix(opt)
                }
            );
            $crate::forward_element_behavior!(@opt $m_try_mass_matrix
                fn try_mass_matrix(
                    &self,
                    opt: $crate::behavior::MassOption,
                ) -> Result<$crate::behavior::LocalMat, String> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.try_mass_matrix(opt)
                }
            );
            $crate::forward_element_behavior!(@opt $m_owns_frame_member_loads
                fn owns_frame_member_loads(&self) -> bool {
                    self.$inner.owns_frame_member_loads()
                }
            );
            $crate::forward_element_behavior!(@opt $m_frame_load_response
                fn frame_load_response(
                    &self,
                    u_elem: &[f64],
                    absolute_loads: &[::sepika_core::model::MemberLoad],
                ) -> Result<Option<$crate::behavior::LoadedFrameResponse>, String> {
                    self.$inner.frame_load_response(u_elem, absolute_loads)
                }
            );
            $crate::forward_element_behavior!(@opt $m_state_frame_load_response
                fn state_frame_load_response(&self) -> Result<Option<$crate::behavior::LoadedFrameResponse>, String> {
                    self.$inner.state_frame_load_response()
                }
            );
            $crate::forward_element_behavior!(@opt $m_member_shear_status
                fn begin_shear_predictor(&mut self) -> bool {
                    self.$inner.begin_shear_predictor()
                }
            );
            $crate::forward_element_behavior!(@opt $m_member_shear_status
                fn member_shear_status(&self) -> Option<&$crate::behavior::MemberShearStatus> {
                    self.$inner.member_shear_status()
                }
            );
            $crate::forward_element_behavior!(@opt $m_member_shear_uses_nonsymmetric_tangent
                fn member_shear_uses_nonsymmetric_tangent(&self) -> bool {
                    self.$inner.member_shear_uses_nonsymmetric_tangent()
                }
            );
            $crate::forward_element_behavior!(@opt $m_recover_forces
                fn recover_forces(&self, u_elem: &[f64]) -> Option<$crate::frame::beam::MemberForces> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.recover_forces(u_elem)
                }
            );
            $crate::forward_element_behavior!(@opt $m_state_member_forces
                fn state_member_forces(
                    &self,
                    ctx: &$crate::behavior::Ctx,
                ) -> Option<$crate::frame::beam::MemberForces> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.state_member_forces(ctx)
                }
            );
            $crate::forward_element_behavior!(@opt $m_snapshot_state
                fn snapshot_state(&self) -> Box<dyn ::std::any::Any> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.snapshot_state()
                }
            );
            $crate::forward_element_behavior!(@opt $m_restore_state
                fn restore_state(&mut self, state: &dyn ::std::any::Any) {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.restore_state(state)
                }
            );
            $crate::forward_element_behavior!(@opt $m_commit_state
                fn commit_state(&mut self) {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.commit_state()
                }
            );
            $crate::forward_element_behavior!(@opt $m_revert_state
                fn revert_state(&mut self) {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.revert_state()
                }
            );
            $crate::forward_element_behavior!(@opt $m_serialize_checkpoint
                fn serialize_checkpoint(&self) -> Vec<u8> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.serialize_checkpoint()
                }
            );
            $crate::forward_element_behavior!(@opt $m_deserialize_checkpoint
                fn deserialize_checkpoint(
                    &mut self,
                    data: &[u8],
                ) -> Result<(), $crate::behavior::CheckpointError> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.deserialize_checkpoint(data)
                }
            );
            $crate::forward_element_behavior!(@opt $m_panel_moments_from
                fn panel_moments_from(&self, u_elem: &[f64]) -> Option<[f64; 2]> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.panel_moments_from(u_elem)
                }
            );
            $crate::forward_element_behavior!(@opt $m_ductility_probe
                fn ductility_probe(&self) -> Option<$crate::behavior::DuctilityProbe> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.ductility_probe()
                }
                fn end_ductility_probes(&self) -> [Option<$crate::behavior::DuctilityProbe>; 2] {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.end_ductility_probes()
                }
            );
            $crate::forward_element_behavior!(@opt $m_fiber_section_states
                fn fiber_section_states(
                    &self,
                ) -> Option<Vec<$crate::behavior::FiberSectionState>> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.fiber_section_states()
                }
                fn rc_beam_end_states(&self, width_mm: f64, depth_mm: f64) -> [$crate::behavior::RcBeamEndState; 2] {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.rc_beam_end_states(width_mm, depth_mm)
                }
                fn rc_beam_face_section(&self, end: usize) -> Option<$crate::frame::fiber::RcBeamFaceSection> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.rc_beam_face_section(end)
                }
            );
            $crate::forward_element_behavior!(@opt $m_end_spring_rotations
                fn rc_column_ends(&self)->Option<[$crate::behavior::RcColumnEnd;2]>{
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.rc_column_ends()
                }
                fn end_spring_rotations(&self) -> Option<[f64; 2]> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.end_spring_rotations()
                }
                fn spring_plastic_rotations_rad(&self) -> Option<[f64; 2]> {
                    self.$inner.spring_plastic_rotations_rad()
                }
            );
            $crate::forward_element_behavior!(@opt $m_steel_end_plasticity
                fn steel_fiber_ends(&self) -> Option<[$crate::behavior::SteelFiberEnd; 2]> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.steel_fiber_ends()
                }
            );
            $crate::forward_element_behavior!(@opt $m_steel_end_plasticity
                fn steel_end_plasticity(&self) -> Option<[$crate::behavior::SteelEndPlasticState; 2]> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.steel_end_plasticity()
                }
            );
            $crate::forward_element_behavior!(@opt $m_steel_end_shear_bending
                fn steel_end_shear_bending(&self) -> Option<[$crate::behavior::SteelEndShearBendingStatus; 2]> {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.steel_end_shear_bending()
                }
            );
            $crate::forward_element_behavior!(@opt $m_set_time_step
                fn set_time_step(&mut self, dt: f64) {
                    #[allow(unused_imports)]
                    use $crate::behavior::ElementBehavior as _;
                    self.$inner.set_time_step(dt)
                }
            );
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Model, Node,
    };

    fn fiber_section(xi: f64) -> FiberSectionState {
        FiberSectionState { xi, fibers: vec![] }
    }

    #[test]
    fn nearest_end_picks_min_and_max_xi() {
        let sections = vec![fiber_section(0.2), fiber_section(-0.9), fiber_section(0.9)];
        let picked = FiberSectionState::nearest_end(&sections, false).unwrap();
        assert!((picked.xi - (-0.9)).abs() < 1e-9);
        let picked = FiberSectionState::nearest_end(&sections, true).unwrap();
        assert!((picked.xi - 0.9).abs() < 1e-9);
    }

    #[test]
    fn nearest_end_empty_input() {
        assert!(FiberSectionState::nearest_end(&[], false).is_none());
        assert!(FiberSectionState::nearest_end(&[], true).is_none());
    }

    /// 2 節点 1 部材。節点 1 は全自由度を拘束する。
    fn two_node_model() -> Model {
        let node = |id: u32, z: f64, restraint| Node {
            id: NodeId(id),
            coord: [0.0, 0.0, z],
            restraint,
            mass: None,
            story: None,
            support_spring: None,
        };
        Model {
            nodes: vec![
                node(0, 3000.0, Dof6Mask::FREE),
                node(1, 0.0, Dof6Mask::FIXED),
            ],
            elements: vec![ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                section: None,
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            }],
            ..Default::default()
        }
    }

    #[test]
    fn node_global_dofs_orders_by_node_and_marks_restrained() {
        let model = two_node_model();
        let dof = DofMap::build(&model);
        let g = node_global_dofs(&[NodeId(0), NodeId(1)], &dof);

        assert_eq!(g.len(), 2 * DOF_PER_NODE);
        for (d, &v) in g.iter().take(DOF_PER_NODE).enumerate() {
            assert_eq!(v, dof.active(d).unwrap() as usize);
        }
        assert!(g[DOF_PER_NODE..].iter().all(|&v| v == usize::MAX));
        let reversed = node_global_dofs(&[NodeId(1), NodeId(0)], &dof);
        assert_eq!(g[..DOF_PER_NODE], reversed[DOF_PER_NODE..]);
        assert_eq!(g[DOF_PER_NODE..], reversed[..DOF_PER_NODE]);
    }

    #[test]
    fn push_helpers_append_to_existing_sequence() {
        let model = two_node_model();
        let dof = DofMap::build(&model);
        let mut g = SmallVec::new();
        push_node_global_dofs(&mut g, &[NodeId(0)], &dof);
        push_panel_global_dofs(&mut g, 0, &dof);

        assert_eq!(g.len(), DOF_PER_NODE + PANEL_DOF_PER_NODE);
        assert_eq!(g[..DOF_PER_NODE], node_global_dofs(&[NodeId(0)], &dof)[..]);
        assert!(g[DOF_PER_NODE..].iter().all(|&v| v == usize::MAX));
    }
}
