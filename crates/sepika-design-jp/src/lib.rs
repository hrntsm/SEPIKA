//! 断面算定（許容応力度検定）と二次設計の日本基準実装。
//!
//! 一次設計（許容応力度検定）は令82条および各構造規準（RC規準・鋼構造設計
//! 規準）に準拠し、構造種別ごとにモジュールへ分割する
//! （材種ごとに `rc`/`steel`、材料強度・許容応力度は
//! `material_strength`、節点単位の検定の入力組み立ては `joint_wiring`）。
//!
//! 二次設計（保有水平耐力計算）は [`secondary`] モジュール
//! （部材ランク・層 Ds・保有水平耐力・剛性率・偏心率・主軸）に分離する。
#[cfg(test)]
extern crate self as sepika_design_jp;
#[cfg(test)]
#[path = "../../sepika-core/tests/support/frame_members.rs"]
mod frame_members;
#[cfg(test)]
#[path = "../tests/fixtures/rc_bar_model.rs"]
mod rc_bar_model;
#[cfg(test)]
#[path = "../../sepika-core/tests/support/rc_rebar_model.rs"]
mod rc_rebar_model;

/// 危険断面位置（断面検定を行う部材軸上の位置）。
pub mod design_position;
pub mod floor;
pub mod floor_bolt;
mod girder_deflection;
pub mod joint_wiring;
/// 材料強度・許容応力度（各構造規準の材料強度・許容応力度）。材種横断の
/// 許容応力度・材料定数を集約する。構成則モデルの `sepika-material`
/// クレートとは別物（本モジュールは設計規準の許容応力度）。
pub mod material_strength;
/// 部材断面検定の共通オーケストレーション。
pub mod member_design_check;
pub mod rc;
pub mod steel;
pub mod steel_route_two;
/// 部材の終局せん断・曲げ・軸力と大地震時の付着を照査する。
pub mod ultimate;
pub mod wall_opening;

pub mod secondary;

pub use material_strength::{steel_f_value, steel_f_value_prefix};
pub use member_design_check::{
    run_confirmed_static_member_design_checks, run_member_design_checks,
    run_member_design_checks_from_saved_response, validate_model_steel_inputs,
    MemberDesignCheckOptions, MemberDesignCheckReport, RcColumnDuctilityAdvisory,
    RcColumnDuctilityApplicability, RcColumnDuctilityComparison,
};
pub use rc::RcDesign;
pub use steel::SteelDesign;

use sepika_core::model::{Material, Section, SteelDesignAttr};

/// 鋼梁・柱・筋かいの許容圧縮応力度の算定方式。学会規準式が既定。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SteelCompressionMethod {
    #[default]
    Aij,
    Notice1024,
}

impl SteelCompressionMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::Aij => "学会規準式",
            Self::Notice1024 => "告示第1024号",
        }
    }
}

/// RC梁の一次検定。既定は曲げ付着と通し筋の平均付着、段別断面、荷重状態ごとのα。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RcBeamChecks {
    /// 打切り筋を含む平均付着で検定する。
    pub average_only: bool,
    /// 矩形断面で圧縮筋を引張側と同じ縁距離に集約し、n倍する照合用の算定。
    pub centroid_bending: bool,
    /// 正負共通の3点略算でαを評価する。
    pub three_point_shear: bool,
}

/// RC柱の最低地震力の追加照査と、判定に含めない単軸比和の表示。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RcColumnChecks {
    /// 地震時の増分N・M・Qを同率で増幅する。既定は中央反曲点・地震時軸力維持。
    pub proportional: bool,
    /// 柱本体の単軸許容曲げによる二方向の比の和を参考表示する。
    pub uniaxial_sum: bool,
}

/// RC柱・梁の地震時せん断力の割増。指定倍率がないときは選択した下限を使う。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcShearAmplification {
    pub route_two: bool,
    pub factor: Option<f64>,
}

impl RcShearAmplification {
    pub fn minimum(self) -> f64 {
        if self.route_two {
            2.0
        } else {
            1.5
        }
    }

    pub fn confirmed(self) -> Result<f64, &'static str> {
        let n = self.factor.unwrap_or_else(|| self.minimum());
        (n.is_finite() && n >= self.minimum())
            .then_some(n)
            .ok_or("RC柱・梁の地震時せん断力割増率が下限未満または非有限です")
    }
}

/// 地震時短期の設計用せん断力 QD の決定方法（RC規準。
/// ユーザー選択により QD1・QD2 のいずれか、または小さいほう）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum QdMethod {
    /// QD1（両端の降伏曲げによる値）のみ。
    Qd1,
    /// QD2 = QL + n・QE（第19条の袖壁付き方向はn・QE）のみ。
    Qd2,
    /// min(QD1, QD2)（既定）。
    #[default]
    Min,
}

impl QdMethod {
    /// 柱についてQD1・QD2から設計用せん断力を決定する。
    /// `Qd1` 選択時でも QD1 が無効（`qd1` が非有限）なら QD2 で代替する。
    pub(crate) fn resolve(self, qd1: f64, qd2: f64) -> f64 {
        match self {
            QdMethod::Qd1 => {
                if qd1.is_finite() {
                    qd1
                } else {
                    qd2
                }
            }
            QdMethod::Qd2 => qd2,
            QdMethod::Min => qd1.min(qd2),
        }
    }
}

/// 地震時短期の設計用せん断力 QD = min(QD1, QD2) の算定に用いる文脈
/// （RC規準、RC 梁・柱）。
///
/// - 梁: `QD1 = Q0 + n_mech・ΣBMy/l′`（`Q0` は両端支持とした長期せん断）、柱: `QD1 = n_mech・ΣcMy/h′`
/// - `QD2 = QL + n・QE`（`QE` = 当該組合せのせん断力 − 長期せん断力）
///
/// 記号 QD1/QD2 は UI・既存コードの呼称（メカニズム側＝QD1、割増 QE 側＝QD2）。
/// 参照実装マニュアルの Qd1/Qd2 とは番号が入れ替わっている点に注意。
///
/// `None`（長期・積雪時・暴風時、または長期結果が未解析）の場合は
/// 解析せん断力をそのまま設計用せん断力とする。積雪時・暴風時の
/// `QD = QL + Qsn／QL + Qw` は組合せ解析の弾性せん断力そのものに一致する
/// ため、本文脈は地震時組合せでのみ与えることを想定する。
#[derive(Clone)]
pub struct SeismicQd {
    /// 同じ部材の重力参照断面力（全長比、`[N,Qy,Qz,Mx,My,Mz]`）。欠落は `None`、非有限値は指定不可。
    pub long_at: Vec<(f64, [Option<f64>; 6])>,
    /// 水平荷重時せん断力の割増係数 n（柱は 1.5 以上。既定 1.5）。QD2 用。
    pub n_factor: f64,
    /// メカニズム側（QD1）の割増係数 n_mech（既定 1.0）。RC矩形梁では有限で1.0以上が必要。
    pub n_mechanism: f64,
    /// 両端支持とした長期せん断力 Q0 `[N]`（絶対値）。梁の QD1 に用いる。
    /// RC矩形梁のQD1とminでは有限な非負値が必須。
    pub q_simple: Option<f64>,
    /// 内法長さ l′／h′ `[mm]`。RC矩形梁および矩形・円形RC柱のQD1では有限な正値が必須。
    pub clear_length: f64,
    /// QD の決定方法。
    pub method: QdMethod,
}

/// ある評価位置 1 点の内力。
///
/// 単位は以下に統一する（プログラム全体と共通）:
/// - `n`: 軸力 `[N]`（**引張を正、圧縮を負**とする）
/// - `qy`, `qz`: 部材局所 y/z 方向のせん断力 `[N]`
/// - `mx`: 部材局所 x 軸まわりのねじりモーメント [N·mm]
/// - `my`, `mz`: 部材局所 y/z 軸まわりの曲げモーメント [N·mm]
///   （`mz` が強軸まわり＝`Section.iy` に対応する曲げ、`my` が弱軸まわり）
/// - `pos`: 部材軸方向の無次元位置 (0.0=始端, 1.0=終端)
///
/// 許容応力度は [N/mm²] で与えられるため、応力算定は
/// `σ = M[N·mm] / Z[mm³]` のように単位を N·mm 系で揃えること。
#[derive(Clone, Debug, PartialEq)]
pub struct MemberForcesAt {
    pub(crate) pos: f64,
    pub(crate) n: Option<f64>,
    pub(crate) qy: Option<f64>,
    pub(crate) qz: Option<f64>,
    pub(crate) mx: Option<f64>,
    pub(crate) my: Option<f64>,
    pub(crate) mz: Option<f64>,
}

impl MemberForcesAt {
    /// 有限な局所断面力 `[N, Qy, Qz, Mx, My, Mz]` と無次元位置から作る。非有限値は入力エラー。
    pub fn from_local(pos: f64, forces: [f64; 6]) -> Result<Self, String> {
        Self::from_components(pos, forces.map(Some))
    }

    /// 局所断面力 `[N, Qy, Qz, Mx, My, Mz]` の欠落は `None`。非有限値は入力エラー。
    pub fn from_components(pos: f64, forces: [Option<f64>; 6]) -> Result<Self, String> {
        if !pos.is_finite() || !(0.0..=1.0).contains(&pos) {
            return Err("検定位置は有限な全長比0以上1以下が必要です".into());
        }
        for (name, value) in ["N", "Qy", "Qz", "Mx", "My", "Mz"].into_iter().zip(forces) {
            if value.is_some_and(|value| !value.is_finite()) {
                return Err(format!("断面力{name}に非有限値は指定できません"));
            }
        }
        Ok(Self::from_available(pos, forces))
    }

    pub(crate) fn from_available(pos: f64, [n, qy, qz, mx, my, mz]: [Option<f64>; 6]) -> Self {
        Self {
            pos,
            n,
            qy,
            qz,
            mx,
            my,
            mz,
        }
    }

    /// 実材軸のi端からの全長比。
    pub fn position(&self) -> f64 {
        self.pos
    }

    /// 局所断面力 `[N, Qy, Qz, Mx, My, Mz]` [N, N·mm]。取得できない成分は `None`。
    pub fn components(&self) -> [Option<f64>; 6] {
        [self.n, self.qy, self.qz, self.mx, self.my, self.mz]
    }

    pub(crate) fn from_recovered(pos: f64, forces: [f64; 6]) -> Self {
        Self::from_available(pos, available_components(forces))
    }
}

pub(crate) fn available_components(forces: [f64; 6]) -> [Option<f64>; 6] {
    forces.map(|value| value.is_finite().then_some(value))
}

/// 検定式の種別（検定比の内訳表示用）。
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum CheckKind {
    /// 曲げ
    Bending,
    /// せん断
    Shear,
    /// 平均付着
    Bond,
    /// 曲げ付着
    FlexuralBond,
    /// 軸力＋曲げの複合（組合せ応力）
    AxialBending,
    /// 軸力のみ（ブレース等）
    Axial,
    /// たわみ
    Deflection,
    /// 構造規定（有効細長比上限・かぶり・補強筋間隔等）
    Provision,
}

impl CheckKind {
    /// 表示用の日本語ラベル。
    pub fn label(&self) -> &'static str {
        match self {
            CheckKind::Bending => "曲げ",
            CheckKind::Shear => "せん断",
            CheckKind::Bond => "平均付着",
            CheckKind::FlexuralBond => "曲げ付着",
            CheckKind::AxialBending => "軸+曲げ",
            CheckKind::Axial => "軸",
            CheckKind::Deflection => "たわみ",
            CheckKind::Provision => "構造規定",
        }
    }
}

/// 1 検定式分の結果（検定比の内訳）。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CheckComponent {
    /// 部材断面で採用した応力と比較値。部材共通の規定などには付かない。
    #[serde(default)]
    pub section: Option<Box<SectionCheck>>,
    pub kind: CheckKind,
    pub ratio: f64,
    /// この検定式に固有の数値根拠（許容値・作用値・中間係数など）。
    pub detail: String,
}

pub(crate) const RC_BEAM_QD1_SLAB_WARNING: &str =
    "スラブ筋の寄与を確認できずQD1に算入していません。設計用せん断力を過小評価する可能性があります";

pub(crate) const STEEL_COLUMN_ASSUMED_C: &str = "C=1.0（仮定）";

/// 通常・終局部材検定の共通の照査範囲。
pub const MEMBER_TORSION_CHECK_SCOPE: &str = "材軸ねじりとそれを含む組合せは検定対象外";

pub(crate) const RC_COLUMN_SLENDERNESS_REVIEW: &str = "細長さは別途照査";

mod section_check;
pub use section_check::{CutSide, SectionCheck, SectionComparison, UnusedLimit};
mod check_ratio;
pub mod design_batch;
pub mod design_load;
pub use check_ratio::{
    assess_positions, check_is_unrated, checked_ratio, dominant_kind, evaluate_check,
    ratio_for_filter, ratio_verdict, CheckAssessment, CheckCounts, CheckEvaluation,
    CheckRatioFilter,
};

impl CheckComponent {
    /// 柱の強軸曲げで横座屈修正係数を仮定した場合に、その注記を返す。
    pub fn steel_column_assumed_c(&self) -> Option<&'static str> {
        (self.kind == CheckKind::AxialBending && self.detail.ends_with(STEEL_COLUMN_ASSUMED_C))
            .then_some(STEEL_COLUMN_ASSUMED_C)
    }

    /// スラブ筋の寄与を未確認としてQD1を算定した場合に警告を返す。
    pub fn rc_beam_qd1_slab_warning(&self) -> Option<&'static str> {
        (self.kind == CheckKind::Shear && self.detail.ends_with(RC_BEAM_QD1_SLAB_WARNING))
            .then_some(RC_BEAM_QD1_SLAB_WARNING)
    }
}

/// 1 検定位置の検定結果（検定を実施できた場合）。
///
/// `ratio`/`ok` は保持せず、`components`（式別内訳）から
/// [`CheckResult::ratio`]/[`CheckResult::ok`] で導出する（単一情報源化）。
/// `components` は **必ず 1 件以上**（検定不能の退化ケースは
/// [`CheckOutcome::Skipped`] で表現するため、`CheckResult` を返す時点で
/// 検定式が確定している）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize, PartialEq)]
pub struct CheckResult {
    pub basis: String,
    /// 全検定式に共通の数値根拠（断面諸元など）。式固有の情報は各
    /// `CheckComponent::detail` に持つ。
    pub detail: String,
    /// 式別の検定比内訳（1件以上）。
    pub components: Vec<CheckComponent>,
}

impl CheckResult {
    /// 全検定式中の最大検定比（`components` が空の場合は 0.0）。
    pub fn ratio(&self) -> f64 {
        self.components
            .iter()
            .map(|c| c.ratio)
            .fold(0.0_f64, f64::max)
    }

    /// 全検定式が許容内か（`ratio() <= 1.0`）。
    pub fn ok(&self) -> bool {
        ratio_verdict(self.ratio()) == Some(true)
    }
}

/// 1 検定位置・1 検定項目の結果。検定を実施できたか（`Checked`）／入力不足・
/// 断面形状不一致等で実施できなかったか（`Skipped`）を型で区別する。
///
/// `Skipped` は「検定比 0・OK」という偽の安全側結果を排除するために導入した
/// （表示側は未検定として扱い、検定比図・検定表のいずれでも NG 件数に含めない）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize, PartialEq)]
pub enum CheckOutcome {
    Checked(CheckResult),
    /// 検定不能（理由の例: 「Fc 未設定」「配筋情報なし」「断面形状不一致」）。
    Skipped {
        reason: String,
    },
}

impl CheckOutcome {
    /// 普通コンクリート柱で細長さの別途照査を要する場合の未算定理由。
    pub fn rc_column_slenderness_reason(&self) -> Option<&str> {
        match self {
            Self::Skipped { reason } if reason.contains(RC_COLUMN_SLENDERNESS_REVIEW) => {
                Some(reason)
            }
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum LoadTerm {
    #[default]
    Long,
    Short,
}

/// 部材種別。検定式の選択に用いる（RC規準・鋼構造設計規準の断面検定）。
///
/// - `Girder`: 大梁（強軸曲げ＋せん断。鋼は横座屈を考慮した fb）
/// - `Column`: 柱（軸力＋二軸曲げの複合検定＋せん断）
/// - `Brace`: ブレース（軸力のみ。圧縮は座屈を考慮した fc）
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MemberKind {
    Girder,
    Column,
    Brace,
}

impl MemberKind {
    /// 断面用途から設計上の部材種別を解決する。
    pub fn try_of_element(
        elem: &sepika_core::model::ElementData,
        model: &sepika_core::model::Model,
    ) -> Result<Self, String> {
        let section = elem
            .section
            .and_then(|id| model.sections.get(id.index()))
            .ok_or_else(|| format!("要素 {} の断面を解決できません", elem.id.0))?;
        let usage = section.frame_use.ok_or_else(|| {
            format!(
                "要素 {} ({:?}) の断面用途が未設定です",
                elem.id.0, elem.kind
            )
        })?;
        let kind = match usage {
            sepika_core::model::FrameSectionUse::Girder => MemberKind::Girder,
            sepika_core::model::FrameSectionUse::Column => MemberKind::Column,
            sepika_core::model::FrameSectionUse::Brace => MemberKind::Brace,
            _ => return Err(format!("要素 {} と断面用途が不整合です", elem.id.0)),
        };
        match (elem.kind, kind) {
            (sepika_core::model::ElementKind::Brace, MemberKind::Brace)
            | (sepika_core::model::ElementKind::Beam, MemberKind::Girder | MemberKind::Column) => {
                Ok(kind)
            }
            _ => Err(format!("要素 {} と断面用途が不整合です", elem.id.0)),
        }
    }

    /// 断面用途を解決できないモデルは設計計算へ進めない。
    pub fn of_element(
        elem: &sepika_core::model::ElementData,
        model: &sepika_core::model::Model,
    ) -> Self {
        Self::try_of_element(elem, model).unwrap_or_else(|message| panic!("{message}"))
    }
}

/// 検定コンテキスト（部材単位で一定の情報）。
pub struct DesignCtx {
    /// 断面が持つ主筋の材料（`Section::rebar_material` の実体）。RC の
    /// 主筋降伏点 σy と付着・定着のグレード判定に用いる。**材料は断面が持つ**ため、
    /// 検定側は部材ではなく断面の材料を見る。未割当は `None`。
    pub rebar_material: Option<sepika_core::model::Material>,
    /// 断面が持つせん断補強筋の材料（`Section::shear_rebar_material` の実体）。
    pub shear_rebar_material: Option<sepika_core::model::Material>,
    pub term: LoadTerm,
    pub kind: MemberKind,
    /// 鋼部材の許容圧縮応力度に共通して用いる方式。
    pub steel_compression_method: SteelCompressionMethod,
    /// 実材軸長 `[mm]`。
    pub length: f64,
    /// 節点座標間距離 \[mm\]。単独検定で未指定なら、座屈長さ・柱の横座屈長さの基準には `length` を用いる。
    pub node_span_mm: Option<f64>,
    /// 一般H形鋼柱の横座屈長さ \[mm\] または現行条件で算定できない理由。未指定時は節点間距離。
    pub column_lateral_buckling_length: Option<Result<f64, &'static str>>,
    /// フェース控除後の内法長 `[mm]`。
    /// None のときは [`Self::length`]（幾何長）で代替する。
    pub clear_length: Option<f64>,
    /// H形鋼大梁の確認済み補剛区間の長さ \[mm\]。単一補剛区間の単独検定で省略するときは `length`。
    pub lb: Option<f64>,
    /// 強軸まわり座屈長さ lk_y `[mm]`（断面二次半径 i_y=√(Iy/A) と対）。
    pub lk_y: Option<f64>,
    pub box_shear_area: sepika_core::model::BoxShearArea,
    pub steel_shear_combination: sepika_core::model::SteelShearCombination,
    /// 弱軸まわり座屈長さ lk_z `[mm]`（断面二次半径 i_z=√(Iz/A) と対）。
    pub lk_z: Option<f64>,
    /// せん断スパン比 M/(Q·d) 算定用の部材代表値 `(|Mz|max, 対応する |Qy|)`
    /// （強軸曲げ方向）。「モーメントが最大となる検定位置の値を採用」の規定に
    /// 対応する。None の場合は当該評価位置の |Mz|, |Qy| を使う。
    pub shear_span: Option<(f64, f64)>,
    /// 短期RC梁の許容せん断力に用いる、解析と照合した部材内断面力。
    pub rc_beam_short_shear: Option<rc::RcBeamShortShear>,
    /// 長期RC梁の許容せん断力に用いる、解析と照合した部材内断面力。
    pub rc_beam_long_shear: Option<Result<rc::RcBeamShearExtrema, String>>,
    /// 平均付着に用いる内法長さと、同じ荷重組合せの部材内断面力。
    /// 単断面入口で省略する場合は局所y軸を鉛直上向きとし、確認済みの内法長さを指定する。
    pub rc_beam_bond: Option<rc::RcBeamBondSpan>,
    /// 長期のせん断ひび割れを許容する梁では true。
    pub rc_beam_allows_long_shear_cracking: bool,
    /// 地震時の安全確保で同じ荷重状態の重力参照を確定できなければ true。
    pub rc_beam_missing_seismic_gravity: bool,
    /// せん断スパン比の弱軸曲げ方向代表値 `(|My|max, 対応する |Qz|)`。
    /// 柱の二方向せん断検定で qz 方向の α に用いる（加力方向ごとに
    /// せん断スパン比を評価する規定）。None の場合は当該評価位置の
    /// |My|, |Qz| を使う（強軸側の値を流用しない）。
    pub shear_span_y: Option<(f64, f64)>,
    /// RC短期せん断を損傷制御で検定する場合はtrue。長期・水平荷重を合算した断面力を使う。
    /// false の場合は「安全確保のための検討」式。
    pub rc_damage_control: bool,
    /// 部材両端の強軸まわり曲げモーメント `(M_i端, M_j端)` [N·mm]（符号付き）。
    /// 鋼柱の横座屈修正係数 C と RC 梁の構造規定に用いる。
    pub end_moments_z: Option<(f64, f64)>,
    /// 部材中央（pos=0.5）の強軸まわり曲げモーメント [N·mm]（符号付き）。
    /// 鋼柱の横座屈修正係数 C と RC 梁の構造規定に用いる。
    pub mid_moment_z: Option<f64>,
    /// 一般H形鋼梁の、照査する補剛区間の強軸曲げ分布。
    pub steel_beam_moment_diagram: steel::SteelBeamMomentDiagram,
    /// 地震時短期の設計用せん断力 QD = min(QD1, QD2) の算定文脈（RC）。
    /// None の場合は解析せん断力をそのまま用いる。
    pub seismic_qd: Option<SeismicQd>,
    /// RC柱の方向別降伏モーメント和 ΣMy [N·mm]。`Err` の方向は理由付きでQD1を未算定とする。
    /// 単独検定で未指定の方向は検定位置の軸力と主筋から `2·Mu` を求める。
    /// このときUSD590系・USD685系のFyが正の有限値でなければ、QD1と最小値選択は未算定。
    pub column_sum_my: Option<rc::ColumnMechanism>,
    /// 単独検定で、寸法未確認のスラブが取り付く場合は true。
    pub beam_has_slab: bool,
    /// 確認したRC大梁の指定断面の床板・梁端の条件。
    pub rc_beam_bending: Option<rc::RcBeamBending>,
    /// 全長換算時のRC大梁端の設計曲げ [N·mm]。鉛直時は節点、地震時増分は柱面。
    pub rc_beam_end_mz_nmm: Option<Result<f64, &'static str>>,
    pub rc_beam_checks: RcBeamChecks,
    /// 一体の壁付き断面と第19条せん断の採否。
    pub rc_attached: rc::AttachedSection,
    pub rc_attached_shear: bool,
    /// 3点略算用の最大曲げと最大せん断力 [N·mm, N]。
    pub rc_beam_envelope: Option<Result<(f64, f64), &'static str>>,
    /// RC矩形梁のQD1を適用できない理由。QD1/minで `None` を渡す呼出側は、
    /// 両端の強軸曲げ伝達と、有限で正のフェース間内法を確認する。
    pub rc_beam_qd1_issue: Option<String>,
    /// 床板が取り付き、QD1でスラブ筋の寄与を確定できない場合に true。
    pub rc_beam_qd1_slab_unverified: bool,
    /// i端・j端それぞれで上端引張時に算入する床板筋の寄与 [N·mm]。
    pub rc_beam_qd1_slab_end_moments_nmm: Option<[f64; 2]>,
    /// 端部断面を指定した梁のi・j端の上端・下端引張時の降伏曲げ [N mm]。床板分は含まない。
    pub rc_beam_end_yield_nmm: Option<Result<[[f64; 2]; 2], String>>,
    /// 端部断面がある部材は構造規定も各検定断面で評価する。
    pub has_member_end_sections: bool,
    /// 鋼材の曲げ座屈・横座屈に用いる中央断面と材料。未指定時は検定位置の断面を用いる。
    pub steel_buckling_section: Option<Box<(Section, Material)>>,
    /// S 造部材の断面検定属性（座屈長さ・横補剛）。
    /// `Model::steel_design_attrs` 由来。None の場合、一般H形鋼柱の横座屈支点は未確認。
    pub steel_attr: Option<SteelDesignAttr>,
}

impl Default for DesignCtx {
    fn default() -> Self {
        DesignCtx {
            rebar_material: None,
            shear_rebar_material: None,
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_compression_method: SteelCompressionMethod::default(),
            length: 0.0,
            node_span_mm: None,
            box_shear_area: Default::default(),
            steel_shear_combination: Default::default(),
            column_lateral_buckling_length: None,
            clear_length: None,
            lb: None,
            lk_y: None,
            lk_z: None,
            shear_span: None,
            rc_beam_short_shear: None,
            rc_beam_long_shear: None,
            rc_beam_bond: None,
            rc_beam_allows_long_shear_cracking: false,
            rc_beam_missing_seismic_gravity: false,
            shear_span_y: None,
            rc_damage_control: true,
            end_moments_z: None,
            mid_moment_z: None,
            steel_beam_moment_diagram: steel::SteelBeamMomentDiagram::Unverified,
            seismic_qd: None,
            column_sum_my: None,
            beam_has_slab: false,
            rc_beam_bending: None,
            rc_beam_end_mz_nmm: None,
            rc_beam_checks: Default::default(),
            rc_attached: Default::default(),
            rc_attached_shear: false,
            rc_beam_envelope: None,
            rc_beam_qd1_issue: None,
            rc_beam_qd1_slab_unverified: false,
            rc_beam_qd1_slab_end_moments_nmm: None,
            rc_beam_end_yield_nmm: None,
            has_member_end_sections: false,
            steel_buckling_section: None,
            steel_attr: None,
        }
    }
}

/// 梁の両端節点が、板厚の定まる床板の支持辺に乗るか（スラブ取付き判定）。
///
/// 「板厚が定まる」は [`sepika_core::model::Model::slab_plate_thickness`]。
/// 大梁または小梁で囲まれた床板は、その床板が属する**床領域の外周**
/// （`FloorRegion::boundary`。小梁による細分によらず常に大梁の1区画を表す）に
/// 両端が含まれること（床領域内のどれか 1 枚でも板厚が定まればよい）。どの床領域にも
/// 属さない床板は割当領域の境界節点で判定する。
pub fn beam_has_slab(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
) -> bool {
    model.beam_has_slab(elem)
}

/// 強軸・弱軸の座屈長さを個別に扱った有効細長比 λ の算定
/// （S造の柱・梁・ブレースで共用）。
///
/// `λ = max(λ_y, λ_z)`（`λ_y = lk_y/i_y`、`λ_z = lk_z/i_z`）。
/// - `i_y = √(max(Iy,0)/A)`、`i_z = √(max(Iz,0)/A)`（`iy`/`iz`/`area` は
///   呼び出し側が渡す断面二次モーメント・断面積）。
/// - `lk_y`/`lk_z` が `None` の場合は `length` を用いる（座屈長さ係数 K=1 相当）。
/// - 各軸の `i` が極小、または対応する座屈長さが 0 以下の場合は、その軸の
///   λ を 0（座屈無視）とする。
///
/// 両軸とも `None`（=`length` 共通）の場合、`λ = max(length/i_y, length/i_z)
/// = length/min(i_y, i_z)` となり、軸別座屈長さ導入前の `λ = lk/i_min`
/// （`i_min = √(min(Iy,Iz)/A)`）と一致する。
pub fn effective_slenderness(
    iy: f64,
    iz: f64,
    area: f64,
    length: f64,
    lk_y: Option<f64>,
    lk_z: Option<f64>,
) -> f64 {
    let axis_lambda = |i_sq: f64, lk: Option<f64>| -> f64 {
        let i = if area > 1e-9 {
            (i_sq.max(0.0) / area).sqrt()
        } else {
            0.0
        };
        let lk_val = lk.unwrap_or(length);
        if i > 1e-9 && lk_val > 1e-9 {
            lk_val / i
        } else {
            0.0
        }
    };
    axis_lambda(iy, lk_y).max(axis_lambda(iz, lk_z))
}

#[cfg(test)]
impl CheckOutcome {
    /// テスト用ヘルパー: `Checked` を展開する（`Skipped` の場合はパニック）。
    pub(crate) fn unwrap_checked(self) -> CheckResult {
        match self {
            CheckOutcome::Checked(cr) => cr,
            CheckOutcome::Skipped { reason } => {
                panic!("expected CheckOutcome::Checked, got Skipped: {reason}")
            }
        }
    }
}

/// 共通 detail と全式の detail を連結する（分割で情報が失われていないことの検証用）。
#[cfg(test)]
pub(crate) fn full_detail(cr: &CheckResult) -> String {
    let mut s = cr.detail.clone();
    for c in &cr.components {
        s.push_str(", ");
        s.push_str(&c.detail);
    }
    s
}

pub trait DesignCheck {
    /// 与えられた位置の断面を検定する。荷重ケースと支持条件を要する大梁の
    /// 長期たわみは [`run_member_design_checks`] で扱う。
    fn check(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> CheckOutcome;
}

/// 構造種別に対応する断面検定器を返す。
///
/// 構造種別は [`sepika_core::structure_kind`] で判定する。
pub fn checker_for(kind: sepika_core::structure_kind::StructureKind) -> Box<dyn DesignCheck> {
    use sepika_core::structure_kind::StructureKind;
    match kind {
        StructureKind::Rc => Box::new(RcDesign),
        StructureKind::S => Box::new(SteelDesign),
    }
}

pub mod wall_check;

pub mod post;
