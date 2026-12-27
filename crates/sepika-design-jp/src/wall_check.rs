//! 壁版・荷重ケース・検定種別を保持する壁検定結果。
use crate::{CheckAssessment, CheckOutcome};
use sepika_core::ids::{ElemId, NodeId, WallPlateId};

#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum WallCheckKind {
    AllowableShear,
    SafetyShear,
    AllowableFlexure,
    UltimateShear,
    UltimateFlexure,
    ReferenceSkeleton,
}
impl WallCheckKind {
    /// 検定種別の集計順。
    const ALL: [Self; 6] = [
        Self::AllowableShear,
        Self::SafetyShear,
        Self::AllowableFlexure,
        Self::UltimateShear,
        Self::UltimateFlexure,
        Self::ReferenceSkeleton,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::AllowableShear => "許容せん断",
            Self::SafetyShear => "短期安全性（せん断）",
            Self::AllowableFlexure => "許容曲げ",
            Self::UltimateShear => "終局せん断",
            Self::UltimateFlexure => "終局曲げ",
            Self::ReferenceSkeleton => "せん断参考骨格",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum WallSafetyRoute {
    Route1,
    Route2,
    Route3,
}

impl WallSafetyRoute {
    pub fn label(self) -> &'static str {
        match self {
            Self::Route1 => "ルート1の耐力壁",
            Self::Route2 => "ルート2-1・2-2の耐力壁",
            Self::Route3 => "ルート3の一次照査",
        }
    }

    pub fn minimum_factor(self) -> Option<f64> {
        match self {
            Self::Route1 | Self::Route2 => Some(2.0),
            Self::Route3 => None,
        }
    }

    pub(crate) fn minimum_wall_rebar_ratio(self) -> f64 {
        match self {
            Self::Route2 => 0.004,
            Self::Route1 | Self::Route3 => 0.0025,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallSafetySettings {
    pub route: Option<WallSafetyRoute>,
    pub factor: Option<f64>,
}

pub const WALL_ROUTE_NOTICE: &str = "RC壁の短期安全性照査に適用するルートが未指定です";
pub const WALL_ROUTE3_NOTICE: &str =
    "ルート3の一次照査はRC規準19条3(3)の安全性照査と条件が異なります。設計者が別途照査してください";

impl WallSafetySettings {
    /// 適用ルートと割増係数、または未算定の区分と理由を返す。
    pub fn confirmed(self) -> Result<(WallSafetyRoute, f64), (WallSkipKind, &'static str)> {
        let route = self
            .route
            .ok_or((WallSkipKind::MissingInput, WALL_ROUTE_NOTICE))?;
        let minimum = route
            .minimum_factor()
            .ok_or((WallSkipKind::NotApplicable, WALL_ROUTE3_NOTICE))?;
        let factor = self.factor.unwrap_or(minimum);
        if factor.is_finite() && factor >= minimum {
            Ok((route, factor))
        } else {
            Err((
                WallSkipKind::InvalidInput,
                "RC壁の地震せん断力割増係数 n が適用ルートの下限未満または非有限です",
            ))
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum WallSkipKind {
    MissingInput,
    InvalidInput,
    NotApplicable,
    NotImplemented,
    MissingResponse,
}

#[derive(Debug, Clone)]
pub(crate) struct WallIssue {
    pub kind: WallSkipKind,
    pub reason: String,
}

pub(crate) type WallResult = Result<crate::CheckResult, WallIssue>;

impl WallIssue {
    pub fn prefixed(mut self, prefix: &str) -> Self {
        self.reason.insert_str(0, prefix);
        self
    }
}

impl std::fmt::Display for WallIssue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.reason)
    }
}

impl WallSkipKind {
    pub(crate) fn issue(self, reason: impl Into<String>) -> WallIssue {
        WallIssue {
            kind: self,
            reason: reason.into(),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::MissingInput => "入力不足",
            Self::InvalidInput => "不正入力",
            Self::NotApplicable => "適用外",
            Self::NotImplemented => "未実装",
            Self::MissingResponse => "応答未取得",
        }
    }
}

/// 実解析へ接続しない純せん断参考骨格。点は原点・ひび割れ・終局の順。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallShearReference {
    /// Qc用の実壁厚×柱心距離 `[mm²]`。
    pub aw_qc_mm2: f64,
    /// (純せん断変位 `[mm]`, せん断力 `[N]`)。
    pub displacement_points: [(f64, f64); 3],
    /// (純せん断角 `[rad]`, せん断力 `[N]`)。
    pub angle_points: [(f64, f64); 3],
    /// 終局割線剛性/純せん断初期剛性。
    pub beta_s: f64,
    /// ひび割れ点と終局点の間の区間剛性 `[N/mm]`。
    pub second_stiffness_n_per_mm: f64,
}

/// `seismic_target=false` は自重・雑壁のみの対象外であり、未検定耐震壁の集計へ含めない。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct WallCheck {
    pub plate: Option<WallPlateId>,
    pub elem: Option<ElemId>,
    pub node: Option<NodeId>,
    pub case: String,
    pub kind: WallCheckKind,
    /// 参考骨格の採用方式。許容せん断ではNone。
    pub shear_method: Option<sepika_core::model::RcWallShearMethod>,
    pub seismic_target: bool,
    pub seismic_scope: Option<crate::steel_route_two::SeismicScope>,
    pub skip_kind: Option<WallSkipKind>,
    pub outcome: CheckOutcome,
    /// 成立した参考骨格のみ保持し、未算定・許容せん断ではNone。
    pub reference_skeleton: Option<WallShearReference>,
}
impl WallCheck {
    /// 耐震壁の検定対象外なら None。未評価が残る場合は確認できた超過だけを返す。
    pub fn assessment(&self) -> Option<CheckAssessment> {
        self.seismic_target
            .then(|| CheckAssessment::from_outcome(&self.outcome, false))
    }

    pub fn label(&self) -> String {
        format!(
            "壁版 {} / 要素 {} / {} / {}",
            self.plate
                .map(|id| id.0.to_string())
                .unwrap_or_else(|| "-".into()),
            self.elem
                .map(|id| id.0.to_string())
                .unwrap_or_else(|| "-".into()),
            self.case,
            self.shear_method.map_or_else(
                || self.kind.label().to_string(),
                |method| format!("{}（{}）", self.kind.label(), method.label()),
            )
        )
    }
}

#[derive(Default, Debug, serde::Serialize)]
pub struct WallCheckSummary {
    pub n_walls: usize,
    pub n_ok_walls: usize,
    pub n_ng_walls: usize,
    pub n_skipped_walls: usize,
    pub n_checks: usize,
    pub n_ok: usize,
    pub n_ng: usize,
    pub n_skipped: usize,
    pub n_outside: usize,
    pub max_ratio: Option<f64>,
}
impl WallCheckSummary {
    /// 検定対象外を含め、結果がある種別だけを集計順に返す。
    pub fn by_kind(checks: &[WallCheck]) -> impl Iterator<Item = (WallCheckKind, Self)> + '_ {
        WallCheckKind::ALL.into_iter().filter_map(|kind| {
            let summary = Self::for_kind(checks, kind);
            (summary.n_checks > 0 || summary.n_outside > 0).then_some((kind, summary))
        })
    }

    pub fn for_kind(checks: &[WallCheck], kind: WallCheckKind) -> Self {
        Self::from_iter(checks.iter().filter(|w| w.kind == kind))
    }
    pub fn from_checks(checks: &[WallCheck]) -> Self {
        Self::from_iter(checks.iter())
    }
    fn from_iter<'a>(checks: impl Iterator<Item = &'a WallCheck>) -> Self {
        let mut summary = Self::default();
        let mut walls = std::collections::HashMap::<_, (bool, bool)>::new();
        for check in checks {
            let Some(assessment) = check.assessment() else {
                summary.n_outside += 1;
                continue;
            };
            let wall = walls.entry((check.plate, check.elem)).or_default();
            summary.n_checks += 1;
            if let Some(ratio) = assessment.ratio() {
                summary.max_ratio = Some(summary.max_ratio.map_or(ratio, |r| r.max(ratio)));
            }
            match assessment.verdict() {
                Some(true) => summary.n_ok += 1,
                Some(false) => {
                    summary.n_ng += 1;
                    wall.0 = true;
                }
                None => {}
            }
            if matches!(
                assessment,
                CheckAssessment::Unchecked | CheckAssessment::KnownNg(_)
            ) {
                summary.n_skipped += 1;
                wall.1 = true;
            }
        }
        summary.n_walls = walls.len();
        for (ng, skipped) in walls.values() {
            if *ng {
                summary.n_ng_walls += 1;
            } else if *skipped {
                summary.n_skipped_walls += 1;
            } else {
                summary.n_ok_walls += 1;
            }
        }
        summary
    }
}
