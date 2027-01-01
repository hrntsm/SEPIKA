//! 床の中での小梁・スラブ（床）の設計。
//!
//! 小梁は大梁を分割せず、床の中で**単純梁または片持ち梁**として検定する。
//!
//! 荷重は床板分配が材軸へ出した辺荷重・小梁自身の自重・架け側の二次部材から
//! 渡された集中荷重の重ね合わせで、二次部材の反力の逐次伝達（`sepika_load::cascade`）が
//! 求める。
//!
//! 単位は N-mm（面荷重 N/mm²、線荷重 N/mm）。

mod fixed_slab;
pub use fixed_slab::FixedSlabCheck;
mod checks;
pub use checks::{
    check_floor_supports, floor_design_checks, secondary_diagnostics, slab_diagnostics, BeamCheck,
    BeamCheckTarget, FloorDesignChecks, FloorSupports, SlabCheck,
};

use sepika_core::model::{BeamSupport, Material, SecondaryBeamBoltConnection, Section};
pub use sepika_load::cascade::{PrimaryReceiver, SupportAt};
use sepika_load::floor::BeamExtremes;

/// 小梁（単純梁・片持ち梁）の設計結果。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamDesignResult {
    /// 検定時の小梁の支持と端部反力。旧記録・未算定・間柱では None。
    #[serde(default)]
    pub transfer: Option<Box<BeamTransfer>>,
    #[serde(default)]
    pub unchecked_reason: Option<String>,
    #[serde(default)]
    pub deflection_limit_denom: Option<f64>,
    #[serde(default)]
    pub bolts: Option<crate::floor_bolt::BeamBoltResult>,
    #[serde(default)]
    pub post: Option<crate::post::PostDesignResult>,
    /// スパン（支持間距離）`[mm]`。
    pub span: f64,
    /// 代表等分布荷重 w [N/mm]（合計荷重 / スパン。表示用であり検定には使わない）。
    pub w: f64,
    /// 指定断面の曲げモーメント [N·mm] の最大絶対値。
    pub m_max: f64,
    /// 両端内側・中央両側のせん断力の最大絶対値 `[N]`。
    pub q_max: f64,
    #[serde(default)]
    pub web_shear: Option<crate::CheckComponent>,
    #[serde(default)]
    pub web_shear_issue: Option<String>,
    /// 曲げ応力度 σ = M/Z [N/mm²]。
    pub sigma: f64,
    /// 許容曲げ応力度 [N/mm²]。
    pub sigma_allow: f64,
    /// 曲げ検定比 σ/σ_allow。
    pub bending_ratio: f64,
    /// スパン内の最大絶対たわみ `[mm]`。
    pub deflection: f64,
    /// たわみ比 δ/L。
    pub deflection_span_ratio: f64,
    /// たわみ検定比 (δ/L)/(1/limit_denom)。
    pub deflection_ratio: f64,
    /// 評価済み項目の最大検定比。接合条件不足時は総合未検定。
    pub ratio: f64,
    /// 必要な検定が成立し、最大検定比が1以下の場合に真。
    pub ok: bool,
    /// 部材力や必要な接合検定が不足している場合は総合未検定。
    #[serde(default)]
    pub unchecked: bool,
}

/// 荷重伝達計算時の端番号順。反力は下向き荷重を正とする。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamTransfer {
    pub primary: [Option<PrimaryReceiver>; 2],
    pub member_loads: Vec<sepika_core::model::MemberLoadKind>,
    pub support: sepika_core::model::BeamSupport,
    pub supports: [SupportAt; 2],
    pub reactions_n: [f64; 2],
    pub endpoints_mm: [[f64; 3]; 2],
    pub section: sepika_core::ids::SectionId,
}

pub(super) fn deflection_span_ratio(deflection_mm: f64, span_mm: f64) -> f64 {
    deflection_mm / span_mm
}

impl BeamDesignResult {
    pub fn forces_available(&self) -> bool {
        self.post
            .as_ref()
            .is_none_or(|post| post.combinations.iter().any(|c| !c.positions.is_empty()))
    }

    /// たわみ比の逆数 L/δ。間柱の合成変位が全組合せで未算定なら None。
    pub fn deflection_denominator(&self) -> Option<f64> {
        if let Some(post) = &self.post {
            post.combinations
                .iter()
                .find_map(|c| c.displacement.as_ref()?.resultant_mm)?;
            return Some(self.deflection_span_ratio.recip());
        }
        Some(if self.deflection_span_ratio > 0.0 {
            self.deflection_span_ratio.recip()
        } else {
            f64::INFINITY
        })
    }

    /// 小梁ウェブの検定成分と合否。未検定理由があっても確認できた超過は不適合とする。
    pub fn web_shear_check(&self) -> Option<(&crate::CheckComponent, Option<bool>)> {
        let shear = self.web_shear.as_ref()?;
        let verdict =
            crate::ratio_verdict(shear.ratio).filter(|ok| !ok || self.web_shear_issue.is_none());
        Some((shear, verdict))
    }
}

/// 鋼小梁の長期検定。スパン \[mm\]、指定断面力・最大たわみ [N, mm]、始端・終端の反力 \[N\] を用いる。
/// 端部ボルトが未設定・片端0本の場合は入力エラー。接合や断面の適用条件を確認できない場合は総合未検定。
pub fn design_beam_from_forces(
    sec: &Section,
    mat: &Material,
    connection: Option<&SecondaryBeamBoltConnection>,
    support: BeamSupport,
    span_mm: f64,
    demand: &BeamExtremes,
    reactions_n: [f64; 2],
) -> Result<BeamDesignResult, String> {
    let supported = match support {
        BeamSupport::Pinned => [true, true],
        BeamSupport::FixedStart => [true, false],
        BeamSupport::FixedEnd => [false, true],
    };
    let bolts = crate::floor_bolt::design_beam_bolts(
        &sec.name,
        connection,
        reactions_n,
        supported,
        support != BeamSupport::Pinned,
    )?;
    let (_, ft) = beam_steel_e_and_ft(sec, Some(mat))?;
    let mut result = check_bending_and_deflection(
        span_mm,
        demand.w_equiv,
        demand.m_max,
        demand.q_max,
        demand.deflection,
        sec.iy / (sec.depth / 2.0),
        ft,
        joist_deflection_limit_denom(support),
    )?;
    (result.web_shear, result.web_shear_issue) =
        crate::steel::joist_web_shear(sec, mat, result.q_max)?;
    if let Some(shear) = &result.web_shear {
        result.ratio = result.ratio.max(shear.ratio);
    }
    if let Some(ratio) = bolts.max_ratio() {
        result.ratio = result.ratio.max(ratio);
    }
    result.unchecked = !bolts.complete() || result.web_shear_issue.is_some();
    result.ok = !result.unchecked && result.ratio <= 1.0;
    result.bolts = Some(bolts);
    Ok(result)
}

/// N-mm 単位の部材力を用いて小梁の曲げ・たわみを検定する（符号は絶対値で評価）。
/// スパン`[mm]`・断面係数`[mm³]`・許容応力度`[N/mm²]`・たわみ限界分母は正の有限値が必要。
/// 荷重・部材力・たわみの非有限値、または計算結果を表現できない場合は理由付きエラー。
#[allow(clippy::too_many_arguments)]
fn check_bending_and_deflection(
    span: f64,
    w: f64,
    m_max: f64,
    q_max: f64,
    deflection: f64,
    section_modulus: f64,
    sigma_allow: f64,
    defl_limit_denom: f64,
) -> Result<BeamDesignResult, String> {
    let m_max = m_max.abs();
    let q_max = q_max.abs();
    let deflection = deflection.abs();
    for (name, value) in [
        ("スパン [mm]", span),
        ("断面係数 [mm³]", section_modulus),
        ("許容曲げ応力度 [N/mm²]", sigma_allow),
        ("たわみ限界分母", defl_limit_denom),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(format!("{name}は正の有限値が必要です"));
        }
    }
    for (name, value) in [
        ("代表等分布荷重 [N/mm]", w),
        ("検定用曲げモーメント [N·mm]", m_max),
        ("最大せん断力 [N]", q_max),
        ("たわみ [mm]", deflection),
    ] {
        if !value.is_finite() {
            return Err(format!("{name}は有限値が必要です"));
        }
    }
    let sigma = m_max / section_modulus;
    let bending_ratio = sigma / sigma_allow;
    let deflection_span_ratio = deflection_span_ratio(deflection, span);
    let deflection_limit = span / defl_limit_denom;
    let deflection_ratio = if deflection_limit.is_finite() && deflection_limit > 0.0 {
        deflection / deflection_limit
    } else {
        deflection_span_ratio * defl_limit_denom
    };
    for (name, value, has_demand) in [
        ("曲げ応力度", sigma, m_max > 0.0),
        ("曲げ検定比", bending_ratio, m_max > 0.0),
        ("たわみ比", deflection_span_ratio, deflection > 0.0),
        ("たわみ検定比", deflection_ratio, deflection > 0.0),
    ] {
        if !value.is_finite() || (has_demand && value == 0.0) {
            return Err(format!("{name}を有限精度で表現できません"));
        }
    }
    let ratio = bending_ratio.max(deflection_ratio);
    Ok(BeamDesignResult {
        transfer: None,
        unchecked_reason: None,
        deflection_limit_denom: Some(defl_limit_denom),
        bolts: None,
        web_shear: None,
        web_shear_issue: None,
        post: None,
        span,
        w,
        m_max,
        q_max,
        sigma,
        sigma_allow,
        bending_ratio,
        deflection,
        deflection_span_ratio,
        deflection_ratio,
        ratio,
        ok: ratio <= 1.0,
        unchecked: false,
    })
}

/// 分配結果が無く断面検定できない小梁の表行（判定は「未」。OK と誤認しない）。
pub fn beam_unchecked(span: f64) -> BeamDesignResult {
    BeamDesignResult {
        transfer: None,
        unchecked_reason: None,
        deflection_limit_denom: None,
        bolts: None,
        web_shear: None,
        web_shear_issue: None,
        post: None,
        span,
        w: 0.0,
        m_max: 0.0,
        q_max: 0.0,
        sigma: 0.0,
        sigma_allow: 0.0,
        bending_ratio: 0.0,
        deflection: 0.0,
        deflection_span_ratio: 0.0,
        deflection_ratio: 0.0,
        ratio: 0.0,
        ok: false,
        unchecked: true,
    }
}

/// 床板の一方向版の参考量と、周辺固定を明示した場合の曲げ照合。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlabDesignResult {
    /// 周辺固定の照合結果。未検定の場合はその理由。
    #[serde(default = "no_fixed_layout")]
    pub flexure: Result<Box<FixedSlabCheck>, String>,
    #[serde(default)]
    pub basis: Option<SlabBasis>,
    /// 設計スパン（短辺）`[mm]`。
    pub span: f64,
    /// 面荷重 w [N/mm²]。
    pub w: f64,
    /// 単位幅あたり設計曲げモーメント M = wL²/coef [N·mm/mm]。
    pub moment: f64,
    /// 板厚 t `[mm]`。
    pub thickness: f64,
    /// 有効せい d = t − かぶり `[mm]`。
    pub effective_depth: f64,
    /// 単位幅あたり必要引張鉄筋量 As [mm²/mm]。
    pub as_req_per_mm: f64,
    /// 1m あたり必要引張鉄筋量 As [mm²/m]（表示用）。
    pub as_req_per_m: f64,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlabBasis {
    pub moment_coef: f64,
    pub cover_mm: f64,
    pub ft_rebar_mpa: f64,
    pub j_ratio: f64,
    pub reinforcement_available: bool,
}

/// 床板の一つの曲げ検定位置。負曲げは上端、正曲げは下端の引張筋で照合する。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlabBarCheck {
    pub depth_mm: f64,
    pub moment_nmm_per_mm: f64,
    pub required_mm2_per_m: f64,
    pub bars: sepika_core::model::SlabBars,
    pub provided_mm2_per_m: f64,
    pub ratio: f64,
    pub ok: bool,
}

impl SlabBarCheck {
    fn check(
        moment_nmm_per_mm: f64,
        depth_mm: f64,
        bars: sepika_core::model::SlabBars,
    ) -> Option<Self> {
        let required_mm2_per_m = required_slab_steel_per_mm(
            moment_nmm_per_mm.abs(),
            REBAR_FT_LONG_SD295,
            SLAB_J_RATIO,
            depth_mm,
        )? * 1000.;
        let provided_mm2_per_m = bars.area_per_m();
        Some(Self {
            moment_nmm_per_mm,
            depth_mm,
            required_mm2_per_m,
            bars,
            provided_mm2_per_m,
            ratio: required_mm2_per_m / provided_mm2_per_m,
            ok: required_mm2_per_m <= provided_mm2_per_m,
        })
    }
}

fn required_slab_steel_per_mm(
    moment_nmm_per_mm: f64,
    ft_mpa: f64,
    j_ratio: f64,
    depth_mm: f64,
) -> Option<f64> {
    if !moment_nmm_per_mm.is_finite()
        || [ft_mpa, j_ratio, depth_mm]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.)
    {
        return None;
    }
    let denominator = ft_mpa * j_ratio * depth_mm;
    let area = moment_nmm_per_mm / denominator;
    (denominator.is_finite() && (area * 1000.).is_finite()).then_some(area)
}

fn no_fixed_layout() -> Result<Box<FixedSlabCheck>, String> {
    Err("周辺固定・床配筋の指定なし".into())
}

/// スラブを一方向版として設計し、設計曲げモーメントと必要鉄筋量を算定する。
///
/// - `span`: 設計スパン（短辺）`[mm]`、`w`: 面荷重 [N/mm²]。
/// - `moment_coef`: 曲げモーメント係数（M = wL²/coef。単純支持=8、連続端=10 等）。
/// - `thickness`: 板厚 `[mm]`、`cover`: 引張縁から鉄筋中心までの距離 `[mm]`。
/// - `ft_rebar`: 鉄筋の許容引張応力度 [N/mm²]（長期）、`j_ratio`: 応力中心距離比 j（≒7/8）。
///
/// 必要鉄筋量 As = M / (ft · j · d)。有効せい d が 0 以下なら As=0。
#[allow(clippy::too_many_arguments)]
pub fn design_slab_oneway(
    span: f64,
    w: f64,
    moment_coef: f64,
    thickness: f64,
    cover: f64,
    ft_rebar: f64,
    j_ratio: f64,
) -> SlabDesignResult {
    let coef = if moment_coef > 0.0 { moment_coef } else { 8.0 };
    let moment = w * span * span / coef;
    let d = (thickness - cover).max(0.0);
    let required = required_slab_steel_per_mm(moment, ft_rebar, j_ratio, d);
    let reinforcement_available = required.is_some();
    let as_req_per_mm = required.unwrap_or(0.);
    SlabDesignResult {
        flexure: no_fixed_layout(),
        basis: Some(SlabBasis {
            moment_coef: coef,
            cover_mm: cover,
            ft_rebar_mpa: ft_rebar,
            j_ratio,
            reinforcement_available,
        }),
        span,
        w,
        moment,
        thickness,
        effective_depth: d,
        as_req_per_mm,
        as_req_per_m: as_req_per_mm * 1000.0,
    }
}

/// 鋼小梁のたわみ制限 L/分母を返す。両端支持は 300、片持ちは 250。
pub fn joist_deflection_limit_denom(support: BeamSupport) -> f64 {
    match support {
        BeamSupport::Pinned => 300.0,
        BeamSupport::FixedStart | BeamSupport::FixedEnd => 250.0,
    }
}

/// 床板の引張縁から外側鉄筋中心までの距離 \[mm\]。
pub const SLAB_DEFAULT_COVER: f64 = 30.0;
/// スラブ設計の既定 j 比（応力中心距離 / 有効せい）。
pub const SLAB_J_RATIO: f64 = 7.0 / 8.0;
/// 異形鉄筋 SD295 の長期許容引張応力度 [N/mm²]。
pub const REBAR_FT_LONG_SD295: f64 = 195.0;

/// 小梁略算に使うヤング係数 E [N/mm²] と長期許容曲げ応力度 [N/mm²]。
/// 長期 `ft = F/1.5` を用い、材料・必要実板厚・強度の不備、正の有限値でないEは理由付きエラー。
pub fn beam_steel_e_and_ft(
    sec: &sepika_core::model::Section,
    mat: Option<&sepika_core::model::Material>,
) -> Result<(f64, f64), String> {
    let f = crate::material_strength::section_steel_f(sec, mat)?;
    let m = mat.ok_or("小梁の鋼材が未割当です")?;
    if !m.young.is_finite() || m.young <= 0.0 {
        return Err("ヤング係数Eは正の有限値が必要です".into());
    }
    let e = m.young;
    Ok((e, f / 1.5))
}

/// 鋼小梁の断面、E、長期 ft [N/mm²] を返す。略算対象外は `None`、入力不備は部材ID付きエラー。
pub fn secondary_beam_steel_e_and_ft<'a>(
    model: &'a sepika_core::model::Model,
    member: &sepika_core::model::SecondaryMember,
) -> Result<Option<(&'a sepika_core::model::Section, f64, f64)>, String> {
    use sepika_core::model::SecondaryMemberKind;
    if member.kind != SecondaryMemberKind::Beam {
        return Ok(None);
    }
    model.validate_secondary_primary_overlap(member)?;
    let sec = member
        .section
        .and_then(|id| model.section(id))
        .ok_or_else(|| format!("小梁 {}: 断面が未割当または参照先が不明です", member.id.0))?;
    sec.require_use(member.kind.section_use())
        .map_err(|reason| format!("小梁 {}: {reason}", member.id.0))?;
    if sec.shape.as_ref().is_some_and(|shape| {
        sepika_core::structure_kind::shape_default_kind(shape)
            != sepika_core::structure_kind::StructureKind::S
    }) {
        return Ok(None);
    }
    let mat = model.secondary_material(member);
    if !crate::member_design_check::is_steel_input_target(Some(sec), mat) {
        return Ok(None);
    }
    if mat
        .and_then(|mat| crate::steel::scope::steel_design_scope_issue(sec, mat))
        .is_some()
    {
        return Ok(None);
    }
    let (e, ft) = beam_steel_e_and_ft(sec, mat)
        .map_err(|reason| format!("小梁 {}: {reason}", member.id.0))?;
    Ok(Some((sec, e, ft)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joist_bending_ratio_uses_specified_sections_with_maximum_deflection() {
        use sepika_core::model::MemberLoadKind;

        let ex = sepika_load::floor::simple_beam_extremes(
            &[MemberLoadKind::Point {
                a: 1000.0,
                p: 100_000.0,
            }],
            4000.0,
            205_000.0,
            1.0e8,
        )
        .unwrap();
        let check = check_bending_and_deflection(
            4000.0,
            ex.w_equiv,
            ex.m_max,
            ex.q_max,
            ex.deflection,
            500_000.0,
            120.0,
            joist_deflection_limit_denom(BeamSupport::Pinned),
        )
        .unwrap();
        // 許容曲げ60 kN·mに対し、荷重点は75 kN·m、中央は50 kN·m。
        assert_eq!(check.m_max, 50.0e6);
        assert_eq!(check.q_max, 75_000.0);
        assert!((check.bending_ratio - 5.0 / 6.0).abs() < 1e-12);
        assert!((check.deflection_ratio - 0.340_864_020_960_334).abs() < 1e-12);
        assert!(check.ok);
    }

    #[test]
    fn beam_normal_values_and_signed_forces() {
        let positive =
            check_bending_and_deflection(4000.0, 10.0, 2.0e7, 2.0e4, 8.0, 1.0e6, 160.0, 250.0)
                .unwrap();
        assert_eq!(positive.sigma, 20.0);
        assert_eq!(positive.bending_ratio, 0.125);
        assert_eq!(positive.deflection_span_ratio, 0.002);
        assert_eq!(positive.deflection_denominator(), Some(500.0));
        assert_eq!(positive.deflection_ratio, 0.5);
        assert_eq!(positive.ratio, 0.5);
        assert!(positive.ok);
        assert!(!positive.unchecked);
        let negative =
            check_bending_and_deflection(4000.0, 10.0, -2.0e7, -2.0e4, -8.0, 1.0e6, 160.0, 250.0)
                .unwrap();
        assert_eq!(negative, positive);
    }

    #[test]
    fn web_shear_keeps_known_failure_when_other_inputs_are_missing() {
        let mut beam = beam_unchecked(4000.0);
        assert!(beam.web_shear_check().is_none());
        beam.web_shear = Some(crate::CheckComponent {
            section: None,
            kind: crate::CheckKind::Shear,
            ratio: 1.0,
            detail: String::new(),
        });
        assert_eq!(beam.web_shear_check().unwrap().1, Some(true));
        beam.web_shear_issue = Some("入力不足".into());
        assert_eq!(beam.web_shear_check().unwrap().1, None);
        beam.web_shear.as_mut().unwrap().ratio = 1.01;
        assert_eq!(beam.web_shear_check().unwrap().1, Some(false));
        beam.web_shear.as_mut().unwrap().ratio = f64::NAN;
        assert_eq!(beam.web_shear_check().unwrap().1, None);
    }

    #[test]
    fn beam_limit_is_inclusive_for_each_check() {
        for (moment, deflection, ratio, ok) in [
            (160.0e6, 0.0, 1.0, true),
            (0.0, 16.0, 1.0, true),
            (176.0e6, 0.0, 1.1, false),
            (0.0, 17.6, 1.1, false),
            (0.0, 0.0, 0.0, true),
        ] {
            let r = check_bending_and_deflection(
                4000.0, 0.0, moment, 0.0, deflection, 1.0e6, 160.0, 250.0,
            )
            .unwrap();
            assert!((r.ratio - ratio).abs() < 1e-12);
            assert_eq!(r.ok, ok);
        }
    }

    #[test]
    fn joist_deflection_limits_depend_on_support() {
        for (support, limit_mm) in [(BeamSupport::Pinned, 10.0), (BeamSupport::FixedStart, 12.0)] {
            for (delta_mm, expected_ok) in [
                (limit_mm - 0.001, true),
                (limit_mm, true),
                (limit_mm + 0.001, false),
            ] {
                let check = check_bending_and_deflection(
                    3000.0,
                    0.0,
                    0.0,
                    0.0,
                    delta_mm,
                    1.0e6,
                    160.0,
                    joist_deflection_limit_denom(support),
                )
                .unwrap();
                assert_eq!(check.deflection_ratio, delta_mm / limit_mm);
                assert_eq!(check.ok, expected_ok);
            }
        }
    }

    #[test]
    fn beam_invalid_inputs_return_named_errors() {
        let names = [
            "スパン",
            "代表等分布荷重",
            "検定用曲げモーメント",
            "最大せん断力",
            "たわみ",
            "断面係数",
            "許容曲げ応力度",
            "たわみ限界分母",
        ];
        for (index, name) in names.iter().enumerate() {
            let invalid = if [0, 5, 6, 7].contains(&index) {
                vec![0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY]
            } else {
                vec![f64::NAN, f64::INFINITY, f64::NEG_INFINITY]
            };
            for value in invalid {
                let mut args = [4000.0, 10.0, 2.0e7, 2.0e4, 10.0, 1.0e6, 160.0, 250.0];
                args[index] = value;
                let error = check_bending_and_deflection(
                    args[0], args[1], args[2], args[3], args[4], args[5], args[6], args[7],
                )
                .unwrap_err();
                assert!(error.contains(name), "{error}");
            }
        }
    }

    #[test]
    fn beam_unrepresentable_ratios_return_errors() {
        for (moment, deflection, modulus, stress, span, limit) in [
            (f64::MAX, 0.0, f64::MIN_POSITIVE, 160.0, 4000.0, 250.0),
            (f64::MAX, 0.0, 1.0, f64::MIN_POSITIVE, 4000.0, 250.0),
            (0.0, f64::MAX, 1.0e6, 160.0, f64::MIN_POSITIVE, 250.0),
            (0.0, f64::MAX, 1.0e6, 160.0, 1.0, 250.0),
            (f64::MIN_POSITIVE, 0.0, f64::MAX, 160.0, 4000.0, 250.0),
            (1.0, 0.0, f64::MAX, f64::MAX, 4000.0, 250.0),
            (0.0, f64::MIN_POSITIVE, 1.0e6, 160.0, f64::MAX, 250.0),
            (0.0, 1.0, 1.0e6, 160.0, f64::MAX, f64::MIN_POSITIVE),
        ] {
            assert!(check_bending_and_deflection(
                span, 0.0, moment, 0.0, deflection, modulus, stress, limit
            )
            .is_err());
        }
    }

    #[test]
    fn 床板の曲げは符号を残し検定比を丸める前に判定する() {
        use sepika_core::model::{SlabBarPattern, SlabBars, SlabPitch};
        let bars = SlabBars {
            pattern: SlabBarPattern::D16,
            pitch: SlabPitch::Mm200,
        };
        let limit = SlabBarCheck::check(-20331.675, 120., bars).unwrap();
        assert_eq!(limit.moment_nmm_per_mm, -20331.675);
        assert_eq!(limit.provided_mm2_per_m, 993.);
        assert!((limit.ratio - 1.).abs() < 1e-12);
        assert!(limit.ok);
        assert!(!SlabBarCheck::check(20331.68, 120., bars).unwrap().ok);
        assert!(SlabBarCheck::check(20331.67, 120., bars).unwrap().ok);
        assert!(SlabBarCheck::check(-120., 0., bars).is_none());
    }

    #[test]
    fn 床板の有効せい不足と算定不能な入力を必要量ゼロと区別する() {
        for depth_mm in [0., -1., f64::NAN, f64::INFINITY] {
            assert_eq!(
                required_slab_steel_per_mm(5625., 195., 0.875, depth_mm),
                None
            );
        }
        assert_eq!(required_slab_steel_per_mm(0., 195., 0.875, 120.), Some(0.));
        assert_eq!(
            required_slab_steel_per_mm(20475., 195., 0.875, 120.),
            Some(1.)
        );
    }

    #[test]
    fn test_slab_oneway_moment_and_rebar() {
        // w=0.005 N/mm², L=3000mm, 単純支持(coef=8) → M=wL²/8=5625 N·mm/mm。
        let r = design_slab_oneway(
            3000.0,
            0.005,
            8.0,
            150.0,
            SLAB_DEFAULT_COVER,
            REBAR_FT_LONG_SD295,
            SLAB_J_RATIO,
        );
        assert!((r.moment - 0.005 * 3000.0 * 3000.0 / 8.0).abs() < 1e-6);
        assert!((r.effective_depth - 120.0).abs() < 1e-9);
        let expect_as = r.moment / (REBAR_FT_LONG_SD295 * SLAB_J_RATIO * 120.0);
        assert!((r.as_req_per_mm - expect_as).abs() / expect_as < 1e-9);
        assert!((r.as_req_per_m - expect_as * 1000.0).abs() / (expect_as * 1000.0) < 1e-9);
    }
}
