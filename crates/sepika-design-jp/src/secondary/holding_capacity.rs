use sepika_core::ids::{ElemId, StoryId};

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MemberRank {
    FA,
    FB,
    FC,
    FD,
}

pub struct StoryCheck {
    pub story: StoryId,
    pub rs: f64,
    pub re: f64,
    pub ds: f64,
    pub fes: f64,
    pub qu: f64,
    pub qud: f64,
    pub qun: f64,
    pub drift_angle: f64,
    pub ok: bool,
}

pub struct HoldingCapacityResult {
    pub stories: Vec<StoryCheck>,
    pub member_ranks: Vec<(ElemId, MemberRank)>,
}

/// 下層から上層の階高・重心位置の層間変位 `[mm]` から剛性率を返す。
/// 同数の有限な正値が必要。空入力・ゼロ変位・演算不能は Err。
pub fn stiffness_ratios(story_heights: &[f64], story_drifts: &[f64]) -> Result<Vec<f64>, String> {
    if story_heights.is_empty() || story_heights.len() != story_drifts.len() {
        return Err("Rs: 階高と層間変位の層数が不一致又は空です".into());
    }
    let ks = story_heights
        .iter()
        .zip(story_drifts)
        .enumerate()
        .map(|(i, (&h, &d))| {
            if !h.is_finite() || h <= 0.0 {
                return Err(format!(
                    "Rs: 下から{}層の階高が正の有限値ではありません",
                    i + 1
                ));
            }
            if !d.is_finite() || d <= 0.0 {
                return Err(format!(
                    "Rs: 下から{}層の層間変位が正の有限値ではありません",
                    i + 1
                ));
            }
            let k = h / d;
            if !k.is_finite() || k <= 0.0 {
                return Err(format!("Rs: 下から{}層の相対剛性を算定できません", i + 1));
            }
            Ok(k)
        })
        .collect::<Result<Vec<_>, String>>()?;
    let mean = ks.iter().sum::<f64>() / ks.len() as f64;
    if !mean.is_finite() || mean <= 0.0 {
        return Err("Rs: 全層の相対剛性の平均を算定できません".into());
    }
    ks.into_iter()
        .enumerate()
        .map(|(i, k)| {
            let rs = k / mean;
            if !rs.is_finite() || rs <= 0.0 {
                Err(format!("Rs: 下から{}層の剛性率を算定できません", i + 1))
            } else {
                Ok(rs)
            }
        })
        .collect()
}

/// 偏心距離 e `[mm]` と正の弾力半径 r `[mm]` から偏心率を返す。
/// 非有限値・非正の半径・演算不能は Err。距離の符号は絶対値として扱う。
pub fn eccentricity_ratio(e: f64, r: f64) -> Result<f64, String> {
    if !e.is_finite() || !r.is_finite() || r <= 0.0 {
        return Err("Re: 偏心距離が非有限又は弾力半径が正の有限値ではありません".into());
    }
    let re = (e / r).abs();
    if !re.is_finite() {
        return Err("Re: 偏心距離と弾力半径から偏心率を算定できません".into());
    }
    Ok(re)
}

/// 有限な非負の剛性率 Rs から Fs を返す。不正値は Err。
pub fn fs(rs: f64) -> Result<f64, String> {
    if !rs.is_finite() || rs < 0.0 {
        return Err("Fs: 剛性率が非負の有限値ではありません".into());
    }
    Ok(if rs >= 0.6 { 1.0 } else { 2.0 - rs / 0.6 })
}

/// 有限な非負の偏心率 Re から Fe を返す。不正値は Err。
pub fn fe(re: f64) -> Result<f64, String> {
    if !re.is_finite() || re < 0.0 {
        return Err("Fe: 偏心率が非負の有限値ではありません".into());
    }
    Ok(if re <= 0.15 {
        1.0
    } else if re >= 0.30 {
        1.5
    } else {
        1.0 + (re - 0.15) / 0.30
    })
}

/// 有限な非負の Rs・Re から形状係数 Fes を返す。不正値は Err。
pub fn fes(rs: f64, re: f64) -> Result<f64, String> {
    Ok(fs(rs)? * fe(re)?)
}

/// 架構種別。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FrameType {
    RcFrame,
    RcWall,
    SteelFrame,
    SteelBrace,
}

/// 同じ層・方向の剛性率、偏心率とそれらから求めた形状係数。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StoryShape {
    rs: f64,
    re: f64,
    fes: f64,
}

impl StoryShape {
    /// Rs・Re が非有限または負なら Err。
    pub fn new(rs: f64, re: f64) -> Result<Self, String> {
        Ok(Self {
            rs,
            re,
            fes: fes(rs, re)?,
        })
    }

    pub fn fes(self) -> f64 {
        self.fes
    }
}

use sepika_solver::nonlinear::pushover::PushoverResult;

/// 二次設計（保有水平耐力）の層チェックを統合する。
/// 判定は `ok = (Qu ≥ Qun)`、`Qun = Ds·Fes·Qud`。
pub fn check_holding_capacity(
    pushover: &PushoverResult,
    qud_by_story: &[f64],
    ds_by_story: &[f64],
    shapes: &[StoryShape],
    story_heights: &[f64],
    member_ranks: Vec<(ElemId, MemberRank)>,
) -> Result<HoldingCapacityResult, String> {
    if let Some(reason) = &pushover.steel_design_issue {
        return Err(reason.clone());
    }
    let last_point = pushover
        .capacity_curve
        .last()
        .ok_or("保有耐力: 性能曲線がありません")?;
    let usable = pushover
        .capacity_curve
        .iter()
        .filter(|point| pushover.member_design_unavailable_at(point.step).is_none());
    let n = qud_by_story.len();
    let mut qu = vec![0.0_f64; n];
    let mut last_usable = None;
    for point in usable {
        if point.story_shear.len() != n || point.story_shear.iter().any(|q| !q.is_finite()) {
            return Err("保有耐力: 性能曲線の層せん断力が欠損又は不正です".into());
        }
        for (peak, &q) in qu.iter_mut().zip(&point.story_shear) {
            *peak = peak.max(q);
        }
        last_usable = Some(point);
    }
    let last_usable = last_usable.ok_or_else(|| {
        pushover
            .member_design_unavailable_at(last_point.step)
            .unwrap_or_else(|| "保有耐力: 採用可能な性能曲線がありません".into())
    })?;
    check_holding_capacity_at_state(
        &qu,
        &last_usable.story_drift,
        qud_by_story,
        ds_by_story,
        shapes,
        story_heights,
        member_ranks,
    )
}

/// 層の必要保有水平耐力 [N]。Ds・Fes・Qud [N] と積は有限、Fesは1以上が必要。
pub fn required_capacity_n(ds: f64, fes: f64, qud_n: f64) -> Result<f64, String> {
    let qun_n = ds * fes * qud_n;
    if fes < 1.0 {
        return Err("Fesが1未満です".into());
    }
    if !qun_n.is_finite() {
        return Err("必要保有水平耐力を算定できません".into());
    }
    Ok(qun_n)
}

/// 明示採用した同一状態の層力 `[N]`・層間変位 `[mm]` で判定する。
/// 全層の入力長・有限性・正の階高が必要。欠損や不正値は Err。
pub fn check_holding_capacity_at_state(
    qu_n: &[f64],
    story_drifts_mm: &[f64],
    qud_n: &[f64],
    ds: &[f64],
    shapes: &[StoryShape],
    heights_mm: &[f64],
    member_ranks: Vec<(ElemId, MemberRank)>,
) -> Result<HoldingCapacityResult, String> {
    let n = qud_n.len();
    if n == 0
        || shapes.len() != n
        || [qu_n, story_drifts_mm, ds, heights_mm]
            .iter()
            .any(|v| v.len() != n || v.iter().any(|x| !x.is_finite()))
        || qud_n.iter().any(|x| !x.is_finite())
        || heights_mm.iter().any(|h| *h <= 0.0)
    {
        return Err("選定状態の層力・変形・階高・設計入力が欠損又は不正です".into());
    }
    let layers = (0..n)
        .map(|i| {
            LayerCapacity::compare(qu_n[i], qud_n[i], ds[i], shapes[i])
                .map_err(|reason| format!("下から{}層: {reason}", i + 1))
        })
        .collect::<Result<Vec<_>, _>>()?;
    finish_capacity(layers, story_drifts_mm, heights_mm, member_ranks)
}

/// 採用保留の有無とは独立した一層の比較。耐力は [N]。
pub(super) struct LayerCapacity {
    shape: StoryShape,
    ds: f64,
    qu_n: f64,
    qud_n: f64,
    qun_n: f64,
    ok: bool,
}

impl LayerCapacity {
    pub fn compare(qu_n: f64, qud_n: f64, ds: f64, shape: StoryShape) -> Result<Self, String> {
        let qun_n = required_capacity_n(ds, shape.fes(), qud_n)?;
        if !qu_n.is_finite() {
            return Err("選定状態の層力・変形・階高・設計入力が欠損又は不正です".into());
        }
        let qu_n = qu_n.abs();
        Ok(Self {
            shape,
            ds,
            qu_n,
            qud_n,
            qun_n,
            ok: qu_n >= qun_n,
        })
    }

    pub fn shortfall(
        &self,
        layer: usize,
        step: u32,
        direction: &str,
        target_reached: bool,
    ) -> Option<sepika_core::diagnostic::Diagnostic> {
        if self.ok {
            return None;
        }
        let label = if target_reached {
            "許容変形量で耐力不足"
        } else {
            "評価点で耐力不足"
        };
        let mut d=sepika_core::diagnostic::Diagnostic::warning("D07042", format!(
            "{direction} 層{} {label}（Qu評価step {step}、Qu={:.3} kN、Qun={:.3} kN、不足量={:.3} kN、Ds候補による比較）",
            layer + 1, self.qu_n / 1000., self.qun_n / 1000., (self.qun_n-self.qu_n) / 1000.
        )).at(format!("第{}層",layer+1));
        d.step = Some(step);
        Some(d)
    }
}

/// 下階から順に層別比較と同一状態の変位・階高 [mm] を対応付ける。
pub(super) fn finish_capacity(
    layers: Vec<LayerCapacity>,
    story_drifts_mm: &[f64],
    heights_mm: &[f64],
    member_ranks: Vec<(ElemId, MemberRank)>,
) -> Result<HoldingCapacityResult, String> {
    let n = layers.len();
    if n == 0
        || [story_drifts_mm, heights_mm]
            .iter()
            .any(|v| v.len() != n || v.iter().any(|x| !x.is_finite()))
        || heights_mm.iter().any(|h| *h <= 0.)
    {
        return Err("選定状態の層力・変形・階高・設計入力が欠損又は不正です".into());
    }
    let mut stories = Vec::with_capacity(n);
    for (i, layer) in layers.into_iter().enumerate() {
        let StoryShape { rs, re, fes } = layer.shape;
        let drift_angle = story_drifts_mm[i] / heights_mm[i];
        if !drift_angle.is_finite() {
            return Err(format!(
                "下から{}層: 必要耐力又は層間変形角を算定できません",
                i + 1
            ));
        }
        stories.push(StoryCheck {
            story: StoryId(i as u32),
            rs,
            re,
            ds: layer.ds,
            fes,
            qu: layer.qu_n,
            qud: layer.qud_n,
            qun: layer.qun_n,
            drift_angle,
            ok: layer.ok,
        });
    }
    Ok(HoldingCapacityResult {
        stories,
        member_ranks,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 耐力の一致と不足を区別して負方向でも不足層と評価点を記録する() {
        let shape = StoryShape::new(1., 0.).unwrap();
        let compare = |qu_n| {
            LayerCapacity::compare(qu_n, 100_000., 0.3, shape)
                .unwrap()
                .shortfall(1, 7, "X負", true)
        };
        assert!(compare(-30_000.).is_none());
        let d = compare(-29_000.).unwrap();
        assert_eq!(d.code, "D07042");
        assert_eq!(d.position.as_deref(), Some("第2層"));
        assert_eq!(d.step, Some(7));
        assert!(d.message.contains("不足量=1.000 kN"));
    }

    #[test]
    fn 設計用dsとfesからquを仮定せず必要耐力を求める() {
        assert_eq!(required_capacity_n(0.30, 1.25, 100_000.0), Ok(37_500.0));
        assert!(required_capacity_n(0.30, 0.99, 100_000.0).is_err());
        assert!(required_capacity_n(0.30, 1.25, f64::NAN).is_err());
    }

    #[test]
    fn 明示状態のqu120と変位30を直接判定し欠損非有限を拒否する() {
        let run = |drift: &[f64], heights: &[f64]| {
            check_holding_capacity_at_state(
                &[120_000.0],
                drift,
                &[200_000.0],
                &[0.3],
                &[StoryShape::new(1.0, 0.0).unwrap()],
                heights,
                vec![],
            )
        };
        let r = run(&[30.0], &[3000.0]).unwrap();
        assert_eq!(r.stories[0].qu, 120_000.0);
        assert_eq!(r.stories[0].qun, 60_000.0);
        assert_eq!(r.stories[0].drift_angle, 0.01);
        assert!(r.stories[0].ok);
        for drift in [vec![], vec![f64::NAN], vec![f64::INFINITY]] {
            assert!(run(&drift, &[3000.0]).is_err());
        }
        assert!(run(&[30.0], &[0.0]).is_err());
    }

    #[test]
    fn test_stiffness_ratios_example() {
        let heights = vec![1.0, 1.0, 1.0];
        let drifts = vec![1.0 / 200.0, 1.0 / 150.0, 1.0 / 250.0];
        let rs = stiffness_ratios(&heights, &drifts).unwrap();
        assert_eq!(rs.len(), 3);
        for (r, expected) in rs.iter().zip([1.0, 0.75, 1.25].iter()) {
            assert!((r - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn stiffness_ratios_reject_missing_nonfinite_nonpositive_and_undefined_inputs() {
        for (heights, drifts) in [
            (vec![], vec![]),
            (vec![3.0], vec![]),
            (vec![3.0], vec![0.0]),
            (vec![3.0, 3.0], vec![0.01, 0.0]),
            (vec![0.0], vec![1.0]),
            (vec![-3.0], vec![1.0]),
            (vec![3.0], vec![-1.0]),
            (vec![f64::NAN], vec![1.0]),
            (vec![3.0], vec![f64::INFINITY]),
            (vec![f64::MAX], vec![f64::MIN_POSITIVE]),
            (vec![f64::MAX; 2], vec![1.0; 2]),
        ] {
            assert!(
                stiffness_ratios(&heights, &drifts).is_err(),
                "{heights:?} {drifts:?}"
            );
        }
        assert_eq!(
            stiffness_ratios(&[3.0, 3.0], &[0.01, 0.01]).unwrap(),
            vec![1.0, 1.0]
        );
    }

    #[test]
    fn test_eccentricity_ratio_basic() {
        assert!((eccentricity_ratio(1.5, 3.0).unwrap() - 0.5).abs() < 1e-9);
        assert!(eccentricity_ratio(1.5, 0.0).is_err());
        assert_eq!(eccentricity_ratio(0.0, 3.0).unwrap(), 0.0);
    }

    #[test]
    fn test_fs_branch_and_cap() {
        assert!((fs(1.0).unwrap() - 1.0).abs() < 1e-9);
        assert!((fs(0.0).unwrap() - 2.0).abs() < 1e-9);
    }

    #[test]
    fn test_fe_branch_and_cap() {
        assert!((fe(0.0).unwrap() - 1.0).abs() < 1e-9);
        assert!((fe(0.45).unwrap() - 1.5).abs() < 1e-9);
    }

    #[test]
    fn test_fes_product_and_cap() {
        assert!((fes(0.8, 0.1).unwrap() - 1.0).abs() < 1e-9);
        assert!((fes(0.3, 0.30).unwrap() - 2.25).abs() < 1e-9);
    }

    #[test]
    fn fes718_normal_values_and_invalid_inputs() {
        for (re, expected) in [(0.15, 1.0), (0.225, 1.25), (0.30, 1.5)] {
            assert!((fe(re).unwrap() - expected).abs() < 1e-12);
        }
        for (rs, expected) in [(0.60, 1.0), (0.30, 1.5), (0.15, 1.75)] {
            assert!((fs(rs).unwrap() - expected).abs() < 1e-12);
        }
        assert!((fes(0.15, 0.225).unwrap() - 2.1875).abs() < 1e-12);
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0] {
            assert!(fe(invalid).is_err());
            assert!(fs(invalid).is_err());
            assert!(fes(invalid, 0.0).is_err());
            assert!(fes(1.0, invalid).is_err());
            assert!(eccentricity_ratio(0.0, invalid).is_err());
        }
        assert!(eccentricity_ratio(f64::NAN, 1.0).is_err());
        assert!(eccentricity_ratio(f64::INFINITY, 1.0).is_err());
        assert!(eccentricity_ratio(f64::MAX, f64::MIN_POSITIVE).is_err());
    }

    #[test]
    fn holding_capacity_uses_the_selected_story_shape_and_rejects_missing_or_invalid_inputs() {
        let run = |shape: &[StoryShape], qud| {
            check_holding_capacity_at_state(
                &[100.0],
                &[1.0],
                &[qud],
                &[0.5],
                shape,
                &[3000.0],
                vec![],
            )
        };
        let shape = StoryShape::new(0.30, 0.30).unwrap();
        let result = run(&[shape], 100.0).unwrap();
        let row = &result.stories[0];
        assert_eq!(
            (row.rs, row.re, row.fes, row.qun),
            (0.30, 0.30, 2.25, 112.5)
        );
        assert!(!row.ok);
        assert!(run(&[], 100.0).is_err());
        assert!(run(&[shape], f64::MAX).is_err());
        assert!(StoryShape::new(f64::NAN, 0.0).is_err());
        assert!(StoryShape::new(1.0, f64::NAN).is_err());
    }

    /// Qu を持つ capacity_curve 1点だけの PushoverResult を作る。
    fn pushover_with_qu(story_shear: Vec<f64>, story_drift: Vec<f64>) -> PushoverResult {
        use sepika_solver::nonlinear::pushover::{CapacityPoint, MechanismType};
        PushoverResult {
            target: None,
            wall_capacities: Vec::new(),
            rc_wall_shear_method: sepika_core::model::RcWallShearMethod::default(),
            steps: vec![],
            wall_history: None,
            wall_run: None,
            confirmed_history: None,
            ds_evaluation: None,
            capacity_evaluation: None,
            capacity_curve: vec![CapacityPoint {
                step: 0,
                roof_disp: 0.0,
                base_shear: story_shear.first().copied().unwrap_or(0.0),
                story_shear,
                story_drift,
            }],
            hinges: vec![],
            shear_yields: vec![],
            shear_diagnostics: vec![],
            steel_design_issue: None,
            steel_limit_checks: vec![],
            mechanism: MechanismType::Overall,
            qu: 0.0,
            member_response: vec![],
            member_history: vec![],
            fiber_states: vec![],
            termination: Default::default(),
            rc_wall_shear: None,
        }
    }

    #[test]
    fn test_check_holding_capacity_uses_peak_not_last_point() {
        use sepika_solver::nonlinear::pushover::{CapacityPoint, MechanismType};
        let pushover = PushoverResult {
            target: None,
            wall_capacities: Vec::new(),
            rc_wall_shear_method: sepika_core::model::RcWallShearMethod::default(),
            steps: vec![],
            wall_history: None,
            wall_run: None,
            confirmed_history: None,
            ds_evaluation: None,
            capacity_evaluation: None,
            capacity_curve: vec![
                CapacityPoint {
                    step: 0,
                    roof_disp: 10.0,
                    base_shear: 100.0,
                    story_shear: vec![100.0],
                    story_drift: vec![5.0],
                },
                CapacityPoint {
                    step: 1,
                    roof_disp: 20.0,
                    base_shear: 150.0,
                    story_shear: vec![150.0],
                    story_drift: vec![8.0],
                },
                CapacityPoint {
                    step: 2,
                    roof_disp: 30.0,
                    base_shear: 120.0,
                    story_shear: vec![120.0],
                    story_drift: vec![12.0],
                },
            ],
            hinges: vec![],
            shear_yields: vec![],
            shear_diagnostics: vec![],
            steel_design_issue: None,
            steel_limit_checks: vec![],
            mechanism: MechanismType::Overall,
            qu: 150.0,
            member_response: vec![],
            member_history: vec![],
            fiber_states: vec![],
            termination: Default::default(),
            rc_wall_shear: None,
        };
        let result = check_holding_capacity(
            &pushover,
            &[100.0],
            &[0.3],
            &[StoryShape::new(1.0, 0.0).unwrap()],
            &[3000.0],
            vec![],
        )
        .unwrap();
        assert!(
            (result.stories[0].qu - 150.0).abs() < 1e-9,
            "Qu should be peak 150, got {}",
            result.stories[0].qu
        );
        assert!((result.stories[0].drift_angle - 12.0 / 3000.0).abs() < 1e-9);
    }

    #[test]
    fn rc_shear_limit_excludes_reference_steps_from_holding_capacity_peak() {
        use sepika_solver::nonlinear::pushover::{
            CapacityPoint, MemberShearYield, ShearYieldEvent,
        };

        let mut pushover = pushover_with_qu(vec![90.0], vec![5.0]);
        pushover.capacity_curve.push(CapacityPoint {
            step: 1,
            roof_disp: 10.0,
            base_shear: 150.0,
            story_shear: vec![150.0],
            story_drift: vec![10.0],
        });
        pushover.shear_yields.push(ShearYieldEvent {
            step: 1,
            elem: ElemId(0),
            detail: Some(MemberShearYield {
                at_i: true,
                is_rc: true,
                shear_n: [140.0, 0.0],
                limit_n: 100.0,
                governing_axis: Some(0),
                exactly_at_limit: false,
            }),
        });
        let result = check_holding_capacity(
            &pushover,
            &[400.0],
            &[0.3],
            &[StoryShape::new(1.0, 0.0).unwrap()],
            &[3000.0],
            vec![],
        )
        .unwrap();
        assert_eq!(result.stories[0].qu, 90.0);
        assert_eq!(result.stories[0].drift_angle, 5.0 / 3000.0);
        assert!(!result.stories[0].ok);
    }

    #[test]
    fn test_check_holding_capacity_basic() {
        let pushover = pushover_with_qu(vec![100.0, 200.0], vec![15.0, 12.0]);
        let qud = vec![80.0, 180.0];
        let ds = vec![0.30, 0.35];
        let shapes = [
            StoryShape::new(1.0, 0.05).unwrap(),
            StoryShape::new(0.75, 0.10).unwrap(),
        ];
        let heights = vec![3000.0, 3000.0];
        let result =
            check_holding_capacity(&pushover, &qud, &ds, &shapes, &heights, vec![]).unwrap();
        assert_eq!(result.stories.len(), 2);
        assert!(result.stories[0].ok);
        assert!(result.stories[1].ok);
        assert!((result.stories[0].qu - 100.0).abs() < 1e-9);
        assert!((result.stories[0].qun - 24.0).abs() < 1e-9);
        assert!((result.stories[1].qun - 63.0).abs() < 1e-9);
        assert!((result.stories[1].rs - 0.75).abs() < 1e-9);
        assert!((result.stories[0].re - 0.05).abs() < 1e-9);
        // 層間変形角 = drift/height = 15/3000 = 1/200。
        assert!((result.stories[0].drift_angle - 15.0 / 3000.0).abs() < 1e-9);
    }

    #[test]
    fn test_check_holding_capacity_ng() {
        let pushover = pushover_with_qu(vec![20.0, 50.0], vec![10.0, 10.0]);
        let qud = vec![80.0, 180.0];
        let ds = vec![0.30, 0.35];
        let shapes = [StoryShape::new(1.0, 0.0).unwrap(); 2];
        let heights = vec![3000.0, 3000.0];
        let result =
            check_holding_capacity(&pushover, &qud, &ds, &shapes, &heights, vec![]).unwrap();
        assert!(!result.stories[0].ok);
        assert!(!result.stories[1].ok);
    }

    #[test]
    fn test_check_holding_capacity_boundary() {
        // Qun = Ds·Fes·Qud = 0.5·1.0·100 = 50。Qu = 50 ちょうど。
        let pushover = pushover_with_qu(vec![50.0], vec![5.0]);
        let qud = vec![100.0];
        let ds = vec![0.5];
        let shapes = [StoryShape::new(1.0, 0.0).unwrap()];
        let heights = vec![3000.0];
        let result =
            check_holding_capacity(&pushover, &qud, &ds, &shapes, &heights, vec![]).unwrap();
        assert!((result.stories[0].qun - 50.0).abs() < 1e-9);
        assert!(result.stories[0].ok, "Qu=Qun は ok（≥）であるべき");
    }

    #[test]
    fn test_check_holding_capacity_member_ranks() {
        let pushover = pushover_with_qu(vec![100.0], vec![5.0]);
        let ranks = vec![(ElemId(0), MemberRank::FA), (ElemId(1), MemberRank::FC)];
        let result = check_holding_capacity(
            &pushover,
            &[80.0],
            &[0.3],
            &[StoryShape::new(1.0, 0.0).unwrap()],
            &[3000.0],
            ranks,
        )
        .unwrap();
        assert_eq!(result.member_ranks.len(), 2);
        assert_eq!(result.member_ranks[1].1, MemberRank::FC);
    }
}
