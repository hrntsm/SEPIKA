use super::*;
use sepika_core::model::Material;
use serde::{Deserialize, Serialize};
use std::fmt::Write;

/// 引張側二段目の左から順に指定する。実長 [mm] は検定断面を起点とする。
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum RcSecondLayerBar {
    #[default]
    Unconfirmed,
    Through,
    Cutoff {
        length_mm: f64,
    },
}

/// 通し筋だけの許容曲げ（絶対値）と同じ符号側の曲げ分布との交点。
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RcBondIntersection {
    /// i端内法面からの位置 [mm]。
    pub position_mm: f64,
    /// 通し筋だけの許容曲げの絶対値 [kN·m]。
    pub allowable_kn_m: f64,
    /// 交点の符号付き曲げ [kN·m]。
    pub moment_kn_m: f64,
    pub reference: String,
    /// 同じ検定断面・主筋・降伏条件の資料と確認した場合だけ true。
    pub same_conditions: bool,
}

/// 一段目全数通し、二段目をスパン内で1段階で打ち切る配筋。
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RcSecondLayerCutoff {
    pub bars: Vec<RcSecondLayerBar>,
    pub single_stage_confirmed: bool,
    /// 検定断面からj端側へ測る場合は true、i端側は false。
    pub toward_j: Option<bool>,
    pub common_plane_confirmed: bool,
    /// 曲げ分布も照合する場合の根拠。未指定なら面積比式のみ。
    pub intersection: Option<RcBondIntersection>,
}

/// 曲げ降伏する矩形梁の検定断面・各段の最不利面と二段目の配筋詳細。スラブの効果は含めない。
#[derive(Clone, Debug)]
pub struct RcBeamCutoffBond {
    pub section: RcUltimateBeamThroughBond,
    pub second_layer: RcSecondLayerCutoff,
}

/// 二段目の打切り筋1本の結果。番号は左から1始まり。
#[derive(Clone, Debug)]
pub struct RcCutoffBarCheck {
    pub number: usize,
    pub length_mm: f64,
    pub alpha2: f64,
    pub stress: Result<RcUltimateBondStress, &'static str>,
    pub length_ok: bool,
}

/// 位置と長さは mm。二段目の通し筋がない場合、inner_through は None。
#[derive(Clone, Debug)]
pub struct RcBeamCutoffCheck {
    /// 引張側の本数（一段目、二段目）。
    pub counts: [u32; 2],
    pub both_ends: bool,
    pub area_ratio_mm: f64,
    pub distribution_mm: Option<f64>,
    pub adopted_mm: f64,
    pub required_mm: f64,
    pub toward_j: bool,
    pub outer_cutoff: bool,
    pub inner_through: Option<Result<RcUltimateBondStress, &'static str>>,
    pub cutoffs: Vec<RcCutoffBarCheck>,
}

impl RcBeamCutoffCheck {
    pub(super) fn prepare(
        input: &RcSecondLayerCutoff,
        section: RcUltimateBeamThroughBond,
        counts: &[u32],
        span: f64,
        depth: f64,
    ) -> Result<Self, &'static str> {
        let [outer, inner] = counts else {
            return Err("打切りを含む段別照査には引張側の二段配筋が必要です");
        };
        if !input.single_stage_confirmed {
            return Err("一段目全数通し・二段目の1段階の打切りを確認してください");
        }
        if input.bars.len() != *inner as usize
            || input.bars.contains(&RcSecondLayerBar::Unconfirmed)
        {
            return Err("二段目の全主筋を左から順に通し筋・打切り筋に区分してください");
        }
        let toward_j = input.toward_j.ok_or("打切り方向を指定してください")?;
        let start = section.distance_from_i_face_mm;
        let reach = if toward_j { span - start } else { start };
        let mut count = 0;
        let mut edge = false;
        for (index, bar) in input.bars.iter().enumerate() {
            if let RcSecondLayerBar::Cutoff { length_mm } = *bar {
                if !(length_mm > 0. && length_mm <= reach) {
                    return Err("各打切り筋の実長は検定断面から指定側の内法面までの正の距離で指定してください");
                }
                count += 1;
                edge |= index == 0 || index + 1 == input.bars.len();
            }
        }
        if count == 0 {
            return Err("二段目の打切り筋を指定してください");
        }
        let outer_cutoff = edge && count < input.bars.len();
        let both_ends = matches!(section.yielding, RcUltimateThroughBarYield::BothEnds);
        let factor = if both_ends { 0.5 } else { 1. };
        // 矩形RC梁は全段が同一径なので、全引張主筋に対する本数比が面積比となる。
        let area_ratio_mm = span * factor * count as f64 / (f64::from(*outer) + f64::from(*inner));
        let distribution_mm = if let Some(point) = &input.intersection {
            let distance = if toward_j {
                point.position_mm - start
            } else {
                start - point.position_mm
            };
            if !point.same_conditions
                || point.reference.trim().is_empty()
                || !(0.0..=span).contains(&point.position_mm)
                || distance < 0.
                || !point.moment_kn_m.is_finite()
                || point.allowable_kn_m <= 0.
                || point.moment_kn_m.abs() != point.allowable_kn_m
                || point.moment_kn_m.is_sign_positive() != section.mz_nmm.is_sign_positive()
                || point.allowable_kn_m * 1e6 > section.mz_nmm.abs()
            {
                return Err("曲げ分布の対象条件・参照先、交点位置と符号付き曲げ、通し筋だけの許容曲げを確認してください");
            }
            Some(distance)
        } else {
            None
        };
        let adopted_mm = area_ratio_mm.max(distribution_mm.unwrap_or_default());
        Ok(Self {
            counts: [*outer, *inner],
            both_ends,
            area_ratio_mm,
            distribution_mm,
            adopted_mm,
            required_mm: adopted_mm + depth,
            toward_j,
            outer_cutoff,
            inner_through: None,
            cutoffs: Vec::with_capacity(count),
        })
    }

    pub(super) fn check_inner(
        &mut self,
        layout: &RcSecondLayerCutoff,
        mut input: RcUltimateBondInput,
        mat: &Material,
        span: f64,
        plane: Result<RcUltimateBondConfinement, &'static str>,
    ) -> Result<RcUltimateBondStress, &'static str> {
        let mixed = layout.bars.contains(&RcSecondLayerBar::Through);
        let plane = if mixed
            && (!layout.common_plane_confirmed
                || plane.is_ok_and(|p| p.splitting_plane_bar_count < 2))
        {
            Err("二段目の両組に共通の最不利な割裂面を確認できません")
        } else {
            plane
        };
        input.confinement = plane.ok();
        let check = |bar| {
            RcUltimateBondInput { bar, ..input }.check_for_layer(
                mat.fc.unwrap_or(f64::NAN),
                mat.concrete_class,
                input.effective_depth_mm,
                false,
            )
        };
        if mixed {
            self.inner_through = Some(plane.and_then(|_| check(input.bar)?.stress));
        }
        for (i, bar) in layout.bars.iter().enumerate() {
            let RcSecondLayerBar::Cutoff { length_mm } = *bar else {
                continue;
            };
            let result = check(RcUltimateBondBar::Cutoff {
                clear_span_mm: span,
                development_length_mm: length_mm,
                unnecessary_distance_mm: self.adopted_mm,
                stress: RcUltimateCutoffBarStress::FlexuralYield,
            })?;
            self.cutoffs.push(RcCutoffBarCheck {
                number: i + 1,
                length_mm,
                alpha2: super::rc_bond::cutoff_factor(false, length_mm, span),
                stress: plane.and(result.stress),
                length_ok: result.development_length_ok == Some(true),
            });
        }
        self.stresses()
            .filter_map(Result::ok)
            .min_by(|a, b| a.margin().total_cmp(&b.margin()))
            .ok_or_else(|| self.issue().unwrap_or("二段目の付着応力度を確認できません"))
    }

    fn stresses(&self) -> impl Iterator<Item = Result<RcUltimateBondStress, &'static str>> + '_ {
        self.inner_through
            .into_iter()
            .chain(self.cutoffs.iter().map(|bar| bar.stress))
    }

    pub(super) fn issue(&self) -> Option<&'static str> {
        self.stresses().find_map(Result::err)
    }

    /// 全打切り筋が必要延長を満たす場合に true。
    pub fn length_ok(&self) -> bool {
        !self.cutoffs.is_empty() && self.cutoffs.iter().all(|bar| bar.length_ok)
    }

    /// 距離の根拠、鉄筋ごとの応力度と延長判定、外周側の打切りに対する注意。
    pub fn detail(&self) -> String {
        let mut text = format!(
            "二段目の打切り（{}端側） 一段目{}本・二段目{}本、打切り{}本、{} ℓ′ 面積比式 {} mm",
            if self.toward_j { "j" } else { "i" },
            self.counts[0],
            self.counts[1],
            self.cutoffs.len(),
            if self.both_ends {
                "両端降伏"
            } else {
                "一端降伏・他端弾性"
            },
            self.area_ratio_mm
        );
        if let Some(value) = self.distribution_mm {
            let _ = write!(text, "、曲げ分布 {value} mm");
        }
        let _ = write!(
            text,
            "、採用 {} mm、必要延長 {} mm",
            self.adopted_mm, self.required_mm
        );
        let describe = |result: Result<RcUltimateBondStress, &str>| {
            result.map_or_else(|r| format!("未算定（{r}）"), |s| s.detail())
        };
        if let Some(through) = self.inner_through {
            let _ = write!(text, "。二段目通し筋 {}", describe(through));
        }
        for bar in &self.cutoffs {
            let _ = write!(
                text,
                "。打切り筋{}番 実長 {} mm、α₂={}、{}、{}",
                bar.number,
                bar.length_mm,
                bar.alpha2,
                if bar.length_ok {
                    "延長OK"
                } else {
                    "延長不足"
                },
                describe(bar.stress)
            );
        }
        if self.outer_cutoff {
            text.push_str("。注意　外周側の打切りは中央側より付着が劣るおそれがあります");
        }
        text
    }
}
