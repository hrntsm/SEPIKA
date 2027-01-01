use super::*;
use sepika_core::model::Material;
use serde::{Deserialize, Serialize};
use std::fmt::Write;

/// 引張側二段目の左から順に指定する。実長 \[mm\] は検定断面を起点とする。
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum RcSecondLayerBar {
    #[default]
    Unconfirmed,
    Through,
    /// 一般RC大梁の部材設定・標準図で打切り位置を仮定する。
    MemberCutoff,
    Cutoff {
        length_mm: f64,
    },
}

/// 通し筋だけの許容曲げ（絶対値）と同じ符号側の曲げ分布との交点。
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RcBondIntersection {
    /// i端内法面からの位置 \[mm\]。
    pub position_mm: f64,
    /// 通し筋だけの許容曲げの絶対値 [kN·m]。
    pub allowable_kn_m: f64,
    /// 交点の符号付き曲げ [kN·m]。
    pub moment_kn_m: f64,
    pub reference: String,
    /// 同じ検定断面・主筋・降伏条件の資料と確認した場合だけ true。
    pub same_conditions: bool,
}

impl RcBondIntersection {
    pub(crate) fn confirmed_for(&self, span_mm: f64, check_moment_nmm: f64) -> bool {
        self.same_conditions
            && !self.reference.trim().is_empty()
            && (0.0..=span_mm).contains(&self.position_mm)
            && check_moment_nmm.is_finite()
            && self.allowable_kn_m > 0.
            && self.moment_kn_m.abs() == self.allowable_kn_m
            && self.moment_kn_m.is_sign_positive() == check_moment_nmm.is_sign_positive()
            && self.allowable_kn_m * 1e6 <= check_moment_nmm.abs()
    }
}

/// 一段目全数通し、二段目をスパン内で1段階で打ち切る配筋。
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RcSecondLayerCutoff {
    pub bars: Vec<RcSecondLayerBar>,
    pub single_stage_confirmed: bool,
    /// 検定断面からj端側へ測る場合は true、i端側は false。
    pub toward_j: Option<bool>,
    pub common_plane_confirmed: bool,
    /// i・j 側の曲げ分布を照合する根拠。未指定の側は面積比式のみ。
    pub intersections: [Option<RcBondIntersection>; 2],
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
    pub toward_j: bool,
    /// 検定断面から鉄筋端までの距離 \[mm\]。検定断面に未到達なら負。
    pub length_mm: f64,
    pub unnecessary_mm: f64,
    pub required_mm: f64,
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
    pub opposite_distribution_mm: Option<f64>,
    pub adopted_mm: f64,
    pub required_mm: f64,
    pub toward_j: bool,
    pub outer_cutoff: bool,
    pub inner_through: Option<Result<RcUltimateBondStress, &'static str>>,
    pub cutoffs: Vec<RcCutoffBarCheck>,
    member_mm: [Option<f64>; 2],
    both_sides: bool,
    missing_length: bool,
    cutoff_count: usize,
}

pub(super) fn unnecessary_distance_mm(
    span_mm: f64,
    antisymmetric: bool,
    cutoff_count: usize,
    total: f64,
) -> f64 {
    // 矩形RC梁は全段が同一径なので、全引張主筋に対する本数比が面積比となる。
    let factor = if antisymmetric { 0.5 } else { 1. };
    span_mm * factor * cutoff_count as f64 / total
}

impl RcBeamCutoffCheck {
    pub(super) fn prepare(
        input: &RcSecondLayerCutoff,
        section: RcUltimateBeamThroughBond,
        counts: &[u32],
        span: f64,
        depth: f64,
        member_mm: [Option<f64>; 2],
        both_sides: bool,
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
            match *bar {
                RcSecondLayerBar::Cutoff {length_mm} if !(length_mm>0. && length_mm<=reach)=>return Err("各打切り筋の実長は検定断面から指定側の内法面までの正の距離で指定してください"),
                RcSecondLayerBar::MemberCutoff if !both_sides && member_mm[usize::from(toward_j)].is_none()=>return Err("指定した配筋・方向の打切り位置を確認できません。実長を入力してください"),
                RcSecondLayerBar::Through | RcSecondLayerBar::Unconfirmed => continue,
                _=>{}
            }
            count += 1;
            edge |= index == 0 || index + 1 == input.bars.len();
        }
        if count == 0 {
            return Err("二段目の打切り筋を指定してください");
        }
        let outer_cutoff = edge && count < input.bars.len();
        let both_ends = matches!(section.yielding, RcUltimateThroughBarYield::BothEnds);
        let area_ratio_mm = unnecessary_distance_mm(
            span,
            both_ends,
            count,
            f64::from(*outer) + f64::from(*inner),
        );
        let intersection_distance = |to_j: bool| -> Result<Option<f64>, &'static str> {
            let Some(point) = &input.intersections[usize::from(to_j)] else {
                return Ok(None);
            };
            let distance = if to_j {
                point.position_mm - start
            } else {
                start - point.position_mm
            };
            if !point.confirmed_for(span, section.mz_nmm) || distance < 0. {
                return Err("曲げ分布の対象条件・参照先、交点位置と符号付き曲げ、通し筋だけの許容曲げを確認してください");
            }
            Ok(Some(distance))
        };
        let distribution_mm = intersection_distance(toward_j)?;
        let opposite_distribution_mm = if both_sides {
            intersection_distance(!toward_j)?
        } else {
            None
        };
        let adopted_mm = area_ratio_mm.max(distribution_mm.unwrap_or_default());
        Ok(Self {
            counts: [*outer, *inner],
            both_ends,
            area_ratio_mm,
            distribution_mm,
            opposite_distribution_mm,
            adopted_mm,
            required_mm: adopted_mm + depth,
            toward_j,
            outer_cutoff,
            inner_through: None,
            cutoffs: Vec::with_capacity(count),
            member_mm,
            both_sides,
            missing_length: false,
            cutoff_count: count,
        })
    }

    pub(super) fn through_distance_mm(&self) -> f64 {
        self.adopted_mm
            .max(self.opposite_distribution_mm.unwrap_or_default())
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
            if *bar == RcSecondLayerBar::Through {
                continue;
            }
            for toward_j in [self.toward_j, !self.toward_j] {
                if !self.both_sides && toward_j != self.toward_j {
                    continue;
                }
                let length_mm = match *bar {
                    RcSecondLayerBar::Cutoff { length_mm } if toward_j == self.toward_j => {
                        length_mm
                    }
                    _ => match self.member_mm[usize::from(toward_j)] {
                        Some(mm) => mm,
                        None => {
                            self.missing_length = true;
                            continue;
                        }
                    },
                };
                let unnecessary_mm = if toward_j == self.toward_j {
                    self.adopted_mm
                } else {
                    self.area_ratio_mm
                        .max(self.opposite_distribution_mm.unwrap_or_default())
                };
                let result = check(RcUltimateBondBar::Cutoff {
                    clear_span_mm: span,
                    development_length_mm: length_mm.max(0.),
                    unnecessary_distance_mm: unnecessary_mm,
                    stress: RcUltimateCutoffBarStress::FlexuralYield,
                })?;
                self.cutoffs.push(RcCutoffBarCheck {
                    number: i + 1,
                    toward_j,
                    length_mm,
                    unnecessary_mm,
                    required_mm: unnecessary_mm + input.effective_depth_mm,
                    alpha2: super::rc_bond::cutoff_factor(false, length_mm, span),
                    stress: plane.and(result.stress),
                    length_ok: result.development_length_ok == Some(true),
                });
            }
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
        self.stresses().find_map(Result::err).or(self
            .missing_length
            .then_some("中央下端筋の両側の打切り位置を確認できません"))
    }

    /// 全打切り筋が必要延長を満たす場合に true。
    pub fn length_ok(&self) -> bool {
        self.development_length_ok() == Some(true)
    }

    /// 不足を優先し、未確認の側が残る場合は None。
    pub fn development_length_ok(&self) -> Option<bool> {
        if self.cutoffs.iter().any(|bar| !bar.length_ok) {
            Some(false)
        } else if self.missing_length || self.cutoffs.is_empty() {
            None
        } else {
            Some(true)
        }
    }

    /// 距離の根拠、鉄筋ごとの応力度と延長判定、外周側の打切りに対する注意。
    pub fn detail(&self) -> String {
        let mut text = format!(
            "二段目の打切り（{}端側） 一段目{}本・二段目{}本、打切り{}本、{} ℓ′ 面積比式 {} mm",
            if self.both_sides {
                "i・j"
            } else if self.toward_j {
                "j"
            } else {
                "i"
            },
            self.counts[0],
            self.counts[1],
            self.cutoff_count,
            if self.both_ends {
                "両端降伏"
            } else {
                "一端降伏・他端弾性"
            },
            self.area_ratio_mm
        );
        if self.both_sides {
            let _ = write!(text, "。{}端側", if self.toward_j { "j" } else { "i" });
        }
        if let Some(value) = self.distribution_mm {
            let _ = write!(text, "、曲げ分布 {value} mm");
        }
        let _ = write!(
            text,
            "、採用 {} mm、必要延長 {} mm",
            self.adopted_mm, self.required_mm
        );
        if self.both_sides {
            let _ = write!(text, "。{}端側", if self.toward_j { "i" } else { "j" });
            if let Some(value) = self.opposite_distribution_mm {
                let _ = write!(text, "、曲げ分布 {value} mm");
            }
            let adopted = self
                .area_ratio_mm
                .max(self.opposite_distribution_mm.unwrap_or_default());
            let _ = write!(
                text,
                "、採用 {adopted} mm、必要延長 {} mm",
                adopted + (self.required_mm - self.adopted_mm)
            );
        }
        let describe = |result: Result<RcUltimateBondStress, &str>| {
            result.map_or_else(|r| format!("未算定（{r}）"), |s| s.detail())
        };
        if let Some(through) = self.inner_through {
            let _ = write!(text, "。二段目通し筋 {}", describe(through));
        }
        if self.missing_length {
            text.push_str("。中央下端筋の打切り位置に未確認の側あり");
        }
        for bar in &self.cutoffs {
            if self.both_sides {
                text.push_str(if bar.toward_j {
                    "。j端側"
                } else {
                    "。i端側"
                });
            }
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
            text.push_str("。注意　");
            text.push_str(OUTER_CUTOFF_CAUTION);
        }
        text
    }
}

pub(super) const OUTER_CUTOFF_CAUTION: &str =
    "外周側の打切りは中央側より付着が劣るおそれがあります";
