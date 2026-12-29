//! 非崩壊S造階の告示表の適用範囲。初回崩壊時の負担率は将来の上下限に使わない。
use super::ds_group::{ds_steel, rank_index_for_group, steel_rows, GroupType};
use super::steel_ds::{SteelGroup, SteelStoryCheck};
use sepika_solver::nonlinear::pushover::story_response::BraceBounds;
use serde::{Deserialize, Serialize};

/// 対象階・方向・符号について設計者が別途確認した条件。力は N、0 は指定なし。
#[derive(Default, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct SteelReview {
    pub base: bool,
    pub transfer: bool,
    pub cold_formed: bool,
    pub resistance: bool,
    pub no_reversal: bool,
    pub story_min_n: u64,
    pub story_max_n: u64,
    pub brace_min_n: u64,
    pub basis: String,
}

/// 仮定と未確認事項を残したまま、成立範囲に対する表値と選定値を区別する。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SteelRange {
    pub frames: Vec<GroupType>,
    pub braces: Vec<GroupType>,
    pub limits: Option<BraceBounds>,
    pub beta_min: f64,
    pub beta_max: f64,
    pub table_ds: Vec<f64>,
    pub observed_ds: f64,
    pub review: SteelReview,
    #[serde(default)]
    pub assumptions: Vec<String>,
    pub holds: Vec<String>,
}

fn possible_groups(ranks: impl Iterator<Item = u8>) -> Vec<GroupType> {
    use GroupType::*;
    let mut present = [false; 3];
    for r in ranks.filter(|&r| r < 3) {
        present[r as usize] = true;
    }
    let [a, b, c] = present;
    [(A, a), (B, b || a && c), (C, c)]
        .into_iter()
        .filter_map(|(g, possible)| possible.then_some(g))
        .collect()
}

fn table(frames: &[GroupType], braces: &[GroupType], min: f64, max: f64) -> Vec<f64> {
    let mut values = Vec::new();
    for &frame in frames {
        for &brace in braces {
            for beta in steel_rows(min, max) {
                values.push(ds_steel(brace, beta, frame));
            }
        }
    }
    values.sort_by(f64::total_cmp);
    values.dedup();
    values
}

impl SteelReview {
    fn interval(&self, limits: BraceBounds) -> Result<(f64, f64), String> {
        if self.story_min_n == 0 && self.story_max_n == 0 && self.brace_min_n == 0 {
            return Ok((0., 1.));
        }
        if !self.resistance || self.basis.trim().is_empty() {
            return Err("層耐力の上下限には耐力低下・破壊の検討と確認根拠が必要です".into());
        }
        let max_n = if self.no_reversal {
            limits.directional_n
        } else {
            limits.either_sign_n
        };
        if self.story_max_n > 0 && self.story_min_n > self.story_max_n
            || self.brace_min_n > self.story_max_n
            || self.brace_min_n as f64 > max_n
        {
            return Err("層と筋かいの水平耐力の上下限が矛盾しています".into());
        }
        let min = if self.brace_min_n > 0 {
            self.brace_min_n as f64 / self.story_max_n as f64
        } else {
            0.
        };
        let max = if self.story_min_n > 0 {
            (max_n / self.story_min_n as f64).min(1.)
        } else {
            1.
        };
        Ok((min, max))
    }
}

impl SteelRange {
    /// 対象区間に該当する表値。複数あるときは最大値。
    pub fn selected(&self) -> Option<f64> {
        self.table_ds.last().copied()
    }

    pub fn unique(&self) -> bool {
        self.table_ds.len() == 1
    }

    pub(super) fn evaluate(
        steel: &SteelGroup,
        wall_ranks: &[(u8, f64)],
        check: &SteelStoryCheck,
        limits: Result<BraceBounds, String>,
        observed_ds: f64,
    ) -> Result<Self, String> {
        let braced = !wall_ranks.is_empty();
        let review = check.bounds.clone();
        let mut holds = vec![];
        let mut assumptions = Vec::new();
        let mut require = |ok: bool, reason: &str| {
            if !ok {
                holds.push(reason.to_owned());
            }
        };
        let frames = if steel.group == GroupType::D {
            vec![GroupType::D]
        } else {
            let reviewed = check.mechanism_clear == Some(true)
                || check.mechanism_clear == Some(false) && check.non_hinge_reviewed;
            require(
                steel.uniform_joints || reviewed,
                "異種別接合の非ヒンジ柱を確認",
            );
            if check.frame_connections.is_none() {
                assumptions.push("柱梁仕口・継手は保有耐力接合".to_owned());
            }
            if braced && check.brace_connections.is_none() {
                assumptions.push("筋かい端部は保有耐力接合".to_owned());
            }
            if check.lateral_bracing.is_none() {
                assumptions.push("梁の横補剛は十分".to_owned());
            }
            require(
                !steel.has_fd || check.collapse_without_fd.is_some(),
                "FD除去時の局部崩壊未確認",
            );
            if !steel.uniform_joints && !reviewed {
                vec![GroupType::A, GroupType::B, GroupType::C, GroupType::D]
            } else {
                possible_groups(
                    steel
                        .columns
                        .iter()
                        .map(|(_, rank)| rank_index_for_group(*rank)),
                )
            }
        };
        require(!check.failed(braced), "接合部または横補剛の不適合");
        if !steel.uniform_joints
            || steel.has_fd
            || check.frame_connections.is_some()
            || braced && check.brace_connections.is_some()
            || check.lateral_bracing.is_some()
        {
            require(!check.basis.trim().is_empty(), "柱梁群の確認根拠なし");
        }
        if !review.base {
            if steel.assigned_base {
                holds.push("指定柱脚の強度・靱性とDs割増しの要否を確認".into());
            } else {
                assumptions.push("未指定の柱脚・アンカーボルトは強度・靱性と下部構造への応力伝達が十分でDs割増し不要".into());
            }
        }
        if steel.mixed_base && !review.transfer {
            if steel.assigned_base {
                holds.push("指定柱脚のRC側の定着・応力伝達を確認".into());
            } else {
                assumptions.push("RC側の定着・応力伝達は十分".into());
            }
        }
        if !review.cold_formed {
            assumptions.push("冷間成形角形鋼管の柱耐力の追加低減は不要".into());
        }
        if !review.resistance {
            assumptions.push("先行する脆性破壊・耐力低下なし".into());
        }
        if (review.base
            || steel.mixed_base && review.transfer
            || review.cold_formed
            || review.resistance)
            && review.basis.trim().is_empty()
        {
            holds.push("非崩壊階の確認根拠なし".into());
        }
        let braces = if braced {
            possible_groups(wall_ranks.iter().map(|v| v.0))
        } else {
            vec![GroupType::A]
        };
        if braces.is_empty() || frames.is_empty() {
            return Err("告示表を適用できる部材群がありません".into());
        }
        let (limits, (beta_min, beta_max)) = if !braced {
            (None, (0., 0.))
        } else {
            match limits {
                Ok(b) => (Some(b), review.interval(b)?),
                Err(reason) => {
                    holds.push(reason);
                    (None, (0., 1.))
                }
            }
        };
        let table_ds = table(&frames, &braces, beta_min, beta_max);
        Ok(Self {
            frames,
            braces,
            beta_min,
            beta_max,
            table_ds,
            observed_ds,
            review,
            assumptions,
            holds,
            limits,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use GroupType::*;

    const LIMITS: BraceBounds = BraceBounds {
        directional_n: 514_892.866,
        either_sign_n: 3_187_744.417,
    };

    #[test]
    fn 柱梁群が異なっても表値が一意な場合と上側の選定を分ける() {
        assert_eq!(table(&[A, B], &[C], 0.51, 1.), [0.40]);
        assert_eq!(table(&[A], &[C], 0., 1.), [0.25, 0.30, 0.35, 0.40]);
        assert_eq!(table(&[A], &[C], 0.2, 0.4), [0.30, 0.35]);
        assert_eq!(table(&[A], &[C], 0.35, 0.80), [0.35, 0.40]);
        assert_eq!(table(&[A], &[C], 0.35, 0.45), [0.35]);
        assert_eq!(table(&[A], &[C], 0.1, 0.2), [0.30]);
        assert_eq!(table(&[A], &[A], 0., 0.), [0.25]);
        assert_eq!(table(&[D], &[C], 0.8, 1.), [0.50]);
    }

    #[test]
    fn 境界値自身を下側に含めて丸めずに行を選ぶ() {
        for (group, beta, left, right) in [
            (C, 0.30_f64, 0.30, 0.35),
            (C, 0.50, 0.35, 0.40),
            (B, 0.70, 0.30, 0.35),
        ] {
            assert_eq!(table(&[A], &[group], beta.next_down(), beta), [left]);
            assert_eq!(table(&[A], &[group], beta, beta.next_up()), [left, right]);
            assert_eq!(
                table(&[A], &[group], beta.next_up(), beta.next_up()),
                [right]
            );
        }
        assert_eq!(table(&[A], &[C], 0., 0_f64.next_up()), [0.25, 0.30]);
    }

    #[test]
    fn 耐力割合の変動と同種部材の群を区別する() {
        for (rank, group) in [(0, A), (1, B), (2, C)] {
            assert_eq!(possible_groups([rank; 6].into_iter()), [group]);
        }
        assert_eq!(possible_groups([0, 1].into_iter()), [A, B]);
        assert_eq!(possible_groups([0, 2].into_iter()), [A, B, C]);
        assert_eq!(possible_groups([1, 2].into_iter()), [B, C]);
    }

    #[test]
    fn 青葉の圧縮側上限だけで層耐力の維持や負担率下限を仮定しない() {
        let mut b = SteelReview::default();
        assert_eq!(b.interval(LIMITS).unwrap(), (0., 1.));
        b.story_min_n = 2_860_000;
        b.no_reversal = true;
        assert!(b.interval(LIMITS).is_err());
        b.basis = "例題とは別の仮想検証".into();
        assert!(b.interval(LIMITS).is_err());
        b.resistance = true;
        let (lo, hi) = b.interval(LIMITS).unwrap();
        assert!((hi - 0.18003247).abs() < 1e-7);
        assert_eq!(table(&[A], &[C], lo, hi), [0.25, 0.30]);
        b.brace_min_n = 400_000;
        assert!(b.interval(LIMITS).is_err());
        b.story_max_n = 4_000_000;
        let (lo, hi) = b.interval(LIMITS).unwrap();
        assert_eq!(table(&[A], &[C], lo, hi), [0.30]);
        b.no_reversal = false;
        assert_eq!(b.interval(LIMITS).unwrap(), (0.1, 1.));
        b.story_min_n = 4_000_001;
        assert!(b.interval(LIMITS).is_err());
    }
}
