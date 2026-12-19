//! 部材ランク（FA..FD）の集約。
use super::ds_group::rank_index_for_group;
use super::holding_capacity::MemberRank;

/// 複数の部材ランクのうち最も不利（FD 寄り）なものを返す。`ranks` が空なら `None`。
///
/// 保有水平耐力（ルート3）の層ランク自動判定（UI-13）で、1 層に属する複数の
/// 鋼部材ランクから層の代表ランクを選ぶために使う。
pub fn worst_rank(ranks: &[MemberRank]) -> Option<MemberRank> {
    ranks
        .iter()
        .copied()
        .max_by_key(|rank| rank_index_for_group(*rank))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_worst_rank_selects_least_favorable_or_none_for_empty_input() {
        for (ranks, expected) in [
            (
                vec![MemberRank::FA, MemberRank::FC, MemberRank::FB],
                Some(MemberRank::FC),
            ),
            (vec![MemberRank::FD, MemberRank::FA], Some(MemberRank::FD)),
            (vec![], None),
        ] {
            assert_eq!(worst_rank(&ranks), expected, "{ranks:?}");
        }
    }
}
