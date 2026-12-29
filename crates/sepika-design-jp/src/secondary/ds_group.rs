//! 部材群としての種別と、各階の構造特性係数 Ds の告示表（昭55建告1792号）。

use super::holding_capacity::MemberRank;
use sepika_core::ids::ElemId;

pub(super) fn group_capacity_n(
    id: ElemId,
    values: &std::collections::HashMap<ElemId, Option<f64>>,
) -> Result<f64, String> {
    match values.get(&id) {
        Some(Some(value)) => Ok(*value),
        Some(None) => Err(format!(
            "部材 ID {} の耐力入力が重複・非有限・非正です",
            id.0
        )),
        None => Err(format!(
            "部材 {:?}: 群判定用の耐力入力がありません。負担力では代用できません",
            id
        )),
    }
}

/// 部材群としての種別（告示「部材群としての種別」表）。
///
/// 構造と部材群ごとに適用する区分を選ぶ。
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
)]
pub enum GroupType {
    A,
    B,
    C,
    /// 局部崩壊のおそれがある壁群などを含む種別D。
    D,
}

/// 部材群としての種別を耐力比 γA・γC から判定する（告示「部材群としての種別」表）。
///
/// `members` は `(種別インデックス, 水平耐力)` の並び。種別インデックスは
/// 0=A、1=B、2=C、3=D とする。
/// S造の柱はFDを除き、別途群Dの条件を判定する。入力に種別Dを含む場合は [`GroupType::D`] を返す。
/// 対象部材がない、または耐力の総和が 0 の場合は `None`。
pub fn member_group(members: &[(u8, f64)]) -> Option<GroupType> {
    if members.is_empty() {
        return None;
    }
    if members.iter().any(|(idx, _)| *idx >= 3) {
        return Some(GroupType::D);
    }
    let denom: f64 = members.iter().map(|(_, q)| *q).sum();
    if !denom.is_finite() || denom <= 0.0 {
        return None;
    }
    let sum_of = |target: u8| -> f64 {
        members
            .iter()
            .filter(|(idx, _)| *idx == target)
            .map(|(_, q)| *q)
            .sum()
    };
    let gamma_a = sum_of(0) / denom;
    let gamma_c = sum_of(2) / denom;
    if gamma_a >= 0.5 && gamma_c <= 0.2 {
        Some(GroupType::A)
    } else if gamma_c < 0.5 {
        Some(GroupType::B)
    } else {
        Some(GroupType::C)
    }
}

/// [`MemberRank`] を [`member_group`] の種別インデックス（0=A..3=D）へ変換する。
pub fn rank_index_for_group(rank: MemberRank) -> u8 {
    match rank {
        MemberRank::FA => 0,
        MemberRank::FB => 1,
        MemberRank::FC => 2,
        MemberRank::FD => 3,
    }
}

/// βu（耐力壁／筋かいの水平耐力の和を保有水平耐力で除した数値）の区分。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BetaBand {
    /// βu = 0（耐力壁・筋かいなし）
    Zero,
    /// 0 < βu ≦ 0.3
    Low,
    /// 0.3 < βu ≦ 0.7
    Mid,
    /// βu > 0.7
    High,
}

const LOW: f64 = 0.3;
const STEEL_C: f64 = 0.5;
const HIGH: f64 = 0.7;

/// 区間が交わる告示表の各行を、右端を含む境界で一度ずつ参照する。
pub(super) fn steel_rows(min: f64, max: f64) -> impl Iterator<Item = f64> {
    [0., LOW, STEEL_C, HIGH]
        .into_iter()
        .filter(move |&b| min <= b && b < max)
        .chain([max])
}

fn beta_band(beta_u: f64) -> BetaBand {
    if beta_u <= 0.0 {
        BetaBand::Zero
    } else if beta_u <= LOW {
        BetaBand::Low
    } else if beta_u <= HIGH {
        BetaBand::Mid
    } else {
        BetaBand::High
    }
}

pub(super) fn invariant_rc_ds(wall: GroupType, beta_u: f64) -> Option<f64> {
    if !beta_u.is_finite() || beta_u <= 0.0 {
        return None;
    }
    let ds = ds_rc(wall, beta_u, GroupType::A);
    [GroupType::B, GroupType::C, GroupType::D]
        .into_iter()
        .all(|group| ds_rc(wall, beta_u, group) == ds)
        .then_some(ds)
}

fn group_col(g: GroupType) -> usize {
    match g {
        GroupType::A => 0,
        GroupType::B => 1,
        GroupType::C => 2,
        GroupType::D => 3,
    }
}

/// RC 造の各階の構造特性係数 Ds（告示「各階の Ds」表）。
///
/// `wall_group`: 耐力壁の部材群としての種別、`beta_u`: 耐力壁の水平耐力の和を保有水平
/// 耐力で除した数値、`cb_group`: 柱及びはりの部材群としての種別。
///
/// 耐力壁がない（βu=0）場合は純ラーメンとして A 行相当の 0.30/0.35/0.40/0.45 を用いる。
pub fn ds_rc(wall_group: GroupType, beta_u: f64, cb_group: GroupType) -> f64 {
    let col = group_col(cb_group);
    let row: [f64; 4] = match (wall_group, beta_band(beta_u)) {
        (_, BetaBand::Zero) => [0.30, 0.35, 0.40, 0.45],
        (GroupType::A, BetaBand::Low) => [0.30, 0.35, 0.40, 0.45],
        (GroupType::A, BetaBand::Mid) => [0.35, 0.40, 0.45, 0.50],
        (GroupType::A, BetaBand::High) => [0.40, 0.45, 0.45, 0.55],
        (GroupType::B, BetaBand::Low) => [0.35, 0.35, 0.40, 0.45],
        (GroupType::B, BetaBand::Mid) => [0.40, 0.40, 0.45, 0.50],
        (GroupType::B, BetaBand::High) => [0.45, 0.45, 0.50, 0.55],
        (GroupType::C, BetaBand::Low) => [0.35, 0.35, 0.40, 0.45],
        (GroupType::C, BetaBand::Mid) => [0.40, 0.45, 0.45, 0.50],
        (GroupType::C, BetaBand::High) => [0.50, 0.50, 0.50, 0.55],
        (GroupType::D, BetaBand::Low) => [0.40, 0.40, 0.45, 0.45],
        (GroupType::D, BetaBand::Mid) => [0.45, 0.50, 0.50, 0.50],
        (GroupType::D, BetaBand::High) => [0.55, 0.55, 0.55, 0.55],
    };
    row[col]
}

/// 鉄骨造の各階の構造特性係数 Ds（告示「各階の構造特性係数 Ds」表）。
///
/// `brace_group`: 筋かいの部材群としての種別、`beta_u`: 筋かい（耐力壁を含む）の水平
/// 耐力の和を保有水平耐力で除した数値、`cb_group`: 柱及びはりの部材群としての種別。
///
/// 筋かい群種別 A 又は βu=0 の場合は 0.25/0.30/0.35/0.40。
pub fn ds_steel(brace_group: GroupType, beta_u: f64, cb_group: GroupType) -> f64 {
    let col = group_col(cb_group);
    let row: [f64; 4] = match (brace_group, beta_band(beta_u)) {
        (GroupType::A, _) | (_, BetaBand::Zero) => [0.25, 0.30, 0.35, 0.40],
        (GroupType::B, BetaBand::Low) => [0.25, 0.30, 0.35, 0.40],
        (GroupType::B, BetaBand::Mid) => [0.30, 0.30, 0.35, 0.45],
        (GroupType::B, BetaBand::High) => [0.35, 0.35, 0.40, 0.50],
        (GroupType::C, BetaBand::Low) => [0.30, 0.30, 0.35, 0.40],
        (GroupType::C, BetaBand::Mid) | (GroupType::C, BetaBand::High) => {
            if beta_u <= STEEL_C {
                [0.35, 0.35, 0.40, 0.45]
            } else {
                [0.40, 0.40, 0.45, 0.50]
            }
        }
        (GroupType::D, _) => [0.40, 0.40, 0.45, 0.50],
    };
    row[col]
}

/// 内法比だけによる形状条件。無効値・未確定値は種別を返さない。
pub fn rc_column_shape_rank(h0_over_d: f64) -> Option<MemberRank> {
    if !h0_over_d.is_finite() || h0_over_d <= 0.0 {
        None
    } else if h0_over_d >= 2.5 {
        Some(MemberRank::FA)
    } else if h0_over_d >= 2.0 {
        Some(MemberRank::FB)
    } else {
        Some(MemberRank::FC)
    }
}

/// RC 柱の部材種別（告示「柱及びはりの部材種別」表の柱の列）。
///
/// - `h0_over_d`: 柱の内法高さ h0 を加力方向の断面せい D で除した値。
/// - `sigma0_over_fc`: 柱の断面に生じる軸方向応力度 σ0 を Fc で除した値。
/// - `pt_percent`: 引張鉄筋比 pt \[%\]。
/// - `tau_over_fc`: 柱の断面に生じる平均せん断応力度 τu を Fc で除した値。
/// - `brittle`: 急激な耐力低下を生じる場合は `true`（無条件で FD）。
pub fn rc_column_type(
    h0_over_d: f64,
    sigma0_over_fc: f64,
    pt_percent: f64,
    tau_over_fc: f64,
    brittle: bool,
) -> MemberRank {
    if brittle {
        return MemberRank::FD;
    }
    let shape = rc_column_shape_rank(h0_over_d);
    if shape == Some(MemberRank::FA)
        && sigma0_over_fc <= 0.35
        && pt_percent <= 0.8
        && tau_over_fc <= 0.1
    {
        MemberRank::FA
    } else if matches!(shape, Some(MemberRank::FA | MemberRank::FB))
        && sigma0_over_fc <= 0.45
        && pt_percent <= 1.0
        && tau_over_fc <= 0.125
    {
        MemberRank::FB
    } else if sigma0_over_fc <= 0.55 && tau_over_fc <= 0.15 {
        MemberRank::FC
    } else {
        MemberRank::FD
    }
}

/// RC はりの部材種別（告示「柱及びはりの部材種別」表のはりの列）。
pub fn rc_beam_type(tau_over_fc: f64, brittle: bool) -> MemberRank {
    if brittle {
        return MemberRank::FD;
    }
    if tau_over_fc <= 0.15 {
        MemberRank::FA
    } else if tau_over_fc <= 0.2 {
        MemberRank::FB
    } else {
        MemberRank::FC
    }
}

/// RC 耐力壁の平均せん断応力度比 τu/Fc。
/// Q `[N]` は符号付き、壁厚・側柱心間距離は `[mm]`、Fc は `[N/mm²]`。
/// Q の非有限値、寸法・Fc の非正値／非有限値、算定結果の非有限値は None。
pub fn rc_wall_tau_over_fc(
    horizontal_force: f64,
    thickness: f64,
    column_center_distance: f64,
    fc: f64,
) -> Option<f64> {
    if !horizontal_force.is_finite()
        || [thickness, column_center_distance, fc]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.0)
    {
        return None;
    }
    let denominator = thickness * column_center_distance * fc;
    let ratio = horizontal_force.abs() / denominator;
    (denominator.is_finite() && denominator > 0.0 && ratio.is_finite()).then_some(ratio)
}

/// 側柱断面積 `[mm²]`・最小径 `[mm]` が内法寸法・壁厚 `[mm]` に対して適格かを返す。
/// 寸法の非正値／非有限値、閾値の非有限値は None。閾値との等号は適格。
pub fn rc_wall_side_column_eligible(
    clear_length_mm: f64,
    clear_height_mm: f64,
    thickness_mm: f64,
    column_area_mm2: f64,
    column_min_diameter_mm: f64,
) -> Option<bool> {
    if [
        clear_length_mm,
        clear_height_mm,
        thickness_mm,
        column_area_mm2,
        column_min_diameter_mm,
    ]
    .iter()
    .any(|v| !v.is_finite() || *v <= 0.0)
    {
        return None;
    }
    let st = clear_length_mm.min(clear_height_mm) * thickness_mm;
    let twice_thickness_mm = 2.0 * thickness_mm;
    if !st.is_finite() || st <= 0.0 || !twice_thickness_mm.is_finite() {
        return None;
    }
    Some(
        column_area_mm2 >= st / 2.0
            && column_min_diameter_mm >= (st / 3.0).sqrt()
            && column_min_diameter_mm >= twice_thickness_mm,
    )
}

/// RC 耐力壁の種別（告示「耐力壁の種別」表）。
/// `wall_structure` が真のとき壁式構造の列を用いる。`brittle` が真なら WD。
pub fn rc_wall_type(tau_over_fc: f64, wall_structure: bool, brittle: bool) -> MemberRank {
    if brittle {
        return MemberRank::FD;
    }
    if wall_structure {
        if tau_over_fc <= 0.1 {
            MemberRank::FA
        } else if tau_over_fc <= 0.125 {
            MemberRank::FB
        } else if tau_over_fc <= 0.15 {
            MemberRank::FC
        } else {
            MemberRank::FD
        }
    } else if tau_over_fc <= 0.20 {
        MemberRank::FA
    } else if tau_over_fc <= 0.25 {
        MemberRank::FB
    } else {
        MemberRank::FC
    }
}

/// 鉄骨筋かいの種別（告示「筋かいの種別」表）。
/// `lambda`: 筋かいの有効細長比、`f_value`: 基準強度 F \[N/mm²\]（0 以下は 235）。
pub fn steel_brace_type(lambda: f64, f_value: f64) -> MemberRank {
    let f = if f_value <= 0.0 { 235.0 } else { f_value };
    let sqrt_f = f.sqrt();
    let b1 = 495.0 / sqrt_f;
    let b2 = 890.0 / sqrt_f;
    let b3 = 1980.0 / sqrt_f;
    if lambda <= b1 {
        MemberRank::FA
    } else if lambda <= b2 || lambda >= b3 {
        MemberRank::FB
    } else {
        MemberRank::FC
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_member_group_depends_on_strength_shares_and_member_types() {
        for (members, expected) in [
            (
                vec![(0u8, 60.0), (1u8, 30.0), (2u8, 10.0)],
                Some(GroupType::A),
            ),
            (
                vec![(0u8, 40.0), (1u8, 50.0), (2u8, 10.0)],
                Some(GroupType::B),
            ),
            (
                vec![(0u8, 60.0), (2u8, 30.0), (1u8, 10.0)],
                Some(GroupType::B),
            ),
            (
                vec![(0u8, 30.0), (2u8, 50.0), (1u8, 20.0)],
                Some(GroupType::C),
            ),
            (vec![(0u8, 90.0), (3u8, 10.0)], Some(GroupType::D)),
            (vec![], None),
            (vec![(0u8, 0.0), (1u8, 0.0)], None),
        ] {
            assert_eq!(member_group(&members), expected, "{members:?}");
        }
    }

    #[test]
    fn test_rc_column_type_depends_on_geometry_stress_reinforcement_and_brittleness() {
        for (h0_over_d, sigma0_over_fc, pt_percent, tau_over_fc, brittle, expected) in [
            (2.5, 0.35, 0.8, 0.1, false, MemberRank::FA),
            (2.5, 0.35, 0.8, 0.11, false, MemberRank::FB),
            (2.4, 0.35, 0.8, 0.1, false, MemberRank::FB),
            (1.5, 0.5, 1.5, 0.14, false, MemberRank::FC),
            (3.0, 0.3, 0.5, 0.16, false, MemberRank::FD),
            (3.0, 0.6, 0.5, 0.05, false, MemberRank::FD),
            (3.0, 0.1, 0.5, 0.05, true, MemberRank::FD),
        ] {
            assert_eq!(
                rc_column_type(h0_over_d, sigma0_over_fc, pt_percent, tau_over_fc, brittle),
                expected,
                "h0/D={h0_over_d}, σ0/Fc={sigma0_over_fc}, pt={pt_percent}, τu/Fc={tau_over_fc}, brittle={brittle}"
            );
        }
    }

    #[test]
    fn test_rc_beam_type_cases() {
        for (tau_over_fc, brittle, expected) in [
            (0.15, false, MemberRank::FA),
            (0.151, false, MemberRank::FB),
            (0.2, false, MemberRank::FB),
            (0.3, false, MemberRank::FC),
            (0.05, true, MemberRank::FD),
        ] {
            assert_eq!(rc_beam_type(tau_over_fc, brittle), expected);
        }
    }

    #[test]
    fn test_rc_wall_type_depends_on_shear_ratio_structure_and_brittleness() {
        for (tau_over_fc, wall_structure, brittle, expected) in [
            (0.20, false, false, MemberRank::FA),
            (0.25, false, false, MemberRank::FB),
            (0.30, false, false, MemberRank::FC),
            (0.1, true, false, MemberRank::FA),
            (0.125, true, false, MemberRank::FB),
            (0.15, true, false, MemberRank::FC),
            (0.16, true, false, MemberRank::FD),
            (0.20, false, true, MemberRank::FD),
        ] {
            assert_eq!(rc_wall_type(tau_over_fc, wall_structure, brittle), expected);
        }
    }

    #[test]
    fn rc_wall_independent_stress_and_normal_table_boundaries() {
        assert_eq!(
            rc_wall_tau_over_fc(3e6, 200.0, 3000.0, 24.0),
            Some(5.0 / 24.0)
        );
        for q in [-1e6, 1e6] {
            assert!(
                (rc_wall_tau_over_fc(q, 200.0, 3000.0, 24.0).unwrap() - 1.0 / 14.4).abs() < 1e-15
            );
        }
        for (q, rank) in [
            (2_880_000.0 - 1.0, MemberRank::FA),
            (2_880_000.0, MemberRank::FA),
            (2_880_000.0 + 1.0, MemberRank::FB),
            (3_600_000.0 - 1.0, MemberRank::FB),
            (3_600_000.0, MemberRank::FB),
            (3_600_000.0 + 1.0, MemberRank::FC),
            (3e6, MemberRank::FB),
        ] {
            assert_eq!(
                rc_wall_type(
                    rc_wall_tau_over_fc(q, 200.0, 3000.0, 24.0).unwrap(),
                    false,
                    false
                ),
                rank
            );
        }
        assert_eq!(rc_wall_tau_over_fc(0.0, 200.0, 3000.0, 24.0), Some(0.0));
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(rc_wall_tau_over_fc(1e6, value, 3000.0, 24.0).is_none());
            assert!(rc_wall_tau_over_fc(1e6, 200.0, value, 24.0).is_none());
            assert!(rc_wall_tau_over_fc(1e6, 200.0, 3000.0, value).is_none());
        }
        for q in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(rc_wall_tau_over_fc(q, 200.0, 3000.0, 24.0).is_none());
        }
    }

    #[test]
    fn rc_wall_side_column_dimension_boundaries_are_independent() {
        for (height, eligible) in [
            (1500.0, true),
            (1600.0 - 1.0, true),
            (1600.0, true),
            (1600.0 + 1.0, false),
            (2400.0, false),
        ] {
            assert_eq!(
                rc_wall_side_column_eligible(2600.0, height, 200.0, 160000.0, 400.0),
                Some(eligible)
            );
        }
        // st=300000 では最小径条件より2t条件が支配する。
        for (diameter, eligible) in [(399.0, false), (400.0, true), (401.0, true)] {
            assert_eq!(
                rc_wall_side_column_eligible(2600.0, 1500.0, 200.0, 200000.0, diameter),
                Some(eligible)
            );
        }
        // st=480000、sqrt(st/3)=400 > 2t=200。面積条件は非支配。
        for (diameter, eligible) in [(399.0, false), (400.0, true), (401.0, true)] {
            assert_eq!(
                rc_wall_side_column_eligible(4800.0, 4800.0, 100.0, 300000.0, diameter),
                Some(eligible)
            );
        }
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for index in 0..5 {
                let mut input = [2600.0, 1500.0, 200.0, 160000.0, 400.0];
                input[index] = value;
                assert!(rc_wall_side_column_eligible(
                    input[0], input[1], input[2], input[3], input[4]
                )
                .is_none());
            }
        }
    }

    #[test]
    fn test_steel_brace_type_f235() {
        // F=235 → √F≈15.33、495/√F≈32.3、890/√F≈58.1、1980/√F≈129.2
        assert_eq!(steel_brace_type(30.0, 235.0), MemberRank::FA);
        assert_eq!(steel_brace_type(50.0, 235.0), MemberRank::FB);
        assert_eq!(steel_brace_type(100.0, 235.0), MemberRank::FC);
        assert_eq!(steel_brace_type(130.0, 235.0), MemberRank::FB);
    }

    #[test]
    fn test_rc_ds_at_wall_share_boundaries_by_member_group() {
        for (wall_group, beta_u, cb_group, expected) in [
            (GroupType::A, 0.0, GroupType::A, 0.30),
            (GroupType::A, 0.0, GroupType::B, 0.35),
            (GroupType::A, 0.0, GroupType::C, 0.40),
            (GroupType::A, 0.0, GroupType::D, 0.45),
            (GroupType::A, 0.2, GroupType::A, 0.30),
            (GroupType::A, 0.2, GroupType::D, 0.45),
            (GroupType::A, 0.3, GroupType::A, 0.30),
            (GroupType::A, 0.31, GroupType::A, 0.35),
            (GroupType::A, 0.7, GroupType::A, 0.35),
            (GroupType::A, 0.71, GroupType::A, 0.40),
            (GroupType::A, 0.8, GroupType::A, 0.40),
            (GroupType::A, 0.8, GroupType::C, 0.45),
            (GroupType::A, 0.8, GroupType::D, 0.55),
            (GroupType::B, 0.2, GroupType::A, 0.35),
            (GroupType::B, 0.5, GroupType::B, 0.40),
            (GroupType::B, 0.8, GroupType::C, 0.50),
            (GroupType::C, 0.2, GroupType::A, 0.35),
            (GroupType::C, 0.5, GroupType::B, 0.45),
            (GroupType::C, 0.8, GroupType::A, 0.50),
            (GroupType::C, 0.8, GroupType::D, 0.55),
            (GroupType::D, 0.2, GroupType::A, 0.40),
            (GroupType::D, 0.8, GroupType::A, 0.55),
            (GroupType::D, 0.8, GroupType::B, 0.55),
            (GroupType::D, 0.8, GroupType::C, 0.55),
            (GroupType::D, 0.8, GroupType::D, 0.55),
            (GroupType::D, 0.5, GroupType::A, 0.45),
            (GroupType::D, 0.5, GroupType::B, 0.50),
        ] {
            assert!(
                (ds_rc(wall_group, beta_u, cb_group) - expected).abs() < 1e-9,
                "ds_rc({wall_group:?}, {beta_u}, {cb_group:?}) should be {expected}"
            );
        }
    }

    #[test]
    fn test_steel_ds_at_brace_share_boundaries_by_member_group() {
        for (brace_group, beta_u, cb_group, expected) in [
            (GroupType::A, 0.0, GroupType::A, 0.25),
            (GroupType::A, 0.0, GroupType::B, 0.30),
            (GroupType::A, 0.0, GroupType::C, 0.35),
            (GroupType::A, 0.0, GroupType::D, 0.40),
            (GroupType::A, 0.9, GroupType::A, 0.25),
            (GroupType::A, 0.9, GroupType::D, 0.40),
            (GroupType::B, 0.0, GroupType::A, 0.25),
            (GroupType::B, 0.0, GroupType::D, 0.40),
            (GroupType::B, 0.2, GroupType::A, 0.25),
            (GroupType::B, 0.5, GroupType::A, 0.30),
            (GroupType::B, 0.5, GroupType::D, 0.45),
            (GroupType::B, 0.8, GroupType::A, 0.35),
            (GroupType::B, 0.8, GroupType::D, 0.50),
            (GroupType::C, 0.2, GroupType::A, 0.30),
            (GroupType::C, 0.4, GroupType::A, 0.35),
            (GroupType::C, 0.5, GroupType::A, 0.35),
            (GroupType::C, 0.51, GroupType::A, 0.40),
            (GroupType::C, 0.6, GroupType::A, 0.40),
            (GroupType::C, 0.6, GroupType::C, 0.45),
            (GroupType::C, 0.6, GroupType::D, 0.50),
            (GroupType::C, 0.8, GroupType::D, 0.50),
            (GroupType::D, 0.2, GroupType::C, 0.45),
        ] {
            assert!(
                (ds_steel(brace_group, beta_u, cb_group) - expected).abs() < 1e-9,
                "ds_steel({brace_group:?}, {beta_u}, {cb_group:?}) should be {expected}"
            );
        }
    }
}
