//! 採用した評価点でのRC柱の部材種別とせん断破壊防止の照査。

use std::f64::consts::FRAC_PI_4;

use sepika_core::rc_rebar_geom::RectEdge;
use sepika_core::section_shape::{CircleColumnHoopKind, SectionShape};
use sepika_element::frame::member_load::quadratic_roots;
use sepika_section::rc_capacity::{arakawa_mean_span_ratio, rc_qsu_arakawa_mean, RcCapacityInput};

use super::ds_group::rc_column_type;
use super::holding_capacity::MemberRank;
use super::rc_column_shape::ColumnShearSection;
use sepika_core::model::RcWingShearMethod;

mod compression;
pub use compression::check_column_compression;
use compression::column_balance;
mod resistance;
use resistance::column_resistance;

/// 一次地震時の梁面応力。軸力は圧縮正 [N]、地震分は加力符号を反映する。
#[derive(Clone, Copy, Debug, Default)]
pub struct PrimaryColumnFace {
    pub gravity_axial_n: f64,
    pub seismic_axial_n: f64,
    pub moment_nmm: f64,
    pub shear_n: f64,
}

/// 既定は評価時の応力。照合は一次の両梁面と主筋の材料強度 [N/mm²] を要する。
#[derive(Clone, Copy, Debug, Default)]
pub enum ColumnShearBasis {
    #[default]
    Evaluation,
    PrimaryYield {
        faces: [PrimaryColumnFace; 2],
        main_strength_mpa: f64,
    },
    /// 照合式の応力だけを同一にした感度分析。設計採用しない。
    CommonActions,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ColumnShearConditions {
    pub basis: ColumnShearBasis,
    pub tension_in_history: bool,
    pub slit_wing_anchorage: bool,
}

/// 一方向の評価点で確認した断面条件と応答。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsInput<'a> {
    pub strong_axis: bool,
    /// 部材種別用の方向別 h₀/D。応力の評価面とは独立。
    pub height_ratio: Option<f64>,
    pub shear_section: ColumnShearSection,
    pub wing_shear_method: RcWingShearMethod,
    pub shear_conditions: ColumnShearConditions,
    pub fc_mpa: f64,
    /// 設計用のせん断補強筋降伏強度 [N/mm²]。材種・強度未確認の場合は `None`。
    pub hoop_yield_mpa: Option<f64>,
    /// 採用したステップの両節点端から求めた最大圧縮軸力 [N]。圧縮なしは0、確認不能は `None`。
    pub max_compression_n: Option<f64>,
    /// 内法までせん断力一定と確認した方向の節点端最大絶対値 [N]。
    pub table_shear_n: Option<f64>,
    pub shear_actions: Option<RcColumnDsShearActions<'a>>,
    pub bond_confirmed: bool,
    pub continuous_main_bars_without_hinges: bool,
    pub detailed_bond_confirmed: bool,
    pub compression_confirmed: bool,
    pub brittle_confirmed: bool,
}

/// 実梁面間の同じ評価点から回復した一方向のせん断照査用内力。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsShearActions<'a> {
    pub max_moment_nmm: f64,
    pub max_shear_n: f64,
    /// 区間に含まれない照査断面。断面値だけを使う場合はせん断力一定の確認と最小軸力断面を要する。
    pub sections: &'a [RcColumnDsShearSection],
    /// 同一の切断位置と切断側で揃えた荷重区間。せん断力が変化する場合は全内法区間を要する。
    pub intervals: &'a [RcColumnDsShearInterval],
    pub both_ends_hinged: bool,
    /// 円形柱の主筋の通し配筋、定着、載荷方向などを確認できた場合に限り `true`。
    pub circular_spiral_applicable: bool,
}

/// 同一断面の内力 [N]。両せん断力は同じ局所方向・切断面の符号、軸力は圧縮正。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsShearSection {
    pub axial_n: f64,
    pub gravity_shear_n: f64,
    pub total_shear_n: f64,
}

/// 荷重区間内の断面力 [N]。軸力は圧縮正で、せん断力は両状態で同じ切断規約を用いる。
/// 係数は区間内位置 `t`（0〜1）の定数、一次、二次の順。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsShearInterval {
    pub axial_n: [f64; 3],
    pub gravity_shear_n: [f64; 3],
    pub total_shear_n: [f64; 3],
}

/// 設計用せん断力／耐力の比が最大の照査断面。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcColumnDsShearCheck {
    pub(super) resistance: ShearResistance,
    pub required_n: f64,
    pub capacity_n: f64,
    pub factor: f64,
    pub shear_span_ratio: f64,
    /// 一次応力を使用した場合の支配側のi・j面降伏時軸力 [N]。
    pub yield_axial_n: Option<[f64; 2]>,
    /// 袖壁の圧縮側（局所負・正の順）を変えたときの支配断面の耐力 [N]。
    pub wing_capacities_n: Option<[f64; 2]>,
    pub section_index: usize,
    /// 区間で支配する場合の区間番号と区間内位置（0〜1）。
    pub interval_section: Option<(usize, f64)>,
    /// 実せん断力／耐力の比が最大の断面での照査。
    pub raw: RcColumnSectionShearCheck,
}

impl RcColumnDsShearCheck {
    /// 設計用せん断力が同じ断面のせん断耐力以下なら `true`。
    pub fn passes(self) -> bool {
        self.required_n <= self.capacity_n
    }
}

/// 一つの断面でのせん断需要と耐力 [N]。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcColumnSectionShearCheck {
    pub demand_n: f64,
    pub capacity_n: f64,
    pub section_index: usize,
    /// 区間で支配する場合の区間番号と区間内位置（0〜1）。
    pub interval_section: Option<(usize, f64)>,
}

impl RcColumnSectionShearCheck {
    /// せん断力が同じ断面のせん断耐力以下なら `true`。
    pub fn passes(self) -> bool {
        self.demand_n <= self.capacity_n
    }

    /// 同じ断面での無次元の需要／耐力比。
    pub fn ratio(self) -> f64 {
        self.demand_n / self.capacity_n
    }

    fn retain_governing(self, governing: &mut Option<Self>) -> Result<(), &'static str> {
        let ratio = self.ratio();
        if !nonnegative(ratio) {
            return Err("せん断需要とせん断耐力の比を有限値として求められません");
        }
        if governing.is_none_or(|check| ratio > check.ratio()) {
            *governing = Some(self);
        }
        Ok(())
    }
}

/// 袖壁付き柱の弾性せん断有効断面積で置き換えた参考値。設計採用には使わない。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ElasticShearReference {
    pub tau_mpa: f64,
    pub tau_over_fc: f64,
    pub candidate: Option<MemberRank>,
}

/// 種別表の候補と破壊形式を反映した確定結果。確認不足は `None`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcColumnDsResult {
    /// 破壊形式によるFDを反映する前の表の判定。
    pub candidate: Option<MemberRank>,
    pub confirmed: Option<MemberRank>,
    pub shear: Result<RcColumnDsShearCheck, &'static str>,
    /// 引張軸力の経路等で設計に使わない照合値。
    pub shear_reference: Option<RcColumnDsShearCheck>,
    /// 引張経路を含むときの表とせん断だけの参考種別。設計用FDや破壊履歴とは独立。
    pub tension_reference_rank: Option<MemberRank>,
    /// 両評価状態で一方向のせん断需要がなく、評価点で曲げもないことを確認した。
    pub shear_demand_absent: bool,
    pub tau_mpa: Option<f64>,
    pub elastic_reference: Option<ElasticShearReference>,
    pub tau_over_fc: Option<f64>,
    pub sigma_over_fc: Option<f64>,
    pub pt_percent: Option<f64>,
}

/// 確認済みの方向別応答をDs・Quに採用する条件。
pub struct ColumnAdoption<'a> {
    pub adopted: bool,
    pub compression_fd: bool,
    pub simultaneous_actions: bool,
    pub bond: &'a crate::ultimate::RcBondAdoption,
}

pub fn bond_rank(bond: &crate::ultimate::RcBondAdoption) -> Option<MemberRank> {
    matches!(bond, crate::ultimate::RcBondAdoption::Failed(_)).then_some(MemberRank::FD)
}

impl RcColumnDsResult {
    pub fn failure_note(
        &self,
        input: &RcColumnDsInput<'_>,
        brittle_confirmed: bool,
        confirmed: Option<MemberRank>,
    ) -> &'static str {
        if !brittle_confirmed && input.brittle_confirmed {
            "、付着不適合による設計用FD"
        } else if input.brittle_confirmed {
            "、破壊形式の照査による設計用FD"
        } else if confirmed == Some(MemberRank::FD) && self.shear.is_ok_and(|s| !s.raw.passes()) {
            "、実せん断力の耐力超過による設計上FD"
        } else if confirmed == Some(MemberRank::FD) && self.shear.is_ok_and(|s| !s.passes()) {
            "、せん断余裕不足による設計上FD"
        } else {
            ""
        }
    }

    pub fn confirmed_rank(
        &self,
        input: &RcColumnDsInput<'_>,
        conditions: &ColumnAdoption<'_>,
    ) -> Option<MemberRank> {
        use crate::ultimate::RcBondAdoption;
        if conditions.compression_fd {
            Some(MemberRank::FD)
        } else {
            self.confirmed.filter(|&rank| {
                (conditions.adopted || matches!(conditions.bond, RcBondAdoption::Failed(_)))
                    && (rank == MemberRank::FD
                        && (!conditions.simultaneous_actions
                            || self.shear_reference.is_some()
                            || input.shear_conditions.tension_in_history
                            || self.candidate == Some(MemberRank::FD)
                            || input.brittle_confirmed)
                        || *conditions.bond == RcBondAdoption::Confirmed
                            && !conditions.simultaneous_actions
                            && !self.shear.is_ok_and(|shear| !shear.raw.passes()))
            })
        }
    }

    pub fn holds_qu(&self, input: &RcColumnDsInput<'_>, conditions: &ColumnAdoption<'_>) -> bool {
        !conditions.adopted
            || conditions.compression_fd
            || input.brittle_confirmed
            || conditions.simultaneous_actions
            || !self.shear_demand_absent
                && !self
                    .shear
                    .is_ok_and(|check| check.passes() && check.raw.passes())
    }
}

#[derive(Default)]
pub struct ColumnRanks {
    ranks: Vec<MemberRank>,
    incomplete: bool,
    confirmed_fd: bool,
}

impl ColumnRanks {
    pub(super) fn shear_failure(&mut self) {
        self.confirmed_fd = true;
    }

    pub fn missing(&mut self) {
        self.incomplete = true;
    }
    pub fn record(
        &mut self,
        result: &RcColumnDsResult,
        confirmed: Option<MemberRank>,
        uniform: bool,
    ) {
        self.confirmed_fd |= confirmed == Some(MemberRank::FD);
        if let Some(rank) = confirmed
            .or(result.confirmed.filter(|_| uniform))
            .or(result.candidate)
        {
            self.ranks.push(rank);
        } else {
            self.missing();
        }
    }
    pub fn finish(self, unavailable: Vec<String>) -> (Option<MemberRank>, Vec<String>) {
        if self.confirmed_fd {
            return (Some(MemberRank::FD), Vec::new());
        }
        let candidate = (!self.incomplete)
            .then(|| super::member_rank::worst_rank(&self.ranks))
            .flatten();
        (candidate, unavailable)
    }
}

struct Geometry {
    width_mm: f64,
    depth_mm: f64,
    effective_depth_mm: f64,
    area_mm2: f64,
    table_tension_area_mm2: Option<f64>,
    shear_tension_area_mm2: f64,
    hoop_ratio: f64,
    circular: bool,
    single_spiral: bool,
    single_layer: bool,
}

impl Geometry {
    fn bj_mm2(&self) -> f64 {
        self.width_mm * (7.0 / 8.0) * self.effective_depth_mm
    }
}

/// 採用した評価点の一方向を評価する。入力断面の不正と照査の未確定を区別する。
pub fn evaluate_rc_column_direction(
    shape: &SectionShape,
    input: RcColumnDsInput<'_>,
) -> Result<RcColumnDsResult, &'static str> {
    evaluate_with_amplification(shape, input, true)
}

pub(super) fn evaluate_with_amplification(
    shape: &SectionShape,
    input: RcColumnDsInput<'_>,
    amplify: bool,
) -> Result<RcColumnDsResult, &'static str> {
    let geometry = geometry(shape, input.strong_axis)?;
    if !positive(input.fc_mpa) {
        return Err("コンクリートの設計基準強度を確認できません");
    }
    let height_ratio = input.height_ratio.filter(|ratio| positive(*ratio));
    let sigma_over_fc = input
        .max_compression_n
        .filter(|value| nonnegative(*value))
        .map(|value| value / geometry.area_mm2 / input.fc_mpa)
        .filter(|value| nonnegative(*value));
    let stress = |area_mm2: f64, factor: f64| {
        input
            .table_shear_n
            .filter(|q| {
                geometry.table_tension_area_mm2.is_some() && nonnegative(*q) && positive(area_mm2)
            })
            .map(|q| factor * q / area_mm2)
            .filter(|v| nonnegative(*v) && nonnegative(*v / input.fc_mpa))
    };
    let (tau_mpa, elastic_mpa) = match input.shear_section {
        ColumnShearSection::Body => (stress(geometry.bj_mm2(), 1.), None),
        ColumnShearSection::WithWings {
            gross_mm2,
            elastic_mm2,
            ..
        } if gross_mm2 > geometry.area_mm2 => {
            let factor = match input.wing_shear_method {
                RcWingShearMethod::GrossArea => 1.,
                RcWingShearMethod::Amplified => 1.2,
            };
            (
                stress(gross_mm2, factor),
                elastic_mm2.and_then(|a| stress(a, 1.)),
            )
        }
        _ => (None, None),
    };
    let tau_over_fc = tau_mpa.map(|tau| tau / input.fc_mpa);
    let pt_percent = geometry
        .table_tension_area_mm2
        .map(|value| 100.0 * value / geometry.area_mm2);
    let mut reference = None;
    let shear = shear_check(shape, &geometry, input, &mut reference, amplify);
    let shear_demand_absent = !matches!(
        input.shear_conditions.basis,
        ColumnShearBasis::CommonActions
    ) && !input.shear_conditions.tension_in_history
        && reference.is_none()
        && input.shear_actions.is_some_and(|actions| {
            input.table_shear_n == Some(0.0)
                && actions.max_moment_nmm == 0.0
                && actions.max_shear_n == 0.0
                && (!actions.sections.is_empty() || !actions.intervals.is_empty())
                && actions.sections.iter().all(|section| {
                    section.axial_n.is_finite()
                        && section.gravity_shear_n == 0.0
                        && section.total_shear_n == 0.0
                })
                && actions.intervals.iter().all(|interval| {
                    interval.axial_n.into_iter().all(f64::is_finite)
                        && interval.gravity_shear_n == [0.0; 3]
                        && interval.total_shear_n == [0.0; 3]
                })
        });
    let table_rank = |tau: Option<f64>| {
        if sigma_over_fc.is_some_and(|ratio| ratio > 0.55) || tau.is_some_and(|ratio| ratio > 0.15)
        {
            return Some(MemberRank::FD);
        }
        let pt = if input.detailed_bond_confirmed {
            0.
        } else {
            pt_percent?
        };
        Some(rc_column_type(
            height_ratio?,
            sigma_over_fc?,
            pt,
            tau?,
            false,
        ))
    };
    let candidate = table_rank(tau_over_fc);
    let elastic_reference = elastic_mpa.map(|tau_mpa| {
        let tau_over_fc = tau_mpa / input.fc_mpa;
        ElasticShearReference {
            tau_mpa,
            tau_over_fc,
            candidate: table_rank(Some(tau_over_fc)),
        }
    });
    let shear_verified = shear.is_ok_and(RcColumnDsShearCheck::passes);
    let bond_verified = input.bond_confirmed
        || input.detailed_bond_confirmed
        || (!geometry.circular && input.continuous_main_bars_without_hinges && shear_verified);
    let tension = !matches!(
        input.shear_conditions.basis,
        ColumnShearBasis::CommonActions
    ) && (input.shear_conditions.tension_in_history || reference.is_some());
    let tension_reference_rank = reference.filter(|_| tension).and_then(|s| {
        if s.passes() && s.raw.passes() {
            candidate
        } else {
            Some(MemberRank::FD)
        }
    });
    let confirmed = if input.brittle_confirmed
        || tension
        || shear.is_ok_and(|s| !s.passes() || !s.raw.passes())
    {
        Some(MemberRank::FD)
    } else if candidate == Some(MemberRank::FD)
        || ((shear_verified || shear_demand_absent) && bond_verified && input.compression_confirmed)
    {
        candidate
    } else {
        None
    };
    Ok(RcColumnDsResult {
        candidate,
        confirmed,
        shear,
        shear_reference: reference,
        tension_reference_rank,
        shear_demand_absent,
        tau_mpa,
        elastic_reference,
        tau_over_fc,
        sigma_over_fc,
        pt_percent,
    })
}

fn geometry(shape: &SectionShape, strong_axis: bool) -> Result<Geometry, &'static str> {
    let geometry = match shape {
        SectionShape::RcColumnRect { b, d, rebar } => {
            if rebar.is_unset() || rebar.validate(*b, *d).is_err() {
                return Err("矩形RC柱の主筋配置を確認できません");
            }
            let (width, depth, edge, hoop_area) = if strong_axis {
                (*b, *d, RectEdge::Top, rebar.aw_x_mm2())
            } else {
                (*d, *b, RectEdge::Left, rebar.aw_y_mm2())
            };
            let steel = rebar.edge_steel(edge, *b, *d);
            let single_layer = rebar.x.len() == 1 && rebar.y.len() == 1;
            Geometry {
                width_mm: width,
                depth_mm: depth,
                effective_depth_mm: steel.effective_depth_mm,
                area_mm2: b * d,
                table_tension_area_mm2: single_layer.then_some(steel.area_mm2),
                shear_tension_area_mm2: steel.area_mm2,
                hoop_ratio: hoop_area / (width * rebar.hoop.pitch),
                circular: false,
                single_spiral: false,
                single_layer,
            }
        }
        SectionShape::RcColumnCircle { d, rebar } => {
            if rebar.is_unset() || rebar.validate(*d).is_err() {
                return Err("円形RC柱の主筋配置を確認できません");
            }
            let side = rebar.equivalent_square_side_mm(*d);
            let count = rebar.main_count();
            Geometry {
                width_mm: side,
                depth_mm: side,
                effective_depth_mm: rebar.equivalent_effective_depth_mm(*d),
                area_mm2: FRAC_PI_4 * d * d,
                table_tension_area_mm2: count
                    .is_multiple_of(4)
                    .then(|| f64::from(count / 4 + 1) * rebar.main_dia.area_mm2()),
                shear_tension_area_mm2: rebar.total_main_area() / 3.0,
                hoop_ratio: FRAC_PI_4 * rebar.pw(side),
                circular: true,
                single_spiral: rebar.hoop.kind == CircleColumnHoopKind::SingleSpiral,
                single_layer: true,
            }
        }
        _ => return Err("矩形または円形のRC柱断面が必要です"),
    };
    if !positive(geometry.area_mm2)
        || !positive(geometry.bj_mm2())
        || !positive(geometry.shear_tension_area_mm2)
    {
        return Err("柱断面の有効せいまたは鉄筋面積を確認できません");
    }
    Ok(geometry)
}

fn shear_check(
    shape: &SectionShape,
    geometry: &Geometry,
    input: RcColumnDsInput<'_>,
    reference: &mut Option<RcColumnDsShearCheck>,
    amplify: bool,
) -> Result<RcColumnDsShearCheck, &'static str> {
    if !geometry.single_layer {
        return Err("多段配筋の矩形RC柱では耐力用の引張主筋量と有効せいの確認に別途照査が必要です");
    }
    let actions = input
        .shear_actions
        .ok_or("採用した評価点と長期載荷直後の同じ断面の内力を確認できません")?;
    let hoop_yield = input
        .hoop_yield_mpa
        .filter(|value| positive(*value))
        .ok_or("せん断補強筋の設計用降伏強度を確認できません")?;
    if !positive(geometry.hoop_ratio) {
        return Err("せん断補強筋量または間隔を確認できません");
    }
    if geometry.circular {
        if !geometry.single_spiral {
            return Err(
                "円形RC柱の帯筋形式が一重スパイラル筋の適用条件を満たさないため別途照査が必要です",
            );
        }
        if !actions.circular_spiral_applicable {
            return Err("円形RC柱の定着・主筋の適用条件を確認できないため別途照査が必要です");
        }
        if hoop_yield > 345.0 || geometry.hoop_ratio > 0.00418 {
            return Err("円形RC柱の補強筋の強度または補強筋比が自動照査範囲外です");
        }
        if !(21.0..=55.0).contains(&input.fc_mpa) {
            return Err(
                "円形RC柱のコンクリート設計基準強度が自動照査範囲の21〜55 N/mm²を外れています",
            );
        }
    } else if hoop_yield > 490.0 || !(18.0..=60.0).contains(&input.fc_mpa) {
        return Err("矩形RC柱のコンクリートまたはせん断補強筋の強度が自動照査範囲外です");
    }
    if !nonnegative(actions.max_moment_nmm) || !nonnegative(actions.max_shear_n) {
        return Err("実梁面間の曲げモーメントまたはせん断力を確認できません");
    }
    let (resistance, shear_span_ratio) =
        column_resistance(shape, geometry, input, actions, hoop_yield)?;
    let factor = if !amplify {
        1.0
    } else if actions.both_ends_hinged {
        1.10
    } else {
        1.25
    };
    let comparison = !matches!(input.shear_conditions.basis, ColumnShearBasis::Evaluation);
    let mut tension = input.shear_conditions.tension_in_history || resistance.yield_tension;
    let mut governing_axial_n = 0.;
    let mut governing = None;
    let mut raw_governing = None;
    let mut include = |required_n, raw_shear_n, axial_n, section_index, interval_section| {
        let capacity_n = resistance.at(axial_n)?;
        tension |= axial_n < 0.;
        if !positive(capacity_n) || !nonnegative(required_n) || !nonnegative(raw_shear_n) {
            return Err("せん断耐力または設計用せん断力を有限値として求められません");
        }
        let check = RcColumnSectionShearCheck {
            demand_n: required_n,
            capacity_n,
            section_index,
            interval_section,
        };
        check.retain_governing(&mut governing)?;
        if governing == Some(check) {
            governing_axial_n = axial_n;
        }
        RcColumnSectionShearCheck {
            demand_n: raw_shear_n,
            ..check
        }
        .retain_governing(&mut raw_governing)
    };
    for (section_index, section) in actions.sections.iter().enumerate() {
        let required_n = if comparison {
            factor * section.total_shear_n.abs()
        } else {
            section.gravity_shear_n.abs()
                + factor * (section.total_shear_n - section.gravity_shear_n).abs()
        };
        include(
            required_n,
            section.total_shear_n.abs(),
            section.axial_n,
            section_index,
            None,
        )?;
    }
    for (interval_index, interval) in actions.intervals.iter().enumerate() {
        check_interval(
            if comparison {
                RcColumnDsShearInterval {
                    gravity_shear_n: [0.; 3],
                    ..*interval
                }
            } else {
                *interval
            },
            resistance,
            factor,
            |t, required_n, raw_shear_n, axial_n| {
                include(
                    required_n,
                    raw_shear_n,
                    axial_n,
                    interval_index,
                    Some((interval_index, t)),
                )
            },
        )?;
    }
    let result = governing
        .zip(raw_governing)
        .map(|(check, raw)| RcColumnDsShearCheck {
            resistance,
            required_n: check.demand_n,
            capacity_n: check.capacity_n,
            factor,
            shear_span_ratio,
            yield_axial_n: resistance.yield_axial_n,
            wing_capacities_n: resistance
                .wing_zero_n
                .map(|ns| ns.map(|zero| zero + resistance.axial_coefficient * governing_axial_n)),
            section_index: check.section_index,
            interval_section: check.interval_section,
            raw,
        })
        .ok_or("せん断破壊防止を照査する断面力がありません")?;
    if tension
        || matches!(
            input.shear_conditions.basis,
            ColumnShearBasis::CommonActions
        )
    {
        *reference = Some(result);
        return Err(if tension {
            "引張軸力を含むせん断破壊防止は別途照査が必要です"
        } else {
            "同一応力による照合専用です"
        });
    }
    Ok(result)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct ShearResistance {
    zero_axial_n: f64,
    axial_coefficient: f64,
    axial_reference_n: f64,
    yield_axial_n: Option<[f64; 2]>,
    yield_tension: bool,
    wing_zero_n: Option<[f64; 2]>,
    circular: bool,
}

impl ShearResistance {
    #[cfg(test)]
    pub(super) fn constant_for_test(zero_axial_n: f64) -> Self {
        Self {
            zero_axial_n,
            axial_coefficient: 0.,
            axial_reference_n: 1.,
            yield_axial_n: None,
            yield_tension: false,
            wing_zero_n: None,
            circular: false,
        }
    }
    pub(super) fn at(self, axial_n: f64) -> Result<f64, &'static str> {
        if !axial_n.is_finite() {
            return Err("同じ物理断面の軸力を確認できません");
        }

        let axial_n = if self.circular {
            if !within_closed_range(axial_n / self.axial_reference_n, 0.0, 0.10) {
                return Err("円形RC柱の圧縮軸力比が自動照査範囲の0〜0.10を外れています");
            }
            axial_n
        } else if self.wing_zero_n.is_some() {
            axial_n
        } else {
            axial_n.min(0.4 * self.axial_reference_n)
        };
        Ok(self.axial_coefficient.mul_add(axial_n, self.zero_axial_n))
    }
}

fn check_interval(
    interval: RcColumnDsShearInterval,
    resistance: ShearResistance,
    factor: f64,
    mut include: impl FnMut(f64, f64, f64, f64) -> Result<(), &'static str>,
) -> Result<(), &'static str> {
    let [n0, n1, n2] = interval.axial_n;
    let gravity = interval.gravity_shear_n;
    let delta = std::array::from_fn(|i| interval.total_shear_n[i] - gravity[i]);
    const INVALID: &str = "荷重区間内の断面力または検定比の極値を確認できません";
    if !interval
        .axial_n
        .into_iter()
        .chain(gravity)
        .chain(delta)
        .all(f64::is_finite)
    {
        return Err(INVALID);
    }
    let mut include_at = |t| {
        include(
            t,
            polynomial_at(gravity, t).abs() + factor * polynomial_at(delta, t).abs(),
            polynomial_at(interval.total_shear_n, t).abs(),
            polynomial_at(interval.axial_n, t),
        )
    };
    include_at(0.0)?;
    include_at(1.0)?;
    // 検定比を支配しない断面でも、引張や軸力比の適用範囲外を見落とせない。
    if n2 != 0.0 {
        let t = (-0.5 * n1) / n2;
        if 0.0 < t && t < 1.0 {
            include_at(t)?;
        }
    }
    let slope = resistance.axial_coefficient;
    let uncapped = [
        slope.mul_add(n0, resistance.zero_axial_n),
        slope * n1,
        slope * n2,
    ];
    let mut check_stationary = |demand: [f64; 3]| {
        for t in stationary_ratios(demand, uncapped)
            .ok_or(INVALID)?
            .into_iter()
            .flatten()
        {
            if 0.0 < t && t < 1.0 {
                include_at(t)?;
            }
        }
        if !resistance.circular && demand[2] != 0.0 {
            let t = (-0.5 * demand[1]) / demand[2];
            if 0.0 < t && t < 1.0 {
                include_at(t)?;
            }
        }
        Ok(())
    };
    check_stationary(interval.total_shear_n)?;
    // 符号と上限の切り替わる点を丸めて区分すると、支配側を取り違え得る。
    for gravity_sign in [-1.0, 1.0] {
        for delta_sign in [-factor, factor] {
            let demand = std::array::from_fn(|i| gravity_sign * gravity[i] + delta_sign * delta[i]);
            check_stationary(demand)?;
        }
    }
    Ok(())
}

fn polynomial_at([constant, linear, quadratic]: [f64; 3], t: f64) -> f64 {
    quadratic.mul_add(t, linear).mul_add(t, constant)
}

fn stationary_ratios(numerator: [f64; 3], denominator: [f64; 3]) -> Option<[Option<f64>; 2]> {
    let [q0, q1, q2] = normalize_coefficients(numerator)?;
    let [r0, r1, r2] = normalize_coefficients(denominator)?;
    let [c, b, a] = normalize_coefficients([
        q1.mul_add(r0, -q0 * r1),
        2.0 * q2.mul_add(r0, -q0 * r2),
        q2.mul_add(r1, -q1 * r2),
    ])?;
    Some(quadratic_roots(a, b, c))
}

fn normalize_coefficients(values: [f64; 3]) -> Option<[f64; 3]> {
    if !values.into_iter().all(f64::is_finite) {
        return None;
    }
    let scale = values.into_iter().map(f64::abs).fold(0.0, f64::max);
    if scale == 0.0 {
        return Some(values);
    }
    let coefficients = values.map(|value| value / scale);
    values
        .into_iter()
        .zip(coefficients)
        .all(|(value, coefficient)| value == 0.0 || coefficient != 0.0)
        .then_some(coefficients)
}

fn circular_arakawa_min(
    geometry: &Geometry,
    fc_mpa: f64,
    hoop_yield_mpa: f64,
    shear_span_ratio: f64,
) -> Result<f64, &'static str> {
    let pt_percent =
        100.0 * geometry.shear_tension_area_mm2 / (geometry.width_mm * geometry.effective_depth_mm);
    if !positive(pt_percent) || pt_percent > 2.5 {
        return Err("円形RC柱のせん断耐力用引張鉄筋比が算定範囲外です");
    }
    let ku = match geometry.effective_depth_mm {
        depth if depth <= 160.0 => 1.0,
        depth if depth <= 260.0 => 0.83,
        depth if depth <= 270.0 => 0.82,
        depth if depth <= 280.0 => 0.80,
        _ => 0.72,
    };
    let kp = 0.82 * pt_percent.powf(0.23);
    let concrete = 0.092 * ku * kp * (fc_mpa + 18.0) / (shear_span_ratio + 0.12);
    let hoop = 0.85 * (geometry.hoop_ratio * hoop_yield_mpa).sqrt();
    Ok((concrete + hoop) * geometry.bj_mm2())
}

fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

fn nonnegative(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

fn within_closed_range(value: f64, lower: f64, upper: f64) -> bool {
    value.is_finite()
        && (value >= lower || lower - value <= 8.0 * f64::EPSILON * lower)
        && (value <= upper || value - upper <= 8.0 * f64::EPSILON * upper)
}
