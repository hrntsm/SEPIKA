//! RC梁・矩形柱・円形柱の終局検定ドライバ。
//!
//! - [`UltimateCheck`] — 1 部材分の終局検定結果。
//! - [`collect_rc_ultimate_checks`] — モデルの RC梁・矩形柱・円形柱を一括検定する。

use std::cell::OnceCell;
use std::collections::HashMap;

use num_rational::BigRational;
use num_traits::ToPrimitive;

use crate::material_strength::shear_rebar_category_issue;
use crate::member_design_check::combine_incomplete_reasons;
use crate::rc::{beam_supports_slab, rc_member_clear_span, RcClearSpanError};
use crate::MemberKind;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, NodeId, SectionId};
use sepika_core::material_grade::standard_deformed_rebar_strength;
use sepika_core::model::{
    Constraint, ElementData, ElementKind, EndCondition, Material, MemberPosition, Model, Section,
};
use sepika_core::rc_rebar_geom::RectEdge;
use sepika_core::section_shape::{RebarSize, SectionShape};
use sepika_section::rc_capacity::{rc_mu_simple, RcCapacityInput};

use super::options::{
    MemberDemand, StaticBeamBending, StaticBeamHingeMechanism, UltimateDemandMode,
    UltimateShearOptions,
};
use super::rc_axial::{
    check_confirmed_column_axial, confirmed_column_axial_capacity, rc_column_axial_ultimate,
    RcAxialUltimate, RcColumnAxialCheck,
};
use super::rc_beam_hinge_shear::{self, RcUltimateBeamHingeShearChecks, BOND_HINGE_CONFLICT};
use super::rc_bond::{
    RcUltimateBeamBondChecks, RcUltimateBeamBondDirectionCheck, RcUltimateBeamBondDirectionDemand,
    RcUltimateBeamBondSection, RcUltimateBeamBondTensionSide, RcUltimateBondAxis,
    RcUltimateBondDemand, RcUltimateBondInput, RcUltimateBondRow, RcUltimateBondStress,
};
use super::rc_props::{rc_bar_props, RcBarProps, RcDirection};
use super::rc_strength::{biaxial_margin, column_mu, member_shear_strength};

const BEAM_SHEAR_UPPER_BOUND_UNVERIFIED: &str =
    "ultimate_beam_hinge_shear_upper_bound_unverified: 保証設計の要求せん断力を過小評価しない曲げ耐力側の強度・係数を確認できません";

/// 一つの検定位置の曲げ・せん断・軸耐力。梁の Mu は引張側を選んだ参考値。
#[derive(Clone, Debug)]
pub struct RcUltimateSectionCheck {
    pub position: MemberPosition,
    pub section: SectionId,
    /// 引張正の [N, Qy, Qz, Mx, My, Mz] [N, N·mm]。
    pub forces: [f64; 6],
    /// 強軸の曲げ終局耐力 [N·mm]。
    pub mu_nmm: f64,
    /// 内法区間の確定総応答による強軸の終局せん断耐力 [N]。
    pub qsu_n: f64,
    /// 配筋が一様でなく、強軸・弱軸の断面耐力を部材の適否に使えない場合に true。
    pub shear_reference_only: bool,
    /// 同じ内法区間による弱軸の終局せん断耐力 [N]。
    pub weak_qsu_n: Option<f64>,
    pub biaxial_bending_margin: Option<f64>,
    pub axial: Option<RcAxialUltimate>,
}

/// 1 部材分の終局検定結果。材軸ねじりとそれを含む組合せは対象外。
/// 未検定で算定条件を確認できない値は NaN とする。
#[derive(Clone, Debug)]
pub struct UltimateCheck {
    /// 端部断面指定時のi端・中央・j端の順の結果。指定なし・位置未確認では空。
    pub sections: Vec<RcUltimateSectionCheck>,
    /// 部材 ID。
    pub elem: ElemId,
    /// 部材種別（梁/柱）。
    pub kind: MemberKind,
    /// 曲げ終局強度 Mu [N·mm]。RC梁は適用未確認の参考値で、方向と理由は `detail` に示す。
    pub mu: f64,
    /// 比較用せん断需要 [N]。静的RC柱は Qmu（上限強度倍率·(Mu_i+Mu_j)/内法）、確定総応答は |Qtotal|。
    /// 静的RC梁および数値の表現範囲を超える静的RC柱の需要は未算定のため NaN。
    pub qmu: f64,
    /// 終局せん断強度 Qsu [N]。算定条件を確認できない場合は、他項目の不適合にかかわらず NaN。
    pub qsu: f64,
    /// 弱軸単独の確定総せん断需要と終局せん断耐力 [N]。弱軸を算定できる場合だけ需要・耐力の順で返す。
    pub weak_shear_n: Option<(f64, f64)>,
    /// 確認できた組のうち付着余裕度が最小の応力度と許容値 [N/mm²]。他の組の未算定時も保持する。
    /// 無効、併用条件の不整合、または算定できる組がない場合は None。
    pub bond_stress: Option<RcUltimateBondStress>,
    /// 付着応力度の未算定理由。一部を算定できる場合や独立した不適合がある場合も保持する。
    pub bond_unchecked_reason: Option<String>,
    /// 方向別入力に対する非降伏RC梁の照査。付着無効または方向別入力なしでは None。
    pub beam_bond: Option<RcUltimateBeamBondChecks>,
    /// 曲げ降伏梁の段別付着照査。二段目に打切りがある場合は鉄筋別の内訳を含む。
    pub beam_through_bond: Option<super::RcUltimateBeamThroughBondCheck>,
    /// 両端曲げ降伏の方向別せん断需要。入力なしは None。従来の需要・耐力・適否には反映しない。
    pub beam_hinge_shear: Option<RcUltimateBeamHingeShearChecks>,
    /// 応力度とは独立したカットオフ筋の必要延長の適否。対象外または適否未確認は None。
    /// 個別に確認できた延長不足は Some(false)。方向別照査では全対象の適否を確認した場合だけ Some(true)。
    pub bond_development_length_ok: Option<bool>,
    /// 照査入力でカットオフ筋なしを確認できた場合だけ true。
    pub bond_cutoff_absent: bool,
    /// 確定総応答の強軸せん断余裕度。耐力が算定済みで需要が 0 の場合は無限大。
    /// 未算定値は、他項目の不適合にかかわらず NaN。
    pub shear_margin: f64,
    /// 確定総応答の弱軸単独のせん断余裕度。`biaxial_shear` が有効で弱軸を算定できる場合に返す。
    pub weak_shear_margin: Option<f64>,
    /// 柱の二軸曲げ余裕度。`biaxial_bending` が有効で算定条件を確認できる場合に返す。
    /// `1/((Mmx/Mux)^2+(Mmy/Muy)^2)^(1/2)`。設計用曲げ需要が 0 なら `f64::INFINITY`。
    pub biaxial_bending_margin: Option<f64>,
    /// 付着余裕度 Kfb/τD。算定済み需要が 0 の場合、または通常の検定結果で付着が無効なら無限大。
    /// 未算定は NaN。部材の検定を開始できない場合は、付着が無効でも NaN。
    pub bond_margin: f64,
    /// 算定できた柱の軸終局耐力。静的・両端ヒンジ略算では参考値。
    pub axial: Option<RcAxialUltimate>,
    /// 確定総応答による柱の軸終局照査。未算定は Err とその理由、対象外は None。
    pub axial_check: Option<Result<RcColumnAxialCheck, String>>,
    /// 対象範囲内の有効な照査がすべて成立した場合だけ true。部材全体の適合を示さない。
    pub ok: bool,
    /// 部材・重力用途・組合せを付記した未検定理由。採用した方式で NG の部材では `None`。
    pub unchecked_reason: Option<String>,
    /// 根拠（表示用）。
    pub basis: String,
    /// 詳細（表示用）。
    pub detail: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum BondFinding {
    Passed,
    Failed,
    Omitted,
}

impl BondFinding {
    pub fn priority(self) -> u8 {
        u8::from(self == Self::Failed)
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Passed => "別途照査で適合",
            Self::Failed => "別途照査で不適合",
            Self::Omitted => "省略",
        }
    }
}

/// 大地震時の付着照査による部材種別と保有水平耐力の採用条件。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RcBondAdoption {
    /// 付着による制約なし。他の照査は別途必要。
    Confirmed,
    /// 未確認の理由。影響する部材種別とQuを保留する。
    Pending(String),
    /// 不適合の理由。設計上FDとし、破壊時点が未確認のため影響するQuを保留する。
    Failed(String),
}

impl UltimateCheck {
    pub fn diagnostics(&self) -> Vec<sepika_core::diagnostic::Diagnostic> {
        use sepika_core::diagnostic::Diagnostic;
        let mut rows = Vec::new();
        if let Some(reason) = &self.unchecked_reason {
            rows.push(Diagnostic::warning("D07039", reason).member(self.elem));
        } else if !self.ok {
            rows.push(
                Diagnostic::warning("D07040", format!("終局検定が不適合です。{}", self.basis))
                    .member(self.elem),
            );
        }
        if let Some(reason) = &self.bond_unchecked_reason {
            rows.push(Diagnostic::warning("D07041", reason).member(self.elem));
        }
        if let Some(bond) = &self.beam_through_bond {
            if bond.cutoff.as_ref().is_some_and(|c| c.outer_cutoff) {
                rows.push(
                    Diagnostic::warning("D07033", super::rc_beam_cutoff::OUTER_CUTOFF_CAUTION)
                        .member(self.elem)
                        .at(format!("i端内法面から {} mm", bond.distance_from_i_face_mm)),
                );
            }
        }
        rows
    }
    /// 未検定と NG の部材数。未検定の部材を NG に含めない。
    pub fn counts(checks: &[Self]) -> (usize, usize) {
        let unchecked = checks
            .iter()
            .filter(|c| c.unchecked_reason.is_some())
            .count();
        let ng = checks
            .iter()
            .filter(|c| !c.ok && c.unchecked_reason.is_none())
            .count();
        (unchecked, ng)
    }

    /// 入力した照査範囲の付着の適否を返す。他の未算定や不適合から独立して判定する。
    pub fn bond_adoption(&self) -> RcBondAdoption {
        RcBondAdoption::from_checks(
            self.bond_stress.map(|_| self.bond_margin),
            self.bond_unchecked_reason.as_deref(),
            self.bond_cutoff_absent,
            self.bond_development_length_ok,
        )
    }
}

impl RcBondAdoption {
    /// 柱・梁・非降伏梁の照査結果を設計採用の可否に統合する。
    pub fn decide_design(
        column: Option<Self>,
        beam: Option<Result<super::RcUltimateBeamThroughBondCheck, &str>>,
        elastic: Option<super::RcBeamBondSummary>,
        external: Option<(BondFinding, String)>,
        enabled: bool,
        has_records: bool,
    ) -> Self {
        Self::resolve(
            column,
            Self::from_beam_check(beam),
            elastic.map(|summary| summary.bond_adoption()),
            external,
            enabled,
            has_records,
        )
    }

    fn from_beam_check(
        check: Option<Result<super::RcUltimateBeamThroughBondCheck, &str>>,
    ) -> Option<Self> {
        Some(match check? {
            Ok(value) => value.bond_adoption(),
            Err(reason) => Self::Pending(reason.to_owned()),
        })
    }

    fn resolve(
        column: Option<Self>,
        beam: Option<Self>,
        elastic: Option<Self>,
        external: Option<(BondFinding, String)>,
        enabled: bool,
        has_records: bool,
    ) -> Self {
        for check in [&column, &beam, &elastic] {
            if let Some(Self::Failed(reason)) = check {
                return Self::Failed(reason.clone());
            }
        }
        if let Some((finding, reason)) = external {
            return if finding == BondFinding::Failed {
                Self::Failed(reason)
            } else {
                Self::Confirmed
            };
        }
        if let Some(check) = column {
            return check;
        }
        if let Some(check) = beam.or(elastic) {
            return if enabled {
                check
            } else {
                Self::Pending("梁の付着照査が無効です".into())
            };
        }
        let reason = if has_records {
            "配筋・計算条件または根拠が確認時と一致しません。再確認が必要です"
        } else if !enabled {
            "付着照査が無効で、別途照査・省略の根拠なし"
        } else {
            "付着応力度・カットオフ筋の有無と必要延長が未確認"
        };
        Self::Pending(reason.into())
    }

    pub(super) fn from_checks(
        margin: Option<f64>,
        reason: Option<&str>,
        cutoff_absent: bool,
        length_ok: Option<bool>,
    ) -> Self {
        if let Some(reason) = combine_incomplete_reasons(
            margin
                .is_some_and(|m| m < 1.0)
                .then(|| "付着余裕度が1未満".into()),
            (length_ok == Some(false)).then_some("カットオフ筋の必要延長不足"),
        ) {
            return RcBondAdoption::Failed(reason);
        }
        if let Some(reason) = reason {
            return RcBondAdoption::Pending(reason.to_owned());
        }
        if margin.is_none_or(f64::is_nan) {
            return RcBondAdoption::Pending("付着照査が無効または応力度が未算定".into());
        }
        if !cutoff_absent && length_ok.is_none() {
            return RcBondAdoption::Pending("カットオフ筋の有無・必要延長が未確認".into());
        }
        RcBondAdoption::Confirmed
    }
}

/// `mz > 0` は下端引張、`mz < 0` は上端引張。柱と確定総応答の `mz == 0` は
/// 上下の引張鉄筋量 `at` が小さい側を使う。
fn strong_tension_is_top(shape: &SectionShape, mz: f64) -> bool {
    if mz < 0.0 {
        return true;
    }
    if mz > 0.0 {
        return false;
    }
    let at_top = rc_bar_props(shape, RcDirection::Strong, true).map(|p| p.at);
    let at_bottom = rc_bar_props(shape, RcDirection::Strong, false).map(|p| p.at);
    match (at_top, at_bottom) {
        (Some(t), Some(b)) => t < b,
        (Some(_), None) => true,
        _ => false,
    }
}

fn static_hinge_shear(
    [i_nmm, j_nmm]: [f64; 2],
    factor: f64,
    span_mm: f64,
    axis: &str,
) -> Result<f64, String> {
    if i_nmm == 0.0 && j_nmm == 0.0 {
        return Ok(0.0);
    }
    if !i_nmm.is_finite() || !j_nmm.is_finite() {
        return Err(format!(
            "ultimate_hinge_shear_mu_nonfinite: {axis}の曲げ終局耐力 Mu が非有限のためヒンジせん断需要を算定できません"
        ));
    }
    // 端別の耐力和や倍率との積だけが表現範囲を超える場合も、除算後に一度だけ丸める。
    let exact = |v| BigRational::from_float(v).unwrap();
    let shear_n = ((exact(i_nmm) + exact(j_nmm)) * exact(factor) / exact(span_mm))
        .to_f64()
        .unwrap();
    if !shear_n.is_finite() {
        Err(format!(
            "ultimate_hinge_shear_overflow: {axis}のヒンジせん断需要が数値の表現上限を超えます"
        ))
    } else if shear_n == 0.0 {
        Err(format!(
            "ultimate_hinge_shear_underflow: {axis}の正のヒンジせん断需要が数値の表現範囲を下回り、丸めで 0 N になります"
        ))
    } else {
        Ok(shear_n)
    }
}

fn unchecked_member(elem: ElemId, kind: MemberKind, reason: &str) -> UltimateCheck {
    UltimateCheck {
        sections: Vec::new(),
        elem,
        kind,
        mu: f64::NAN,
        qmu: f64::NAN,
        qsu: f64::NAN,
        weak_shear_n: None,
        bond_stress: None,
        bond_unchecked_reason: None,
        beam_bond: None,
        beam_through_bond: None,
        beam_hinge_shear: None,
        bond_development_length_ok: None,
        bond_cutoff_absent: false,
        shear_margin: f64::NAN,
        weak_shear_margin: None,
        biaxial_bending_margin: None,
        bond_margin: f64::NAN,
        axial: None,
        axial_check: None,
        ok: false,
        unchecked_reason: Some(reason.into()),
        basis: match kind {
            MemberKind::Column => "RC柱 終局検定",
            _ => "RC梁 終局検定",
        }
        .into(),
        detail: reason.into(),
    }
}

#[test]
fn counts_distinguish_unchecked_members_from_failed_checks() {
    let unchecked = unchecked_member(ElemId(0), MemberKind::Column, "未検定");
    let mut failed = unchecked.clone();
    failed.unchecked_reason = None;
    let mut checked = failed.clone();
    checked.ok = true;
    assert_eq!(UltimateCheck::counts(&[unchecked, failed, checked]), (1, 1));
}

fn apply_column_axial_check(
    check: &mut UltimateCheck,
    capacity: Result<RcAxialUltimate, String>,
    range_n: Option<[f64; 2]>,
) {
    check.axial = capacity.as_ref().ok().copied();
    let axial = capacity.and_then(|capacity| check_confirmed_column_axial(capacity, range_n));
    match &axial {
        Ok(axial) => {
            let status = if axial.is_ok() { "OK" } else { "NG" };
            check.detail.push_str(&format!(
                "。軸終局照査 {status}（圧縮 {:.3} / {:.3} kN、引張 {:.3} / {:.3} kN、圧縮正）",
                axial.compression_n / 1000.0,
                axial.capacity.nuc / 1000.0,
                axial.tension_n / 1000.0,
                axial.capacity.nut / 1000.0,
            ));
            if !axial.is_ok() {
                check.ok = false;
                check.unchecked_reason = None;
            }
        }
        Err(reason) => {
            let reason = format!("軸終局照査は未算定（{reason}）");
            check.detail.push_str(&format!("。{reason}"));
            if check.ok || check.unchecked_reason.is_some() {
                check.ok = false;
                check.unchecked_reason =
                    combine_incomplete_reasons(check.unchecked_reason.take(), Some(&reason));
            }
        }
    }
    check.axial_check = Some(axial);
}

fn node_connection_counts(model: &Model) -> HashMap<NodeId, usize> {
    let mut counts = HashMap::new();
    let mut add = |id: NodeId| {
        *counts.entry(id).or_insert(0) += 1;
    };
    for node in model.elements.iter().flat_map(|elem| &elem.nodes) {
        add(*node);
    }
    // 解析用の壁要素が未展開のモデルでも、壁版の取り付く節点を自由端に分類しない。
    for node in model
        .wall_plates
        .iter()
        .filter_map(|plate| plate.boundary_nodes(model))
        .flatten()
    {
        add(node);
    }
    for constraint in &model.constraints {
        match constraint {
            Constraint::RigidDiaphragm { master, slaves, .. }
            | Constraint::RigidLink { master, slaves, .. } => {
                add(*master);
                slaves.iter().copied().for_each(&mut add);
            }
            Constraint::Mpc { master, terms, .. } => {
                add(*master);
                terms.iter().for_each(|(node, _, _)| add(*node));
            }
        }
    }
    counts
}

fn static_beam_support_reason(
    elem: &ElementData,
    model: &Model,
    connection_counts: &HashMap<NodeId, usize>,
) -> Option<String> {
    if !matches!(elem.kind, ElementKind::Beam) {
        return Some(
            "ultimate_beam_hinge_support_unverified: 強軸曲げを伝達する梁要素を確認できません"
                .into(),
        );
    }
    let rotational_dofs = [Dof::Rx, Dof::Ry, Dof::Rz];
    let mut unverified_end = None;
    for (index, end) in ["i端", "j端"].into_iter().enumerate() {
        let condition = elem.end_cond[index];
        if matches!(
            condition,
            EndCondition::Pinned | EndCondition::SemiRigid { k_theta: 0.0 }
        ) {
            return Some(format!(
                "ultimate_beam_hinge_end_released: {end}の強軸曲げを解放しているため、両端ヒンジ略算の適用外です"
            ));
        }
        let Some(node) = elem.nodes.get(index).and_then(|id| model.node(*id)) else {
            unverified_end.get_or_insert(end);
            continue;
        };
        if condition == EndCondition::Fixed
            && rotational_dofs
                .into_iter()
                .all(|dof| node.restraint.is_fixed(dof))
        {
            continue;
        }
        let unattached = connection_counts.get(&node.id) == Some(&1);
        let all_rotations_free = rotational_dofs
            .into_iter()
            .all(|dof| !node.restraint.is_fixed(dof))
            && node
                .support_spring
                .is_none_or(|spring| spring[3..].iter().all(|k| *k == 0.0));
        let free = node.restraint == Dof6Mask::FREE
            && node.support_spring.is_none_or(|spring| spring == [0.0; 6]);
        if unattached && (free || (all_rotations_free && elem.end_offsets_mm[index] == [0.0; 3])) {
            let (code, support) = if free {
                ("ultimate_beam_hinge_free_end", "自由端")
            } else {
                ("ultimate_beam_hinge_end_released", "回転自由な支点")
            };
            return Some(format!(
                "{code}: {end}が{support}で強軸曲げを支持先に伝達できないため、両端ヒンジ略算の適用外です"
            ));
        }
        unverified_end.get_or_insert(end);
    }
    unverified_end.map(|end| {
        format!("ultimate_beam_hinge_support_unverified: {end}の支持・接合による強軸曲げ伝達を確認できません")
    })
}

fn beam_mu_direction_detail(p: &RcBarProps, location: &str) -> String {
    let side = if p.top_bar {
        "上端引張"
    } else {
        "下端引張"
    };
    if p.at <= 0.0 {
        return format!("{location}{side}: 引張主筋がありません");
    }
    let pt = 100.0 * (p.at / p.b_dir) / p.d_eff;
    let ratio = if pt >= 2.0 {
        "、表示定義で2%以上です"
    } else {
        ""
    };
    format!(
        "{location}{side}: a_t/(b d)={pt:.4}%{ratio}、圧縮幅/有効せい={:.3}",
        p.b_dir / p.d_eff
    )
}

fn beam_mu_applicability_reason(
    mat: &Material,
    fc: f64,
    main_rebar: &Material,
    sigma_y: f64,
    demand: MemberDemand,
) -> String {
    let mut details = vec![format!(
        "Fc={fc} N/mm²、主筋 {}（fy={sigma_y} N/mm²）",
        main_rebar.name
    )];
    if fc < 18.0 {
        details.push("Fcが通常域の目安18 N/mm²を下回ります".into());
    }
    let grade = main_rebar.name.trim();
    if sigma_y > 490.0 {
        details.push("主筋強度が原典記載のSD490級を超えます".into());
    } else if standard_deformed_rebar_strength(grade) != Some(sigma_y) {
        details.push("材料名とfyから原典の通常域に該当する主筋材種を確認できません".into());
    }
    if !mat.is_standard_concrete() {
        details.push("普通コンクリートを確認できません".into());
    }
    if demand.n_axial != 0.0 || demand.my != 0.0 {
        details.push("軸力または弱軸曲げを含む断面の略算適用を確認できません".into());
    }
    details.push(
        "圧縮幅の適否と、圧縮コンクリートの破壊に先行する引張主筋の降伏を確認できません".into(),
    );
    format!(
        "ultimate_beam_mu_applicability_unverified: {}",
        details.join("。")
    )
}

fn clear_span_mm(
    model: &Model,
    elem: &ElementData,
    adjacency: &OnceCell<NodeAdjacency>,
) -> Result<f64, String> {
    if model.has_member_end_sections(elem) && model.is_general_rc_girder(elem) {
        let adjacency = adjacency.get_or_init(|| NodeAdjacency::primary_frame(model));
        return sepika_core::face_distance::rc_girder_faces_mm(model, elem, adjacency)
            .map(|[i, j]| j - i)
            .ok_or_else(|| {
                "ultimate_clear_span_uncomputed: RC大梁の実柱面間の内法を確認できません".into()
            });
    }
    rc_member_clear_span(elem, model).map_err(|error| {
        let code = match error {
            RcClearSpanError::Uncomputed(_) => "ultimate_clear_span_uncomputed",
            RcClearSpanError::Invalid(_) => "ultimate_clear_span_invalid",
        };
        format!("{code}: {error}")
    })
}

struct SectionInput<'a> {
    sec: &'a Section,
    mat: &'a Material,
    section_check: Option<&'a mut RcUltimateSectionCheck>,
    position_dependent: bool,
    clear_span_mm: Result<f64, String>,
}

fn direct_shear_actions(
    demand: &MemberDemand,
) -> Option<sepika_section::rc_capacity::RcUltimateShearActions> {
    Some(sepika_section::rc_capacity::RcUltimateShearActions {
        axial_range_n: [demand.min_axial_for_shear_n?, demand.n_axial],
        max_mq: [
            (demand.mz.abs(), demand.shear?.abs()),
            (demand.my.abs(), demand.shear_weak?.abs()),
        ],
    })
}

/// 非対象断面は `Ok(None)`。検定結果を確定できない断面・材料の不備は部材 ID 付きで `Err`。
/// せん断補強筋の不備はせん断を未算定とし、確認済みの独立した照査結果を保持する。
fn check_member(
    elem: &ElementData,
    SectionInput {
        sec,
        mat,
        section_check,
        position_dependent,
        clear_span_mm: l_clear,
    }: SectionInput<'_>,
    model: &Model,
    connection_counts: &HashMap<NodeId, usize>,
    demand: MemberDemand,
    cutoff: Option<&super::RcBeamCutoffBond>,
    opts: &UltimateShearOptions,
) -> Result<Option<UltimateCheck>, String> {
    let position = section_check.as_ref().map(|s| s.position);
    let Some(shape) = sec.shape.as_ref() else {
        return Ok(None);
    };
    let (b, d, kind) = match shape {
        SectionShape::RcBeamRect { b, d, .. } => (*b, *d, MemberKind::Girder),
        SectionShape::RcColumnRect { b, d, .. } => (*b, *d, MemberKind::Column),
        SectionShape::RcColumnCircle { d, .. } => (*d, *d, MemberKind::Column),
        _ => return Ok(None),
    };
    let shear_symbol = "Qsu";
    let bond_detail = |stress: Option<RcUltimateBondStress>| {
        if !opts.include_bond {
            "τD=無効, Kfb=無効, 付着余裕度=無効".into()
        } else if let Some(stress) = stress {
            stress.detail()
        } else {
            "τD=未算定, Kfb=未算定, 付着余裕度=未算定".into()
        }
    };
    let unavailable_bond_detail = || bond_detail(None);
    let unchecked_without_bond_values = |reason: &str| {
        let mut check = unchecked_member(elem.id, kind, reason);
        check.bond_unchecked_reason = opts.include_bond.then(|| reason.to_owned());
        check
            .detail
            .push_str(&format!("。{}", unavailable_bond_detail()));
        check
    };
    let main_rebar = model.element_rebar_material(elem);
    let main_rebar_issue = crate::material_strength::main_rebar_category_issue(main_rebar)
        .map(|reason| format!("部材 ID {}（断面「{}」）の{reason}", elem.id.0, sec.name));
    let shear_rebar = model.element_shear_rebar_material(elem);
    let shear_category_issue = shear_rebar_category_issue(sec, shear_rebar)
        .map(|reason| format!("部材 ID {}: {reason}", elem.id.0));
    let shear_rebar = shear_rebar.filter(|_| shear_category_issue.is_none());
    let shear_rebar_issue = shear_category_issue.or_else(|| {
        shear_rebar
            .and_then(|material| {
                sepika_core::material_grade::shear_rebar_fy_issue(material).or_else(|| {
                    sepika_core::material_grade::shear_rebar_material_issue(Some(material))
                })
            })
            .or_else(|| shape.validate_rebar_size_materials(None, shear_rebar).err())
            .map(|reason| format!("部材 ID {}（断面「{}」）の{reason}", elem.id.0, sec.name))
    });
    let shear_pitch_issue = match shape {
        SectionShape::RcBeamRect { rebar, .. }
            if rebar.aw_mm2() > 0.0 && !rebar.stirrup.pitch.is_finite() =>
        {
            Some("ultimate_beam_stirrup_pitch_nonfinite: あばら筋間隔が非有限です。断面のあばら筋間隔を確認してください".to_owned())
        }
        _ => None,
    };
    let member_incompleteness = |reason: &str| {
        let reason = main_rebar_issue
            .as_ref()
            .map_or_else(|| reason.to_owned(), |issue| format!("{issue}。{reason}"));
        [&shear_pitch_issue, &shear_rebar_issue]
            .into_iter()
            .flatten()
            .fold(reason, |reason, issue| format!("{reason}。{issue}"))
    };
    let unchecked = |reason: &str| {
        let reason = member_incompleteness(reason);
        Ok(Some(unchecked_without_bond_values(&reason)))
    };
    if [b, d].into_iter().any(|v| !v.is_finite() || v <= 0.0) {
        return Err(format!(
            "部材 ID {} の Fc または断面寸法が不正です",
            elem.id.0
        ));
    }
    let fc = mat.fc.unwrap_or(f64::NAN);
    let concrete_type_issue = (mat.category != sepika_core::model::MaterialCategory::Concrete)
        .then(|| {
            format!(
                "部材 ID {} の断面主材料に「コンクリート」区分を割り当ててください",
                elem.id.0
            )
        });
    let concrete_error = match mat.fc {
        None => Some(format!(
            "部材 ID {} のコンクリート強度 Fc が未設定です",
            elem.id.0
        )),
        Some(_) if !fc.is_finite() || fc <= 0.0 => Some(format!(
            "部材 ID {} の Fc または断面寸法が不正です",
            elem.id.0
        )),
        Some(_) => None,
    };
    if let Err(reason) =
        shape.validate_rebar_size_materials(main_rebar.filter(|_| main_rebar_issue.is_none()), None)
    {
        if main_rebar_issue.is_some() || shear_rebar_issue.is_some() {
            return unchecked(&reason);
        }
        return Err(format!("部材 ID {} の{reason}", elem.id.0));
    }
    let main_rebar_strength =
        main_rebar
            .filter(|_| main_rebar_issue.is_none())
            .and_then(|material| {
                sepika_core::material_grade::rebar_yield_strength(Some(material))
                    .filter(|fy| fy.is_finite())
                    .map(|fy| (material, fy))
            });
    let main_rebar_strength_error = (main_rebar_issue.is_none() && main_rebar_strength.is_none())
        .then(|| format!("部材 ID {} の主筋の降伏強度を解決できません", elem.id.0));
    let sigma_y = main_rebar_strength.map(|(_, fy)| fy);
    let invalid_rebar = || {
        format!(
            "部材 ID {} の配筋形状が不正または有効せいが 0 以下です",
            elem.id.0
        )
    };
    let static_beam_rebar = match (shape, demand.mode) {
        (SectionShape::RcBeamRect { rebar, .. }, UltimateDemandMode::StaticHinge) => Some(rebar),
        _ => None,
    };
    let is_beam = matches!(shape, SectionShape::RcBeamRect { .. });
    let whole_beam_shear = (is_beam && demand.mode == UltimateDemandMode::ConfirmedTotal)
        .then_some(demand.rc_beam_ultimate_shear)
        .flatten();
    let supports_slab = || beam_supports_slab(model, elem);
    let representation_issue = REPRESENTATION_ISSUE;
    let check_bond_input = |mut input: RcUltimateBondInput,
                            section: Option<RcUltimateBeamBondSection>,
                            shared_side: bool,
                            row: Option<RcUltimateBondRow>| {
        let l_clear = *l_clear
            .as_ref()
            .map_err(|_| "付着照査の内法長さを確認できません")?;
        if position_dependent
            && !is_beam
            && row.is_none()
            && matches!(input.bar, super::RcUltimateBondBar::Through { .. })
        {
            return Err(representation_issue);
        }
        let shape = if is_beam && model.has_member_end_sections(elem) {
            let x_mm = section
                .map(|s| s.distance_from_i_face_mm)
                .or_else(|| row.map(|r| r.distance_from_i_face_mm))
                .ok_or("端部配筋を指定したRC梁の付着照査には検定断面の位置が必要です")?;
            crate::rc::bond::bond_beam_shape(model, elem, l_clear, x_mm)?
        } else {
            shape
        };
        let one_layer = match shape {
            SectionShape::RcBeamRect { rebar, .. } => {
                if matches!(input.axis, RcUltimateBondAxis::Weak) {
                    return Err("RC梁の付着照査は強軸方向に限ります");
                }
                rebar.top.len() == 1 && rebar.bottom.len() == 1
            }
            SectionShape::RcColumnRect { rebar, .. } => rebar.x.len() == 1 && rebar.y.len() == 1,
            _ => return Err("終局付着は矩形断面のRC梁・柱に限ります"),
        };
        if !one_layer {
            return Err("この付着入力による終局付着は一段配筋に限ります");
        }
        let direction = match input.axis {
            RcUltimateBondAxis::Strong => RcDirection::Strong,
            RcUltimateBondAxis::Weak => RcDirection::Weak,
        };
        if let Some(section) = section {
            section.check_lengths(l_clear, input.bar)?;
        }
        if let Some(row) = row {
            row.check_location(input, section, l_clear)?;
        }
        let props = rc_bar_props(
            shape,
            direction,
            row.map_or_else(
                || section.is_none_or(|s| s.tension_side == RcUltimateBeamBondTensionSide::Top),
                |row| row.edge == RectEdge::Top,
            ),
        )
        .ok_or("付着照査の検討方向の配筋を確認できません")?;
        let matches_depth = |depth: f64| (input.effective_depth_mm - depth).abs() <= depth * 1e-9;
        let depth_mismatch = "付着照査の有効せいが検討方向の配筋と一致しません";
        if !matches_depth(props.d_eff) {
            return Err(depth_mismatch);
        }
        let zero_moment = section.filter(|s| s.long_term_mz_nmm == 0.0 && s.lateral_mz_nmm == 0.0);
        let opposite_at_zero_moment = zero_moment
            .filter(|_| props.n_tension > 0)
            .and_then(|s| {
                rc_bar_props(
                    shape,
                    direction,
                    s.tension_side == RcUltimateBeamBondTensionSide::Bottom,
                )
            })
            .filter(|other| other.n_tension > 0 && matches_depth(other.d_eff));
        let (model_depth_mm, model_tension_count) = if section.is_some() || row.is_some() {
            opposite_at_zero_moment.map_or((props.d_eff, props.n_tension), |other| {
                (
                    props.d_eff.max(other.d_eff),
                    props.n_tension.min(other.n_tension),
                )
            })
        } else {
            let opposite = rc_bar_props(shape, direction, false)
                .filter(|other| matches_depth(other.d_eff))
                .ok_or(depth_mismatch)?;
            (
                props.d_eff.max(opposite.d_eff),
                props.n_tension.min(opposite.n_tension),
            )
        };
        if (input.clear_span_mm() - l_clear).abs() > l_clear * 1e-9 {
            return Err("付着照査の内法長さが部材の内法長さと一致しません");
        }
        if input.bar_designation_mm != props.main_dia.designation_or_diameter_mm() {
            return Err("付着照査の鉄筋呼び名がモデルと一致しません");
        }
        let through_compatible = || {
            if !is_beam || !model.has_member_end_sections(elem) {
                return Ok(());
            }
            let counts = crate::rc::bond::through_counts(model, elem)?;
            let common = counts[usize::from(!props.top_bar)]
                .first()
                .copied()
                .unwrap_or_default();
            if row.map_or(props.n_tension as usize, |r| r.through_count) > common as usize {
                return Err("通し筋の径または本数がほかの断面の配筋と整合しません");
            }
            Ok(())
        };
        if row.is_none() && matches!(input.bar, super::RcUltimateBondBar::Through { .. }) {
            through_compatible()?;
        }
        let groups = row.map_or(Ok(()), |row| {
            row.check_groups(props.n_tension)?;
            through_compatible()?;
            if zero_moment.is_some() && opposite_at_zero_moment.is_none_or(|other| other.n_tension < 2) {
                return Err("曲げがともにゼロのため、両側の主筋が各2本以上で有効せいが一致することを確認してください");
            }
            Ok(())
        });
        let plane_issue = row.and_then(|row| {
            let plane = groups.and_then(|()| row.check_plane(input.confinement, props));
            input.confinement = plane.ok();
            plane.err()
        });
        let mut check = input.check(fc, mat.concrete_class, model_depth_mm)?;
        if let Some(row) = row {
            check.cutoff_absent = false;
            if let Err(reason) = groups {
                check.stress = Err(reason);
                check.development_length_ok = check
                    .development_length_ok
                    .filter(|&ok| !ok && row.has_cutoff(props.n_tension));
                check.length_unchecked_reason = Some(reason);
                check.through_tension_side_confirmed = None;
                return Ok(check);
            }
            if let Some(reason) = plane_issue {
                check.stress = Err(reason);
            }
        }
        let elastic_stress = input.bar.elastic_stress();
        let tension_side_confirmed = match section {
            Some(section) => elastic_stress
                .and_then(|stress| stress.verified_lateral_factor())
                .is_some_and(|factor| {
                    section.design_tension_side(factor) == Some(section.tension_side)
                }),
            None => !is_beam || elastic_stress.is_none(),
        };
        let common_side_confirmed =
            section.is_some_and(|s| s.common_tension_side() == Some(s.tension_side));
        check.through_tension_side_confirmed = check
            .through_tension_side_confirmed
            .filter(|_| model_tension_count > 0)
            .map(|_| tension_side_confirmed || common_side_confirmed);
        check.cutoff_absent &= props.n_tension > 0
            && matches!(props.main_dia, RebarSize::Standard(_))
            && main_rebar_issue.is_none()
            && (tension_side_confirmed || common_side_confirmed);
        if concrete_type_issue.is_some() {
            check.stress = Err("終局付着照査に必要な主材料のコンクリート区分を確認できません");
        } else if sigma_y.is_none() {
            check.stress = Err("終局付着照査に必要な主筋の降伏強度を確認できません");
        } else if !matches!(props.main_dia, RebarSize::Standard(_)) {
            check.stress = Err("終局付着照査には主筋の標準呼び名（D41以下）が必要です");
        } else if main_rebar.is_none_or(|material| {
            sepika_core::material_grade::rc_standard_deformed_rebar_fy(material, props.main_dia)
                .is_none()
        }) {
            check.stress =
                Err("終局付着照査には、材種と基準強度が一致するD41以下のJIS異形鉄筋が必要です");
        } else if input
            .design_yield_stress_mpa
            .is_some_and(|design| sigma_y.is_some_and(|nominal| design < nominal))
        {
            check.stress = Err("付着照査の設計用降伏応力度が主筋の規格降伏強度を下回っています");
        } else if let (Some(section), Some(stress), Some(yield_mpa)) =
            (section, elastic_stress, input.design_yield_stress_mpa)
        {
            check.yield_before_amplification = check.positive_effective_length
                && stress.reaches_yield_before_amplification(yield_mpa)
                && section.check_stress_conditions(stress).is_ok();
        }
        if check.stress.is_ok() && is_beam {
            check.stress = match (section, elastic_stress, input.design_yield_stress_mpa) {
                (Some(section), Some(stress), Some(yield_mpa)) => {
                    section.check_stress(stress, yield_mpa).and(check.stress)
                }
                (Some(_), _, _) => Err("地震荷重方向ごとの曲げ非降伏と鉄筋応力度を確認できません"),
                (None, Some(_), _) => {
                    Err("非降伏RC梁の正負地震荷重ごとの検定断面と採用主筋を確認できません")
                }
                (None, None, _) => check.stress,
            };
        }
        let length_side_confirmed = tension_side_confirmed
            || shared_side
            || opposite_at_zero_moment.is_some()
            || common_side_confirmed;
        if section.is_some() && !length_side_confirmed && check.development_length_ok == Some(true)
        {
            check.development_length_ok = None;
            let reason =
                "カットオフ筋の採用主筋と設計曲げの引張側の一致を確認できないため、必要延長は未算定です";
            check.length_unchecked_reason = Some(reason);
            check.stress = check.stress.and(Err(reason));
        }
        Ok(check)
    };
    let require_representative = |result: &mut RcUltimateBeamBondDirectionCheck| {
        if position_dependent {
            result.unchecked_reason.get_or_insert(representation_issue);
            result
                .length_unchecked_reason
                .get_or_insert(representation_issue);
            result.cutoff_absent = false;
            result.development_length_ok = result.development_length_ok.filter(|ok| !ok);
        }
    };
    let check_legacy_bond = |bond| {
        let mut result = RcUltimateBeamBondDirectionCheck::from_bars(
            bond,
            None,
            None,
            |bar, shared_side, row| check_bond_input(bar, None, shared_side, row),
        );
        require_representative(&mut result);
        result
    };
    let mut beam_bond = None;
    let mut beam_through_bond = None;
    let mut legacy_length_reason = None;
    let mut bond_cutoff_absent = false;
    let layered = match (cutoff, demand.bond) {
        (Some(input), _) => Some((input.section, Some(&input.second_layer))),
        (None, Some(RcUltimateBondDemand::BeamThroughLayers(input))) => Some((input, None)),
        _ => None,
    };
    let (bond_stress, bond_issue, bond_development_length_ok) = if !opts.include_bond {
        (None, None, None)
    } else if let Some(by_direction) = demand.beam_bond.filter(|_| is_beam) {
        let conflict = if demand.bond.is_some() {
            Some("方向別の非降伏RC梁の付着照査入力に、方向を指定しない付着照査入力が併用されています")
        } else if demand.static_beam_hinge_mechanism.is_some() {
            Some("非降伏RC梁の付着照査入力と確認済みの梁端曲げ降伏機構が矛盾します")
        } else {
            None
        };
        let hinge = demand
            .beam_hinge_shear
            .filter(|hinge| hinge.seismic_axis == by_direction.seismic_axis);
        let positive_conflict =
            by_direction.positive.is_some() && hinge.is_some_and(|hinge| hinge.positive.is_some());
        let negative_conflict =
            by_direction.negative.is_some() && hinge.is_some_and(|hinge| hinge.negative.is_some());
        let check_direction = |input: Option<RcUltimateBeamBondDirectionDemand>,
                               hinge_conflict: bool| {
            let Some(input) = input else {
                return RcUltimateBeamBondDirectionCheck {
                    unchecked_reason: Some(
                        "曲げ非降伏、検定断面・採用主筋と存在応力度を確認できません",
                    ),
                    ..Default::default()
                };
            };
            let section = Some(input.section);
            let conflict = conflict.or(hinge_conflict.then_some(BOND_HINGE_CONFLICT));
            let mut result = RcUltimateBeamBondDirectionCheck::from_bars(
                input.bars,
                section,
                conflict,
                |bar, shared_side, row| check_bond_input(bar, section, shared_side, row),
            );
            require_representative(&mut result);
            if !input.represents_all_bond_checks {
                result.unchecked_reason.get_or_insert(
                    "指定断面・主筋でこの方向に必要な付着照査を代表できるか確認できません",
                );
                result.length_unchecked_reason.get_or_insert(
                    "必要延長の全体判定に必要な、この方向の指定断面・主筋の代表性を確認できません",
                );
            }
            result
        };
        let positive = check_direction(by_direction.positive, positive_conflict);
        let negative = check_direction(by_direction.negative, negative_conflict);
        beam_bond = Some(RcUltimateBeamBondChecks {
            seismic_axis: by_direction.seismic_axis,
            positive,
            negative,
        });
        let stress = [positive.stress, negative.stress]
            .into_iter()
            .flatten()
            .min_by(|a, b| a.margin().total_cmp(&b.margin()));
        let directions = [positive, negative];
        let all_directions_represented = conflict.is_none()
            && !positive_conflict
            && !negative_conflict
            && [by_direction.positive, by_direction.negative]
                .into_iter()
                .all(|input| input.is_some_and(|input| input.represents_all_bond_checks));
        bond_cutoff_absent = all_directions_represented
            && directions.iter().all(|direction| direction.cutoff_absent);
        let legacy_length_ng = demand
            .bond
            .is_some_and(|bond| check_legacy_bond(bond).development_length_ok == Some(false));
        let developmental = if legacy_length_ng
            || directions
                .iter()
                .any(|direction| direction.development_length_ok == Some(false))
        {
            Some(false)
        } else if all_directions_represented
            && directions
                .iter()
                .any(|direction| direction.development_length_ok == Some(true))
            && directions.iter().all(|direction| {
                direction.cutoff_absent || direction.development_length_ok == Some(true)
            })
        {
            Some(true)
        } else {
            None
        };
        let issue = conflict
            .or(positive.unchecked_reason)
            .or(negative.unchecked_reason);
        (stress, issue, developmental)
    } else if let Some(RcUltimateBondDemand::BeamGroups(groups)) = demand.bond {
        if !is_beam || groups.id != elem.id {
            (None, Some("主筋別の付着照査の対象梁が一致しません"), None)
        } else {
            bond_cutoff_absent = groups.cutoff_absent;
            let conflict = (demand.static_beam_hinge_mechanism.is_some()
                || demand.beam_hinge_shear.is_some())
            .then_some("非降伏梁の付着照査と梁端曲げ降伏機構が矛盾します");
            (groups.stress, conflict.or(groups.issue()), groups.length_ok)
        }
    } else if let Some((input, layout)) = layered {
        match input.check(
            model,
            elem,
            l_clear.as_ref().ok().copied(),
            demand.static_beam_hinge_mechanism,
            layout,
        ) {
            Err(reason) => (None, Some(reason), None),
            Ok(check) => {
                let stress = check.controlling_layer().map(|(_, s)| s);
                let issue = check.unchecked_reason;
                bond_cutoff_absent = check.cutoff_absent;
                let length = check
                    .cutoff
                    .as_ref()
                    .and_then(|c| c.development_length_ok());
                beam_through_bond = Some(check);
                (stress, issue, length)
            }
        }
    } else if let Some(bond) = demand.bond {
        let result = check_legacy_bond(bond);
        legacy_length_reason = result
            .length_unchecked_reason
            .filter(|&reason| Some(reason) != result.unchecked_reason);
        bond_cutoff_absent = result.cutoff_absent;
        (
            result.stress,
            result.unchecked_reason,
            result.development_length_ok,
        )
    } else if is_beam {
        (None, Some("終局付着を未算定とします。正負地震荷重ごとの梁端の曲げ降伏状態、検定断面の採用主筋・鉄筋応力度、必要な付着長さと補強条件を確認できません"), None)
    } else {
        (None, Some("終局付着を未算定とします。検討軸、通し筋・カットオフ筋の区分、必要な付着長さと補強条件を確認できません"), None)
    };
    let bond_issue = if position_dependent && bond_cutoff_absent {
        bond_cutoff_absent = false;
        bond_issue.or(Some(representation_issue))
    } else {
        bond_issue
    };
    let directional_detail = beam_bond.map(|checks| {
        format!(
            "{:?}軸の{}。{:?}軸の{}",
            checks.seismic_axis,
            checks.positive.detail("正"),
            checks.seismic_axis,
            checks.negative.detail("負")
        )
    });
    let bond_detail = || {
        let mut detail = bond_detail(bond_stress);
        if let Some(check) = &beam_through_bond {
            detail.push('。');
            detail.push_str(&check.detail());
        }
        if let Some(by_direction) = &directional_detail {
            format!("{detail}。{by_direction}")
        } else if let Some(reason) = legacy_length_reason {
            format!("{detail}。{reason}")
        } else {
            detail
        }
    };
    let bond_margin = if opts.include_bond {
        bond_stress.map_or(f64::NAN, RcUltimateBondStress::margin)
    } else {
        f64::INFINITY
    };
    let bond_length_issue = (bond_development_length_ok == Some(false))
        .then_some("カットオフ筋の付着長さが必要な延長を満たしません");
    let bond_ng = bond_margin < 1.0 || bond_length_issue.is_some();
    let set_bond_result = |check: &mut UltimateCheck| {
        check.bond_stress = bond_stress;
        check.bond_unchecked_reason = bond_issue.map(str::to_owned);
        check.beam_bond = beam_bond;
        check.beam_through_bond = beam_through_bond.clone();
        check.bond_development_length_ok = bond_development_length_ok;
        check.bond_cutoff_absent = bond_cutoff_absent;
        check.bond_margin = bond_margin;
        check.detail.push_str(&format!("。{}", bond_detail()));
        for issue in [bond_issue, bond_length_issue].into_iter().flatten() {
            check.detail.push('。');
            check.detail.push_str(issue);
        }
        if bond_development_length_ok == Some(true) {
            check
                .detail
                .push_str("。カットオフ筋の必要延長を満たします");
        }
    };
    let unchecked_bending = |reason: &str| {
        let reason = member_incompleteness(reason);
        let mut check = unchecked_member(elem.id, kind, &reason);
        check.unchecked_reason = if bond_ng {
            None
        } else {
            combine_incomplete_reasons(Some(reason), bond_issue)
        };
        set_bond_result(&mut check);
        Ok(Some(check))
    };
    if let Some(reason) = concrete_type_issue {
        return unchecked_bending(&reason);
    }
    let mut material_errors = [concrete_error, main_rebar_strength_error]
        .into_iter()
        .flatten();
    if let Some(mut reason) = material_errors.next() {
        if bond_stress.is_none() && bond_development_length_ok.is_none() {
            return Err(reason);
        }
        if let Some(other) = material_errors.next() {
            reason.push('。');
            reason.push_str(&other);
        }
        return unchecked_bending(&reason);
    }
    let beam_support_reason = static_beam_rebar.and_then(|rebar| {
        static_beam_support_reason(elem, model, connection_counts).or_else(|| {
            if demand.static_beam_hinge_mechanism.is_none() {
                Some("ultimate_beam_hinge_mechanism_unverified: 想定する載荷方向で両端の強軸曲げ降伏を確認できません".into())
            } else if position.is_none() && rebar.top != rebar.bottom {
                Some("ultimate_beam_hinge_bending_unverified: 上下の主筋配置が異なり、単一の引張側を両端に用いる略算の適用を確認できません".into())
            } else {
                None
            }
        })
    });
    let beam_applicability = main_rebar_strength
        .filter(|_| kind == MemberKind::Girder)
        .map(|(material, fy)| beam_mu_applicability_reason(mat, fc, material, fy, demand));
    let mut static_beam_reasons = Vec::new();
    if static_beam_rebar.is_some() {
        static_beam_reasons.extend(beam_support_reason.iter().cloned());
        static_beam_reasons.extend(beam_applicability.iter().cloned());
        static_beam_reasons.push(BEAM_SHEAR_UPPER_BOUND_UNVERIFIED.into());
        if let Some(mechanism) = demand.static_beam_hinge_mechanism {
            let i_top = mechanism == StaticBeamHingeMechanism::ITopJBottom;
            for (side, (end, top)) in [("i端", i_top), ("j端", !i_top)].into_iter().enumerate() {
                if position.is_some_and(|p| p != MemberPosition::end(side)) {
                    continue;
                }
                let props =
                    rc_bar_props(shape, RcDirection::Strong, top).ok_or_else(invalid_rebar)?;
                static_beam_reasons.push(beam_mu_direction_detail(&props, end));
            }
        }
    }
    if let (Some(rebar), Some(_)) = (static_beam_rebar, &beam_support_reason) {
        let reason = match demand.static_beam_bending {
            StaticBeamBending::Mixed => Some("ultimate_beam_mz_mixed_signs: 長期強軸曲げに正負が混在し、参考断面値の引張側を決定できません"),
            StaticBeamBending::Unverified => Some("ultimate_beam_mz_unverified: 長期強軸曲げの符号を確認できず、参考断面値の引張側を決定できません"),
            StaticBeamBending::Signed if demand.mz == 0.0 => Some("ultimate_beam_mz_zero: 長期強軸曲げが0で、参考断面値の引張側を決定できません"),
            StaticBeamBending::Signed => None,
        };
        if let Some(reason) = reason {
            if rebar.is_unset() || rebar.validate(b, d).is_err() {
                return Err(invalid_rebar());
            }
            let reason = match &l_clear {
                Ok(_) => {
                    static_beam_reasons.push(reason.into());
                    static_beam_reasons.join("。")
                }
                Err(reason) => reason.clone(),
            };
            return unchecked_bending(&reason);
        }
    }

    let beam_mechanism = match (static_beam_rebar, &beam_support_reason) {
        (Some(_), None) if position != Some(MemberPosition::Center) => {
            demand.static_beam_hinge_mechanism
        }
        _ => None,
    };
    let tension_is_top = beam_mechanism.map_or_else(
        || strong_tension_is_top(shape, demand.mz),
        |mechanism| {
            (mechanism == StaticBeamHingeMechanism::ITopJBottom)
                != (position == Some(MemberPosition::J))
        },
    );
    let p = rc_bar_props(shape, RcDirection::Strong, tension_is_top).ok_or_else(invalid_rebar)?;
    let (legacy_span_mm, legacy_span_issue) = match &l_clear {
        Ok(span) => (Some(*span), None),
        Err(reason)
            if demand.mode == UltimateDemandMode::ConfirmedTotal
                && (demand.rc_ultimate_shear.is_some()
                    || matches!(whole_beam_shear, Some(Ok(_)))) =>
        {
            (None, Some(reason.as_str()))
        }
        Err(span_reason) => {
            let reason = span_reason;
            return if beam_bond.is_some()
                || cutoff.is_some()
                || matches!(
                    demand.bond,
                    Some(
                        RcUltimateBondDemand::BeamThroughLayers(_)
                            | RcUltimateBondDemand::BeamGroups(_)
                    )
                ) {
                unchecked_bending(reason)
            } else {
                unchecked(reason)
            };
        }
    };
    if static_beam_rebar.is_some() && p.at <= 0.0 {
        let reason = if tension_is_top {
            "ultimate_beam_tension_rebar_missing: 上端引張の主筋がありません"
        } else {
            "ultimate_beam_tension_rebar_missing: 下端引張の主筋がありません"
        };
        static_beam_reasons.push(reason.into());
        return unchecked_bending(&static_beam_reasons.join("。"));
    }
    let at = p.at;
    let ag = p.ag;
    let pw = p.pw;
    let n_axial = demand.n_axial;

    let mu = sigma_y
        .zip(legacy_span_mm)
        .map_or(f64::NAN, |(sigma_y, span_mm)| match kind {
            MemberKind::Column => column_mu(p.b_dir, p.d_dir, p.dt, at, ag, sigma_y, fc, n_axial),
            _ => {
                let reference = rc_mu_simple(&RcCapacityInput {
                    b: p.b_dir,
                    d: p.d_dir,
                    at,
                    d_eff: p.d_eff,
                    sigma_y,
                    fc,
                    pw,
                    sigma_wy: 0.0,
                    clear_span: span_mm,
                    sigma_0: 0.0,
                });
                if reference.is_finite() && reference > 0.0 {
                    reference
                } else {
                    f64::NAN
                }
            }
        });
    let beam_reference = beam_applicability.as_ref().map(|_| {
        let direction = beam_mu_direction_detail(&p, "");
        let value = if mu.is_finite() {
            format!("参考曲げ略算 Mu={mu:.0} N·mm")
        } else {
            "参考曲げ略算 Muは未算定".into()
        };
        let selection = if demand.mode == UltimateDemandMode::ConfirmedTotal && demand.mz == 0.0 {
            "応答Mz=0のため引張鉄筋量の小さい側を参照。"
        } else {
            ""
        };
        format!("{value}（{selection}{direction}）")
    });

    let direct_mq = demand
        .shear
        .zip(demand.shear_weak)
        .map(|(qz, qy)| [(demand.mz.abs(), qz.abs()), (demand.my.abs(), qy.abs())]);
    let shear_actions = match whole_beam_shear {
        Some(result) => result.ok(),
        None => demand
            .rc_ultimate_shear
            .or_else(|| direct_shear_actions(&demand)),
    };
    let valid_shear_actions = shear_actions.filter(|actions| {
        actions
            .max_mq
            .into_iter()
            .all(|(m, q)| m.is_finite() && q.is_finite() && m >= 0.0 && q >= 0.0)
    });
    let [(mz, qz), (my, qy)] = valid_shear_actions
        .map(|actions| actions.max_mq)
        .or(direct_mq)
        .unwrap_or_default();
    let strong_action = mz != 0.0 || qz != 0.0;
    let weak_action = my != 0.0 || qy != 0.0;
    let has_cutoff = cutoff.is_some()
        || demand.bond.is_some_and(RcUltimateBondDemand::has_cutoff)
        || (is_beam
            && demand.beam_bond.is_some_and(|bond| {
                [bond.positive, bond.negative]
                    .into_iter()
                    .flatten()
                    .any(|input| input.bars.has_cutoff())
            }));
    let nonuniform = has_cutoff || position_dependent;
    let shear_applicability = if demand.mode == UltimateDemandMode::StaticHinge {
        Err("せん断スパン比の算定には確定総応答のMとQが必要です")
    } else if matches!(shape, SectionShape::RcColumnCircle { .. }) {
        Err("荒川mean式の終局検定は矩形断面に限ります")
    } else if let Some(Err(reason)) = whole_beam_shear {
        Err(reason.reason())
    } else if kind == MemberKind::Girder && supports_slab() {
        Err("スラブ付きRC梁の終局せん断の適用条件を確認できません")
    } else if !mat.is_standard_concrete() || !(18.0..=60.0).contains(&fc) {
        Err("荒川mean式には普通コンクリートでFcが18〜60 N/mm²の範囲を用います")
    } else if !main_rebar.is_some_and(sepika_core::material_grade::has_jis_rebar_strength_limit) {
        Err("荒川mean式の適用に必要なJIS主筋を確認できません（大臣認定材料は対象外）")
    } else if main_rebar_strength.is_none() {
        Err("荒川mean式の適用に必要な主筋の降伏強度を確認できません")
    } else if matches!(shape, SectionShape::RcColumnRect { rebar, .. } if rebar.x.len() != 1 || rebar.y.len() != 1)
    {
        Err("多段配筋のRC柱では荒川mean式に用いる引張鉄筋を確認できません")
    } else if shear_pitch_issue.is_some() {
        Err("せん断補強筋間隔を確認できません")
    } else if shear_actions.is_some() && valid_shear_actions.is_none() {
        Err("確定総応答の曲げ・せん断の最大絶対値が不正です")
    } else {
        valid_shear_actions
            .ok_or("部材荷重があるか、フェース位置の断面力の範囲を確認できません。保存応答に内力がない場合は増分解析を再実行してください")
            .and_then(|actions| {
                let [min, max] = actions.axial_range_n;
                if !min.is_finite() || !max.is_finite() || min < 0.0 || max < min
                    || (kind == MemberKind::Girder && max != 0.0)
                {
                    return Err("終局せん断に必要な軸力の範囲（梁は軸力なし、柱は非引張）を確認できません");
                }
                Ok(min)
            })
    };
    let confirmed_shear_rebar = shear_rebar.filter(|_| shear_rebar_issue.is_none());
    let shear_result = shear_applicability.and_then(|axial| {
        let capacity =
            |props| member_shear_strength(props, fc, axial, mz, qz, confirmed_shear_rebar);
        let qsu = capacity(&p)?;
        if kind == MemberKind::Column {
            return Ok(qsu);
        }
        // 確定総応答の曲げは絶対値のみ保持するため、片側の配筋だけでは耐力を確定できない。
        let other = rc_bar_props(shape, RcDirection::Strong, !tension_is_top)
            .ok_or("反対側の配筋を確認できません")?;
        Ok(qsu.min(capacity(&other)?))
    });
    let weak_only_column = kind == MemberKind::Column && weak_action && !strong_action;
    let uniformity_issue = (nonuniform && demand.mode == UltimateDemandMode::ConfirmedTotal)
        .then_some("カットオフ筋または断面ごとの配筋差により内法区間で一様な配筋を確認できません");
    let shear_issue = if weak_only_column && shear_applicability.is_ok() {
        None
    } else {
        shear_result.as_ref().err().copied()
    };
    let shear_strength = shear_result.ok().filter(|_| !nonuniform);
    let qsu = shear_strength.unwrap_or(f64::NAN);

    if static_beam_rebar.is_some() {
        static_beam_reasons.extend(beam_reference);
        static_beam_reasons.extend(main_rebar_issue);
        static_beam_reasons.extend(bond_issue.map(str::to_owned));
        static_beam_reasons.extend(bond_length_issue.map(str::to_owned));
        static_beam_reasons.extend(shear_issue.map(str::to_owned));
        static_beam_reasons.extend(shear_rebar_issue.iter().cloned());
        static_beam_reasons.extend(shear_pitch_issue.iter().cloned());
        if bond_ng {
            static_beam_reasons.push("大地震時の付着の照査条件を満たしません".into());
        }
        let reason = static_beam_reasons.join("。");
        let bond_detail = bond_detail();
        return Ok(Some(UltimateCheck {
            mu,
            qsu,
            bond_stress,
            bond_unchecked_reason: bond_issue.map(str::to_owned),
            beam_bond,
            beam_through_bond,
            bond_development_length_ok,
            bond_cutoff_absent,
            bond_margin,
            unchecked_reason: (!bond_ng).then(|| reason.clone()),
            detail: format!("Qmu=未算定, {shear_symbol}=未算定, {bond_detail}。{reason}"),
            ..unchecked_member(elem.id, kind, &reason)
        }));
    }

    let qmu = match (demand.shear, legacy_span_mm) {
        (Some(_), _) => Ok(qz.abs()),
        (None, Some(span_mm)) if sigma_y.is_some() => {
            if position.is_none() {
                static_hinge_shear([mu; 2], opts.upper_strength_factor, span_mm, "強軸")
            } else {
                Ok(f64::NAN)
            }
        }
        _ => Ok(f64::NAN),
    };
    let strong_hinge_issue = qmu.as_ref().err().map(String::as_str);
    let qmu = qmu.as_ref().copied().unwrap_or(f64::NAN);
    let ql = demand.q_long.map_or(0.0, f64::abs);
    let shear_margin = shear_strength.map_or(f64::NAN, |capacity_n| capacity_n / qmu);
    let weak_shear =
        (demand.mode == UltimateDemandMode::ConfirmedTotal && weak_action).then(|| {
            if kind != MemberKind::Column {
                return Err("RC梁の弱軸曲げ・せん断を含む終局せん断は適用範囲外です");
            }
            if !opts.biaxial_shear {
                return Err(
                    "弱軸の確定総応答がありますが、柱の弱軸単独せん断検定を指定していません",
                );
            }
            let axial = shear_applicability?;
            let p_y = rc_bar_props(shape, RcDirection::Weak, false)
                .ok_or("弱軸の配筋形状または有効せいが不正です")?;
            member_shear_strength(&p_y, fc, axial, my, qy, confirmed_shear_rebar)
        });
    if let Some(section) = section_check {
        section.shear_reference_only = nonuniform;
        section.qsu_n = shear_result.unwrap_or(f64::NAN);
        section.weak_qsu_n = weak_shear.and_then(Result::ok);
    }
    let weak_shear_capacity = weak_shear.and_then(Result::ok).filter(|_| !nonuniform);
    let weak_shear_n = weak_shear_capacity.map(|capacity| (qy, capacity));
    let weak_shear_margin = weak_shear_capacity.map(|capacity| capacity / qy);
    let weak_shear_ng = weak_shear_margin.is_some_and(|margin| margin < 1.0);
    let weak_shear_issue = weak_shear
        .and_then(Result::err)
        .map(|reason| format!("弱軸せん断は未算定（{reason}）"));
    let combined_shear_issue = (demand.mode == UltimateDemandMode::ConfirmedTotal
        && kind == MemberKind::Column
        && strong_action
        && weak_action)
        .then_some("二軸同時作用に対する終局せん断は未算定です");

    let biaxial_bending_margin = if let Some(sigma_y) = sigma_y
        .filter(|_| kind == MemberKind::Column && opts.biaxial_bending && legacy_span_mm.is_some())
    {
        rc_bar_props(shape, RcDirection::Weak, tension_is_top).map(|p_y| {
            let mux = mu;
            let muy = column_mu(
                p_y.b_dir, p_y.d_dir, p_y.dt, p_y.at, p_y.ag, sigma_y, fc, n_axial,
            );
            let rx = if mux > 0.0 {
                demand.mz.abs() / mux
            } else if demand.mz.abs() > 0.0 {
                f64::INFINITY
            } else {
                0.0
            };
            let ry = if muy > 0.0 {
                demand.my.abs() / muy
            } else if demand.my.abs() > 0.0 {
                f64::INFINITY
            } else {
                0.0
            };
            biaxial_margin(rx, ry, 2.0)
        })
    } else {
        None
    };

    let axial = sigma_y
        .filter(|_| {
            kind == MemberKind::Column
                && demand.mode == UltimateDemandMode::StaticHinge
                && legacy_span_mm.is_some()
        })
        .map(|fy| rc_column_axial_ultimate(p.b_dir, p.d_dir, fc, ag, fy));

    let demand_symbol = demand.mode.strong_shear_demand_symbol();
    let demand_detail = match demand.mode {
        UltimateDemandMode::StaticHinge if position.is_some() => {
            format!("QL={ql:.0} N（強軸）")
        }
        UltimateDemandMode::StaticHinge if qmu.is_nan() => {
            format!("Qmu=未算定, QL={ql:.0} N（強軸）")
        }
        UltimateDemandMode::StaticHinge if qmu == 0.0 => {
            format!("Qmu=0 N, QL={ql:.0} N（強軸）")
        }
        UltimateDemandMode::StaticHinge if qmu <= 0.5 => {
            format!("{demand_symbol}={qmu:e} N, QL={ql:.0} N（強軸）")
        }
        UltimateDemandMode::StaticHinge => {
            format!("{demand_symbol}={qmu:.0} N, QL={ql:.0} N（強軸）")
        }
        UltimateDemandMode::ConfirmedTotal if qmu.is_nan() => {
            format!("{demand_symbol}=未算定（初期重力込み）")
        }
        UltimateDemandMode::ConfirmedTotal => {
            format!("{demand_symbol}={qmu:.0} N（初期重力込み）")
        }
    };
    let margin_label = |label: &str, capacity| {
        if qmu > 0.0 && shear_strength.is_some() {
            format!(
                "{label} {}",
                demand.mode.strong_shear_margin_formula(capacity)
            )
        } else {
            label.to_owned()
        }
    };
    let shear_margin_label = margin_label("強軸せん断余裕度", shear_symbol);
    let format_margin = |margin: f64| {
        if strong_hinge_issue.is_some() && margin.is_nan() {
            "未算定".into()
        } else {
            format!("{margin:.3}")
        }
    };
    let shear_detail = if shear_strength.is_none() {
        format!("{shear_symbol}=未算定, {shear_margin_label}=未算定")
    } else {
        format!(
            "{shear_symbol}={qsu:.0} N, {shear_margin_label}={}",
            format_margin(shear_margin)
        )
    };
    if let Some(reason) = main_rebar_issue {
        let reason =
            combine_incomplete_reasons(Some(reason), shear_rebar_issue.as_deref()).unwrap();
        let reason =
            combine_incomplete_reasons(Some(reason), shear_pitch_issue.as_deref()).unwrap();
        let reason = combine_incomplete_reasons(Some(reason), uniformity_issue).unwrap();
        let reason = combine_incomplete_reasons(Some(reason), shear_issue).unwrap();
        let reason = combine_incomplete_reasons(Some(reason), weak_shear_issue.as_deref()).unwrap();
        let reason = combine_incomplete_reasons(Some(reason), legacy_span_issue).unwrap();
        let shear_ng = shear_margin < 1.0;
        let mut check = unchecked_member(elem.id, kind, &reason);
        if shear_ng || weak_shear_ng || bond_ng {
            check.unchecked_reason = None;
            check.qmu = qmu;
            check.detail.push_str(&format!("。{demand_detail}"));
            if shear_ng {
                check.qsu = qsu;
                check.shear_margin = shear_margin;
                check.detail.push_str(&format!("。{shear_detail}"));
                check.detail.push_str("。強軸せん断耐力を超えます");
            }
            if weak_shear_ng {
                check.weak_shear_n = weak_shear_n;
                check.weak_shear_margin = weak_shear_margin;
                check.detail.push_str("。弱軸せん断耐力を超えます");
            }
            if bond_ng {
                check
                    .detail
                    .push_str("。大地震時の付着の照査条件を満たしません");
            }
        }
        if check.unchecked_reason.is_some() {
            check.unchecked_reason = combine_incomplete_reasons(check.unchecked_reason, bond_issue);
        }
        set_bond_result(&mut check);
        return Ok(Some(check));
    }

    let shear_ok = (shear_strength.is_none() || shear_margin >= 1.0) && !weak_shear_ng;
    let bending_ok = biaxial_bending_margin.is_none_or(|m| m >= 1.0);
    let checked_parts_ok = shear_ok && !bond_ng && bending_ok;
    let unchecked_reason = if checked_parts_ok {
        let reason = combine_incomplete_reasons(weak_shear_issue.clone(), bond_issue);
        let reason = combine_incomplete_reasons(reason, shear_rebar_issue.as_deref());
        let reason = combine_incomplete_reasons(reason, shear_pitch_issue.as_deref());
        let reason = combine_incomplete_reasons(reason, uniformity_issue);
        let reason = combine_incomplete_reasons(reason, shear_issue);
        let reason = combine_incomplete_reasons(reason, combined_shear_issue);
        let reason = combine_incomplete_reasons(reason, legacy_span_issue);
        combine_incomplete_reasons(reason, strong_hinge_issue)
    } else {
        None
    };
    let ok = checked_parts_ok && unchecked_reason.is_none();

    let basis = match kind {
        MemberKind::Column => {
            format!("RC柱 終局検定（修正荒川mean式 {shear_symbol}）")
        }
        _ => format!("RC梁 終局検定（荒川mean式 {shear_symbol}）"),
    };
    let weak_shear_str = match (weak_shear_capacity, weak_shear_margin) {
        (Some(capacity), Some(m)) => {
            format!(", 弱軸 |Qtotal|={qy:.0} N, Qsu={capacity:.0} N, 弱軸単独せん断余裕度={m:.3}")
        }
        _ => String::new(),
    };
    let bend_str = match biaxial_bending_margin {
        Some(m) => format!(", 2軸曲げ余裕度={m:.3}"),
        None => String::new(),
    };
    let bending_detail = match (beam_reference, beam_applicability) {
        (Some(reference), Some(reason)) => format!("{reference}。{reason}"),
        _ if legacy_span_issue.is_some() => "Mu=未算定".into(),
        _ => format!("Mu={mu:.0} N·mm"),
    };
    let bond_detail = bond_detail();
    let span_detail = legacy_span_mm.map_or_else(
        || "L=未算定（従来の内法）".into(),
        |span_mm| format!("L={span_mm} mm"),
    );
    let mut detail = format!(
        "{bending_detail}, {demand_detail}, {shear_detail}, {bond_detail}\
         {weak_shear_str}{bend_str}, {span_detail}",
    );
    if weak_shear_ng {
        detail.push_str("。弱軸せん断耐力を超えます");
    }
    for reason in [
        bond_issue,
        bond_length_issue,
        uniformity_issue,
        shear_issue,
        weak_shear_issue.as_deref(),
        combined_shear_issue,
        shear_rebar_issue.as_deref(),
        shear_pitch_issue.as_deref(),
        legacy_span_issue,
        strong_hinge_issue,
    ]
    .into_iter()
    .flatten()
    {
        detail.push('。');
        detail.push_str(reason);
    }

    Ok(Some(UltimateCheck {
        sections: Vec::new(),
        elem: elem.id,
        kind,
        mu,
        qmu,
        qsu,
        weak_shear_n,
        beam_hinge_shear: None,
        bond_stress,
        bond_unchecked_reason: bond_issue.map(str::to_owned),
        beam_bond,
        beam_through_bond,
        bond_development_length_ok,
        bond_cutoff_absent,
        shear_margin,
        weak_shear_margin,
        biaxial_bending_margin,
        bond_margin,
        axial,
        axial_check: None,
        ok,
        unchecked_reason,
        basis,
        detail,
    }))
}

pub(super) const REPRESENTATION_ISSUE: &str =
    "端部と中央の配筋または打切り位置が異なるため、指定断面だけで部材全体の付着照査を代表できません";

pub(super) fn position_dependent_reinforcement(model: &Model, elem: &ElementData) -> bool {
    model.rc_member_cutoff(elem.id).is_some()
        || (model.has_member_end_sections(elem) && !uniform_reinforcement(model, elem))
}

fn uniform_reinforcement(model: &Model, elem: &ElementData) -> bool {
    let Some(center) = model.element_section(elem) else {
        return false;
    };
    [MemberPosition::I, MemberPosition::J]
        .into_iter()
        .all(|position| {
            model.member_section_at(elem, position).is_some_and(|end| {
                end.rebar_material == center.rebar_material
                    && end.shear_rebar_material == center.shear_rebar_material
                    && match (&center.shape, &end.shape) {
                        (
                            Some(SectionShape::RcBeamRect { rebar: a, .. }),
                            Some(SectionShape::RcBeamRect { rebar: b, .. }),
                        ) => a == b,
                        (
                            Some(SectionShape::RcColumnRect { rebar: a, .. }),
                            Some(SectionShape::RcColumnRect { rebar: b, .. }),
                        ) => a == b,
                        (
                            Some(SectionShape::RcColumnCircle { rebar: a, .. }),
                            Some(SectionShape::RcColumnCircle { rebar: b, .. }),
                        ) => a == b,
                        _ => false,
                    }
            })
        })
}

fn positioned_check(
    elem: &ElementData,
    model: &Model,
    connection_counts: &HashMap<NodeId, usize>,
    mut demand: MemberDemand,
    cutoff: Option<&super::RcBeamCutoffBond>,
    opts: &UltimateShearOptions,
    (kind, span_mm): (MemberKind, Result<f64, String>),
) -> Result<UltimateCheck, String> {
    let Some(forces) = demand.member_section_forces else {
        let reason = "端部断面に対応するi端・中央・j端の符号付き断面力を確認できません";
        let mut check = unchecked_member(elem.id, kind, reason);
        check.bond_unchecked_reason = opts.include_bond.then(|| reason.into());
        return Ok(check);
    };
    // 直接入力の区間最大値も位置別の曲げ需要で上書きしない。
    if demand.mode == UltimateDemandMode::ConfirmedTotal && demand.rc_ultimate_shear.is_none() {
        demand.rc_ultimate_shear = direct_shear_actions(&demand);
    }
    let end_opts = UltimateShearOptions {
        include_bond: false,
        ..opts.clone()
    };
    let position_dependent = position_dependent_reinforcement(model, elem);
    let mut sections = Vec::with_capacity(3);
    let mut checks = Vec::with_capacity(3);
    let mut detail = Vec::with_capacity(3);
    let mut pending = Vec::new();
    let mut ng = false;
    for ((position, label), force) in [
        (MemberPosition::I, "i端"),
        (MemberPosition::Center, "中央"),
        (MemberPosition::J, "j端"),
    ]
    .into_iter()
    .zip(forces)
    {
        let member = model.member_at_position(elem, position);
        let missing = || {
            format!(
                "部材 ID {} の{label}のRC断面または材料を確認できません",
                elem.id.0
            )
        };
        let sec = model.element_section(&member).ok_or_else(missing)?;
        let mat = model.element_material(&member).ok_or_else(missing)?;
        let shape = sec
            .shape
            .as_ref()
            .filter(|s| rc_ultimate_kind(s) == Some(kind))
            .ok_or_else(missing)?;
        let local = MemberDemand {
            n_axial: -force[0],
            my: force[4],
            mz: force[5],
            static_beam_bending: StaticBeamBending::Signed,
            ..demand
        };
        // 付着入力は位置・鉄筋組を含む部材単位の照査なので一度だけ評価する。
        let options = if position == MemberPosition::Center {
            opts
        } else {
            &end_opts
        };
        let mut section = RcUltimateSectionCheck {
            position,
            section: sec.id,
            forces: force,
            mu_nmm: f64::NAN,
            qsu_n: f64::NAN,
            weak_qsu_n: None,
            shear_reference_only: position_dependent,
            biaxial_bending_margin: None,
            axial: None,
        };
        let mut check = check_member(
            &member,
            SectionInput {
                sec,
                mat,
                section_check: Some(&mut section),
                position_dependent,
                clear_span_mm: span_mm.clone(),
            },
            model,
            connection_counts,
            local,
            cutoff,
            options,
        )?
        .ok_or_else(missing)?;
        if kind == MemberKind::Column && demand.mode == UltimateDemandMode::ConfirmedTotal {
            let capacity =
                confirmed_column_axial_capacity(shape, mat, model.element_rebar_material(&member));
            apply_column_axial_check(&mut check, capacity, demand.rc_column_axial_range_n);
        }
        section.mu_nmm = check.mu;
        section.biaxial_bending_margin = check.biaxial_bending_margin;
        section.axial = check.axial;
        if section.shear_reference_only {
            if section.qsu_n.is_finite() {
                check.detail.push_str(&format!(
                    "。強軸 参考Qsu={:.0} N（適否判定外）",
                    section.qsu_n
                ));
            }
            if let Some(qsu_n) = section.weak_qsu_n {
                check
                    .detail
                    .push_str(&format!("。弱軸 参考Qsu={qsu_n:.0} N（適否判定外）"));
            }
        }
        sections.push(section);
        if let Some(reason) = &check.unchecked_reason {
            pending.push(format!("{label}（{}）{reason}", sec.name));
        } else if !check.ok {
            ng = true;
        }
        detail.push(format!("{label}（{}） {}", sec.name, check.detail));
        checks.push(check);
    }
    let mut result = checks[1].clone();
    let minimum = |value: fn(&UltimateCheck) -> f64| {
        checks
            .iter()
            .map(value)
            .try_fold(f64::INFINITY, |min, v| (!v.is_nan()).then(|| min.min(v)))
            .unwrap_or(f64::NAN)
    };
    result.mu = minimum(|c| c.mu);
    let bending = minimum(|c| c.biaxial_bending_margin.unwrap_or(f64::NAN));
    result.biaxial_bending_margin = (!bending.is_nan()).then_some(bending);
    if kind == MemberKind::Column && demand.mode == UltimateDemandMode::StaticHinge {
        let nuc = minimum(|c| c.axial.map_or(f64::NAN, |a| a.nuc));
        let nut = -minimum(|c| c.axial.map_or(f64::NAN, |a| -a.nut));
        result.axial = (nuc.is_finite() && nut.is_finite()).then_some(RcAxialUltimate { nuc, nut });
        let shear = span_mm.and_then(|span_mm| {
            static_hinge_shear(
                [checks[0].mu, checks[2].mu],
                opts.upper_strength_factor,
                span_mm,
                "強軸",
            )
        });
        match shear {
            Ok(qmu) => {
                result.qmu = qmu;
                detail.push(format!("両端Muの和によるQmu={qmu:.0} N"));
            }
            Err(reason) => {
                pending.push(reason.clone());
                detail.push(reason);
            }
        }
    }
    if demand.mode == UltimateDemandMode::ConfirmedTotal {
        // 同一区間の需要を使うため、各軸で最小の耐力が支配する。未算定を他の断面の値で補わない。
        result.qsu = minimum(|c| c.qsu);
        result.shear_margin = minimum(|c| c.shear_margin);
        let weak_n = minimum(|c| c.weak_shear_n.map_or(f64::NAN, |(_, q)| q));
        result.weak_shear_n = result
            .weak_shear_n
            .and_then(|(q, _)| (!weak_n.is_nan()).then_some((q, weak_n)));
        result.weak_shear_margin = result.weak_shear_n.map(|(q, capacity)| capacity / q);
        let axial_margin = |c: &UltimateCheck| match &c.axial_check {
            Some(Ok(a)) => {
                let [compression, tension] = a.margins();
                compression.min(tension)
            }
            _ => f64::NEG_INFINITY,
        };
        if let Some(c) = checks
            .iter()
            .min_by(|a, b| axial_margin(a).total_cmp(&axial_margin(b)))
        {
            result.axial = c.axial;
            result.axial_check = c.axial_check.clone();
        }
    }
    result.sections = sections;
    result.detail = detail.join("。");
    result.ok = !ng && pending.is_empty();
    result.unchecked_reason = (!ng && !pending.is_empty()).then(|| pending.join("。"));
    Ok(result)
}

/// RC梁・柱の終局検定。必須需要・材料・配筋・寸法の不足は部材ID付きのエラーを返す。
/// 確定総応答の直接入力では、同じ正常な解析実行・初期重力・方向・確定評価点の内力であることを呼び出し側で確認する。
/// 確定総応答には両軸のせん断力が必須。部材変形角を用いない照査では `MemberDemand::rp` に `None` を指定できる。
/// 上限強度倍率は静的・両端ヒンジ略算で有限の正値、確定総応答で 1.0 を要し、違反時は部材ID付きのエラーを返す。
/// 鉄筋の材料区分や内法長さ等の適用条件を満たさない部材は、未検定理由を保持する。
/// 梁の確認済み両端降伏による方向別せん断需要は `UltimateCheck::beam_hinge_shear` に返す。
/// 非降伏RC梁の付着は `MemberDemand::beam_bond` を用い、方向別の結果を `UltimateCheck::beam_bond` に返す。
pub fn collect_rc_ultimate_checks(
    model: &Model,
    demand_by_elem: &[(ElemId, MemberDemand)],
    opts: &UltimateShearOptions,
) -> Result<Vec<UltimateCheck>, String> {
    collect_rc_ultimate_checks_with_cutoffs(model, demand_by_elem, opts, &HashMap::new())
}

/// 二段目に打切りがある曲げ降伏梁を含む終局検定。対象梁は他の付着入力と併用できない。
/// 需要と算定条件は [`collect_rc_ultimate_checks`] と同じ。配筋詳細は部材ごとに指定する。
pub fn collect_rc_ultimate_checks_with_cutoffs(
    model: &Model,
    demand_by_elem: &[(ElemId, MemberDemand)],
    opts: &UltimateShearOptions,
    cutoffs: &HashMap<ElemId, super::RcBeamCutoffBond>,
) -> Result<Vec<UltimateCheck>, String> {
    for &id in cutoffs.keys() {
        if !matches!(
            model
                .element(id)
                .and_then(|e| model.element_section(e))
                .and_then(|s| s.shape.as_ref()),
            Some(SectionShape::RcBeamRect { .. })
        ) {
            return Err(format!(
                "部材 ID {} の二段目打切りは矩形RC梁に限ります",
                id.0
            ));
        }
    }
    let connection_counts = node_connection_counts(model);
    let hinge_adjacency = OnceCell::new();
    let gravity_resolution = OnceCell::new();
    let mut demands = HashMap::with_capacity(demand_by_elem.len());
    for &(id, demand) in demand_by_elem {
        demands
            .entry(id)
            .and_modify(|entry| *entry = None)
            .or_insert(Some(demand));
    }
    let mut out = Vec::new();
    for elem in &model.elements {
        let Some(sec) = model.element_section(elem) else {
            continue;
        };
        let kind = sec.shape.as_ref().and_then(rc_ultimate_kind);
        let Some(mat) = model.element_material(elem) else {
            if kind.is_some() {
                return Err(format!("部材 ID {} の材料が未設定です", elem.id.0));
            }
            continue;
        };
        let Some(kind) = kind else {
            continue;
        };
        let gravity = gravity_resolution
            .get_or_init(|| crate::design_load::ultimate_gravity_terms(model))
            .as_deref()
            .map_err(String::as_str);
        let diagnose =
            |reason| super::demand_diagnostic::demand_diagnostic(model, elem.id, reason, gravity);
        let gravity_terms =
            gravity.map_err(|reason| diagnose(format!("RC部材 ID {}: {reason}", elem.id.0)))?;
        let demand = match demands.get(&elem.id).copied() {
            Some(Some(demand)) => demand,
            Some(None) => {
                return Err(diagnose(format!(
                    "ultimate_demand_duplicate: RC部材 ID {} の需要が重複しています",
                    elem.id.0
                )));
            }
            None => {
                return Err(diagnose(format!(
                    "ultimate_demand_missing: RC部材 ID {} の長期架構用需要が不足しています",
                    elem.id.0
                )));
            }
        };
        if demand
            .member_section_forces
            .is_some_and(|f| f.iter().flatten().any(|v| !v.is_finite()))
            || [demand.n_axial, demand.mz, demand.my]
                .iter()
                .any(|v| !v.is_finite())
            || [
                demand.shear,
                demand.shear_weak,
                demand.rp,
                demand.q_long,
                demand.q_long_weak,
            ]
            .into_iter()
            .flatten()
            .any(|v| !v.is_finite())
        {
            return Err(diagnose(format!(
                "ultimate_demand_nonfinite: RC部材 ID {} の需要が非有限です",
                elem.id.0
            )));
        }
        match demand.mode {
            UltimateDemandMode::StaticHinge
                if demand.q_long.is_none()
                    || demand.shear.is_some()
                    || demand.shear_weak.is_some() =>
            {
                return Err(diagnose(format!(
                    "ultimate_gravity_missing: RC部材 ID {} の静的N/M/QL参照が不完全です",
                    elem.id.0
                )));
            }
            UltimateDemandMode::StaticHinge
                if !opts.upper_strength_factor.is_finite() || opts.upper_strength_factor <= 0.0 =>
            {
                return Err(diagnose(format!(
                    "ultimate_upper_strength_factor_invalid: RC部材 ID {} の上限強度倍率は有限かつ正である必要があります（入力値: {}）",
                    elem.id.0, opts.upper_strength_factor
                )));
            }
            UltimateDemandMode::ConfirmedTotal
                if demand.shear.is_none()
                    || demand.shear_weak.is_none()
                    || demand.q_long.is_some()
                    || demand.q_long_weak.is_some()
                    || opts.upper_strength_factor != 1.0 =>
            {
                return Err(diagnose(format!("ultimate_total_unsupported: RC部材 ID {} の確定総応答は両軸のせん断力が必須で、追加QLなし・倍率1に限ります", elem.id.0)));
            }
            _ => {}
        }
        let cutoff = cutoffs.get(&elem.id);
        if cutoff.is_some() && (demand.bond.is_some() || demand.beam_bond.is_some()) {
            return Err(diagnose(format!(
                "部材 ID {} の二段目打切りと他の付着入力が重複しています",
                elem.id.0
            )));
        }
        let span_mm = clear_span_mm(model, elem, &hinge_adjacency);
        if kind == MemberKind::Column {
            if let Err(reason) = &span_mm {
                return Err(diagnose(format!(
                    "ultimate_column_clear_span: RC柱 ID {} の内法高さを確認できません（{reason}）",
                    elem.id.0
                )));
            }
        }
        let mut check = if model.has_member_end_sections(elem) {
            positioned_check(
                elem,
                model,
                &connection_counts,
                demand,
                cutoff,
                opts,
                (kind, span_mm),
            )
            .map_err(diagnose)?
        } else {
            let Some(mut check) = check_member(
                elem,
                SectionInput {
                    sec,
                    mat,
                    section_check: None,
                    position_dependent: position_dependent_reinforcement(model, elem),
                    clear_span_mm: span_mm,
                },
                model,
                &connection_counts,
                demand,
                cutoff,
                opts,
            )?
            else {
                continue;
            };
            if let Some(shape) = sec.shape.as_ref().filter(|_| {
                check.kind == MemberKind::Column
                    && demand.mode == UltimateDemandMode::ConfirmedTotal
            }) {
                let capacity =
                    confirmed_column_axial_capacity(shape, mat, model.element_rebar_material(elem));
                apply_column_axial_check(&mut check, capacity, demand.rc_column_axial_range_n);
            }
            check
        };
        check.unchecked_reason = check.unchecked_reason.map(diagnose);
        check.detail = format!(
            "mode={:?}, gravity_terms={:?}; {}",
            demand.mode, gravity_terms, check.detail
        );
        check.beam_hinge_shear =
            rc_beam_hinge_shear::check(model, elem, check.kind, demand, &hinge_adjacency);
        if let Some(by_direction) = &check.beam_hinge_shear {
            by_direction.append_detail(&mut check.detail);
        }
        check.detail.push('。');
        check.detail.push_str(crate::MEMBER_TORSION_CHECK_SCOPE);
        out.push(check);
    }
    Ok(out)
}

/// 終局検定の対象断面に対応する部材種別。
pub fn rc_ultimate_kind(shape: &SectionShape) -> Option<MemberKind> {
    match shape {
        SectionShape::RcBeamRect { .. } => Some(MemberKind::Girder),
        SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. } => {
            Some(MemberKind::Column)
        }
        _ => None,
    }
}

#[cfg(test)]
mod bond_adoption_tests {
    use super::{
        BondFinding,
        RcBondAdoption::{self, Confirmed, Failed, Pending},
    };

    #[test]
    fn 照査無効や別途確認でも柱と梁の不適合を優先する() {
        for i in 0..3 {
            let mut inputs = [None, None, None];
            inputs[i] = Some(Failed("不適合".into()));
            let [column, beam, elastic] = inputs;
            assert_eq!(
                RcBondAdoption::resolve(
                    column,
                    beam,
                    elastic,
                    Some((BondFinding::Omitted, "別途確認".into())),
                    false,
                    true
                ),
                Failed("不適合".into())
            );
        }
        assert_eq!(
            RcBondAdoption::resolve(
                None,
                Some(Confirmed),
                None,
                Some((BondFinding::Failed, "外部".into())),
                true,
                true
            ),
            Failed("外部".into())
        );
        assert_eq!(
            RcBondAdoption::resolve(
                Some(Pending("未確認".into())),
                None,
                None,
                Some((BondFinding::Passed, "外部".into())),
                true,
                true
            ),
            Confirmed
        );
        assert!(matches!(
            RcBondAdoption::resolve(None, Some(Confirmed), None, None, false, true),
            Pending(_)
        ));
    }

    #[test]
    fn 梁の照査不能理由を保ち梁入力なしは未確認として扱う() {
        assert_eq!(
            RcBondAdoption::decide_design(
                None,
                Some(Err("梁の入力が未確認")),
                None,
                None,
                true,
                true,
            ),
            Pending("梁の入力が未確認".into())
        );
        assert!(matches!(
            RcBondAdoption::decide_design(None, None, None, None, true, false),
            Pending(reason) if reason.contains("未確認")
        ));
    }
}
