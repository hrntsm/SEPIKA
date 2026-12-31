//! 床領域の分配結果（[`super::distribute_region`]）から領域内小梁の設計部材力を求める。
//!
//! 床板割当領域の支持部材と有向区間で、分割された辺荷重を同じ小梁上に重ね合わせる。

use std::collections::{HashMap, HashSet};

#[cfg(test)]
use sepika_core::geom::MEMBER_AXIS_TOL_MM;
use sepika_core::ids::{NodeId, SecondaryMemberId, SlabId};
use sepika_core::model::{BeamSupport, MemberLoadKind, Model, Slab, SupportMemberId};

use super::response::beam_response;
use super::types::{BeamLoad, LoadShape, LoadTarget};
use super::{
    distribute_slab_geometry, resolve_edges_to_span, FloorDistributionError,
    PolygonIntegrationOptions,
};
use crate::cascade::{SelfWeightBasis, SupportIssues};
#[cfg(test)]
use crate::secondary::project_on_segment;

/// 節点対を順不同キー `(min, max)` に正規化する。
pub fn span_node_key(a: NodeId, b: NodeId) -> (NodeId, NodeId) {
    if a.0 <= b.0 {
        (a, b)
    } else {
        (b, a)
    }
}

/// 分配結果 1 件の線荷重形状を、小梁スパン上の [`MemberLoadKind`] 列へ変換する。
///
/// `len` は支持間距離 `[mm]`。`flip` が true のとき、荷重作用位置をスパン終端から見た
/// 座標へ鏡映する（分配側の `Span.nodes` 順と二次部材の `nodes` 順が逆のとき）。
pub fn load_shape_to_member_loads(shape: &LoadShape, len: f64, flip: bool) -> Vec<MemberLoadKind> {
    if len <= 1e-9 {
        return Vec::new();
    }
    let mut out = match *shape {
        LoadShape::Uniform { w } => vec![MemberLoadKind::Distributed {
            a: 0.0,
            b: len,
            w1: w,
            w2: w,
        }],
        LoadShape::Linear { w_i, w_j } => vec![MemberLoadKind::Distributed {
            a: 0.0,
            b: len,
            w1: w_i,
            w2: w_j,
        }],
        LoadShape::Triangle { w0 } => {
            let mid = len / 2.0;
            vec![
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: mid,
                    w1: 0.0,
                    w2: w0,
                },
                MemberLoadKind::Distributed {
                    a: mid,
                    b: len,
                    w1: w0,
                    w2: 0.0,
                },
            ]
        }
        LoadShape::Trapezoid { w0, a, b } => {
            vec![
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: a,
                    w1: 0.0,
                    w2: w0,
                },
                MemberLoadKind::Distributed {
                    a,
                    b: a + b,
                    w1: w0,
                    w2: w0,
                },
                MemberLoadKind::Distributed {
                    a: a + b,
                    b: len,
                    w1: w0,
                    w2: 0.0,
                },
            ]
        }
        LoadShape::Point { p, x } => vec![MemberLoadKind::Point { a: x, p }],
    };
    if flip {
        out = out
            .into_iter()
            .map(|load| flip_member_load(&load, len))
            .collect();
    }
    out
}

fn flip_member_load(load: &MemberLoadKind, len: f64) -> MemberLoadKind {
    match *load {
        MemberLoadKind::Point { a, p } => MemberLoadKind::Point { a: len - a, p },
        MemberLoadKind::Distributed { a, b, w1, w2 } => MemberLoadKind::Distributed {
            a: len - b,
            b: len - a,
            w1: w2,
            w2: w1,
        },
    }
}

/// `loads` の材軸位置を材端で鏡映する。片持ち梁の基端を座標原点へ移す用途に使う。
pub fn flip_member_loads(loads: &[MemberLoadKind], len: f64) -> Vec<MemberLoadKind> {
    loads
        .iter()
        .map(|load| flip_member_load(load, len))
        .collect()
}

fn beam_flexural_rigidity(young: f64, inertia: f64) -> Result<f64, &'static str> {
    if !young.is_finite() || young <= 0.0 {
        return Err("ヤング係数Eは正の有限値が必要です");
    }
    if !inertia.is_finite() || inertia <= 0.0 {
        return Err("断面二次モーメントIyは正の有限値が必要です");
    }
    let ei = young * inertia;
    if !ei.is_finite() || ei <= 0.0 {
        return Err("曲げ剛性EIを正の有限値として算定できません");
    }
    Ok(ei)
}

/// 梁の設計部材力（重ね合わせ）。支持条件（両端支持／片持ち）は算定側が選ぶ。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeamExtremes {
    /// 両端・中央の曲げモーメント [N·mm] の最大絶対値。
    pub m_max: f64,
    /// 両端内側・中央両側のせん断力の最大絶対値 `[N]`。
    pub q_max: f64,
    /// 最大たわみ `[mm]`（絶対値）。
    pub deflection: f64,
    /// 表示用の等価等分布線荷重 [N/mm]（合計荷重 / スパン）。
    pub w_equiv: f64,
}

/// 指定した支持条件で、小梁の指定断面の曲げ・せん断力と最大たわみを返す。
/// E [N/mm²]・Iy [mm⁴]・EI は正の有限値が必要。
pub fn joist_extremes(
    loads: &[MemberLoadKind],
    span: f64,
    young: f64,
    inertia: f64,
    support: BeamSupport,
) -> Result<BeamExtremes, &'static str> {
    let ei = beam_flexural_rigidity(young, inertia)?;
    if !span.is_finite() {
        return Err("スパンが有限値ではありません");
    }
    if span <= 1e-9 || loads.is_empty() {
        return Ok(BeamExtremes {
            m_max: 0.0,
            q_max: 0.0,
            deflection: 0.0,
            w_equiv: 0.0,
        });
    }
    let response = beam_response(loads, span, ei, support)?;
    let sections = response.design_sections();
    if sections
        .iter()
        .any(|s| !s.moment.is_finite() || !s.shear.is_finite())
    {
        return Err("指定断面の曲げモーメントとせん断力は有限値が必要です");
    }
    let m_max = sections.iter().map(|s| s.moment.abs()).fold(0.0, f64::max);
    let q_max = sections.iter().map(|s| s.shear.abs()).fold(0.0, f64::max);
    let total_n: f64 = response.reactions.into_iter().sum();
    Ok(BeamExtremes {
        m_max,
        q_max,
        deflection: response.maximum_abs_displacement_mm()?,
        w_equiv: total_n / span,
    })
}

/// 両端支持の小梁の指定断面の曲げ・せん断力と最大たわみを返す。
/// E [N/mm²]・Iy [mm⁴]・EI は正の有限値が必要。
pub fn simple_beam_extremes(
    loads: &[MemberLoadKind],
    span: f64,
    young: f64,
    inertia: f64,
) -> Result<BeamExtremes, &'static str> {
    joist_extremes(loads, span, young, inertia, BeamSupport::Pinned)
}

/// 始端固定・終端自由の小梁の指定断面の曲げ・せん断力と最大たわみを返す。
/// E [N/mm²]・Iy [mm⁴]・EI は正の有限値が必要。
pub fn cantilever_extremes(
    loads: &[MemberLoadKind],
    span: f64,
    young: f64,
    inertia: f64,
) -> Result<BeamExtremes, &'static str> {
    joist_extremes(loads, span, young, inertia, BeamSupport::FixedStart)
}

/// 二次部材小梁 1 本ぶんの分配荷重。
#[derive(Clone, Debug, PartialEq, Default)]
pub struct SecondaryBeamLoads {
    /// 分配 `Span` を単純梁荷重へ変換した重ね合わせ。
    pub member_loads: Vec<MemberLoadKind>,
    unset: bool,
    /// この小梁を支持辺に持つ床板の最小ID。
    pub rep_slab_id: Option<SlabId>,
    /// 重ね合わせに実際に載った床板。
    pub contributed_slab_ids: HashSet<SlabId>,
}

#[cfg(test)]
fn coord(model: &Model, id: NodeId) -> Option<[f64; 3]> {
    model.nodes.get(id.index()).map(|n| n.coord)
}

#[cfg(test)]
fn lerp3(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

/// 分配辺の局所長さ `loaded_len` 上の荷重を、材軸区間 `[s0, s1]` へ写す。
/// 合計力は保存する（長さが変われば線荷重強度を逆比でスケールする）。
fn map_loads_onto_axis(
    loads: &[MemberLoadKind],
    loaded_len: f64,
    s0: f64,
    s1: f64,
) -> Vec<MemberLoadKind> {
    if loaded_len <= 1e-9 {
        return Vec::new();
    }
    let axis_len = (s1 - s0).abs();
    let scale = axis_len / loaded_len;
    let w_scale = if axis_len > 1e-9 {
        loaded_len / axis_len
    } else {
        1.0
    };
    loads
        .iter()
        .map(|load| match *load {
            MemberLoadKind::Point { a, p } => MemberLoadKind::Point {
                a: s0 + a * scale,
                p,
            },
            MemberLoadKind::Distributed { a, b, w1, w2 } => MemberLoadKind::Distributed {
                a: s0 + a * scale,
                b: s0 + b * scale,
                w1: w1 * w_scale,
                w2: w2 * w_scale,
            },
        })
        .collect()
}

/// 分配荷重が材軸を覆う長さの合計 `[mm]`（重なりは結合）。集中荷重は区間 0。
pub fn covered_length_of_loads(loads: &[MemberLoadKind], span: f64) -> f64 {
    if span <= 1e-9 {
        return 0.0;
    }
    let mut ivs: Vec<(f64, f64)> = loads
        .iter()
        .filter_map(|l| match l {
            MemberLoadKind::Point { .. } => None,
            MemberLoadKind::Distributed { a, b, .. } => {
                let lo = (*a).min(*b).clamp(0.0, span);
                let hi = (*a).max(*b).clamp(0.0, span);
                (hi - lo > 1e-9).then_some((lo, hi))
            }
        })
        .collect();

    if ivs.is_empty() {
        return 0.0;
    }
    ivs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut cover = 0.0;
    let (mut cur_lo, mut cur_hi) = ivs[0];
    for &(lo, hi) in ivs.iter().skip(1) {
        if lo <= cur_hi + 1e-6 {
            cur_hi = cur_hi.max(hi);
        } else {
            cover += cur_hi - cur_lo;
            cur_lo = lo;
            cur_hi = hi;
        }
    }
    cover + (cur_hi - cur_lo)
}

/// 小梁に接する床板の割当が確定していること。版なし・一方向床の非負担辺も含む。
pub fn beam_distribution_is_ready(entry: &SecondaryBeamLoads, span: f64) -> bool {
    !entry.unset && span.is_finite() && span > 1e-9
}

/// 二次部材小梁の自重を単純梁の等分布荷重 [N/mm] として返す（設計重量）。
///
/// 自重算定（`enumerate_self_weight`）と同じ設計単位体積重量（鋼材 78.5 kN/m³・
/// その他は密度×g）と鉄骨割増に、階共通被覆を加算する。被覆の解決失敗はエラー。
pub fn beam_self_weight_udl(
    model: &Model,
    sm: &sepika_core::model::SecondaryMember,
) -> Result<Option<f64>, String> {
    beam_line_weight(model, sm, SelfWeightBasis::Design)
}

/// 二次部材小梁の物理質量相当の自重 [N/mm]（質量行列・動的解析用）。
/// 材料領域の物理質量に鉄骨割増を掛ける。
/// 被覆は設計重量と同じ値を加算し、解決失敗はエラー。
pub fn beam_mass_equiv_udl(
    model: &Model,
    sm: &sepika_core::model::SecondaryMember,
) -> Result<Option<f64>, String> {
    beam_line_weight(model, sm, SelfWeightBasis::MassEquiv)
}

fn beam_line_weight(
    model: &Model,
    sm: &sepika_core::model::SecondaryMember,
    basis: SelfWeightBasis,
) -> Result<Option<f64>, String> {
    let coating = crate::fireproof::secondary_line_weight(model, sm)?;
    let (Some(mat), Some(sec)) = (
        model.secondary_material(sm),
        sm.section.and_then(|id| model.sections.get(id.index())),
    ) else {
        return Ok(None);
    };
    let factor = if mat.fc.is_some() {
        1.0
    } else {
        model.member_steel_factor(sepika_core::model::SupportMemberId::Secondary(sm.id))?
    };
    let bare_n_per_mm = match basis {
        SelfWeightBasis::Design => {
            mat.validate_design_self_weight(
                &format!("二次部材 {}", sm.id.0),
                "二次部材のDL・地震用重量・小梁設計",
            )?;
            mat.design_unit_weight_n_per_mm3() * sec.resolved_area()? * factor
        }
        SelfWeightBasis::MassEquiv => sepika_core::units::to_internal::mass_to_weight_n(
            sepika_core::model::SectionMassProperties::try_from_section(
                sec,
                Some(mat),
                model.secondary_rebar_material(sm),
                model.secondary_shear_rebar_material(sm),
            )?
            .mass_per_length
                * factor,
        ),
    };
    let id = sepika_core::model::SupportMemberId::Secondary(sm.id);
    let q = model.member_finish_n_mm2(id, None)?;
    let perimeter_mm = crate::story_gen::finish_perimeter(
        sec.width,
        sec.depth,
        sm.kind == sepika_core::model::SecondaryMemberKind::Post,
    );
    if q > 0. && perimeter_mm <= 0. {
        return Err(format!(
            "二次部材 #{} の仕上げ周長を算定できません",
            sm.id.0
        ));
    }
    let w = bare_n_per_mm + coating + model.weight_settings.extra_line_n_mm(id)? + q * perimeter_mm;
    Ok((w > 0.0).then_some(w))
}

/// 床板の支持辺に指定した小梁へその材軸の有向区間に従って分配する。
pub fn secondary_beam_distribution_loads(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
) -> Result<HashMap<SecondaryMemberId, SecondaryBeamLoads>, FloorDistributionError> {
    Ok(secondary_beam_distribution_split(model, w_of)?.0)
}

/// [`secondary_beam_distribution_loads`] に加えて、**どの二次部材にも載らなかった**
/// 辺荷重を返す。
///
/// 二次部材が受け持った辺荷重は、その反力として主架構へ渡る（逐次伝達。
/// [`crate::cascade`]）。そのぶんをそのまま主架構へ載せると二重計上になるため、
/// 荷重同期側は残りだけを主架構へ解決する。**どの辺荷重が二次部材に載ったかの判定は
/// ここ 1 か所に置く**（検定側と荷重同期側で判定が食い違うと、解析では受け側が
/// 架け側の反力を受けているのに検定では受けていない、という不整合が生じる）。
pub fn secondary_beam_distribution_split(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
) -> Result<
    (
        HashMap<SecondaryMemberId, SecondaryBeamLoads>,
        Vec<BeamLoad>,
    ),
    FloorDistributionError,
> {
    secondary_beam_distribution(model, w_of, &mut SupportIssues::default())
}

pub(crate) fn secondary_beam_distribution(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
    issues: &mut SupportIssues,
) -> Result<
    (
        HashMap<SecondaryMemberId, SecondaryBeamLoads>,
        Vec<BeamLoad>,
    ),
    FloorDistributionError,
> {
    let mut map = HashMap::new();
    let mut leftover = Vec::new();
    let mut assigned = HashMap::with_capacity(model.slabs.len());

    for region in &model.floor_assignment_regions.regions {
        let id = region.assignment.plate();
        if let Some(id) = id {
            if assigned.insert(id, region).is_some() || model.slab(id).is_none() {
                return Err(FloorDistributionError::InvalidBoundary(format!(
                    "床板 {} の割当が重複、または床板がありません",
                    id.0
                )));
            }
        }
        for edge in &region.boundary {
            let SupportMemberId::Secondary(key) = edge.support else {
                continue;
            };

            let entry = map.entry(key).or_insert_with(SecondaryBeamLoads::default);
            entry.unset |= region.assignment.is_unset();
            if let Some(id) = id {
                entry.rep_slab_id = Some(entry.rep_slab_id.map_or(id, |other| other.min(id)));
            }
        }
    }

    let axes = model.secondary_beam_axes();
    for slab in &model.slabs {
        let Some(region) = assigned.remove(&slab.id) else {
            return Err(FloorDistributionError::InvalidBoundary(format!(
                "床板 {} の割当がないか床板が重複しています",
                slab.id.0
            )));
        };
        let d = distribute_slab_geometry(
            model,
            slab,
            Some(region),
            w_of(slab),
            PolygonIntegrationOptions::default(),
        )?;
        let loads = resolve_edges_to_span(model, slab, Some(region), &axes, d.loads)?;
        if let Err(reason) = validate_receivers(model, &loads) {
            let message = format!("床板 {}: {reason}", slab.id.0);
            issues.report(&message)?;
            for bl in loads {
                if let LoadTarget::Secondary { member, .. } = bl.target {
                    issues.block(member, &message);
                }
            }
            continue;
        }
        for bl in loads {
            let LoadTarget::Secondary { member, t } = bl.target else {
                leftover.push(bl);
                continue;
            };
            let entry = map.entry(member).or_default();
            entry.rep_slab_id = Some(entry.rep_slab_id.map_or(slab.id, |id| id.min(slab.id)));
            let (_, _, span_mm) = model
                .secondary_member(member)
                .and_then(|sm| model.secondary_member_axis(sm))
                .ok_or_else(|| {
                    super::floor_support_error(
                        slab,
                        format!("小梁 {} の材軸がありません", member.0),
                    )
                })?;
            let [a, b] = t.map(|x| x * span_mm);
            let len_mm = (a - b).abs();
            let piece = load_shape_to_member_loads(&bl.shape, len_mm, a > b);
            if piece.is_empty() {
                return Err(super::floor_support_error(
                    slab,
                    format!("小梁 {} への分配区間が空です", member.0),
                ));
            }
            entry
                .member_loads
                .extend(map_loads_onto_axis(&piece, len_mm, a.min(b), a.max(b)));
            entry.contributed_slab_ids.insert(slab.id);
        }
    }
    Ok((map, leftover))
}

fn boundary_receiver(load: &BeamLoad) -> Option<SupportMemberId> {
    match load.target {
        LoadTarget::Span { .. } => Some(SupportMemberId::Primary(load.elem)),
        LoadTarget::Secondary { member, .. } => Some(SupportMemberId::Secondary(member)),
        _ => None,
    }
}

fn validate_floor_receiver(model: &Model, receiver: SupportMemberId) -> Result<(), String> {
    use sepika_core::model::FrameSectionUse;
    match receiver {
        SupportMemberId::Primary(id) => crate::secondary::validate_girder_receiver(model, id),
        SupportMemberId::Secondary(id) => {
            let member = model
                .secondary_member(id)
                .ok_or_else(|| format!("支持部材 {} がありません", id.0))?;
            model.validate_secondary_primary_overlap(member)?;
            if member.kind.section_use() != FrameSectionUse::Beam
                || member
                    .section
                    .and_then(|id| model.section(id))
                    .is_none_or(|s| s.require_use(FrameSectionUse::Beam).is_err())
            {
                return Err(format!("支持部材 {} の小梁用途を確認できません", id.0));
            }
            Ok(())
        }
    }
}

pub(super) fn validate_enclosed_distribution(
    model: &Model,
    slab: &Slab,
    loads: &[BeamLoad],
) -> Result<(), FloorDistributionError> {
    validate_receivers(model, loads).map_err(|reason| super::floor_support_error(slab, reason))
}

fn validate_receivers(model: &Model, loads: &[BeamLoad]) -> Result<(), String> {
    let mut checked = HashSet::new();
    for load in loads {
        let receiver = boundary_receiver(load).ok_or("分配先の支持辺がありません")?;
        if checked.insert(receiver) {
            validate_floor_receiver(model, receiver)?;
        }
    }
    Ok(())
}

/// `member_loads` を二次部材の節点順 `(a, b)` に合わせて向きを揃える。
pub fn orient_member_loads(
    loads: &[MemberLoadKind],
    span_len: f64,
    distribution_nodes: (NodeId, NodeId),
    beam_nodes: (NodeId, NodeId),
) -> Vec<MemberLoadKind> {
    let flip = distribution_nodes != beam_nodes;
    if flip {
        loads
            .iter()
            .map(|l| flip_member_load(l, span_len))
            .collect()
    } else {
        loads.to_vec()
    }
}

/// 床板の割当や支持境界が未確定の二次部材小梁の本数。
///
/// 断面未割当の部材は数えない。
pub fn secondary_beams_missing_distribution(
    model: &Model,
) -> Result<usize, FloorDistributionError> {
    Ok(secondary_beam_distribution_gaps(model)?.total())
}

/// 小梁の支持境界や床板割当に関する診断。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SecondaryBeamDistributionGaps {
    /// 境界が未確定、または隣接する床板割当領域が未設定の本数。
    pub no_distribution: usize,
}

impl SecondaryBeamDistributionGaps {
    /// 断面検定しない二次部材小梁の合計本数。
    pub fn total(self) -> usize {
        self.no_distribution
    }
}

/// [`secondary_beams_missing_distribution`] の内訳。
pub fn secondary_beam_distribution_gaps(
    model: &Model,
) -> Result<SecondaryBeamDistributionGaps, FloorDistributionError> {
    use sepika_core::model::{LoadPurpose, SecondaryMemberKind};

    let w_of = |s: &Slab| model.slab_intensity(s, LoadPurpose::Beam);
    let distribution = secondary_beam_distribution_loads(model, w_of)?;

    let mut gaps = SecondaryBeamDistributionGaps::default();
    for sm in model.beams() {
        if sm.kind != SecondaryMemberKind::Beam {
            continue;
        }
        if sm.section.is_none() {
            continue;
        }
        model
            .validate_secondary_primary_overlap(sm)
            .map_err(FloorDistributionError::InvalidBoundary)?;
        let Some((_, _, span)) = model.secondary_member_axis(sm) else {
            gaps.no_distribution += 1;
            continue;
        };
        if !distribution
            .get(&sm.id)
            .is_some_and(|e| beam_distribution_is_ready(e, span))
        {
            gaps.no_distribution += 1;
        }
    }
    Ok(gaps)
}

#[cfg(test)]
mod tests {
    use super::super::types::LoadShape;
    use super::*;

    fn member_load_total(load: &MemberLoadKind) -> f64 {
        match *load {
            MemberLoadKind::Point { p, .. } => p,
            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                if b <= a {
                    0.0
                } else {
                    (w1 + w2) / 2.0 * (b - a)
                }
            }
        }
    }

    use sepika_core::ids::SectionId;
    use sepika_core::ids::{ElemId, FloorRegionId};
    use sepika_core::model::{
        AreaLoad, DistributionMethod, ElementData, ElementKind, EndCondition, FloorRegion,
        ForceRegime, FrameSectionUse, LocalAxis, MemberLoadKind, Node, SecondaryMember,
        SecondaryMemberKind, Section, Slab, SlabPlate,
    };

    fn square_model_with_shared_beam() -> Model {
        let mk_node = |id: u32, x: f64, y: f64| Node {
            id: NodeId(id),
            coord: [x, y, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        };
        let nodes = vec![
            mk_node(0, 0.0, 0.0),
            mk_node(1, 4000.0, 0.0),
            mk_node(2, 4000.0, 4000.0),
            mk_node(3, 0.0, 4000.0),
            mk_node(4, 2000.0, 0.0),
            mk_node(5, 2000.0, 4000.0),
        ];
        let mk_beam = |id: u32, i: u32, j: u32| ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        let elements = vec![
            mk_beam(0, 0, 1),
            mk_beam(1, 1, 2),
            mk_beam(2, 2, 3),
            mk_beam(3, 3, 0),
        ];
        let plate = SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section: None,
            loads: vec![AreaLoad {
                kind: "DL".into(),
                value: 0.005,
            }],
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        };
        let mut region = FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        );
        region.secondary_beams = vec![SecondaryMember {
            display_local_axis: None,
            id: sepika_core::ids::SecondaryMemberId(4),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Supported([
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                    position: 0.5,
                },
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                    position: 0.5,
                },
            ]),
            section: Some(SectionId(1)),
            name: "J".into(),
        }];
        let mut model = Model {
            nodes,
            elements,
            sections: vec![
                Section {
                    frame_use: Some(FrameSectionUse::Girder),
                    ..Section::zero(SectionId(0), "G".into())
                },
                Section {
                    frame_use: Some(FrameSectionUse::Beam),
                    ..Section::zero(SectionId(1), "B".into())
                },
            ],
            floor_regions: vec![region],
            ..Default::default()
        };
        model.rebuild_floor_assignment_regions();
        let first = model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(0), NodeId(4), NodeId(5), NodeId(3)],
                plate.clone(),
            )
            .expect("左半分の割当領域");
        let second = model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(4), NodeId(1), NodeId(2), NodeId(5)],
                plate,
            )
            .expect("右半分の割当領域");
        model.floor_regions[0].slab_ids = vec![first, second];
        model
    }

    #[test]
    fn beam_deflection_rejects_invalid_stiffness_and_nonfinite_integration() {
        let loads = [MemberLoadKind::Point {
            a: 2000.0,
            p: 1000.0,
        }];
        for extremes in [simple_beam_extremes, cantilever_extremes] {
            for young in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                assert_eq!(
                    extremes(&loads, 4000.0, young, 1.0e8),
                    Err("ヤング係数Eは正の有限値が必要です")
                );
            }
            for inertia in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                assert!(extremes(&loads, 4000.0, 205_000.0, inertia).is_err());
            }
            assert_eq!(
                extremes(&loads, 4000.0, 205_000.0, f64::MAX),
                Err("曲げ剛性EIを正の有限値として算定できません")
            );
            assert_eq!(
                extremes(&loads, 4000.0, 1.0e-300, 1.0),
                Err("たわみ積分を有限値として算定できません")
            );
            assert!(extremes(&loads, 4000.0, f64::MIN_POSITIVE, 1.0).is_err());
            assert!(extremes(&loads, 4000.0, f64::MIN_POSITIVE, f64::MIN_POSITIVE).is_err());
        }
    }

    #[test]
    fn joist_shear_uses_both_sides_of_midspan_and_only_member_sides_at_ends() {
        for (a, b, expected_n) in [
            (1000., 2000., 75_000.),
            (2000., 3000., 75_000.),
            (1000., 1200., 5_000.),
            (0., 4000., 0.),
        ] {
            let loads = [
                MemberLoadKind::Point { a, p: 100_000. },
                MemberLoadKind::Point { a: b, p: -100_000. },
            ];
            let ex = simple_beam_extremes(&loads, 4000., 205_000., 1.0e8).unwrap();
            assert!((ex.q_max - expected_n).abs() < 1e-7, "{a}..{b}: {ex:?}");
        }
    }

    #[test]
    fn simple_beam_extremes_uniform_matches_closed_form() {
        let w = 10.0_f64;
        let l = 4000.0_f64;
        let loads = vec![MemberLoadKind::Distributed {
            a: 0.0,
            b: l,
            w1: w,
            w2: w,
        }];
        let e = 205_000.0;
        let i = 1.0e8;
        let ex = simple_beam_extremes(&loads, l, e, i).unwrap();
        let m = w * l * l / 8.0;
        let q = w * l / 2.0;
        let d = 5.0 * w * l.powi(4) / (384.0 * e * i);
        assert!((ex.m_max - m).abs() / m < 1e-6, "m_max={}", ex.m_max);
        assert!((ex.q_max - q).abs() / q < 1e-6, "q_max={}", ex.q_max);
        assert!(
            (ex.deflection - d).abs() / d < 1e-12,
            "defl={}",
            ex.deflection
        );
        assert!((ex.w_equiv - w).abs() < 1e-9);
    }

    #[test]
    fn simple_beam_uses_midspan_moment_even_when_quarter_point_moment_is_larger() {
        let loads = [MemberLoadKind::Point {
            a: 1000.0,
            p: 100_000.0,
        }];
        let ex = simple_beam_extremes(&loads, 4000.0, 205_000.0, 1.0e8).unwrap();
        assert_eq!(ex.m_max, 50.0e6);
        assert_eq!(ex.q_max, 75_000.0);
        // L/4 の集中荷重では最大たわみ位置は (1 - √5/4)L。
        assert!((ex.deflection - 4.544_853_612_804_454).abs() < 1e-10);
    }

    #[test]
    fn simple_beam_combines_partial_linear_and_point_loads_at_midspan() {
        let loads = [
            MemberLoadKind::Distributed {
                a: 1000.0,
                b: 2000.0,
                w1: 0.0,
                w2: 12.0,
            },
            MemberLoadKind::Distributed {
                a: 2000.0,
                b: 3000.0,
                w1: 12.0,
                w2: 0.0,
            },
            MemberLoadKind::Point {
                a: 2000.0,
                p: 1500.0,
            },
        ];
        let ex = simple_beam_extremes(&loads, 4000.0, 205_000.0, 1.0e7).unwrap();
        let l = 4000.0_f64;
        // 中央に単位荷重を置いた仮想仕事から求めた変位。
        let expected =
            (151.0 * 12.0 * l.powi(4) / 30720.0 + 1500.0 * l.powi(3) / 48.0) / (205_000.0 * 1.0e7);
        assert!((ex.deflection - expected).abs() < 1e-10);
    }

    #[test]
    fn cantilever_maximum_can_be_inside_an_interval_with_opposing_loads() {
        let loads = [
            MemberLoadKind::Point {
                a: 2000.0,
                p: 15_000.0,
            },
            MemberLoadKind::Point {
                a: 4000.0,
                p: -4000.0,
            },
        ];
        let ex = cantilever_extremes(&loads, 4000.0, 205_000.0, 1.0e7).unwrap();
        // 二つの集中荷重のたわみ角が相殺する 3L/4 で最大となる。
        let expected = 250.0 * 4000.0_f64.powi(3) / (205_000.0 * 1.0e7);
        assert!((ex.deflection - expected).abs() < 1e-10);
    }

    #[test]
    fn cantilever_uses_midspan_moment_if_end_moments_cancel() {
        let loads = [
            MemberLoadKind::Point {
                a: 1000.0,
                p: 90_000.0,
            },
            MemberLoadKind::Point {
                a: 3000.0,
                p: -30_000.0,
            },
        ];
        let ex = cantilever_extremes(&loads, 4000.0, 205_000.0, 1.0e8).unwrap();
        assert_eq!(ex.m_max, 30.0e6);
        assert_eq!(ex.q_max, 60_000.0);
    }

    #[test]
    fn cantilever_extremes_uniform_matches_closed_form() {
        // 等分布 w・L の片持ち: M=wL²/2、Q=wL、δ=wL⁴/(8EI)。
        let w = 10.0_f64;
        let l = 4000.0_f64;
        let loads = vec![MemberLoadKind::Distributed {
            a: 0.0,
            b: l,
            w1: w,
            w2: w,
        }];
        let e = 205_000.0;
        let i = 1.0e8;
        let ex = cantilever_extremes(&loads, l, e, i).unwrap();
        let m = w * l * l / 2.0;
        let q = w * l;
        let d = w * l.powi(4) / (8.0 * e * i);
        assert!((ex.m_max - m).abs() / m < 1e-6, "m_max={}", ex.m_max);
        assert!((ex.q_max - q).abs() / q < 1e-6, "q_max={}", ex.q_max);
        assert!(
            (ex.deflection - d).abs() / d < 1e-12,
            "defl={}",
            ex.deflection
        );
        assert!((ex.w_equiv - w).abs() < 1e-9);
    }

    #[test]
    fn cantilever_extremes_point_at_tip_matches_closed_form() {
        // 先端集中 P の片持ち: M=PL、Q=P、δ=PL³/(3EI)。
        let l = 4000.0_f64;
        let p = 10_000.0_f64;
        let loads = vec![MemberLoadKind::Point { a: l, p }];
        let e = 205_000.0;
        let i = 1.0e8;
        let ex = cantilever_extremes(&loads, l, e, i).unwrap();
        let m = p * l;
        let d = p * l.powi(3) / (3.0 * e * i);
        assert!((ex.m_max - m).abs() / m < 1e-6, "m_max={}", ex.m_max);
        assert!((ex.q_max - p).abs() / p < 1e-6, "q_max={}", ex.q_max);
        assert!(
            (ex.deflection - d).abs() / d < 1e-12,
            "defl={}",
            ex.deflection
        );
    }

    #[test]
    fn cantilever_extremes_flipped_base_matches() {
        let l = 4000.0_f64;
        let p = 10_000.0_f64;
        let e = 205_000.0;
        let i = 1.0e8;
        let base_at_node1 = vec![MemberLoadKind::Point { a: 1000.0, p }];
        let flipped = flip_member_loads(&base_at_node1, l);
        let expected = vec![MemberLoadKind::Point { a: 3000.0, p }];
        let a = cantilever_extremes(&flipped, l, e, i).unwrap();
        let b = cantilever_extremes(&expected, l, e, i).unwrap();
        assert!((a.m_max - b.m_max).abs() / b.m_max < 1e-9);
        assert!((a.deflection - b.deflection).abs() / b.deflection < 1e-9);
    }

    #[test]
    fn flip_member_loads_mirrors_distributed() {
        let loads = vec![MemberLoadKind::Distributed {
            a: 500.0,
            b: 1500.0,
            w1: 3.0,
            w2: 5.0,
        }];
        let flipped = flip_member_loads(&loads, 4000.0);
        match &flipped[0] {
            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                assert_eq!((*a, *b), (2500.0, 3500.0));
                assert_eq!((*w1, *w2), (5.0, 3.0));
            }
            other => panic!("Distributed ではない: {other:?}"),
        }
    }

    #[test]
    fn split_slab_edges_compose_onto_full_beam() {
        let mut model = square_model_with_shared_beam();
        model.nodes.push(Node {
            id: NodeId(6),
            coord: [2000.0, 2000.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.nodes.push(Node {
            id: NodeId(7),
            coord: [0.0, 2000.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        let plate = model.slabs[0].plate.clone();
        model.slabs.clear();
        model.floor_assignment_regions = Default::default();
        model.add_enclosed_slab_from_nodes(
            &[NodeId(0), NodeId(4), NodeId(6), NodeId(7)],
            plate.clone(),
        );
        model.add_enclosed_slab_from_nodes(
            &[NodeId(7), NodeId(6), NodeId(5), NodeId(3)],
            plate.clone(),
        );
        let third = model
            .add_enclosed_slab_from_nodes(&[NodeId(4), NodeId(1), NodeId(2), NodeId(5)], plate);
        for element in &mut model.elements {
            element.section = Some(SectionId(0));
        }
        model.floor_regions[0].slab_ids = vec![SlabId(0), SlabId(1), third];
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let key = sepika_core::ids::SecondaryMemberId(4);
        let entry = map.get(&key).expect("分割辺も全長小梁へ合成される");
        let total: f64 = entry
            .member_loads
            .iter()
            .map(|l| match l {
                MemberLoadKind::Point { p, .. } => *p,
                MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            })
            .sum();
        let unsplit = square_model_with_shared_beam();
        let unsplit_map = secondary_beam_distribution_loads(&unsplit, w_of).unwrap();
        let unsplit_total: f64 = unsplit_map[&key]
            .member_loads
            .iter()
            .map(|l| match l {
                MemberLoadKind::Point { p, .. } => *p,
                MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            })
            .sum();
        // 左側の分割境界にも荷重が伝わるため、未分割時の総量とは一致しない。
        let half = 2000.0_f64;
        let load_on = |s0: f64, s1: f64| -> f64 {
            entry
                .member_loads
                .iter()
                .map(|l| match l {
                    MemberLoadKind::Point { a, p } => {
                        if *a >= s0 - 1e-9 && *a <= s1 + 1e-9 {
                            *p
                        } else {
                            0.0
                        }
                    }
                    MemberLoadKind::Distributed { a, b, w1, w2 } => {
                        let lo = (*a).max(s0);
                        let hi = (*b).min(s1);
                        if hi <= lo {
                            return 0.0;
                        }
                        let t0 = (lo - *a) / (*b - *a);
                        let t1 = (hi - *a) / (*b - *a);
                        let w_lo = w1 + (w2 - w1) * t0;
                        let w_hi = w1 + (w2 - w1) * t1;
                        (w_lo + w_hi) / 2.0 * (hi - lo)
                    }
                })
                .sum()
        };
        let left = load_on(0.0, half);
        let right = load_on(half, 4000.0);
        assert!(
            left > 5000.0,
            "始端側半区間の荷重が薄い left={left}（左側欠落の兆候）"
        );
        assert!(right > 5000.0, "終端側半区間の荷重が薄い right={right}");
        assert!(
            total > 0.9 * (left + right).min(unsplit_total),
            "split={total} left+right={} unsplit={unsplit_total}",
            left + right
        );
        assert!(
            total > 20000.0,
            "右側だけだと ~15000。合成後はそれを十分上回る total={total}"
        );
        let (mut s_min, mut s_max) = (f64::INFINITY, 0.0_f64);
        for l in &entry.member_loads {
            match l {
                MemberLoadKind::Point { a, .. } => {
                    s_min = s_min.min(*a);
                    s_max = s_max.max(*a);
                }
                MemberLoadKind::Distributed { a, b, .. } => {
                    s_min = s_min.min(*a);
                    s_max = s_max.max(*b);
                }
            }
        }
        assert!(s_min < 200.0, "始端側が欠ける s_min={s_min}");
        assert!(s_max > 3800.0, "終端側が欠ける s_max={s_max}");
        // 左下1枚だけを残し、支持区間を1.6 mとする。
        model.nodes[7].coord[1] = 1600.;
        model.nodes[6].coord[1] = 1600.;

        for r in &mut model.floor_assignment_regions.regions[1..] {
            r.assignment = sepika_core::model::PlateAssignment::NoPlate;
        }
        model.slabs.truncate(1);
        model.floor_regions[0].slab_ids.truncate(1);
        model.slabs[0].plate.method = DistributionMethod::OneWay;
        model.slabs[0].plate.one_way = Some(sepika_core::model::OneWayDir::X);
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let entry = &map[&key];
        assert!(beam_distribution_is_ready(entry, 4000.));
        assert_eq!(
            entry.member_loads,
            vec![MemberLoadKind::Distributed {
                a: 0.,
                b: 1600.,
                w1: 5.,
                w2: 5.
            }]
        );
    }

    #[test]
    fn distribution_mq_vs_uniform_tributary_width() {
        let model = square_model_with_shared_beam();
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let key = sepika_core::ids::SecondaryMemberId(4);
        let entry = map.get(&key).expect("共有辺");
        assert_eq!(entry.contributed_slab_ids.len(), 2);
        assert!(beam_distribution_is_ready(entry, 4000.0));
        let l = 4000.0_f64;
        let ex = simple_beam_extremes(&entry.member_loads, l, 205_000.0, 1.0e8).unwrap();
        let w_trib = 15.0_f64;
        let m_trib = w_trib * l * l / 8.0;
        let q_trib = w_trib * l / 2.0;
        assert!(
            ex.m_max < 0.85 * m_trib,
            "分配 M={} が負担幅一様 M={m_trib} の 85% 未満であること",
            ex.m_max
        );
        assert!(
            ex.q_max < 0.85 * q_trib,
            "分配 Q={} が負担幅一様 Q={q_trib} の 85% 未満であること",
            ex.q_max
        );
        let m_u = 7.5 * l * l / 8.0;
        let q_u = 7.5 * l / 2.0;
        assert!((ex.w_equiv - 7.5).abs() < 0.1, "w_equiv={}", ex.w_equiv);
        // 形状が非一様なので M は等価一様と完全一致しないが、同じオーダー。
        assert!(
            (ex.m_max - m_u).abs() / m_u < 0.25,
            "m_max={} m_uniform={m_u}",
            ex.m_max
        );
        assert!(
            (ex.q_max - q_u).abs() / q_u < 0.25,
            "q_max={} q_uniform={q_u}",
            ex.q_max
        );
    }

    #[test]
    fn span_attaches_to_nearest_beam_only() {
        let mut model = square_model_with_shared_beam();
        model.nodes.push(Node {
            id: NodeId(6),
            coord: [2005.0, 0.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.nodes.push(Node {
            id: NodeId(7),
            coord: [2005.0, 4000.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.floor_regions[0]
            .secondary_beams
            .push(SecondaryMember {
                display_local_axis: None,
                id: sepika_core::ids::SecondaryMemberId(6),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                gravity_end_shares: None,
                post_distances: None,
                lateral_bracing_exclusions: None,
                kind: SecondaryMemberKind::Beam,
                ends: sepika_core::model::SecondaryMemberEnds::Detached([
                    [2005.0, 0.0, 0.0],
                    [2005.0, 4000.0, 0.0],
                ]),
                section: None,
                name: "J2".into(),
            });
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let k1 = sepika_core::ids::SecondaryMemberId(4);
        let k2 = sepika_core::ids::SecondaryMemberId(6);
        let t1 = map
            .get(&k1)
            .map(|e| {
                e.member_loads
                    .iter()
                    .map(|l| match l {
                        MemberLoadKind::Point { p, .. } => *p,
                        MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
                    })
                    .sum::<f64>()
            })
            .unwrap_or(0.0);
        let t2 = map
            .get(&k2)
            .map(|e| {
                e.member_loads
                    .iter()
                    .map(|l| match l {
                        MemberLoadKind::Point { p, .. } => *p,
                        MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
                    })
                    .sum::<f64>()
            })
            .unwrap_or(0.0);
        assert!(t1 > 10000.0, "近い小梁 t1={t1}");
        assert!(t2 < 1.0, "遠い小梁へ二重計上 t2={t2}");
    }

    #[test]
    fn 節点対の辺に重なる小梁が複数なら分配を止める() {
        let mut model = square_model_with_shared_beam();
        let mut extra = model.floor_regions[0].secondary_beams[0].clone();
        extra.id = SecondaryMemberId(15);
        model.floor_regions[0].secondary_beams.push(extra);
        let axis = &model.nodes;
        let [a, b] = [axis[4].id, axis[5].id];
        let mut e = model.elements[0].clone();
        e.id = ElemId(4);
        e.nodes = [a, b].into_iter().collect();
        model.elements.push(e);
        for region in &mut model.floor_assignment_regions.regions {
            for edge in &mut region.boundary {
                if edge.support == SupportMemberId::Secondary(SecondaryMemberId(4)) {
                    edge.support = SupportMemberId::Primary(ElemId(4));
                }
            }
        }
        let error = secondary_beam_distribution_loads(&model, |_| 0.005).unwrap_err();
        assert!(error.to_string().contains("複数の小梁"), "{error}");
    }

    #[test]
    fn 一方向床の非負担辺は直接分配ゼロで検定する() {
        let mut model = square_model_with_shared_beam();
        for slab in &mut model.slabs {
            slab.plate.method = DistributionMethod::OneWay;
            slab.plate.one_way = Some(sepika_core::model::OneWayDir::Y);
        }
        let map = secondary_beam_distribution_loads(&model, |_| 0.005).unwrap();
        let entry = &map[&SecondaryMemberId(4)];
        assert!(entry.member_loads.is_empty());
        assert!(beam_distribution_is_ready(entry, 4000.));
    }

    #[test]
    fn map_loads_onto_axis_preserves_total_force() {
        let model = square_model_with_shared_beam();
        let a = coord(&model, NodeId(4)).unwrap();
        let b = coord(&model, NodeId(5)).unwrap();
        let s0 = project_on_segment(lerp3(a, b, 0.375), a, b, MEMBER_AXIS_TOL_MM).unwrap();
        let s1 = project_on_segment(lerp3(a, b, 0.625), a, b, MEMBER_AXIS_TOL_MM).unwrap();
        assert!((s0 - 1500.0).abs() < 1e-6);
        assert!((s1 - 2500.0).abs() < 1e-6);
        for (intensity, start_mm, end_mm, expected_intensity, intensity_tolerance) in
            [(4.0, 100.0, 900.0, 5.0, 1e-9), (2.0, s0, s1, 2.0, 1e-12)]
        {
            let loaded_len = 1000.0;
            let loads =
                load_shape_to_member_loads(&LoadShape::Uniform { w: intensity }, loaded_len, false);
            let mapped = map_loads_onto_axis(&loads, loaded_len, start_mm, end_mm);
            let total: f64 = mapped.iter().map(member_load_total).sum();
            assert!(
                (total - intensity * loaded_len).abs() < 1e-6,
                "total={total}"
            );
            let MemberLoadKind::Distributed { a, b, w1, w2 } = mapped[0] else {
                panic!("{:?}", mapped[0]);
            };
            assert!((a - start_mm).abs() < 1e-9 && (b - end_mm).abs() < 1e-9);
            assert!((w1 - expected_intensity).abs() < intensity_tolerance);
            assert!((w2 - expected_intensity).abs() < intensity_tolerance);
        }
    }

    #[test]
    fn perimeter_parallel_beam_does_not_steal_beam_span() {
        let mut model = square_model_with_shared_beam();
        model.nodes.push(Node {
            id: NodeId(8),
            coord: [0.0, 5.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.nodes.push(Node {
            id: NodeId(9),
            coord: [4000.0, 5.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.floor_regions[0]
            .secondary_beams
            .push(SecondaryMember {
                display_local_axis: None,
                id: sepika_core::ids::SecondaryMemberId(8),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                gravity_end_shares: None,
                post_distances: None,
                lateral_bracing_exclusions: None,
                kind: SecondaryMemberKind::Beam,
                ends: sepika_core::model::SecondaryMemberEnds::Detached([
                    [0.0, 5.0, 0.0],
                    [4000.0, 5.0, 0.0],
                ]),
                section: None,
                name: "parallel".into(),
            });
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let k_shared = sepika_core::ids::SecondaryMemberId(4);
        let k_par = sepika_core::ids::SecondaryMemberId(8);
        let t_shared = map
            .get(&k_shared)
            .map(|e| e.member_loads.iter().map(member_load_total).sum::<f64>())
            .unwrap_or(0.0);
        let t_par = map
            .get(&k_par)
            .map(|e| e.member_loads.iter().map(member_load_total).sum::<f64>())
            .unwrap_or(0.0);
        assert!(t_shared > 20000.0, "共有辺 t_shared={t_shared}");
        assert!(t_par < 1.0, "外周並走が大梁辺を奪う t_par={t_par}");
        assert!(
            beam_distribution_is_ready(&map[&k_shared], 4000.0),
            "共有辺の荷重分配が未確定"
        );
    }

    #[test]
    fn one_sided_slab_is_ready_when_only_one_slab_emits() {
        let mut model = square_model_with_shared_beam();
        model.slabs.pop();
        for r in &mut model.floor_assignment_regions.regions {
            if r.assignment.plate() == Some(SlabId(1)) {
                r.assignment = sepika_core::model::PlateAssignment::NoPlate;
            }
        }
        model.floor_regions[0].slab_ids = vec![SlabId(0)];
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let key = sepika_core::ids::SecondaryMemberId(4);
        let entry = map.get(&key).expect("片側でも期待床板があれば載る");
        assert_eq!(entry.contributed_slab_ids.len(), 1);
        assert!(entry.contributed_slab_ids.contains(&SlabId(0)));
        assert!(beam_distribution_is_ready(entry, 4000.0));
    }

    #[test]
    fn 床板の参照欠落と二重割当は解析用分配でエラー() {
        let mut m = square_model_with_shared_beam();
        m.slabs.pop();
        assert!(secondary_beam_distribution_loads(&m, |_| 0.005).is_err());
        m.floor_assignment_regions.regions[1].assignment =
            m.floor_assignment_regions.regions[0].assignment;
        assert!(secondary_beam_distribution_loads(&m, |_| 0.005).is_err());
    }

    #[test]
    fn zero_expected_axis_does_not_receive_spans() {
        let mut model = square_model_with_shared_beam();
        model.nodes.push(Node {
            id: NodeId(10),
            coord: [8000.0, 0.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.nodes.push(Node {
            id: NodeId(11),
            coord: [8000.0, 4000.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.unassigned_beams.push(SecondaryMember {
            display_local_axis: None,
            id: sepika_core::ids::SecondaryMemberId(10),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Detached([
                [8000.0, 0.0, 0.0],
                [8000.0, 4000.0, 0.0],
            ]),
            section: None,
            name: "far".into(),
        });
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let k_far = sepika_core::ids::SecondaryMemberId(10);
        let k_shared = sepika_core::ids::SecondaryMemberId(4);
        assert!(
            !map.contains_key(&k_far),
            "期待床板 0 枚の材軸は付着先にしない"
        );
        assert!(beam_distribution_is_ready(&map[&k_shared], 4000.0));
    }
}
