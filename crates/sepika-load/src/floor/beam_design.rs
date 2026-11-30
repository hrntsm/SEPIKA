//! 床領域の分配結果（[`super::distribute_region`]）から領域内小梁の設計部材力を求める。
//!
//! 領域内小梁（[`sepika_core::model::FloorRegion::secondary_beams`]）の断面検定は、
//! 幾何から負担幅を再導出せず、荷重分配と同じ `BeamLoad`（`LoadTarget::Span`）を
//! 単純梁として重ね合わせる。床板境界が途中節点で分割されていても、小梁材軸上に
//! 載る `Span` は全長へ合成する（T 字取り付きの片側欠落を防ぐ）。

use std::collections::{HashMap, HashSet};

use sepika_core::geom::MEMBER_AXIS_TOL_MM;
use sepika_core::ids::{NodeId, SecondaryMemberId, SlabId};
use sepika_core::model::{ElementKind, MemberLoadKind, Model, Slab, SlabShape, SupportMemberId};
use sepika_core::units::GRAVITY_MM_S2;

use super::fem::{simple_beam_moment_at, simple_reactions};
use super::geometry::dist3;
use super::types::{BeamLoad, LoadShape, LoadTarget};
use super::{
    distribute_slab_geometry, resolve_distribution_supports, resolve_edges_to_span,
    FloorDistributionError, PolygonIntegrationOptions,
};
use crate::cascade::SupportIssues;
use crate::secondary::project_on_segment;
use sepika_core::model::SecondaryBeamAxis;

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

fn load_intensity_up_to(load: &MemberLoadKind, x: f64) -> f64 {
    match *load {
        MemberLoadKind::Point { a, p } => {
            if x >= a {
                p
            } else {
                0.0
            }
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            if b <= a || x <= a {
                return 0.0;
            }
            let x_eff = x.min(b);
            let m = (w2 - w1) / (b - a);
            let c = w1 - m * a;
            let integral_linear = |s0: f64, s1: f64| {
                let f = |s: f64| m * s * s / 2.0 + c * s;
                f(s1) - f(s0)
            };
            integral_linear(a, x_eff)
        }
    }
}

fn simple_beam_shear_at(loads: &[MemberLoadKind], x: f64, r_i: f64) -> f64 {
    let loaded: f64 = loads.iter().map(|l| load_intensity_up_to(l, x)).sum();
    r_i - loaded
}

/// 曲げ・せん断の最大値を探す分割数（スパンをこの数で等分。端点を含む）。
pub const JOIST_FORCE_SAMPLE_DIVISIONS: usize = 64;
/// たわみ積分・最大値探索の分割数。
pub const JOIST_DEFLECTION_SAMPLE_DIVISIONS: usize = 80;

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

/// 単純梁（両端ピン）の最大たわみ [mm]。
fn simple_beam_max_deflection(
    loads: &[MemberLoadKind],
    span: f64,
    young: f64,
    inertia: f64,
) -> Result<f64, &'static str> {
    let ei = beam_flexural_rigidity(young, inertia)?;
    if span <= 1e-9 || loads.is_empty() {
        return Ok(0.0);
    }
    const N: usize = JOIST_DEFLECTION_SAMPLE_DIVISIONS;
    let h = span / N as f64;
    let kappa: Vec<f64> = (0..=N)
        .map(|i| simple_beam_moment_at(loads, span, i as f64 * h) / ei)
        .collect();
    if kappa.iter().any(|v| !v.is_finite()) {
        return Err("曲率を有限値として算定できません");
    }
    let mut integral_kappa_l = 0.0;
    for j in 0..N {
        integral_kappa_l += (kappa[j] + kappa[j + 1]) / 2.0 * (span - (j as f64 + 0.5) * h) * h;
    }
    let mut max_d = 0.0_f64;
    for i in 0..=N {
        let x = i as f64 * h;
        let mut area = 0.0;
        for j in 0..i {
            let s_mid = (j as f64 + 0.5) * h;
            let kap = (kappa[j] + kappa[j + 1]) / 2.0;
            area += kap * (x - s_mid) * h;
        }
        let d = area - x / span * integral_kappa_l;
        if !d.is_finite() {
            return Err("たわみ積分を有限値として算定できません");
        }
        max_d = max_d.max(d.abs());
    }
    Ok(max_d)
}

/// 梁の設計部材力（重ね合わせ）。支持条件（両端支持／片持ち）は算定側が選ぶ。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeamExtremes {
    /// 最大曲げモーメント [N·mm]（絶対値）。
    pub m_max: f64,
    /// 最大せん断力 `[N]`（絶対値）。
    pub q_max: f64,
    /// 最大たわみ `[mm]`（絶対値）。
    pub deflection: f64,
    /// 表示用の等価等分布線荷重 [N/mm]（合計荷重 / スパン）。
    pub w_equiv: f64,
}

/// `loads` を単純梁として重ね合わせ、設計に用いる最大値を返す。
/// E [N/mm²]・Iy `[mm⁴]`・EIが正の有限値でない場合、たわみ算定が非有限になる場合はエラー。
pub fn simple_beam_extremes(
    loads: &[MemberLoadKind],
    span: f64,
    young: f64,
    inertia: f64,
) -> Result<BeamExtremes, &'static str> {
    beam_flexural_rigidity(young, inertia)?;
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
    const N: usize = JOIST_FORCE_SAMPLE_DIVISIONS;
    let r_i: f64 = loads.iter().map(|l| simple_reactions(l, span).0).sum();
    let mut m_max = 0.0_f64;
    let mut q_max = 0.0_f64;
    for i in 0..=N {
        let x = span * i as f64 / N as f64;
        m_max = m_max.max(simple_beam_moment_at(loads, span, x).abs());
        q_max = q_max.max(simple_beam_shear_at(loads, x, r_i).abs());
    }
    let total: f64 = loads.iter().map(member_load_total).sum();
    Ok(BeamExtremes {
        m_max,
        q_max,
        deflection: simple_beam_max_deflection(loads, span, young, inertia)?,
        w_equiv: total / span,
    })
}

/// `MemberLoadKind` 1件のみが作用する片持ち梁（基端 i、先端 j 自由）の、
/// 基端から `x` [mm] の曲げモーメント。
fn single_load_cantilever_moment_at(load: &MemberLoadKind, l: f64, x: f64) -> f64 {
    match *load {
        MemberLoadKind::Point { a, p } => {
            let a = a.clamp(0.0, l);
            if x < a {
                -p * (a - x)
            } else {
                0.0
            }
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            if b <= a {
                return 0.0;
            }
            let s1 = x.clamp(a, b);
            if b <= s1 {
                return 0.0;
            }
            let m = (w2 - w1) / (b - a);
            let c = w1 - m * a;
            let f = |s: f64| m * s.powi(3) / 3.0 + (c - m * x) * s * s / 2.0 - c * x * s;
            -(f(b) - f(s1))
        }
    }
}

/// `loads` 列の片持ち梁（基端 i、先端 j 自由）の曲げモーメントを、基端から `x` [mm] で評価する。
fn cantilever_moment_at(loads: &[MemberLoadKind], l: f64, x: f64) -> f64 {
    loads
        .iter()
        .map(|load| single_load_cantilever_moment_at(load, l, x))
        .sum()
}

/// `loads` 列のうち基端から `x` [mm] より先にある荷重の合計 [N]（片持ち梁のせん断力）。
fn cantilever_shear_at(loads: &[MemberLoadKind], x: f64) -> f64 {
    loads
        .iter()
        .map(|load| match *load {
            MemberLoadKind::Point { a, p } => {
                if a > x {
                    p
                } else {
                    0.0
                }
            }
            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                if b <= a {
                    return 0.0;
                }
                let s1 = x.clamp(a, b);
                if b <= s1 {
                    return 0.0;
                }
                let w_s1 = w1 + (w2 - w1) * (s1 - a) / (b - a);
                (w_s1 + w2) / 2.0 * (b - s1)
            }
        })
        .sum()
}

/// 片持ち梁（基端固定・先端自由）の最大たわみ [mm]。
fn cantilever_max_deflection(
    loads: &[MemberLoadKind],
    span: f64,
    young: f64,
    inertia: f64,
) -> Result<f64, &'static str> {
    let ei = beam_flexural_rigidity(young, inertia)?;
    if span <= 1e-9 || loads.is_empty() {
        return Ok(0.0);
    }
    const N: usize = JOIST_DEFLECTION_SAMPLE_DIVISIONS;
    let h = span / N as f64;
    let kappa: Vec<f64> = (0..=N)
        .map(|i| cantilever_moment_at(loads, span, i as f64 * h) / ei)
        .collect();
    if kappa.iter().any(|v| !v.is_finite()) {
        return Err("曲率を有限値として算定できません");
    }
    let mut slope = vec![0.0_f64; N + 1];
    for j in 0..N {
        slope[j + 1] = slope[j] + (kappa[j] + kappa[j + 1]) / 2.0 * h;
    }
    let mut max_d = 0.0_f64;
    let mut v = 0.0_f64;
    for j in 0..N {
        v += (slope[j] + slope[j + 1]) / 2.0 * h;
        if !v.is_finite() {
            return Err("たわみ積分を有限値として算定できません");
        }
        max_d = max_d.max(v.abs());
    }
    Ok(max_d)
}

/// `loads` を片持ち梁（基端固定・先端自由）として重ね合わせ、設計に用いる最大値を返す。
/// E [N/mm²]・Iy `[mm⁴]`・EIが正の有限値でない場合、たわみ算定が非有限になる場合はエラー。
pub fn cantilever_extremes(
    loads: &[MemberLoadKind],
    span: f64,
    young: f64,
    inertia: f64,
) -> Result<BeamExtremes, &'static str> {
    beam_flexural_rigidity(young, inertia)?;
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
    const N: usize = JOIST_FORCE_SAMPLE_DIVISIONS;
    let mut m_max = 0.0_f64;
    let mut q_max = 0.0_f64;
    for i in 0..=N {
        let x = span * i as f64 / N as f64;
        m_max = m_max.max(cantilever_moment_at(loads, span, x).abs());
        q_max = q_max.max(cantilever_shear_at(loads, x).abs());
    }
    let total: f64 = loads.iter().map(member_load_total).sum();
    Ok(BeamExtremes {
        m_max,
        q_max,
        deflection: cantilever_max_deflection(loads, span, young, inertia)?,
        w_equiv: total / span,
    })
}

/// 二次部材小梁 1 本ぶんの分配荷重。
#[derive(Clone, Debug, PartialEq)]
pub struct SecondaryBeamLoads {
    /// 分配 `Span` を単純梁荷重へ変換した重ね合わせ。
    pub member_loads: Vec<MemberLoadKind>,
    /// 代表床板（所属床領域の `slab_ids` 先頭。無いときは `None`）。
    pub rep_slab_id: Option<SlabId>,
    /// この材軸へ分配がその辺へ `Span` を出すと期待される床板。
    pub expected_slab_ids: HashSet<SlabId>,
    /// 重ね合わせに実際に載った床板。
    pub contributed_slab_ids: HashSet<SlabId>,
}

fn coord(model: &Model, id: NodeId) -> Option<[f64; 3]> {
    model.nodes.get(id.index()).map(|n| n.coord)
}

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

/// 片側欠落とみなすカバー率の下限（材軸長に対する載荷区間）。既定 0.5。
pub const JOIST_COVER_MIN_RATIO: f64 = 0.5;

/// 分配荷重が空でなく、材軸の半分以上を覆っていれば長さカバーは足りる。
pub fn beam_distribution_is_sufficient(loads: &[MemberLoadKind], span: f64) -> bool {
    !loads.is_empty()
        && span > 1e-9
        && covered_length_of_loads(loads, span) / span + 1e-9 >= JOIST_COVER_MIN_RATIO
}

/// 期待床板の寄与がすべて重ね合わせに載っているか。
pub fn beam_expected_slabs_covered(
    expected: &HashSet<SlabId>,
    contributed: &HashSet<SlabId>,
) -> bool {
    expected.iter().all(|id| contributed.contains(id))
}

/// 期待床板が空でなく、各床板の寄与があり、載荷長さも半分以上なら検定に使える。
pub fn beam_distribution_is_ready(entry: &SecondaryBeamLoads, span: f64) -> bool {
    !entry.expected_slab_ids.is_empty()
        && beam_expected_slabs_covered(&entry.expected_slab_ids, &entry.contributed_slab_ids)
        && beam_distribution_is_sufficient(&entry.member_loads, span)
}

fn nearest_beam_dist(model: &Model, p0: [f64; 3], p1: [f64; 3]) -> f64 {
    let mut best = f64::INFINITY;
    for e in &model.elements {
        if !e.kind.is_primary_frame_support() || e.nodes.len() != 2 {
            continue;
        }
        let (Some(a), Some(b)) = (coord(model, e.nodes[0]), coord(model, e.nodes[1])) else {
            continue;
        };
        let d = point_dist_to_axis(p0, a, b).max(point_dist_to_axis(p1, a, b));
        if d < best {
            best = d;
        }
    }
    best
}

fn segment_on_beam_only(
    model: &Model,
    p0: [f64; 3],
    p1: [f64; 3],
    axes: &[SecondaryBeamAxis],
) -> bool {
    // 小梁材軸上にあれば大梁並走でも落とさない（10 mm 以内の並走で欠落するのを防ぐ）。
    let on_beam = axes.iter().any(|axis| {
        project_on_segment(p0, axis.a, axis.b, MEMBER_AXIS_TOL_MM).is_some()
            && project_on_segment(p1, axis.a, axis.b, MEMBER_AXIS_TOL_MM).is_some()
    });
    if on_beam {
        return false;
    }
    model.elements.iter().any(|e| {
        if e.kind != ElementKind::Beam || e.nodes.len() != 2 {
            return false;
        }
        let (Some(a), Some(b)) = (coord(model, e.nodes[0]), coord(model, e.nodes[1])) else {
            return false;
        };
        project_on_segment(p0, a, b, MEMBER_AXIS_TOL_MM).is_some()
            && project_on_segment(p1, a, b, MEMBER_AXIS_TOL_MM).is_some()
    })
}

fn point_dist_to_axis(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len = dist3(a, b);
    if len <= 1e-9 {
        return dist3(p, a);
    }
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let t = ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / (len * len)).clamp(0.0, 1.0);
    dist3(p, lerp3(a, b, t))
}

/// 二次部材小梁の自重を単純梁の等分布荷重 [N/mm] として返す（設計重量）。
///
/// 自重算定（`enumerate_self_weight`）と同じ設計単位体積重量（鋼材 78.5 kN/m³・
/// その他は密度×g）と鉄骨割増に、階共通被覆を加算する。被覆の解決失敗はエラー。
pub fn beam_self_weight_udl(
    model: &Model,
    sm: &sepika_core::model::SecondaryMember,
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
        model
            .load_cfg
            .as_ref()
            .map(|c| c.effective_steel_factor())
            .unwrap_or(1.0)
    };
    mat.validate_design_self_weight(
        &format!("二次部材 {}", sm.id.0),
        "二次部材のDL・地震用重量・小梁設計",
    )?;
    let w = mat.design_unit_weight_n_per_mm3() * sec.resolved_area()? * factor + coating;
    Ok((w > 0.0).then_some(w))
}

/// 二次部材小梁の物理質量相当の自重 [N/mm]（質量行列・動的解析用）。
/// 材料領域の物理質量に鉄骨割増を掛ける。CFTコアは割増しない。
/// 被覆は設計重量と同じ値を加算し、解決失敗はエラー。
pub fn beam_mass_equiv_udl(
    model: &Model,
    sm: &sepika_core::model::SecondaryMember,
) -> Result<Option<f64>, String> {
    let coating = crate::fireproof::secondary_line_weight(model, sm)?;
    let (Some(mat), Some(sec)) = (
        model.secondary_material(sm),
        sm.section.and_then(|id| model.sections.get(id.index())),
    ) else {
        return Ok(None);
    };
    let is_cft = matches!(
        sec.shape.as_ref(),
        Some(
            sepika_core::section_shape::SectionShape::CftBox { .. }
                | sepika_core::section_shape::SectionShape::CftPipe { .. }
        )
    );
    let factor = if mat.fc.is_some() && !is_cft {
        1.0
    } else {
        model
            .load_cfg
            .as_ref()
            .map(|c| c.effective_steel_factor())
            .unwrap_or(1.0)
    };
    let material = |id: Option<sepika_core::ids::MaterialId>| {
        id.and_then(|id| model.materials.get(id.index()))
    };
    let mass_per_length = sepika_core::model::SectionMassProperties::try_from_section(
        sec,
        Some(mat),
        model.secondary_rebar_material(sm),
        model.secondary_shear_rebar_material(sm),
        material(sec.steel_material),
    )?
    .mass_per_length;
    let factored_mass_per_length = if is_cft {
        let core = sec
            .shape
            .as_ref()
            .map(|shape| shape.try_cft_core_props())
            .transpose()?
            .flatten()
            .ok_or_else(|| format!("CFT断面 {} のコアを解決できません", sec.name))?;
        mass_per_length
            + (factor - 1.0) * (mass_per_length - mat.cft_core_mass_density() * core.area)
    } else {
        mass_per_length * factor
    };
    let w = factored_mass_per_length * GRAVITY_MM_S2 + coating;
    Ok((w > 0.0).then_some(w))
}

/// 全床領域の [`crate::floor::distribute_region`] 出力から、小梁へ荷重を載せる。
///
/// 床板境界の `Span` は、両端が小梁材軸上にあれば（節点対の完全一致を要求しない）
/// その小梁の局所座標へ写して重ねる。部分区間 `t` も同じ。大梁材軸上の `Span` は除外する
/// （ただし同じ位置に小梁がある場合は小梁側を優先する）。
/// 1 本の `Span` が複数の小梁材軸に載りうる場合は、端点の材軸距離が最小の 1 本だけに載せる。
///
/// 期待床板が 0 枚の材軸には載せない（並走・未割当への奪取を防ぐ）。期待床板は、
/// 境界が材軸に載り、かつその床板の分配がその辺へ `Span` を出す囲まれ床板である。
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
    let axes = model.secondary_beam_axes();
    let mut failed_slabs = HashMap::new();
    let mut tagged = Vec::new();
    for slab in &model.slabs {
        let d = distribute_slab_geometry(
            model,
            slab,
            w_of(slab),
            PolygonIntegrationOptions::default(),
        )?;
        let supports = match resolve_distribution_supports(model, slab, &d.loads) {
            Ok(supports) => supports,
            Err(error @ FloorDistributionError::AttachedSlabSupportUse(_)) if !issues.local => {
                return Err(error);
            }
            Err(
                FloorDistributionError::Support(reason)
                | FloorDistributionError::AttachedSlabSupportUse(reason),
            ) => {
                issues.report(&reason)?;
                failed_slabs.insert(slab.id, reason);
                None
            }
            Err(error) => return Err(error),
        };
        for bl in resolve_edges_to_span(model, slab, d.loads, supports) {
            tagged.push((slab, bl));
        }
    }
    let mut expected: HashMap<SecondaryMemberId, HashSet<SlabId>> = HashMap::new();
    for (slab, bl) in &tagged {
        let Some((p0, p1, loaded_len)) = span_points(model, bl) else {
            continue;
        };
        if loaded_len <= 1e-9 {
            continue;
        }
        for axis in &axes {
            if !span_belongs_to_axis(model, p0, p1, axis) {
                continue;
            }
            let key = axis.member;
            if !slab_in_beam_scope(model, key, slab.id) {
                continue;
            }
            expected.entry(key).or_default().insert(slab.id);
        }
    }

    let candidates: Vec<&SecondaryBeamAxis> = axes
        .iter()
        .filter(|axis| {
            let key = axis.member;
            expected.get(&key).is_some_and(|s| !s.is_empty())
        })
        .collect();

    let mut map: HashMap<SecondaryMemberId, SecondaryBeamLoads> = HashMap::new();
    for axis in &candidates {
        let key = axis.member;
        let expected_slab_ids = expected.get(&key).cloned().unwrap_or_default();
        let rep_slab_id = expected_slab_ids.iter().copied().min_by_key(|id| id.0);
        map.insert(
            key,
            SecondaryBeamLoads {
                member_loads: Vec::new(),
                rep_slab_id,
                expected_slab_ids,
                contributed_slab_ids: HashSet::new(),
            },
        );
    }

    let mut leftover = Vec::new();
    let mut placements = Vec::new();
    for (slab, bl) in tagged {
        let placement = span_points(model, &bl).and_then(|(p0, p1, len)| {
            secondary_receiver(model, &axes, &candidates, p0, p1, len)
                .map(|(key, span)| (key, span, len))
        });
        if let std::collections::hash_map::Entry::Vacant(failed) = failed_slabs.entry(slab.id) {
            let receiver = match placement {
                Some((key, ..)) => Some(SupportMemberId::Secondary(key)),
                None if matches!(slab.shape, SlabShape::Enclosed) => boundary_receiver(&bl),
                None => None,
            };
            if let Some(reason) =
                receiver.and_then(|receiver| validate_floor_receiver(model, receiver).err())
            {
                let reason = format!("床板 {}: {reason}", slab.id.0);
                issues.report(&reason)?;
                failed.insert(reason);
            }
        }
        let Some((key, [mut s0, mut s1], loaded_len)) = placement else {
            leftover.push((slab.id, bl));
            continue;
        };
        let flip = s1 + 1e-9 < s0;
        if flip {
            std::mem::swap(&mut s0, &mut s1);
        }
        let piece = load_shape_to_member_loads(&bl.shape, loaded_len, flip);
        placements.push((slab.id, key, piece, loaded_len, s0, s1));
    }
    for (slab, key, piece, len, s0, s1) in placements {
        if let Some(reason) = failed_slabs.get(&slab) {
            issues.block(key, reason);
        } else {
            let entry = map.get_mut(&key).expect("分配候補");
            entry
                .member_loads
                .extend(map_loads_onto_axis(&piece, len, s0, s1));
            entry.contributed_slab_ids.insert(slab);
        }
    }
    Ok((
        map,
        leftover
            .into_iter()
            .filter_map(|(id, load)| (!failed_slabs.contains_key(&id)).then_some(load))
            .collect(),
    ))
}

fn secondary_receiver(
    model: &Model,
    axes: &[SecondaryBeamAxis],
    candidates: &[&SecondaryBeamAxis],
    p0: [f64; 3],
    p1: [f64; 3],
    loaded_len: f64,
) -> Option<(SecondaryMemberId, [f64; 2])> {
    if loaded_len <= 1e-9 || segment_on_beam_only(model, p0, p1, axes) {
        return None;
    }
    let mut best: Option<(f64, SecondaryMemberId, [f64; 2])> = None;
    for axis in candidates {
        let Some(s0) = project_on_segment(p0, axis.a, axis.b, MEMBER_AXIS_TOL_MM) else {
            continue;
        };
        let Some(s1) = project_on_segment(p1, axis.a, axis.b, MEMBER_AXIS_TOL_MM) else {
            continue;
        };
        let distance =
            point_dist_to_axis(p0, axis.a, axis.b).max(point_dist_to_axis(p1, axis.a, axis.b));
        if best.is_none_or(|(best_d, ..)| distance + 1e-9 < best_d) {
            best = Some((distance, axis.member, [s0, s1]));
        }
    }
    let (distance, key, span) = best?;
    (nearest_beam_dist(model, p0, p1) + 1e-9 >= distance).then_some((key, span))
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
    if loads.is_empty() {
        return Ok(());
    }
    let axes = model.secondary_beam_axes();
    let candidates: Vec<_> = axes
        .iter()
        .filter(|axis| slab_in_beam_scope(model, axis.member, slab.id))
        .collect();
    for load in loads {
        let receiver = span_points(model, load)
            .and_then(|(p0, p1, len)| secondary_receiver(model, &axes, &candidates, p0, p1, len))
            .map(|(key, _)| SupportMemberId::Secondary(key))
            .or_else(|| boundary_receiver(load));
        if let Some(receiver) = receiver {
            validate_floor_receiver(model, receiver)
                .map_err(|reason| super::floor_support_error(slab, reason))?;
        }
    }
    Ok(())
}

fn span_points(model: &Model, bl: &BeamLoad) -> Option<([f64; 3], [f64; 3], f64)> {
    let (c0, c1, t) = match bl.target {
        LoadTarget::Span { nodes: [n0, n1], t } => (coord(model, n0)?, coord(model, n1)?, t),
        LoadTarget::Secondary { member, t } => {
            let (a, b, _) = model.secondary_member_axis(model.secondary_member(member)?)?;
            (a, b, t)
        }
        _ => return None,
    };
    let p0 = lerp3(c0, c1, t[0]);
    let p1 = lerp3(c0, c1, t[1]);
    let loaded_len = dist3(p0, p1);
    Some((p0, p1, loaded_len))
}

fn span_belongs_to_axis(
    model: &Model,
    p0: [f64; 3],
    p1: [f64; 3],
    axis: &SecondaryBeamAxis,
) -> bool {
    if project_on_segment(p0, axis.a, axis.b, MEMBER_AXIS_TOL_MM).is_none()
        || project_on_segment(p1, axis.a, axis.b, MEMBER_AXIS_TOL_MM).is_none()
    {
        return false;
    }
    let candidate_d =
        point_dist_to_axis(p0, axis.a, axis.b).max(point_dist_to_axis(p1, axis.a, axis.b));
    let nearest_d = nearest_beam_dist(model, p0, p1);
    nearest_d + 1e-9 >= candidate_d
}

fn slab_in_beam_scope(model: &Model, beam_id: SecondaryMemberId, slab_id: SlabId) -> bool {
    for region in &model.floor_regions {
        if region.secondary_beams.iter().any(|j| j.id == beam_id) {
            return region.slab_ids.contains(&slab_id)
                || model.slab(slab_id).is_some_and(|s| s.is_attached());
        }
    }
    true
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

/// 床板分配から荷重が得られず、断面検定対象から外れる二次部材小梁の本数。
///
/// 断面未割当の部材は数えない。
pub fn secondary_beams_missing_distribution(
    model: &Model,
) -> Result<usize, FloorDistributionError> {
    Ok(secondary_beam_distribution_gaps(model)?.total())
}

/// 二次部材小梁の分配欠落を理由別に数える（診断用。1 本は最も具体的な理由へ排他集計）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SecondaryBeamDistributionGaps {
    /// 期待床板の寄与が欠けている本数。
    pub missing_expected_slabs: usize,
    /// 期待床板は揃っているが載荷長さが半分未満の本数。
    pub short_cover: usize,
    /// 分配荷重が無い、または期待床板が 0 枚の本数。
    pub no_distribution: usize,
}

impl SecondaryBeamDistributionGaps {
    /// 断面検定しない二次部材小梁の合計本数。
    pub fn total(self) -> usize {
        self.missing_expected_slabs + self.short_cover + self.no_distribution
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
        match distribution.get(&sm.id) {
            Some(e)
                if !beam_expected_slabs_covered(&e.expected_slab_ids, &e.contributed_slab_ids) =>
            {
                gaps.missing_expected_slabs += 1;
            }
            Some(e) if beam_distribution_is_sufficient(&e.member_loads, span) => {}
            Some(e) if !e.member_loads.is_empty() => {
                gaps.short_cover += 1;
            }
            _ => {
                gaps.no_distribution += 1;
            }
        }
    }
    Ok(gaps)
}

#[cfg(test)]
mod tests {
    use super::super::types::LoadShape;
    use super::*;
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
            (ex.deflection - d).abs() / d < 2e-3,
            "defl={}",
            ex.deflection
        );
        assert!((ex.w_equiv - w).abs() < 1e-9);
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
            (ex.deflection - d).abs() / d < 2e-3,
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
            (ex.deflection - d).abs() / d < 2e-3,
            "defl={}",
            ex.deflection
        );
    }

    #[test]
    fn cantilever_extremes_flipped_base_matches() {
        // 基端が nodes[1] のときは荷重を鏡映して評価する。自由端から 1000 の荷重は
        // 基端から 3000 であり、鏡映後は基端から 3000 の荷重と一致する。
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
        // 片側だけの半区間荷重15000 Nを下回らないことを下限とする。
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
    }

    #[test]
    fn distribution_mq_vs_uniform_tributary_width() {
        let model = square_model_with_shared_beam();
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let key = sepika_core::ids::SecondaryMemberId(4);
        let entry = map.get(&key).expect("共有辺");
        assert_eq!(entry.expected_slab_ids.len(), 2);
        assert_eq!(entry.contributed_slab_ids.len(), 2);
        assert!(beam_distribution_is_ready(entry, 4000.0));
        let l = 4000.0_f64;
        let ex = simple_beam_extremes(&entry.member_loads, l, 205_000.0, 1.0e8).unwrap();
        let w_trib = 15.0_f64;
        let m_trib = w_trib * l * l / 8.0;
        let q_trib = w_trib * l / 2.0;
        // 分配経路は負担幅一様より系統的に小さい（大梁伝達と同じ 45°）。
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
        // 等価等分布 7.5 の閉形式と比較（三角/台形の重ねでも合計は一致）。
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
    fn beam_distribution_cover_rejects_half_span() {
        let l = 4000.0;
        let half = vec![MemberLoadKind::Distributed {
            a: 0.0,
            b: 1800.0,
            w1: 7.5,
            w2: 7.5,
        }];
        assert!(!beam_distribution_is_sufficient(&half, l));
        let full = vec![MemberLoadKind::Distributed {
            a: 0.0,
            b: l,
            w1: 7.5,
            w2: 7.5,
        }];
        assert!(beam_distribution_is_sufficient(&full, l));
        assert!((covered_length_of_loads(&half, l) - 1800.0).abs() < 1e-9);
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
            beam_distribution_is_sufficient(&map[&k_shared].member_loads, 4000.0),
            "共有辺のカバーが足りない"
        );
    }

    #[test]
    fn one_sided_slab_is_ready_when_only_one_slab_emits() {
        let mut model = square_model_with_shared_beam();
        model.slabs.pop();
        model.floor_regions[0].slab_ids = vec![SlabId(0)];
        let w_of = |_: &Slab| 0.005_f64;
        let map = secondary_beam_distribution_loads(&model, w_of).unwrap();
        let key = sepika_core::ids::SecondaryMemberId(4);
        let entry = map.get(&key).expect("片側でも期待床板があれば載る");
        assert_eq!(entry.expected_slab_ids.len(), 1);
        assert!(entry.expected_slab_ids.contains(&SlabId(0)));
        assert!(beam_distribution_is_ready(entry, 4000.0));
    }

    #[test]
    fn missing_expected_slab_is_not_ready() {
        let expected = HashSet::from([SlabId(0), SlabId(1)]);
        let contributed = HashSet::from([SlabId(0)]);
        assert!(!beam_expected_slabs_covered(&expected, &contributed));
        let loads = vec![MemberLoadKind::Distributed {
            a: 0.0,
            b: 4000.0,
            w1: 7.5,
            w2: 7.5,
        }];
        let entry = SecondaryBeamLoads {
            member_loads: loads,
            rep_slab_id: Some(SlabId(0)),
            expected_slab_ids: expected,
            contributed_slab_ids: contributed,
        };
        assert!(!beam_distribution_is_ready(&entry, 4000.0));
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
