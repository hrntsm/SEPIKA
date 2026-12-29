//! スラブ面荷重の大梁・小梁・柱への分配。
//!
//! 責務ごとにサブモジュールへ分割している:
//! - `types` — 基本型（[`LoadShape`]・[`Cmq`]・[`LoadTarget`]・[`BeamLoad`]）と辺荷重ヘルパ
//! - `geometry` — 幾何ヘルパ（座標取得・距離・矩形判定）
//! - `fem` — 固定端モーメント・せん断（CMQ）の閉形式公式
//! - `rect` — 矩形床の分配戦略（三角形・台形／一方向／負担面積／小梁二段階）
//! - `polygon` — 多角形床の負担面積法（最近接辺グリッドサンプリング）
//!
//! 本モジュールにはこれらを束ねるディスパッチャ [`distribute_slab`] と、床領域単位の
//! 束ね役 [`distribute_region`] を置く。
//!
//! # 床領域と床板の分配
//!
//! 床領域（大梁の 1 スパン区画）は、床領域内が小梁でさらに細かい打設単位に分かれていれば
//! 複数の床板（[`Slab`]）を持つ。[`distribute_region`] は床領域内の各床板を**独立に**
//! [`distribute_slab_w`] へ渡し、各辺荷重を床板割当領域の境界に従って実支持部材へ解決する
//! （`resolve_edges_to_span`）。主架構の辺は `LoadTarget::Span`、二次部材の辺は
//! `LoadTarget::Secondary` となり、二次部材が受け持った荷重は逐次伝達（[`crate::cascade`]）が
//! 両端反力へ変換して主架構へ渡す。支持先を解決できない辺は `LoadTarget::Edge` のまま残り、
//! 呼び出し側（`sepika-job::auto_loads`）が捨てる。

mod beam_design;
mod fem;
mod geometry;
mod polygon;
mod rect;
pub mod response;
mod types;
pub(crate) use beam_design::secondary_beam_distribution;

pub use beam_design::{
    beam_distribution_is_ready, beam_mass_equiv_udl, beam_self_weight_udl, cantilever_extremes,
    covered_length_of_loads, flip_member_loads, joist_extremes, load_shape_to_member_loads,
    orient_member_loads, secondary_beam_distribution_gaps, secondary_beam_distribution_loads,
    secondary_beam_distribution_split, secondary_beams_missing_distribution, simple_beam_extremes,
    span_node_key, BeamExtremes, SecondaryBeamDistributionGaps,
};
pub(crate) use fem::fem_uniform;
pub use fem::{fixed_end_moments, simple_beam_moment_at, simple_reactions};
pub use geometry::{
    point_in_slab_boundary, slab_clear_spans_mm, slab_design_spans_mm, slab_dimensions,
    slab_dimensions_of,
};
pub use polygon::{
    integrate_polygon, PolygonDistribution, PolygonDistributionError, PolygonIntegrationOptions,
};
pub use types::{BeamLoad, Cmq, LoadShape, LoadTarget};

/// 分配荷重と、多角形経路の面積・格子・誤差診断。
#[derive(Clone, Debug)]
pub struct SlabDistribution {
    pub loads: Vec<BeamLoad>,
    pub polygon: Option<PolygonDistribution>,
}

use geometry::boundary_coords;
use polygon::distribute_polygon;
use rect::distribute_rect;
use sepika_core::model::{FloorRegion, Model, Slab, SupportMemberId};

#[derive(Clone, Debug, PartialEq)]
pub enum FloorDistributionError {
    Polygon(PolygonDistributionError),
    InvalidBoundary(String),
    Support(String),
    SelfWeight(String),
    ShortDirectionOnSquare { slab_id: sepika_core::ids::SlabId },
    ShortDirectionRequiresRectangle { slab_id: sepika_core::ids::SlabId },
}

impl std::fmt::Display for FloorDistributionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Polygon(error) => error.fmt(f),
            Self::InvalidBoundary(message) => f.write_str(message),
            Self::Support(message) => f.write_str(message),
            Self::SelfWeight(message) => f.write_str(message),
            Self::ShortDirectionOnSquare { slab_id } => write!(
                f,
                "床板 {} は X・Y スパンが同寸の正方形のため、短辺方向を決められません。X または Y を指定してください。",
                slab_id.0
            ),
            Self::ShortDirectionRequiresRectangle { slab_id } => write!(
                f,
                "床板 {} の短辺方向指定は矩形床にのみ対応しています。X または Y を指定してください。",
                slab_id.0
            ),
        }
    }
}

impl std::error::Error for FloorDistributionError {}

fn validate_direction(slab: &Slab, coords: &[[f64; 3]]) -> Result<(), FloorDistributionError> {
    use sepika_core::model::{DistributionMethod, OneWayDir};
    if slab.method() == DistributionMethod::OneWay
        && !matches!(slab.one_way(), Some(OneWayDir::X | OneWayDir::Y))
    {
        match slab_dimensions_of(coords) {
            Some((x, y)) if (x - y).abs() < 1e-6 => {
                return Err(FloorDistributionError::ShortDirectionOnSquare { slab_id: slab.id })
            }
            None if slab.one_way() == Some(OneWayDir::Short) => {
                return Err(FloorDistributionError::ShortDirectionRequiresRectangle {
                    slab_id: slab.id,
                })
            }
            _ => {}
        }
    }
    Ok(())
}

pub fn validate_one_way_directions(model: &Model) -> Result<(), FloorDistributionError> {
    for slab in &model.slabs {
        validate_direction(slab, &boundary_coords(model, slab).unwrap_or_default())?;
    }
    Ok(())
}

#[cfg(test)]
use fem::{fem_trapezoid, fem_triangle};

/// 床板の面荷重を境界（および二次部材経由の節点荷重）へ分配する。
/// 自重の参照が未解決、または鋼の物理単位重量が固定設計値を超える場合はエラー。
///
/// - 境界が矩形（[`slab_dimensions`] が `Some` を返す）→ 矩形床の分配
///   （`distribute_rect`）。一方向の指定があればその方向（全体座標 X/Y）へ、
///   なければ境界辺 0・2 が負担する。
/// - それ以外（三角形・台形・五角形などの多角形）→ 多角形の負担面積法
///   （`distribute_polygon`）。ただし短辺方向指定は入力エラーとする。
///
/// いずれの経路も総和保存（Σ大梁荷重 (+Σ小梁反力・Σ柱集中荷重) = w×面積）を満たすよう
/// 設計している（床は全体座標 XY 平面内（Z一定）にあることを仮定する）。
pub fn distribute_slab(
    model: &Model,
    slab: &Slab,
) -> Result<Vec<BeamLoad>, FloorDistributionError> {
    let loads = distribute_slab_w(model, slab, model.slab_dead_intensity(slab))?;
    model
        .validate_slab_design_self_weight(slab, "床板の設計DL分配")
        .map_err(FloorDistributionError::SelfWeight)?;
    Ok(loads)
}

/// 指定した面荷重強度 `w`（N/mm²）のみを床板の境界へ分配する。
///
/// 分岐ロジックは [`distribute_slab`] と同一で、荷重源だけを引数 `w` に差し替える。
/// これにより DL（固定荷重）と LL（積載荷重）を別々の荷重ケースへ分配できる
/// （用途別（床用/小梁用/大梁・柱・基礎用/地震力用）の積載荷重の使い分けや、荷重組合せでの DL/LL 係数分けに用いる）。
/// ゼロ荷重でも境界の幾何と参照を検査する。
pub fn distribute_slab_w(
    model: &Model,
    slab: &Slab,
    w: f64,
) -> Result<Vec<BeamLoad>, FloorDistributionError> {
    Ok(
        distribute_slab_w_with_diagnostics(model, slab, w, PolygonIntegrationOptions::default())?
            .loads,
    )
}

/// 面荷重 [N/mm²] を分配し、多角形では辺別面積・格子・誤差上界も返す。
/// 要求誤差は多角形経路に適用する。境界の幾何・参照異常はゼロ荷重時もエラー。
pub fn distribute_slab_w_with_diagnostics(
    model: &Model,
    slab: &Slab,
    w: f64,
    options: PolygonIntegrationOptions,
) -> Result<SlabDistribution, FloorDistributionError> {
    let distribution = distribute_slab_geometry(model, slab, w, options)?;
    let resolved = resolve_edges_to_span(model, slab, distribution.loads.clone())?;
    beam_design::validate_enclosed_distribution(model, slab, &resolved)?;
    Ok(distribution)
}

pub(crate) fn plan_area_mm2(model: &Model, slab: &Slab) -> Result<f64, FloorDistributionError> {
    let coords = boundary_coords(model, slab).ok_or_else(|| {
        FloorDistributionError::InvalidBoundary(format!(
            "床板 {} の境界参照を解決できません",
            slab.id.0
        ))
    })?;
    area_mm2(&coords)
}

fn area_mm2(coords: &[[f64; 3]]) -> Result<f64, FloorDistributionError> {
    let outline = polygon::local_polygon(coords).map_err(FloorDistributionError::Polygon)?;
    Ok(sepika_core::geom::polygon::area(&outline))
}

fn distribute_slab_geometry(
    model: &Model,
    slab: &Slab,
    w: f64,
    options: PolygonIntegrationOptions,
) -> Result<SlabDistribution, FloorDistributionError> {
    let mut loads = Vec::new();
    if let Some(id) = slab.section() {
        model
            .section(id)
            .ok_or_else(|| {
                FloorDistributionError::InvalidBoundary(format!(
                    "床板 {}: 断面 {} がありません",
                    slab.id.0, id.0
                ))
            })?
            .require_use(sepika_core::model::FrameSectionUse::Slab)
            .map_err(|reason| {
                FloorDistributionError::InvalidBoundary(format!("床板 {}: {reason}", slab.id.0))
            })?;
    }
    if !w.is_finite() {
        return Err(FloorDistributionError::InvalidBoundary(
            "床板の面荷重が非有限".into(),
        ));
    }
    validate_enclosed_boundary(model, slab)?;
    let coords = boundary_coords(model, slab).ok_or_else(|| {
        FloorDistributionError::InvalidBoundary(format!(
            "床板 {} の境界参照を解決できません",
            slab.id.0
        ))
    })?;
    if coords.len() < 3 || coords.iter().flatten().any(|x| !x.is_finite()) {
        return Err(FloorDistributionError::InvalidBoundary(
            "床板の境界頂点不足または非有限座標".into(),
        ));
    }
    let area = area_mm2(&coords)?;
    validate_direction(slab, &coords)?;
    let polygon = match slab_dimensions_of(&coords) {
        Some((lx, ly)) => {
            if w != 0.0 {
                distribute_rect(slab, &coords, lx, ly, w, &mut loads)?;
            }
            None
        }
        None if slab.method() == sepika_core::model::DistributionMethod::TwoWayGrid => {
            return Err(FloorDistributionError::InvalidBoundary(format!(
                "床板 {}: 100 mm分割には矩形床が必要です",
                slab.id.0
            )))
        }
        None => Some(
            distribute_polygon(&coords, w, &mut loads, options)
                .map_err(FloorDistributionError::Polygon)?,
        ),
    };
    let expected_n = w * area;
    let total_n: f64 = loads.iter().map(|l| l.cmq.q_i + l.cmq.q_j).sum();
    if !expected_n.is_finite()
        || !total_n.is_finite()
        || (total_n - expected_n).abs() > 1e-9 * expected_n.abs()
    {
        return Err(floor_support_error(
            slab,
            format!("床板荷重 {expected_n} N と支持辺への分配合計 {total_n} N が一致しません"),
        ));
    }
    Ok(SlabDistribution { loads, polygon })
}

fn floor_support_error(slab: &Slab, reason: String) -> FloorDistributionError {
    FloorDistributionError::Support(format!("床板 {}: {reason}", slab.id.0))
}

fn validate_enclosed_boundary(model: &Model, slab: &Slab) -> Result<(), FloorDistributionError> {
    let invalid = |reason: String| {
        FloorDistributionError::InvalidBoundary(format!("床板 {}: {reason}", slab.id.0))
    };
    let region = model
        .slab_assignment_region(slab.id)
        .ok_or_else(|| invalid("支持境界なし（全周支持以外は未対応）".into()))?;
    if region.boundary.len() < 3 {
        return Err(invalid("支持境界不足（自由辺・支持欠落は未対応）".into()));
    }
    let mut intervals = Vec::new();
    for edge in &region.boundary {
        if edge
            .span
            .iter()
            .any(|t| !t.is_finite() || *t < 0.0 || *t > 1.0)
            || edge.span[0] == edge.span[1]
        {
            return Err(invalid("支持辺の有向区間が不正".into()));
        }
        let (a, b) = model
            .support_member_axis(edge.support)
            .ok_or_else(|| invalid(format!("支持部材 {:?} の参照不明", edge.support)))?;
        if a.iter().chain(b.iter()).any(|x| !x.is_finite()) {
            return Err(invalid("支持部材の非有限座標".into()));
        }
        if let SupportMemberId::Primary(id) = edge.support {
            if model
                .element(id)
                .is_none_or(|e| !e.kind.is_primary_frame_support() || e.nodes.len() != 2)
            {
                return Err(invalid(format!(
                    "支持部材 {} は2節点の曲げ線材ではありません",
                    id.0
                )));
            }
        }
        let at = |t| sepika_core::geom::vec3::lerp(a, b, t);
        intervals.push((at(edge.span[0]), at(edge.span[1])));
    }
    let origin = intervals[0].0;
    let points: Vec<_> = intervals
        .iter()
        .flat_map(|&(a, b)| [a, b])
        .map(|p| [p[0] - origin[0], p[1] - origin[1]])
        .collect();
    let (lo, hi) = sepika_core::geom::polygon::bounding_box(&points);
    let tolerance = 64.0 * f64::EPSILON * (hi[0] - lo[0]).hypot(hi[1] - lo[1]).max(1.0);
    for i in 0..intervals.len() {
        let end = intervals[i].1;
        let start = intervals[(i + 1) % intervals.len()].0;
        if (0..2).any(|k| (end[k] - start[k]).abs() > tolerance) {
            return Err(invalid(
                "支持辺が閉じていない（開口・自由辺・支持欠落は未対応）".into(),
            ));
        }
    }
    Ok(())
}

/// 局所辺インデックス（`Edge(k)`）を、実支持部材への作用（`Span`/`Secondary`）へ解決する。
/// 床板割当領域から辺の実支持部材と材軸区間を解決する。
fn resolve_edges_to_span(
    model: &Model,
    slab: &Slab,
    loads: Vec<BeamLoad>,
) -> Result<Vec<BeamLoad>, FloorDistributionError> {
    let region = model.slab_assignment_region(slab.id);
    let axes = model.secondary_beam_axes();
    let mut resolved = std::collections::HashMap::new();
    loads
        .into_iter()
        .map(|mut bl| {
            let LoadTarget::Edge(k) = bl.target else {
                return Err(floor_support_error(
                    slab,
                    "支持辺の参照を解決できません".into(),
                ));
            };
            let Some(boundary) = region.and_then(|region| region.boundary.get(k)) else {
                return Err(floor_support_error(
                    slab,
                    "支持辺の参照を解決できません".into(),
                ));
            };
            if let Some((a, b)) = model.support_member_axis(boundary.support) {
                let actual_length = sepika_core::geom::vec3::dist(a, b)
                    * (boundary.span[1] - boundary.span[0]).abs();
                let plan_length =
                    (b[0] - a[0]).hypot(b[1] - a[1]) * (boundary.span[1] - boundary.span[0]).abs();
                if actual_length > 0.0 && plan_length > 0.0 {
                    let stretch = actual_length / plan_length;
                    bl.shape = match bl.shape {
                        LoadShape::Uniform { w } => LoadShape::Uniform { w: w / stretch },
                        LoadShape::Linear { w_i, w_j } => LoadShape::Linear {
                            w_i: w_i / stretch,
                            w_j: w_j / stretch,
                        },
                        LoadShape::Triangle { w0 } => LoadShape::Triangle { w0: w0 / stretch },
                        LoadShape::Trapezoid { w0, a, b } => LoadShape::Trapezoid {
                            w0: w0 / stretch,
                            a: a * stretch,
                            b: b * stretch,
                        },
                        LoadShape::Point { p, x } => LoadShape::Point { p, x: x * stretch },
                    };
                    bl.cmq.q_i /= stretch;
                    bl.cmq.q_j /= stretch;
                }
            }
            match boundary.support {
                SupportMemberId::Secondary(member) => {
                    bl.target = LoadTarget::Secondary {
                        member,
                        t: boundary.span,
                    };
                    bl.elem = sepika_core::ids::ElemId(u32::MAX);
                }
                SupportMemberId::Primary(elem) => {
                    let element = model
                        .element(elem)
                        .filter(|e| e.nodes.len() == 2)
                        .ok_or_else(|| {
                            floor_support_error(
                                slab,
                                format!("支持辺 {k} の部材 {} が不正です", elem.0),
                            )
                        })?;
                    bl.target = LoadTarget::Span {
                        nodes: [element.nodes[0], element.nodes[1]],
                        t: boundary.span,
                    };
                    bl.elem = elem;
                    // 節点対の境界を、分割されていない通し小梁が支持する場合がある。
                    if let std::collections::hash_map::Entry::Vacant(slot) = resolved.entry(k) {
                        let (start, end) =
                            model.support_member_axis(boundary.support).ok_or_else(|| {
                                floor_support_error(slab, format!("支持辺 {k} の材軸がありません"))
                            })?;
                        let [p, q] = boundary
                            .span
                            .map(|t| sepika_core::geom::vec3::lerp(start, end, t));
                        let mut receiver = None;
                        for axis in &axes {
                            if model
                                .floor_region_of_beam(axis.member)
                                .is_some_and(|r| !r.slab_ids.contains(&slab.id))
                            {
                                continue;
                            }
                            let project =
                                |x| crate::secondary::project_on_segment(x, axis.a, axis.b, 1e-9);
                            if let (Some(a), Some(b)) = (project(p), project(q)) {
                                if receiver.is_some() {
                                    return Err(floor_support_error(
                                        slab,
                                        format!("支持辺 {k} に複数の小梁が重なります"),
                                    ));
                                }
                                receiver = Some(LoadTarget::Secondary {
                                    member: axis.member,
                                    t: [a / axis.len, b / axis.len],
                                });
                            }
                        }
                        slot.insert(receiver);
                    }
                    if let Some(target) = resolved[&k] {
                        bl.target = target;
                        bl.elem = sepika_core::ids::ElemId(u32::MAX);
                    }
                }
            }
            Ok(bl)
        })
        .collect()
}

/// 床板の境界荷重を実支持部材へ解決する。支持未解決はエラー。
pub fn distribute_slab_resolved(
    model: &Model,
    slab: &Slab,
    w: f64,
) -> Result<Vec<BeamLoad>, FloorDistributionError> {
    let distribution =
        distribute_slab_geometry(model, slab, w, PolygonIntegrationOptions::default())?;
    let resolved = resolve_edges_to_span(model, slab, distribution.loads)?;
    beam_design::validate_enclosed_distribution(model, slab, &resolved)?;
    Ok(resolved)
}

/// 床領域（大梁の 1 スパン区画）の面荷重を、床領域内の床板へ束ねて分配する。
///
/// 床領域内が小梁でさらに細かい打設単位に分かれていれば、各床板を独立に
/// [`distribute_slab_w`] へ渡す（[`Self`] のモジュールドキュメント参照）。
/// `w_of` は床板ごとの面荷重強度 [N/mm²] を返す関数（DL/LL を分けるため）。
/// 戻り値の `LoadTarget` は `Node`/`Span`/`Secondary` と、支持先を解決できなかった辺の
/// `Edge`（`resolve_edges_to_span`）。
pub fn distribute_region(
    model: &Model,
    region: &FloorRegion,
    w_of: impl Fn(&Slab) -> f64,
) -> Result<Vec<BeamLoad>, FloorDistributionError> {
    let mut loads = Vec::new();
    for &sid in &region.slab_ids {
        let slab = model.slab(sid).ok_or_else(|| {
            FloorDistributionError::InvalidBoundary(format!("床領域の床板 {} は参照不明", sid.0))
        })?;
        loads.extend(distribute_slab_resolved(model, slab, w_of(slab))?);
    }
    Ok(loads)
}

#[cfg(test)]
mod distribution_verification;
#[cfg(test)]
mod tests;
