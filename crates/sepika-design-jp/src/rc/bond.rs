use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::{
    rc_girder_faces_mm, rc_girder_position, rc_girder_positions, rc_girder_rebar_boundaries_mm,
};
use sepika_core::model::MemberPosition;
use sepika_core::section_shape::{RebarPoint, RebarSize, SectionShape};
use sepika_core::units::ConcreteClass;
use sepika_core::{
    geom::vec3::local_frame_axes,
    model::{ElementData, Model},
};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::common::member_response::StaticMemberLoads;

use super::beam::{alpha_from_extrema, BeamQd1Geometry};
use super::beam_flexure::{depth_from_compression_mm, flexure_at};
use super::beam_short_shear::ShearExtrema;
use super::beam_slab_qd1::BeamQd1Slab;
use super::{axis_props_from_shape, rc_member_clear_span, RcAllow};
use crate::design_position::same_qd1_station;
use crate::material_strength::{concrete_allowable_shear, covered_allowable_bond, is_top_cast};
use crate::ultimate::rc_props::RcDirection;
use crate::{CheckComponent, CheckKind, DesignCtx, LoadTerm, MemberForcesAt};

#[derive(Debug)]
pub(crate) struct BeamBondStations {
    explicit_mm: [[Option<f64>; 2]; 3],
    pub span_mm: f64,
    pub positions: [f64; 3],
    pub center_mm: f64,
    pub general_girder: bool,
}

impl BeamBondStations {
    pub fn read(model: &Model, elem: &ElementData) -> Result<Self, &'static str> {
        let length_mm = model.member_length(elem);
        let explicit_mm = model.rc_girder_cutoff_lengths(elem.id);
        if model.has_member_end_sections(elem) && model.is_general_rc_girder(elem) {
            if let Some(ends_mm) =
                rc_girder_faces_mm(model, elem, &NodeAdjacency::primary_frame(model))
            {
                let span_mm = ends_mm[1] - ends_mm[0];
                return Ok(Self {
                    span_mm,
                    positions: rc_girder_positions(ends_mm, length_mm),
                    center_mm: span_mm / 2.,
                    general_girder: true,
                    explicit_mm,
                });
            }
            return Err("一般RC大梁の両端の実柱面を確認できません");
        }
        let span_mm = rc_member_clear_span(elem, model)
            .map_err(|_| "両端のフェースと内法長さを確認してください")?;
        let [Some((i, face_i_mm)), Some((j, _))] = elem.rigid_zone.face_stations(length_mm) else {
            return Err("両端のフェースを確認してください");
        };
        Ok(Self {
            span_mm,
            positions: [i, 0.5, j],
            center_mm: length_mm / 2. - face_i_mm,
            general_girder: false,
            explicit_mm,
        })
    }

    pub fn central_bottom(&self, x_mm: f64, top: bool) -> bool {
        !top && if self.general_girder {
            rc_girder_position([0., self.span_mm], x_mm) == MemberPosition::Center
        } else {
            x_mm == self.center_mm && self.explicit_mm[2].iter().any(Option::is_some)
        }
    }

    /// 検定断面から各鉄筋端までの符号付き距離 [mm]。未到達は負、位置不明・内法外は None。
    pub fn cutoff_mm(&self, x_mm: f64, top: bool, diameter: RebarSize) -> [Option<f64>; 2] {
        let span_mm = self.span_mm;
        let db_mm = diameter.designation_or_diameter_mm();
        let [i_mm, j_mm] = rc_girder_rebar_boundaries_mm([0., span_mm]);
        let standard = |length_mm| {
            (self.general_girder && matches!(diameter, RebarSize::Standard(_))).then_some(length_mm)
        };
        let end_lengths = self.explicit_mm[usize::from(!top)];
        let position = if self.general_girder {
            rc_girder_position([0., span_mm], x_mm)
        } else if x_mm == 0. {
            MemberPosition::I
        } else if x_mm == span_mm {
            MemberPosition::J
        } else if x_mm == self.center_mm {
            MemberPosition::Center
        } else {
            return [None; 2];
        };
        let [start_mm, end_mm] = match position {
            MemberPosition::I => [
                None,
                end_lengths[0].or_else(|| standard(i_mm + 15. * db_mm)),
            ],
            MemberPosition::J => [
                end_lengths[1]
                    .map(|mm| span_mm - mm)
                    .or_else(|| standard(j_mm - 15. * db_mm)),
                None,
            ],
            MemberPosition::Center if !top => [
                self.explicit_mm[2][0]
                    .map(|mm| span_mm / 2. - mm)
                    .or_else(|| standard(i_mm - 20. * db_mm)),
                self.explicit_mm[2][1]
                    .map(|mm| span_mm / 2. + mm)
                    .or_else(|| standard(j_mm + 20. * db_mm)),
            ],
            MemberPosition::Center => [None; 2],
        };
        let inside = |mm: &f64| (0.0..=span_mm).contains(mm);
        [
            start_mm.filter(inside).map(|s| x_mm - s),
            end_mm.filter(inside).map(|e| e - x_mm),
        ]
    }
}

pub(crate) fn bond_beam_shape<'a>(
    model: &'a Model,
    elem: &ElementData,
    span_mm: f64,
    x_mm: f64,
) -> Result<&'a SectionShape, &'static str> {
    if !(0.0..=span_mm).contains(&x_mm) {
        return Err("付着検定断面の位置が部材の内法区間にありません");
    }
    let position = if model.is_general_rc_girder(elem) {
        rc_girder_position([0., span_mm], x_mm)
    } else if x_mm == 0. {
        MemberPosition::I
    } else if x_mm == span_mm {
        MemberPosition::J
    } else {
        MemberPosition::Center
    };
    model
        .member_section_at(elem, position)
        .and_then(|s| s.shape.as_ref())
        .ok_or("付着照査の断面を確認できません")
}

pub(crate) fn through_counts(
    model: &Model,
    elem: &ElementData,
) -> Result<[Vec<u32>; 2], &'static str> {
    let bars = |position| match model
        .member_section_at(elem, position)
        .and_then(|s| s.shape.as_ref())
    {
        Some(SectionShape::RcBeamRect { rebar, .. }) => Ok(rebar),
        _ => Err("端部と中央の主筋配置を確認できません"),
    };
    let [i, c, j] = [
        bars(MemberPosition::I)?,
        bars(MemberPosition::Center)?,
        bars(MemberPosition::J)?,
    ];
    if i.main_dia != c.main_dia || j.main_dia != c.main_dia {
        return Err("主筋径が異なるため通し筋と打切り筋の対応を確認できません");
    }
    let common = |a: &[u32], b: &[u32], c: &[u32]| {
        a.iter()
            .zip(b)
            .zip(c)
            .map(|((&na, &nb), &nc)| na.min(nb).min(nc))
            .collect()
    };
    Ok([
        common(&i.top, &c.top, &j.top),
        common(&i.bottom, &c.bottom, &j.bottom),
    ])
}

#[derive(Debug)]
struct GirderBars {
    stations: BeamBondStations,
    through: [Vec<u32>; 2],
}

impl GirderBars {
    fn read(model: &Model, elem: &ElementData) -> Result<Self, &'static str> {
        let stations = BeamBondStations::read(model, elem)?;
        let through = through_counts(model, elem)?;
        Ok(Self { stations, through })
    }

    fn cutoff_length_mm(
        &self,
        pos: f64,
        top: bool,
        layer: usize,
        count: u32,
        diameter: RebarSize,
    ) -> Result<Option<f64>, &'static str> {
        let through = self.through[usize::from(!top)]
            .get(layer - 1)
            .copied()
            .unwrap_or_default();
        if count <= through {
            return Ok(None);
        }
        let [i, center, j] = self.stations.positions;
        let x_mm = if same_qd1_station(pos, i) {
            0.
        } else if same_qd1_station(pos, j) {
            self.stations.span_mm
        } else if same_qd1_station(pos, center) {
            self.stations.center_mm
        } else {
            return Err("指定3点以外の打切り筋の検定断面を確認してください");
        };
        let lengths = self.stations.cutoff_mm(x_mm, top, diameter);
        let length = if x_mm == 0. {
            lengths[1]
        } else if x_mm == self.stations.span_mm {
            lengths[0]
        } else {
            lengths[0].zip(lengths[1]).map(|(i, j)| i.min(j))
        };
        length
            .map(Some)
            .ok_or("打切り筋の実長を確認できません。配筋と打切り位置を指定してください")
    }
}

/// RC梁の平均付着に用いる内法と、同じ荷重組合せの部材内断面力。
#[derive(Debug)]
pub struct RcBeamBondSpan {
    clear_length_mm: Result<f64, String>,
    cast_down: Result<[f64; 2], &'static str>,
    response: Result<BondSpanResponse, String>,
    girder_bars: Option<Result<GirderBars, &'static str>>,
    all_sections_uncracked: bool,
}

#[derive(Debug)]
struct BondSpanResponse {
    extrema: ShearExtrema,
    weak_shear_absent: bool,
    outside_stations: [Option<f64>; 2],
}

impl RcBeamBondSpan {
    pub(crate) fn outside_detail(&self) -> String {
        let mut detail = String::new();
        if let Ok(response) = &self.response {
            for (side, position) in ["上端引張", "下端引張"]
                .into_iter()
                .zip(response.outside_stations)
            {
                if let Some(xi) = position {
                    detail.push_str(&format!(
                        "。{side}の最大曲げは指定断面外（材軸位置 {:.3}%）、別途照査",
                        xi * 100.0
                    ));
                }
            }
        }
        detail
    }

    fn response_detail(&self) -> String {
        match &self.response {
            Ok(_) => self.outside_detail(),
            Err(reason) => format!("。内法内の曲げ・せん断分布を確認できません（{reason}）"),
        }
    }
}

struct BarCheck {
    ratio: f64,
    layer: usize,
    on_upper_face: bool,
    upper: bool,
    stress_mpa: f64,
    bond_mpa: f64,
    allowance_mpa: f64,
    cover: f64,
    length_mm: f64,
    cutoff: bool,
}

pub(crate) fn beam_cast_down(model: &Model, elem: &ElementData) -> Result<[f64; 2], &'static str> {
    let [i, j] = super::frame_end_positions(model, elem)
        .ok_or("主筋の下側を求める梁の実材軸を確認できません")?;
    let [ex, ey, ez] = local_frame_axes(i, j, elem.local_axis.ref_vector)?;
    if ex[2].abs() > 32.0 * f64::EPSILON {
        return Err("傾斜梁の主筋は水平鉄筋の打込み深さを確認できません");
    }
    let vertical_projection = ey[2].hypot(ez[2]);
    Ok([-ez[2] / vertical_projection, -ey[2] / vertical_projection])
}

pub(crate) fn recover(
    model: &Model,
    elem: &ElementData,
    loads: Result<&StaticMemberLoads<'_>, &str>,
    recorded: &MemberForces,
    geometry: Option<BeamQd1Geometry>,
) -> RcBeamBondSpan {
    let girder_bars = model
        .has_member_end_sections(elem)
        .then(|| GirderBars::read(model, elem));
    let stations = girder_bars
        .as_ref()
        .and_then(|b| b.as_ref().ok())
        .map(|b| &b.stations);
    let clear_length_mm = if let Some(stations) = stations.filter(|s| s.general_girder) {
        Ok(stations.span_mm)
    } else {
        geometry.map_or_else(
            || rc_member_clear_span(elem, model).map_err(|reason| reason.to_string()),
            |geometry| Ok(geometry.clear_span_mm),
        )
    };
    let cast_down = beam_cast_down(model, elem);
    let response = (|| {
        clear_length_mm.as_ref().map_err(Clone::clone)?;
        let length_mm = geometry.map_or_else(
            || model.member_length(elem),
            |geometry| geometry.axis_length_mm,
        );
        let ([i, j], [i_mm, j_mm]) = if let Some(stations) = stations.filter(|s| s.general_girder) {
            let [i, _, j] = stations.positions;
            ([i, j], [i * length_mm, j * length_mm])
        } else if let Some(geometry) = geometry {
            (geometry.end_positions, geometry.end_positions_mm)
        } else {
            let [Some((i, i_mm)), Some((j, j_mm))] = elem.rigid_zone.face_stations(length_mm)
            else {
                return Err("両端フェースの位置を実材軸上で確定できません".into());
            };
            ([i, j], [i_mm, j_mm])
        };
        let response = loads?.recover_strong_section_response(elem, recorded)?;
        let is_design_position = |pos| {
            [i, stations.map_or(0.5, |s| s.positions[1]), j]
                .into_iter()
                .any(|xi| i <= xi && xi <= j && same_qd1_station(xi, pos))
        };
        let extrema = response.section_force_extrema_mm([i_mm, j_mm], length_mm, |x_mm| {
            !is_design_position(x_mm / length_mm)
        })?;
        let mz_range_nmm = extrema.values[5];
        let outside_stations = std::array::from_fn(|side| {
            let moment_nmm = mz_range_nmm[side];
            let position = extrema.positions_mm[5][side] / length_mm;
            let has_tension = if side == 0 {
                moment_nmm < 0.0
            } else {
                moment_nmm > 0.0
            };
            (has_tension && !is_design_position(position)).then_some(position)
        });
        Ok(BondSpanResponse {
            extrema: ShearExtrema::from_force_ranges(extrema.values, [i_mm, j_mm]),
            weak_shear_absent: extrema.values[2] == [0.0; 2]
                && recorded.at.iter().all(|(_, forces)| forces[2] == 0.0),
            outside_stations,
        })
    })();
    let all_sections_uncracked = girder_bars.is_none()
        || response.as_ref().is_ok_and(|response| {
            model
                .element_material(elem)
                .and_then(|m| m.fc)
                .is_some_and(|fc_mpa| {
                    [MemberPosition::I, MemberPosition::Center, MemberPosition::J]
                        .into_iter()
                        .all(|position| {
                            model
                                .member_section_at(elem, position)
                                .and_then(|section| section.shape.as_ref())
                                .is_some_and(|shape| no_shear_cracking(response, shape, fc_mpa))
                        })
                })
        });
    RcBeamBondSpan {
        girder_bars,
        all_sections_uncracked,
        clear_length_mm,
        cast_down,
        response,
    }
}

fn no_shear_cracking(response: &BondSpanResponse, shape: &SectionShape, fc_mpa: f64) -> bool {
    if !response.weak_shear_absent {
        return false;
    }
    let Ok(alpha) = alpha_from_extrema(shape, response.extrema, "", BeamQd1Slab::default()) else {
        return false;
    };
    let [min_mz, max_mz] = response.extrema.mz_range_nmm;
    let q_n = response.extrema.max_qy_n;
    let m_nmm = min_mz.abs().max(max_mz.abs());
    let shear_allowable_mpa = concrete_allowable_shear(fc_mpa, true);
    [true, false]
        .into_iter()
        .filter(|&top| m_nmm == 0.0 || if top { min_mz < 0.0 } else { max_mz > 0.0 })
        .all(|top| {
            axis_props_from_shape(shape, RcDirection::Strong, top).is_some_and(|props| {
                let capacity_n = props.b * props.j * alpha.alpha * shear_allowable_mpa;
                props.at > 0.0 && capacity_n.is_finite() && capacity_n > 0.0 && q_n <= capacity_n
            })
        })
}

fn cover_mm(
    RebarPoint { x, y }: RebarPoint,
    half_width: f64,
    half_depth: f64,
    radius: f64,
    slabs: [[f64; 2]; 2],
) -> f64 {
    let mut distance = half_depth - y.abs();
    for (direction, [slab_width, thickness]) in [1.0, -1.0].into_iter().zip(slabs) {
        let horizontal = half_width - direction * x;
        if slab_width > 0.0 && thickness > 0.0 {
            let slab_bottom = half_depth - thickness;
            distance = distance
                .min(horizontal.hypot((y - slab_bottom).max(0.0)))
                .min(horizontal + slab_width);
        } else {
            distance = distance.min(horizontal);
        }
    }
    distance - radius
}

pub(crate) fn casting_depth_mm(
    RebarPoint { x, y }: RebarPoint,
    [down_x, down_y]: [f64; 2],
    [half_width, half_depth]: [f64; 2],
    slabs: [[f64; 2]; 2],
) -> f64 {
    let exit = |position: f64, direction: f64, extent: f64| {
        if direction == 0.0 {
            f64::INFINITY
        } else {
            (extent - direction.signum() * position) / direction.abs()
        }
    };
    let across = exit(x, down_x, half_width);
    let through_depth = exit(y, down_y, half_depth);
    let [slab_width_mm, slab_thickness_mm] = slabs[usize::from(down_x < 0.0)];
    if across < through_depth
        && slab_width_mm > 0.0
        && down_y.mul_add(across, y) >= half_depth - slab_thickness_mm
    {
        let outward = across + slab_width_mm / down_x.abs();
        let downward = if down_y < 0.0 {
            (half_depth - slab_thickness_mm - y) / down_y
        } else {
            through_depth
        };
        outward.min(downward)
    } else {
        across.min(through_depth)
    }
}

fn surroundings(
    forces: &MemberForcesAt,
    ctx: &DesignCtx,
) -> Result<([f64; 2], [[f64; 2]; 2]), String> {
    let span = ctx.rc_beam_bond.as_ref();
    let cast_down = span.map_or(Ok([0.0, -1.0]), |span| span.cast_down)?;
    let slabs = match ctx.rc_beam_bending.as_ref() {
        Some(bending) => {
            bending
                .section_at(forces.pos)
                .ok_or("指定断面の床板の取付きを確認できません")?
                .bond_slabs?
        }
        None if ctx.beam_has_slab => return Err("床板の取付きと外周を確認できません".into()),
        None => [[0.0; 2]; 2],
    };
    Ok((cast_down, slabs))
}

fn applicable(fc_mpa: f64, concrete_class: ConcreteClass) -> Result<(), String> {
    if !matches!(
        concrete_class,
        ConcreteClass::Normal | ConcreteClass::UserDefined
    ) || !(18.0..=60.0).contains(&fc_mpa)
    {
        return Err("普通コンクリートのFc 18〜60 N/mm²が適用範囲です".into());
    }
    Ok(())
}

pub(super) fn deformed_bar(dia: RebarSize, ctx: &DesignCtx, main_rebar_valid: bool) -> bool {
    matches!(dia, RebarSize::Standard(_))
        || (main_rebar_valid
            && ctx
                .rebar_material
                .as_ref()
                .is_some_and(|m| m.category == sepika_core::model::MaterialCategory::Rebar))
}

fn flexural_component(
    forces: &MemberForcesAt,
    long_term: bool,
    face: &str,
    q_n: f64,
    perimeter_mm: f64,
    j_mm: f64,
    (fa, cover, upper): (f64, f64, bool),
) -> Result<CheckComponent, String> {
    if !fa.is_finite()
        || fa <= 0.
        || !perimeter_mm.is_finite()
        || perimeter_mm <= 0.
        || !j_mm.is_finite()
    {
        return Err("許容付着応力度・周長・応力中心間距離を確認できません".into());
    }
    let demand_mpa = q_n.abs() / (perimeter_mm * j_mm);
    let ratio = demand_mpa / fa;
    if !ratio.is_finite() || j_mm <= 0. {
        return Err("引張主筋の周長と有効せいを確認できません".into());
    }
    let eq = if long_term { "16.1" } else { "16.3" };

    let cast = if upper {
        "上端筋"
    } else {
        "その他の鉄筋"
    };
    Ok(CheckComponent {
            section: crate::SectionCheck::at(
                forces,
                crate::SectionComparison::RcBond {
                    demand_mpa,
                    allowable_mpa: Some(fa),
                    long_term,
                },
            ),
            kind: CheckKind::FlexuralBond,
            ratio,
            detail: format!(
                "式({eq})・曲げ付着、{face}主筋（表6.3の{cast}）、実かぶり={cover:.2} mm、Q={q_n:.1} N、Σψ={perimeter_mm:.2} mm、j={j_mm:.2} mm、τa1={demand_mpa:.4} N/mm²、fa={fa:.4} N/mm²"
            ),
        })
}

pub(crate) fn column_bond_scope(
    shape: &SectionShape,
    mat: &sepika_core::model::Material,
) -> Result<(), &'static str> {
    if !matches!(shape, SectionShape::RcColumnRect { .. }) {
        return Err("円形柱は引張側主筋の周長を特定できないため曲げ付着を別途照査してください");
    }
    applicable(mat.fc.unwrap_or_default(), mat.concrete_class)
        .map_err(|_| "柱の曲げ付着は普通コンクリートのFc 18〜60 N/mm²が適用範囲です")
}

pub(super) fn column_flexural(
    forces: &MemberForcesAt,
    ctx: &DesignCtx,
    shape: &SectionShape,
    fc_mpa: f64,
    valid: bool,
    axis: usize,
) -> Result<CheckComponent, String> {
    use sepika_core::rc_rebar_geom::RectEdge;
    let SectionShape::RcColumnRect { b, d, rebar } = shape else {
        return Err("矩形柱の断面がありません".into());
    };
    if !deformed_bar(rebar.main_dia, ctx, valid) {
        return Err("柱の曲げ付着には異形主筋の確認が必要です".into());
    }
    let (edge, q, face) = if axis == 0 {
        (RectEdge::Top, forces.qy, "Qy方向")
    } else {
        (RectEdge::Left, forces.qz, "Qz方向")
    };
    let q = q.ok_or_else(|| format!("柱の{face}の曲げ付着に必要なせん断力がありません"))?;
    let steel = rebar.edge_steel_all_layers(edge, *b, *d);
    let cover = rebar.cover + rebar.hoop.dia.outer_diameter_mm();
    let long = ctx.term == LoadTerm::Long;
    let fa = covered_allowable_bond(
        fc_mpa,
        false,
        long,
        cover,
        rebar.main_dia.designation_or_diameter_mm(),
    );
    flexural_component(
        forces,
        long,
        face,
        q,
        steel.count as f64 * rebar.main_dia.perimeter_mm(),
        0.875 * steel.effective_depth_mm,
        (fa, cover, false),
    )
}

pub(super) fn flexural_check(
    forces: &MemberForcesAt,
    ctx: &DesignCtx,
    shape: &SectionShape,
    fc_mpa: f64,
    concrete_class: ConcreteClass,
) -> Result<CheckComponent, String> {
    applicable(fc_mpa, concrete_class)?;
    let SectionShape::RcBeamRect { b, d, rebar } = shape else {
        return Err("RC梁の断面形状を確認できません".into());
    };
    let (down, slabs) = surroundings(forces, ctx)?;
    let long_term = ctx.term == LoadTerm::Long;
    let q_n = forces
        .qy
        .filter(|v| v.is_finite())
        .ok_or("曲げ付着のせん断力Qyを確認できません")?;
    let m = forces
        .mz
        .filter(|v| v.is_finite())
        .ok_or("曲げ付着の引張側を確認できません")?;
    if m == 0. && q_n == 0. {
        return Ok(CheckComponent {
            kind: CheckKind::FlexuralBond,
            ratio: 0.,
            detail: "曲げ付着・曲げとせん断力がともに0".into(),
            section: crate::SectionCheck::at(
                forces,
                crate::SectionComparison::RcBond {
                    demand_mpa: 0.,
                    allowable_mpa: None,
                    long_term,
                },
            ),
        });
    }
    let bars = rebar
        .bar_positions(*b, *d)
        .map_err(|_| "主筋位置を確認できません")?;
    let db = rebar.main_dia.designation_or_diameter_mm();
    let radius = rebar.main_dia.outer_diameter_mm() / 2.;
    let mut worst: Option<CheckComponent> = None;
    for top in [true, false] {
        if m != 0. && (m < 0.) != top {
            continue;
        }
        let steel = rebar.bending_steel(*d, top).tension;
        let perimeter_mm = steel.count as f64 * rebar.main_dia.perimeter_mm();
        let j_mm = 0.875 * steel.effective_depth_mm;

        let mut minimum = None;
        for &bar in bars.iter().filter(|bar| (bar.y >= 0.) == top) {
            let cover = cover_mm(bar, *b / 2., *d / 2., radius, slabs);
            let upper = is_top_cast(casting_depth_mm(bar, down, [*b / 2., *d / 2.], slabs));
            let fa = covered_allowable_bond(fc_mpa, upper, long_term, cover, db);
            if !fa.is_finite() || fa <= 0. {
                return Err("主筋の実かぶりと許容付着応力度を確認できません".into());
            }
            if minimum.is_none_or(|(prev, _, _)| fa < prev) {
                minimum = Some((fa, cover, upper));
            }
        }
        let (fa, cover, upper) = minimum.ok_or("引張側の主筋を確認できません")?;
        let face = if top { "上側" } else { "下側" };
        let check = flexural_component(
            forces,
            long_term,
            face,
            q_n,
            perimeter_mm,
            j_mm,
            (fa, cover, upper),
        )?;
        if worst.as_ref().is_none_or(|c| c.ratio < check.ratio) {
            worst = Some(check);
        }
    }
    worst.ok_or_else(|| "曲げ付着の対象主筋を確認できません".into())
}

pub(super) fn check(
    forces: &MemberForcesAt,
    ctx: &DesignCtx,
    shape: &SectionShape,
    allow: &RcAllow,
    fc_mpa: f64,
    concrete_class: ConcreteClass,
) -> Result<CheckComponent, String> {
    applicable(fc_mpa, concrete_class)?;
    let SectionShape::RcBeamRect { b, d, rebar } = shape else {
        return Err("RC梁の断面形状を確認できません".into());
    };
    let moment_nmm = forces
        .mz
        .filter(|m| m.is_finite())
        .ok_or("同じ荷重組合せの曲げモーメントMzを確認できません")?;
    let span = ctx.rc_beam_bond.as_ref();
    let girder_bars = span
        .and_then(|s| s.girder_bars.as_ref())
        .map(|b| b.as_ref().map_err(|e| e.to_string()))
        .transpose()?;
    let ld_mm = match span {
        Some(span) => *span.clear_length_mm.as_ref().map_err(Clone::clone)?,
        None => ctx
            .clear_length
            .filter(|ld| ld.is_finite() && *ld > 0.0)
            .ok_or("両端フェース間の内法長さを確認できません")?,
    };
    let (cast_down, slabs) = surroundings(forces, ctx)?;
    let long_term = ctx.term == LoadTerm::Long;
    let equation = if long_term { "16.2" } else { "16.4" };
    let response_detail = span.map_or_else(
        || "。内法内の曲げ・せん断分布は未確認".into(),
        RcBeamBondSpan::response_detail,
    );
    if moment_nmm == 0.0 {
        return Ok(CheckComponent {
            section: crate::SectionCheck::at(
                forces,
                crate::SectionComparison::RcBond {
                    demand_mpa: 0.0,
                    allowable_mpa: None,
                    long_term,
                },
            ),
            kind: CheckKind::Bond,
            ratio: 0.0,
            detail: format!("式({equation})・引張応力度0、内法={ld_mm:.1} mm{response_detail}"),
        });
    }
    let (flexure, note) = flexure_at(forces, ctx, shape, allow)?;
    let (depth_mm, stress) = flexure
        .signed_stress_at(moment_nmm)
        .ok_or("段別配筋の引張応力度を求められません")?;
    let response = span.map(|span| &span.response);
    let shear_cracking_excluded = span.is_some_and(|s| s.all_sections_uncracked)
        && response.is_some_and(|value| {
            value
                .as_ref()
                .is_ok_and(|response| no_shear_cracking(response, shape, fc_mpa))
        });
    let (deduction_mm, length_label) = if shear_cracking_excluded {
        (0., "ld（式(15.1)以下）")
    } else {
        (depth_mm, "ld−d")
    };
    let diameter_mm = rebar.main_dia.designation_or_diameter_mm();
    let bars = rebar
        .bar_positions(*b, *d)
        .map_err(|_| "梁の主筋位置を求められません")?;
    let mut controlling: Option<BarCheck> = None;
    let mut prev_bar: Option<RebarPoint> = None;
    let mut layer = 1;
    for bar in bars {
        if let Some(previous) = prev_bar {
            if (previous.y >= 0.0) != (bar.y >= 0.0) {
                layer = 1;
            } else if previous.y != bar.y {
                layer += 1;
            }
        }
        prev_bar = Some(bar);
        let stress_mpa = stress(depth_from_compression_mm(*d, moment_nmm, bar));
        if stress_mpa <= 0.0 {
            continue;
        }
        let top = bar.y >= 0.;
        let count = if top { &rebar.top } else { &rebar.bottom };
        let cutoff = if let Some(bars) = girder_bars {
            let n = *count
                .get(layer - 1)
                .ok_or("主筋配置と段別本数が一致しません")?;
            if ctx.rc_beam_checks.average_only {
                bars.cutoff_length_mm(forces.pos, top, layer, n, rebar.main_dia)?
            } else {
                if !bars.through[usize::from(!top)]
                    .get(layer - 1)
                    .is_some_and(|&count| count > 0)
                {
                    continue;
                }
                None
            }
        } else {
            None
        };
        // 同じ段の同径筋は応力度が等しい。番号が不明なため最小のかぶりでも短い方の付着長さを確認する。
        let length_mm = cutoff.unwrap_or(ld_mm);
        let effective_mm = length_mm - deduction_mm;
        if !effective_mm.is_finite() || effective_mm <= 0.0 {
            return Err("有効付着長さが正の値になりません".into());
        }
        let cover = cover_mm(
            bar,
            b / 2.0,
            d / 2.0,
            rebar.main_dia.outer_diameter_mm() / 2.0,
            slabs,
        );
        let upper = is_top_cast(casting_depth_mm(bar, cast_down, [b / 2.0, d / 2.0], slabs));
        let allowance_mpa =
            covered_allowable_bond(fc_mpa, upper, long_term, cover, diameter_mm) * 0.8;
        let bond_mpa = stress_mpa * diameter_mm / (4.0 * effective_mm);
        let ratio = bond_mpa / allowance_mpa;
        if !(allowance_mpa > 0.0 && ratio.is_finite()) {
            return Err("主筋の実かぶりまたは平均付着応力度を確認できません".into());
        }
        if controlling
            .as_ref()
            .is_none_or(|previous| ratio > previous.ratio)
        {
            controlling = Some(BarCheck {
                ratio,
                layer,
                on_upper_face: bar.y >= 0.0,
                upper,
                stress_mpa,
                bond_mpa,
                allowance_mpa,
                cover,
                length_mm,
                cutoff: cutoff.is_some(),
            });
        }
    }
    let BarCheck {
        ratio,
        layer,
        on_upper_face,
        upper,
        stress_mpa,
        bond_mpa,
        allowance_mpa,
        cover,
        length_mm: ld_mm,
        cutoff,
    } = controlling.ok_or("引張側の主筋を確認できません")?;
    let face = if on_upper_face { "上側" } else { "下側" };
    let classification = if upper {
        "上端筋"
    } else {
        "その他の鉄筋"
    };
    let effective_mm = ld_mm - deduction_mm;
    let group = if cutoff {
        "カットオフ筋（部材指定または標準図、段の最小かぶり）"
    } else if girder_bars.is_some() && ctx.rc_beam_checks.average_only {
        "通し筋が支配"
    } else {
        "通し筋のみ（カットオフ筋は別途照査）"
    };
    let mut detail = format!(
        "式({equation})・{group}。付着検定比={ratio:.3}、支配段={face}{layer}段目（表6.3の{classification}）、実かぶり={cover:.2} mm、σt={stress_mpa:.3} N/mm²、τa2={bond_mpa:.4} N/mm²、0.8fa={allowance_mpa:.4} N/mm²、ld={ld_mm:.1} mm、{length_label}={effective_mm:.1} mm"
    );
    if let Some(note) = note {
        detail.push_str(&format!("。{note}"));
    }
    detail.push_str(&response_detail);
    Ok(CheckComponent {
        section: crate::SectionCheck::at(
            forces,
            crate::SectionComparison::RcBond {
                demand_mpa: bond_mpa,
                allowable_mpa: Some(allowance_mpa),
                long_term,
            },
        ),
        kind: CheckKind::Bond,
        ratio,
        detail,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 曲げ付着は長短期のせん断力と同じ位置の引張側全段で照査する() {
        use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, StandardRebar::*};
        let shape = SectionShape::RcBeamRect {
            b: 350.,
            d: 750.,
            rebar: RcBeamRebar {
                top: vec![4, 2],
                bottom: vec![4],
                cover: 40.,
                main_dia: RebarSize::Standard(D25),
                stirrup: BeamStirrup {
                    dia: RebarSize::Standard(D13),
                    pitch: 100.,
                    legs: 2,
                },
            },
        };
        // 上側6本の周長478.8 mm・j=575.89583 mm、下側4本の周長319.2 mm・j=595.4375 mm。
        for (term, m_nmm, q_n, expected) in [
            (LoadTerm::Long, -261e6, 173000., 0.44814647975953553),
            (LoadTerm::Short, -503e6, -250000., 0.4317403465891479),
            (LoadTerm::Short, 15e6, 114000., 0.19041240232141282),
        ] {
            let forces = MemberForcesAt::from_local(0.5, [0., q_n, 0., 0., 0., m_nmm]).unwrap();
            let ctx = DesignCtx {
                term,
                clear_length: None,
                ..Default::default()
            };
            let result = flexural_check(&forces, &ctx, &shape, 21., ConcreteClass::Normal).unwrap();
            assert!((result.ratio - expected).abs() < 1e-10, "{result:?}");
        }
    }

    #[test]
    fn physical_cover_uses_slab_reentrant_corner() {
        let bar = RebarPoint { x: 132.0, y: 240.0 };
        assert!((cover_mm(bar, 150.0, 270.0, 10.0, [[0.0; 2]; 2]) - 8.0).abs() < 1e-12);
        assert!((cover_mm(bar, 150.0, 270.0, 10.0, [[70.0, 60.0], [0.0; 2]]) - 20.0).abs() < 1e-12);
    }

    #[test]
    fn rolled_beam_uses_casting_vertical_for_the_table_6_3_position() {
        let bar = RebarPoint {
            x: 170.0,
            y: -120.0,
        };
        assert_eq!(
            casting_depth_mm(bar, [0.0, -1.0], [200.0, 300.0], [[0.0; 2]; 2]),
            180.0
        );
        assert_eq!(
            casting_depth_mm(bar, [-1.0, 0.0], [200.0, 300.0], [[0.0; 2]; 2]),
            370.0
        );
    }
}
