//! RC柱梁接合部の検定入力。

pub(super) mod ds;

use super::{rc_joint_hoops, ForcesAt, RC_JOINT_HOOP_RECOMMENDATION_LABEL};
use crate::rc::joint::{
    effective_joint_width, joint_allowable_shear, joint_shear_demand, roundoff_equal, JointShape,
    YieldingBeamEnd,
};
use crate::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::geom::vec3::{dist, dot, local_frame_axes, scale};
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::material_grade::rebar_yield_strength;
use sepika_core::model::{ElementData, FrameSectionUse, MaterialCategory, Model};
use sepika_core::section_shape::{RcBeamRebar, RectColumnHoop, SectionShape};
use sepika_core::units::ConcreteClass;

const JOINT: &str = "接合部(RC)";
const VERTICAL: [f64; 3] = [0.0, 0.0, 1.0];

use super::{JointCheck, JointKind, RcJointRole};

struct Column<'a> {
    elem: &'a ElementData,
    end: usize,
    axes: [[f64; 3]; 2],
    sizes_mm: [f64; 2],
    height_mm: f64,
    above: bool,
    hoop: &'a RectColumnHoop,
}

struct Beam<'a> {
    elem: &'a ElementData,
    end: usize,
    axis: usize,
    positive_side: bool,
    width_edges_mm: [f64; 2],
    elevation_edges_mm: [f64; 2],
    top_is_local_top: bool,
    width_mm: f64,
    depth_mm: f64,
    rebar: &'a RcBeamRebar,
}

fn push_issue(
    out: &mut Vec<JointCheck>,
    nid: NodeId,
    kind: JointKind,
    label: &str,
    reason: impl Into<String>,
) {
    out.push(JointCheck::new(
        nid,
        kind,
        label,
        CheckOutcome::Skipped {
            reason: reason.into(),
        },
    ));
}

fn parallel(a: [f64; 3], b: [f64; 3]) -> bool {
    roundoff_equal(dot(a, b).abs(), 1.0)
        && sepika_core::geom::vec3::cross(a, b)
            .into_iter()
            .all(|component| roundoff_equal(component, 0.0))
}

fn connected_frame_use(model: &Model, elem: &ElementData) -> Option<FrameSectionUse> {
    model.element_section(elem)?.frame_use
}

fn frame_geometry(
    model: &Model,
    elem: &ElementData,
    nid: NodeId,
) -> Result<(usize, [[f64; 3]; 2]), String> {
    let [i, j] = *elem.nodes.as_slice() else {
        return Err("部材には異なる二つの端節点が必要です".into());
    };
    if i == j || (i != nid && j != nid) {
        return Err("部材の取付き端を確定できません".into());
    }
    let reference = [
        model.node(i).ok_or("i端節点を確認できません")?.coord,
        model.node(j).ok_or("j端節点を確認できません")?.coord,
    ];
    let ends = model.primary_frame_axis_ends(elem)?.unwrap_or(reference);
    Ok((usize::from(j == nid), ends))
}

fn resolve_column<'a>(
    model: &'a Model,
    elem: &'a ElementData,
    nid: NodeId,
) -> Result<Column<'a>, String> {
    if elem.end_offsets_mm != [[0.0; 3]; 2] {
        return Err("非0XYZ偏心柱の柱梁接合部式は未対応です".into());
    }
    let shape = model
        .member_section_at_node(elem, nid)
        .and_then(|section| section.shape.as_ref());
    let (b, d, rebar) = match shape {
        Some(SectionShape::RcColumnRect { b, d, rebar }) => (*b, *d, rebar),
        Some(SectionShape::RcColumnCircle { .. }) => {
            return Err(
                "円形柱の接合部有効幅・せいと帯筋の適用条件は未確認です。別途照査してください"
                    .into(),
            );
        }
        _ => return Err("接続柱が同じ矩形RC接合部を構成することを確認できません".into()),
    };
    rebar
        .validate(b, d)
        .map_err(|err| format!("柱の実配筋の幾何が不整合です（{err}）"))?;
    let (end, ends) = frame_geometry(model, elem, nid)?;
    let [axis, ey, ez] = local_frame_axes(ends[0], ends[1], elem.local_axis.ref_vector)?;
    if !parallel(axis, VERTICAL) {
        return Err("非鉛直柱の矩形接合部せん断式は未対応です".into());
    }
    Ok(Column {
        elem,
        end,
        axes: [ey, ez],
        sizes_mm: [d, b],
        height_mm: dist(ends[0], ends[1]),
        above: ends[1 - end][2] > ends[end][2],
        hoop: &rebar.hoop,
    })
}

fn confirm_column_geometry(columns: &[Column<'_>]) -> Result<(), &'static str> {
    match columns {
        [lower, upper] if !lower.above && upper.above => {
            let same_section = lower.axes.iter().enumerate().all(|(i, axis)| {
                upper.axes.iter().enumerate().any(|(j, other)| {
                    parallel(*axis, *other) && roundoff_equal(lower.sizes_mm[i], upper.sizes_mm[j])
                })
            });
            if !same_section {
                return Err("上下柱で共通する矩形の実柱面を確定できません");
            }
            Ok(())
        }
        [_] => Ok(()),
        _ => Err("同じ節点で上側と下側の柱を一本ずつ確定できません"),
    }
}

fn joint_height(columns: &[Column<'_>]) -> Result<f64, &'static str> {
    match columns {
        [lower, upper] => Ok(lower.height_mm / 2.0 + upper.height_mm / 2.0),
        [lower] if !lower.above => Ok(lower.height_mm / 2.0),
        _ => Err("下側に柱のない接合部に適用する柱高さを確認できません"),
    }
}

#[derive(Clone, Copy, PartialEq)]
struct JointConcrete {
    fc_n_mm2: f64,
    class: ConcreteClass,
}

fn joint_concrete(model: &Model, columns: &[Column<'_>]) -> Result<JointConcrete, String> {
    let concrete_at = |column: &Column<'_>| {
        let id = column.elem.id.0;
        let material = model
            .element_material(&model.member_at_position(
                column.elem,
                sepika_core::model::MemberPosition::end(column.end),
            ))
            .filter(|material| material.category == MaterialCategory::Concrete)
            .ok_or_else(|| format!("柱 ID {id} のコンクリート材料を確認できません"))?;
        let fc_n_mm2 = material
            .fc
            .filter(|fc| fc.is_finite() && *fc > 0.0)
            .ok_or_else(|| format!("柱 ID {id} のコンクリート設計基準強度を確認できません"))?;
        Ok::<_, String>(JointConcrete {
            fc_n_mm2,
            class: material.concrete_class,
        })
    };
    let concrete = concrete_at(&columns[0])?;
    if let Some(upper) = columns.get(1) {
        if concrete != concrete_at(upper)? {
            return Err(
                "上下柱で共通するコンクリートの設計基準強度または種類を確定できません".into(),
            );
        }
    }
    Ok(concrete)
}

fn resolve_beam<'a>(
    model: &'a Model,
    elem: &'a ElementData,
    nid: NodeId,
    column: &Column<'_>,
) -> Result<Beam<'a>, String> {
    let Some(SectionShape::RcBeamRect { b, d, rebar }) = model
        .member_section_at_node(elem, nid)
        .and_then(|section| section.shape.as_ref())
    else {
        return Err("接続大梁が矩形RC梁であることを確認できません".into());
    };
    let (end, ends) = frame_geometry(model, elem, nid)?;
    let [ex, ey, _] = local_frame_axes(ends[0], ends[1], elem.local_axis.ref_vector)?;
    let Some(axis) = column
        .axes
        .iter()
        .position(|col_axis| parallel(*col_axis, ex))
    else {
        return Err("実柱面に斜交する梁の接合部は、矩形直交構面に換算できません".into());
    };
    if !parallel(ey, VERTICAL) {
        return Err("実材軸回りに回転した梁の重なりと引張側を確認できません".into());
    }
    let outward = scale(ex, if end == 0 { 1.0 } else { -1.0 });
    let offset = elem.end_offsets_mm[end];
    let width_center_mm = dot(offset, column.axes[1 - axis]);
    let elevation_mm = offset[2];
    Ok(Beam {
        elem,
        end,
        axis,
        positive_side: dot(outward, column.axes[axis]) > 0.0,
        width_edges_mm: [width_center_mm - b / 2.0, width_center_mm + b / 2.0],
        elevation_edges_mm: [elevation_mm - d / 2.0, elevation_mm + d / 2.0],
        top_is_local_top: ey[2] > 0.0,
        width_mm: *b,
        depth_mm: *d,
        rebar,
    })
}

fn overlap(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[1].min(b[1]) - a[0].max(b[0])).max(0.0)
}

fn through_reinforcement(a: &Beam<'_>, b: &Beam<'_>) -> bool {
    let wider_half_mm = a.width_mm.max(b.width_mm) / 2.0;
    let deeper_half_mm = a.depth_mm.max(b.depth_mm) / 2.0;
    let width_mm = overlap(a.width_edges_mm, b.width_edges_mm);
    let height_mm = overlap(a.elevation_edges_mm, b.elevation_edges_mm);
    let centered = roundoff_equal(
        a.width_edges_mm[0] + a.width_edges_mm[1],
        b.width_edges_mm[0] + b.width_edges_mm[1],
    );
    let plan_matches =
        centered || (width_mm > wider_half_mm && !roundoff_equal(width_mm, wider_half_mm));
    plan_matches && height_mm > deeper_half_mm && !roundoff_equal(height_mm, deeper_half_mm)
}

struct BeamDemand<'a> {
    beam: &'a Beam<'a>,
    strength_n_mm2: f64,
    center_span_mm: f64,
    clear_span_mm: Option<f64>,
    slab: bool,
    material_end: bool,
}

impl<'a> BeamDemand<'a> {
    fn new(
        model: &Model,
        adjacency: &NodeAdjacency,
        beam: &'a Beam<'a>,
        needs_clear_span: bool,
    ) -> Result<Self, String> {
        let elem = beam.elem;
        beam.rebar
            .validate(beam.width_mm, beam.depth_mm)
            .map_err(|err| format!("梁の実配筋の幾何が不整合です（{err}）"))?;
        let material = model
            .element_rebar_material(
                &model.member_at_position(elem, sepika_core::model::MemberPosition::end(beam.end)),
            )
            .filter(|material| material.category == MaterialCategory::Rebar);
        let strength_n_mm2 = rebar_yield_strength(material)
            .filter(|strength| strength.is_finite())
            .ok_or("梁主筋の規格降伏点を確認できません")?;
        let far = elem.nodes[1 - beam.end];
        let mut far_columns = adjacency
            .elements_at(model, far)
            .filter(|elem| connected_frame_use(model, elem) == Some(FrameSectionUse::Column))
            .peekable();
        if far_columns.peek().is_none() {
            return Err("他端に接続する柱がなく、梁の柱心間長さを確認できません".into());
        }
        if far_columns.any(|column| column.end_offsets_mm != [[0.0; 3]; 2]) {
            return Err("梁の他端の接続柱に偏心があり、梁の柱心間長さを確認できません".into());
        }
        let center_span_mm = dist(
            model
                .node(elem.nodes[beam.end])
                .ok_or("梁の接合節点がありません")?
                .coord,
            model.node(far).ok_or("梁の他端節点がありません")?.coord,
        );
        if !center_span_mm.is_finite() || center_span_mm <= 0.0 {
            return Err("梁の柱心間長さが有限な正値になりません".into());
        }
        let (clear_span_mm, material_end) = if needs_clear_span {
            let geometry = crate::rc::beam_qd1_geometry(model, adjacency, elem)?;
            (
                Some(geometry.demand_clear_span_mm()?),
                geometry.uses_material_end.into_iter().any(|end| end),
            )
        } else {
            crate::rc::beam_column_bending_connections(model, adjacency, elem)?;
            (None, false)
        };
        Ok(Self {
            beam,
            strength_n_mm2,
            center_span_mm,
            clear_span_mm,
            slab: crate::rc::beam_supports_slab(model, elem),
            material_end,
        })
    }

    fn end_yield(&self, physical_top: bool) -> Result<YieldingBeamEnd, String> {
        let local_top = self.beam.top_is_local_top == physical_top;
        let rebar = self.beam.rebar;
        let (area_mm2, centroid_mm) = if local_top {
            (rebar.top_area(), rebar.top_centroid_from_edge())
        } else {
            (rebar.bottom_area(), rebar.bottom_centroid_from_edge())
        };
        let tension_n = area_mm2 * self.strength_n_mm2;
        let lever_arm_mm = 7.0 / 8.0 * (self.beam.depth_mm - centroid_mm);
        if !tension_n.is_finite()
            || tension_n <= 0.0
            || !lever_arm_mm.is_finite()
            || lever_arm_mm <= 0.0
        {
            return Err(format!(
                "大梁 ID {} の引張主筋と応力中心距離を確定できません",
                self.beam.elem.id.0
            ));
        }
        Ok(YieldingBeamEnd {
            tension_n,
            lever_arm_mm,
            center_span_mm: self.center_span_mm,
            clear_span_mm: self.clear_span_mm,
        })
    }
}

fn column_axial_issue(
    columns: &[Column<'_>],
    member_forces: &[(ElemId, ForcesAt<'_>)],
) -> Option<&'static str> {
    let mut missing = false;
    for col in columns {
        let position = col.end as f64;
        let mut ends = member_forces
            .iter()
            .filter(|(id, _)| *id == col.elem.id)
            .flat_map(|(_, rows)| rows.iter())
            .filter(|(pos, _)| *pos == position);
        let axial = ends.next().map(|(_, row)| row[0]);
        match axial {
            Some(n) if n.is_finite() && n > 0.0 => {
                return Some("柱に引張軸力があり、接合部の許容せん断力への影響は別途照査")
            }
            Some(n) if n.is_finite() && ends.next().is_none() => {}
            _ => missing = true,
        }
    }
    missing.then_some("柱端の軸力を確認できないため、引張軸力の影響は別途照査")
}

fn nominal_axis(model: &Model, elem: &ElementData, column: &Column<'_>) -> Option<usize> {
    let a = model.node(*elem.nodes.first()?)?.coord;
    let b = model.node(*elem.nodes.get(1)?)?.coord;
    let ex = sepika_core::geom::vec3::unit_from(a, b)?;
    column.axes.iter().position(|axis| parallel(*axis, ex))
}

fn neighboring_level_is_eccentric(context: &PlaneContext<'_>, axis: usize) -> bool {
    let reference = &context.columns[0];
    context.columns.iter().any(|column| {
        let far = column.elem.nodes[1 - column.end];
        context
            .adjacency
            .elements_at(context.model, far)
            .any(|elem| {
                let end = usize::from(elem.nodes[1] == far);
                connected_frame_use(context.model, elem) == Some(FrameSectionUse::Girder)
                    && elem.end_offsets_mm[end][2] != 0.0
                    && (nominal_axis(context.model, elem, reference) == Some(axis)
                        || frame_geometry(context.model, elem, far).is_ok_and(|(_, [a, b])| {
                            sepika_core::geom::vec3::unit_from([a[0], a[1], 0.0], [b[0], b[1], 0.0])
                                .is_some_and(|direction| parallel(reference.axes[axis], direction))
                        }))
            })
    })
}

fn in_plane_result(
    context: &PlaneContext<'_>,
    beams: &[Beam<'_>],
    design: &InPlaneDesign<'_>,
) -> Result<CheckResult, String> {
    let column = &context.columns[0];
    let height = match context.height_mm {
        Some(mm) => format!("Hc={mm:.2} mm"),
        None => "ピン支点の基礎接合部（Hc不使用）".into(),
    };
    let axis = beams[0].axis;
    let depth_mm = column.sizes_mm[axis];
    let mut demands = Vec::with_capacity(beams.len());
    let mut bj_mm = f64::INFINITY;
    for beam in beams {
        let id = beam.elem.id.0;
        let width_mm = effective_joint_width(beam.width_edges_mm, design.column_edges_mm, depth_mm)
            .ok_or_else(|| {
                format!("大梁 ID {id} の取付きが有効幅に用いる柱断面の範囲に収まりません")
            })?;
        bj_mm = bj_mm.min(width_mm);
        demands.push(
            BeamDemand::new(
                context.model,
                context.adjacency,
                beam,
                design.both_loading_directions && context.height_mm.is_some(),
            )
            .map_err(|reason| format!("大梁 ID {id}: {reason}"))?,
        );
    }
    let (qaj_n, fs_n_mm2) = joint_allowable_shear(
        design.shape,
        context.concrete.fc_n_mm2,
        context.concrete.class,
        bj_mm,
        depth_mm,
    )
    .ok_or("式（15.10）の許容せん断力が有限な正値になりません")?;

    let mut details = design.notes.join("。");
    if demands.iter().any(|demand| demand.material_end) {
        details.push_str("。偏心により実柱面と交差しない端は実材軸端を採用");
    }
    let components = [false, true]
        .into_iter()
        .filter(|positive_loading| {
            design.both_loading_directions || *positive_loading != beams[0].positive_side
        })
        .map(|positive_loading| {
            let ends = demands.iter().map(|demand| {
                demand.end_yield(positive_loading != demand.beam.positive_side)
            }).collect::<Result<Vec<_>, _>>()?;
            let demand = match context.height_mm {
                Some(mm) => joint_shear_demand(&ends, mm, depth_mm, design.individual_coefficients),
                None => crate::rc::joint::pinned_base_demand(&ends),
            }?;
            let loading = if positive_loading { "正" } else { "負" };
            let contributions = beams
                .iter()
                .zip(ends.iter().zip(&demand.coefficients))
                .map(|(beam, (end, coefficient))| {
                    let force_n = end.tension_n;
                    let j_mm = end.lever_arm_mm;
                    let moment_nmm = force_n * j_mm;
                    let span_mm = end.center_span_mm;
                    let clear_span = end.clear_span_mm
                        .map(|span_mm| format!(", ℓ={span_mm:.2} mm"))
                        .unwrap_or_default();
                    let reinforcement = if positive_loading != beam.positive_side { "上端" } else { "下端" };
                    format!(
                        "梁 ID {} {reinforcement}引張 T={force_n:.1} N, j={j_mm:.2} mm, My={moment_nmm:.1} N·mm, L={span_mm:.2} mm{clear_span}, ξ={coefficient:.6}",
                        beam.elem.id.0
                    )
                })
                .collect::<Vec<_>>()
                .join("／");
            let slab_note = if demands.iter().any(|input| {
                input.slab && positive_loading != input.beam.positive_side
            }) {
                "。スラブ筋の寄与は別途照査"
            } else {
                ""
            };
            let ratio = demand.shear_n / qaj_n;
            if !ratio.is_finite() {
                return Err("面内せん断の検定比が有限値になりません".into());
            }
            Ok(CheckComponent {
                section: None,
                kind: CheckKind::Shear,
                ratio,
                detail: format!(
                    "{loading}加力 {} QDj={:.1} N（{contributions}）{slab_note}",
                    demand.formula, demand.shear_n
                ),
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    Ok(CheckResult {
        basis: format!(
            "RC規準15条 柱梁接合部せん断検定 {}（κA={}）",
            design.shape.label(), design.shape.factor()
        ),
        detail: format!(
            "式（15.10）fs={fs_n_mm2:.4} N/mm², bj={bj_mm:.2} mm, D={depth_mm:.2} mm, {height}, QAj={qaj_n:.1} N。{details}"
        ),
        components,
    })
}

struct InPlaneDesign<'a> {
    shape: JointShape,
    column_edges_mm: [f64; 2],
    individual_coefficients: bool,
    both_loading_directions: bool,
    notes: Vec<&'a str>,
}

fn shifted(beam: &Beam<'_>) -> bool {
    beam.elem.end_offsets_mm != [[0.0; 3]; 2]
}

fn same_elevations(a: &Beam<'_>, b: &Beam<'_>) -> bool {
    a.elevation_edges_mm
        .into_iter()
        .zip(b.elevation_edges_mm)
        .all(|(a, b)| roundoff_equal(a, b))
}

fn needs_hoop_detail(beams: &[Vec<Beam<'_>>; 2]) -> bool {
    let mut all = beams.iter().flatten();
    all.next()
        .is_some_and(|first| all.any(|beam| !same_elevations(first, beam)))
        || beams.iter().any(|group| match group.as_slice() {
            [a, b] => {
                a.positive_side == b.positive_side
                    || roundoff_equal(overlap(a.width_edges_mm, b.width_edges_mm), 0.0)
            }
            _ => group.len() > 2,
        })
}

fn joint_hoops(
    model: &Model,
    columns: &[Column<'_>],
    beams: &[Vec<Beam<'_>>; 2],
    has_unsupported_beams: bool,
) -> Result<String, String> {
    if has_unsupported_beams || needs_hoop_detail(beams) {
        return Err("段違い・分割・未確認の取付きがあり、接合部帯筋の配筋範囲と有効脚を確定できません。別途照査してください".into());
    }
    let first = &columns[0];
    if beams.iter().flatten().any(|beam| {
        let half_width_mm = first.sizes_mm[1 - beam.axis] / 2.0;
        effective_joint_width(
            beam.width_edges_mm,
            [-half_width_mm, half_width_mm],
            first.sizes_mm[beam.axis],
        )
        .is_none()
    }) {
        return Err("梁の取付きが柱断面の範囲に収まらず、接合部帯筋の配筋範囲と有効脚を確定できません。別途照査してください".into());
    }
    hoop_layout(model, columns)
}

fn hoop_layout(model: &Model, columns: &[Column<'_>]) -> Result<String, String> {
    let first = &columns[0];
    let normalized: Vec<_> = columns
        .iter()
        .map(|column| {
            let mut hoop = column.hoop.clone();
            if !parallel(first.axes[0], column.axes[0]) {
                std::mem::swap(&mut hoop.legs_x, &mut hoop.legs_y);
            }
            let material = model
                .element_shear_rebar_material(&model.member_at_position(
                    column.elem,
                    sepika_core::model::MemberPosition::end(column.end),
                ))
                .map(|mat| mat.name.as_str());
            (hoop, material)
        })
        .collect();
    let adjacent = normalized
        .iter()
        .map(|(hoop, material)| (hoop, *material))
        .collect::<Vec<_>>();
    rc_joint_hoops::recommend(&adjacent, [first.sizes_mm[1], first.sizes_mm[0]])
}

fn connected_wall_or_brace(model: &Model, nid: NodeId) -> bool {
    use sepika_core::model::ElementKind;

    model.elements.iter().any(|elem| {
        elem.nodes.contains(&nid)
            && match elem.kind {
                ElementKind::Wall => !model
                    .wall_attrs
                    .iter()
                    .find(|attr| attr.elem == elem.id)
                    .is_some_and(|attr| attr.slit.any()),
                ElementKind::Brace => true,
                _ => false,
            }
    }) || model.wall_plates.iter().any(|wall| {
        model.wall_plate_becomes_element(wall)
            && !wall.slit.any()
            && wall
                .boundary_nodes(model)
                .is_some_and(|nodes| nodes.contains(&nid))
    })
}

fn emit_plane(
    out: &mut Vec<JointCheck>,
    nid: NodeId,
    axis: usize,
    positive_side: Option<bool>,
    label: &str,
    result: Result<CheckResult, String>,
    separate_review: &[&str],
) {
    let kind = |role| JointKind::RcShear {
        axis,
        positive_side,
        role,
    };
    match result {
        Ok(mut result) => {
            let name = if separate_review.is_empty() {
                label.to_string()
            } else {
                result.basis.push('。');
                result.basis.push_str(&separate_review.join("。"));
                format!("{label}（面内）")
            };
            out.push(JointCheck::new(
                nid,
                kind(RcJointRole::Assessment),
                name,
                CheckOutcome::Checked(result),
            ));
            if !separate_review.is_empty() {
                push_issue(
                    out,
                    nid,
                    kind(RcJointRole::SeparateReview),
                    &format!("{label} 別途照査"),
                    separate_review.join("。"),
                );
            }
        }
        Err(reason) => push_issue(out, nid, kind(RcJointRole::Assessment), label, reason),
    }
}

fn check_plane(
    context: &PlaneContext<'_>,
    beams: &[Beam<'_>],
    axis: usize,
    base_label: &str,
    out: &mut Vec<JointCheck>,
) {
    let nid = context.nid;
    if beams.len() > 2 || matches!(beams, [a, b] if a.positive_side == b.positive_side) {
        push_issue(
            out,
            nid,
            JointKind::RcShear {
                axis,
                positive_side: None,
                role: RcJointRole::Assessment,
            },
            base_label,
            "検討構面の片側に複数の梁があり、梁の組合せを確定できません",
        );
        return;
    }
    let (through, split, stepped) = match beams {
        [a, b] => (
            through_reinforcement(a, b),
            roundoff_equal(overlap(a.width_edges_mm, b.width_edges_mm), 0.0),
            !same_elevations(a, b),
        ),
        _ => (false, false, false),
    };
    let shape = match (context.columns.len() == 2, through) {
        (true, true) => JointShape::Cross,
        (false, true) => JointShape::Tee,
        (true, false) => JointShape::Knee,
        (false, false) => JointShape::Corner,
    };
    let mut notes =
        vec!["設計用せん断力は梁本体主筋の規格降伏点により算定する。式（15.12）は別途照査"];
    let mut separate_review = context.general_reviews.to_vec();
    if beams.iter().any(shifted) {
        separate_review.push("偏心の影響は別途照査");
    }
    if stepped {
        separate_review.push("段違い梁の応力伝達と配筋範囲は別途照査");
    }
    if context.height_mm.is_some()
        && beams
            .iter()
            .any(|beam| beam.elem.end_offsets_mm[beam.end][2] != 0.0)
    {
        separate_review
            .push("梁の取付きに鉛直偏心があり、Hcは節点間の参考値。梁芯間の柱高さは別途照査");
    } else if context.height_mm.is_some() && neighboring_level_is_eccentric(context, axis) {
        separate_review
            .push("隣接層の梁芯に鉛直偏心があり、Hcは節点間の参考値。梁芯間の柱高さは別途照査");
    }
    if beams
        .iter()
        .any(|beam| crate::rc::beam_supports_slab(context.model, beam.elem))
    {
        separate_review.push("スラブ筋の寄与は別途照査");
    }
    if through {
        notes.push("対向梁の主筋はほとんどが通し配筋と仮定。実配筋を確認");
    } else {
        notes.push("梁主筋は十分に定着し投影定着長さは0.75D以上と仮定。実配筋と必要な低減を確認");
    }
    if context.columns.len() == 2 {
        notes.push("上下柱の主筋は連続と仮定");
    }
    notes.extend_from_slice(&separate_review);
    let column = &context.columns[0];
    let half_width_mm = column.sizes_mm[1 - axis] / 2.0;
    let calculate = |beams, design: &InPlaneDesign<'_>| in_plane_result(context, beams, design);
    if split {
        let half_edges = |beam: &Beam<'_>| {
            if beam.width_edges_mm[0] + beam.width_edges_mm[1] < 0.0 {
                [-half_width_mm, 0.0]
            } else {
                [0.0, half_width_mm]
            }
        };
        if half_edges(&beams[0]) == half_edges(&beams[1])
            || beams.iter().any(|beam| {
                effective_joint_width(beam.width_edges_mm, half_edges(beam), column.sizes_mm[axis])
                    .is_none()
            })
        {
            push_issue(
                out,
                nid,
                JointKind::RcShear {
                    axis,
                    positive_side: None,
                    role: RcJointRole::Assessment,
                },
                base_label,
                "左右梁の取付きがそれぞれ対応する柱の半断面に収まりません。偏心の影響は別途照査",
            );
            return;
        }
        for beam in beams {
            let side = if beam.positive_side {
                "正側"
            } else {
                "負側"
            };
            let design = InPlaneDesign {
                shape,
                column_edges_mm: half_edges(beam),
                individual_coefficients: true,
                both_loading_directions: true,
                notes: notes.clone(),
            };
            emit_plane(
                out,
                nid,
                axis,
                Some(beam.positive_side),
                &format!("{base_label} {side}"),
                calculate(std::slice::from_ref(beam), &design),
                &separate_review,
            );
        }
    } else {
        let design = InPlaneDesign {
            shape,
            column_edges_mm: [-half_width_mm, half_width_mm],
            individual_coefficients: beams.len() == 2 && !through,
            both_loading_directions: beams.len() == 2 || context.height_mm.is_none(),
            notes,
        };
        emit_plane(
            out,
            nid,
            axis,
            None,
            base_label,
            calculate(beams, &design),
            &separate_review,
        );
    }
}

struct PlaneContext<'a> {
    model: &'a Model,
    adjacency: &'a NodeAdjacency,
    nid: NodeId,
    columns: &'a [Column<'a>],
    concrete: JointConcrete,
    height_mm: Option<f64>,
    general_reviews: &'a [&'a str],
}

fn joint_members<'a>(
    model: &'a Model,
    adjacency: &'a NodeAdjacency,
    nid: NodeId,
) -> Option<(Vec<&'a ElementData>, Vec<&'a ElementData>)> {
    let mut cols = Vec::new();
    let mut girders = Vec::new();
    for elem in adjacency.elements_at(model, nid) {
        match connected_frame_use(model, elem) {
            Some(FrameSectionUse::Column) => cols.push(elem),
            Some(FrameSectionUse::Girder) => girders.push(elem),
            _ => {}
        }
    }
    let shape_of = |elem: &ElementData| model.element_section(elem)?.shape.as_ref();
    if !cols.iter().any(|elem| {
        matches!(
            shape_of(elem),
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
        )
    }) || !girders
        .iter()
        .any(|elem| matches!(shape_of(elem), Some(SectionShape::RcBeamRect { .. })))
    {
        return None;
    }
    Some((cols, girders))
}

fn upper_steel_column(model: &Model, elem: &ElementData, nid: NodeId) -> bool {
    let Ok((end, ends)) = frame_geometry(model, elem, nid) else {
        return false;
    };
    let member = model.member_at_position(elem, sepika_core::model::MemberPosition::end(end));
    elem.end_offsets_mm == [[0.0; 3]; 2]
        && ends[1 - end][2] > ends[end][2]
        && local_frame_axes(ends[0], ends[1], elem.local_axis.ref_vector)
            .is_ok_and(|[axis, ..]| parallel(axis, VERTICAL))
        && model
            .member_section_at_node(elem, nid)
            .and_then(|section| section.shape.as_ref())
            .is_some_and(SectionShape::is_steel)
        && model
            .element_material(&member)
            .is_some_and(|m| m.category == MaterialCategory::Steel)
}

/// RC柱梁接合部の一次設計結果を追加する。
pub(super) fn check_rc_joint(
    model: &Model,
    adjacency: &NodeAdjacency,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    nid: NodeId,
    out: &mut Vec<JointCheck>,
) {
    let Some((mut cols, mut girders)) = joint_members(model, adjacency, nid) else {
        return;
    };
    let mixed = cols.len() == 2
        && cols.iter().any(|elem| upper_steel_column(model, elem, nid))
        && cols
            .iter()
            .any(|elem| resolve_column(model, elem, nid).is_ok_and(|c| !c.above));
    if mixed {
        cols.retain(|elem| !upper_steel_column(model, elem, nid));
    }
    let columns = cols
        .iter()
        .map(|elem| {
            resolve_column(model, elem, nid)
                .map_err(|reason| format!("柱 ID {}: {reason}", elem.id.0))
        })
        .collect::<Result<Vec<_>, _>>();
    let mut columns = match columns {
        Ok(columns) => columns,
        Err(reason) => {
            push_issue(out, nid, JointKind::RcHoop, "接合部帯筋(RC)", &reason);
            push_issue(out, nid, JointKind::RcInput, JOINT, reason);
            return;
        }
    };
    columns.sort_by_key(|column| (column.above, column.elem.id.0));
    if let Err(reason) = confirm_column_geometry(&columns) {
        push_issue(out, nid, JointKind::RcHoop, "接合部帯筋(RC)", reason);
        push_issue(out, nid, JointKind::RcInput, JOINT, reason);
        return;
    }
    let first = &columns[0];
    let mut planes = [Vec::new(), Vec::new()];
    let mut held_planes = [false; 2];
    let mut unsupported = false;
    girders.sort_by_key(|elem| elem.id.0);
    for elem in girders {
        match resolve_beam(model, elem, nid, first) {
            Ok(beam) => planes[beam.axis].push(beam),
            Err(reason) => {
                unsupported = true;
                if let Some(axis) = nominal_axis(model, elem, first) {
                    held_planes[axis] = true;
                }
                push_issue(
                    out,
                    nid,
                    JointKind::RcBeam(elem.id),
                    &format!("{JOINT} 梁 ID {}", elem.id.0),
                    reason,
                );
            }
        }
    }
    let hoop = joint_hoops(model, &columns, &planes, unsupported);
    match &hoop {
        Ok(recommendation) => push_issue(
            out,
            nid,
            JointKind::RcHoopRecommendation,
            RC_JOINT_HOOP_RECOMMENDATION_LABEL,
            format!("{recommendation}。構造規定による配置間隔の上限。実配筋は別途照査"),
        ),
        Err(reason) => push_issue(out, nid, JointKind::RcHoop, "接合部帯筋(RC)", reason),
    }
    let pinned_base = matches!(columns.as_slice(), [upper] if upper.above)
        && model.node(nid).is_some_and(|node| {
            node.restraint == sepika_core::dof::Dof6Mask::PINNED && node.support_spring.is_none()
        });
    let shear_inputs = joint_concrete(model, &columns).and_then(|concrete| {
        if pinned_base {
            return Ok((concrete, None));
        }
        joint_height(&columns)
            .map(|height_mm| (concrete, Some(height_mm)))
            .map_err(String::from)
    });
    let (concrete, height_mm) = match shear_inputs {
        Ok(inputs) => inputs,
        Err(reason) => {
            push_issue(out, nid, JointKind::RcInput, JOINT, reason);
            return;
        }
    };
    let biaxial = planes.iter().all(|beams| !beams.is_empty());
    use super::RC_JOINT_BIAXIAL_NOTE as BIAXIAL_NOTE;
    if biaxial {
        push_issue(
            out,
            nid,
            JointKind::RcBiaxial,
            "接合部二軸せん断(RC)",
            BIAXIAL_NOTE,
        );
    }
    let mut general_reviews = Vec::new();
    if pinned_base {
        general_reviews.push("ピン支点の基礎接合部にT形・L形の許容せん断力を準用。柱せん断力の控除なし。基礎反力の伝達と定着は別途照査");
    }
    if mixed {
        general_reviews.push("下RC柱の最上階相当として準用（Hcは下柱高さの半分）。鉄骨柱脚の応力伝達と定着は別途照査");
    }
    if let Some(reason) = column_axial_issue(&columns, member_forces) {
        general_reviews.push(reason);
    }
    if biaxial {
        general_reviews.push(BIAXIAL_NOTE);
    }
    if connected_wall_or_brace(model, nid) {
        general_reviews.push("壁またはブレースとの力の伝達を含む接合部の適用条件は別途照査");
    }
    if hoop.is_err() {
        general_reviews.push("接合部帯筋の構造規定は別途照査");
    }
    let suffixes = ["柱局所y方向", "柱局所z方向"];
    for (axis, beams) in planes.iter_mut().enumerate() {
        if beams.is_empty() || held_planes[axis] {
            continue;
        }
        beams.sort_by_key(|beam| beam.positive_side);
        let label = if biaxial {
            format!("{JOINT} {}", suffixes[axis])
        } else {
            JOINT.into()
        };
        let context = PlaneContext {
            model,
            adjacency,
            nid,
            columns: &columns,
            concrete,
            height_mm,
            general_reviews: &general_reviews,
        };
        check_plane(&context, beams, axis, &label, out);
    }
}

/// 応力の有無によらず、モデルのRC柱・RC矩形梁が接続する節点を未算定として残す。
pub(super) fn check_rc_joint_ultimate(
    model: &sepika_core::model::Model,
    nid: NodeId,
    out: &mut Vec<JointCheck>,
) {
    let mut has_column = false;
    let mut has_beam = false;
    for element in &model.elements {
        if !element.nodes.iter().take(2).any(|node| *node == nid) {
            continue;
        }
        let Some(section) = model.element_section(element) else {
            continue;
        };
        match (
            &section.shape,
            crate::MemberKind::try_of_element(element, model),
        ) {
            (
                Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }),
                Ok(crate::MemberKind::Column),
            ) => has_column = true,
            (Some(SectionShape::RcBeamRect { .. }), Ok(crate::MemberKind::Girder)) => {
                has_beam = true
            }
            _ => {}
        }
    }
    if has_column && has_beam {
        out.push(JointCheck::new(
            nid,
            JointKind::RcUltimate,
            "接合部終局(RC)",
            CheckOutcome::Skipped {
                reason: super::RC_JOINT_ULTIMATE_STATIC_NOTICE.into(),
            },
        ));
    }
}
