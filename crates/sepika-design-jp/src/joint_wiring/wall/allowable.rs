use super::{wall_rebar_strength, ForcesAt, WallCheckContext};
use crate::rc::wall::{RcWallInput, WallSideColumn};
use crate::wall_check::{WallIssue, WallResult, WallSkipKind};
use crate::LoadTerm;
use sepika_core::geom::vec3::{dot, local_frame_axes, sub, unit};
use sepika_core::ids::ElemId;
use sepika_core::model::{
    ElementData, Model, SupportMemberId, WallElementGeometry, WallSideColumnBinding,
};
use sepika_core::section_shape::SectionShape;

mod continuous;
mod openings;

pub(super) fn check(
    context: &WallCheckContext<'_>,
    wall: &ElementData,
    geometry: &WallElementGeometry,
    bindings: &[&WallSideColumnBinding],
    forces: ForcesAt<'_>,
    batch: &[(ElemId, ForcesAt<'_>)],
) -> WallResult {
    let index = context.side_columns.get().expect("解決済みの側柱接続");
    if let Some(id) = openings::excluded_neighbor(context.model, index, bindings) {
        return Err(WallSkipKind::InvalidInput.issue(format!(
            "連続耐震壁の壁 ID {} が開口の成立条件を満たしません",
            id.0
        )));
    }
    if bindings.iter().any(|b| {
        index
            .replacement_bindings(b.column)
            .is_ok_and(|s| s.len() > 1)
    }) {
        return continuous::check(context, wall.id, batch);
    }
    evaluate(context, wall, geometry, bindings, forces)
        .map_err(|error| error.prefixed(&format!("耐震壁 ID {}: ", wall.id.0)))
}

struct Span {
    input: RcWallInput,
    total: [f64; 2],
    gravity_forces: Option<[f64; 2]>,
    geometry_issue: Option<WallIssue>,
    q2_issue: Option<WallIssue>,
    ratio_confirmed: bool,
    opening_detail: Option<String>,
}

fn prepare(
    context: &WallCheckContext<'_>,
    wall: &ElementData,
    g: &WallElementGeometry,
    bindings: &[&WallSideColumnBinding],
    forces: ForcesAt<'_>,
    continuous: bool,
) -> Result<Span, WallIssue> {
    let gravity = context
        .safety
        .transpose()
        .map_err(|(kind, reason)| kind.issue(reason))?;
    let model = context.model;
    let section = model
        .element_section(wall)
        .ok_or_else(|| WallSkipKind::InvalidInput.issue("RC壁断面が必要です"))?;
    let Some(SectionShape::RcWall {
        thickness,
        pwh_ratio,
        pwv_ratio,
        ..
    }) = section.shape.as_ref()
    else {
        return Err(WallSkipKind::InvalidInput.issue("RC壁断面が必要です"));
    };
    let material = model
        .element_material(wall)
        .ok_or_else(|| WallSkipKind::MissingInput.issue("壁のコンクリート材料が不足しています"))?;
    let fc = material
        .fc
        .filter(|v| v.is_finite() && *v > 0.0)
        .ok_or_else(|| WallSkipKind::MissingInput.issue("壁のFcが不足しています"))?;
    let long_term = context.term == LoadTerm::Long;
    let wall_axis = g.ex_bottom;
    let side_elements: Vec<_> = bindings
        .iter()
        .map(|binding| {
            model.element(binding.column).ok_or_else(|| {
                WallSkipKind::MissingInput
                    .issue(format!("側柱 ID {} が不足しています", binding.column.0))
            })
        })
        .collect::<Result<_, _>>()?;
    if side_elements
        .iter()
        .any(|c| c.end_offsets_mm != [[0.0; 3]; 2])
    {
        return Err(WallSkipKind::NotImplemented
            .issue("側柱の実材軸と壁縁の対応が確認できない偏心壁は未対応です"));
    }
    for column in &side_elements {
        let a = model
            .node(column.nodes[0])
            .ok_or_else(|| WallSkipKind::MissingInput.issue("側柱i端の節点不足"))?
            .coord;
        let b = model
            .node(column.nodes[1])
            .ok_or_else(|| WallSkipKind::MissingInput.issue("側柱j端の節点不足"))?
            .coord;
        let [dx, dy, dz] = sub(b, a);
        let horizontal = dx.hypot(dy);
        if !horizontal.is_finite() || !dz.is_finite() || dz == 0.0 || horizontal > 1e-8 * dz.abs() {
            return Err(WallSkipKind::NotImplemented.issue(format!(
                "傾斜する側柱 ID {} の水平切断面寸法は未対応です",
                column.id.0
            )));
        }
    }
    let mut column_outer = 0.0;
    let mut column_inner = 0.0;
    let mut geometry_issue = None;
    for (binding, column) in bindings.iter().zip(&side_elements) {
        match column_range(model, column, wall_axis) {
            Ok([min, max]) => {
                let (outer, inner) = if binding.side == 0 {
                    (-min, max)
                } else {
                    (max, -min)
                };
                column_outer += outer;
                column_inner += inner;
            }
            Err(reason) => geometry_issue = Some(reason),
        }
    }
    if geometry_issue.is_some() && side_elements.len() != 2 {
        return Err(WallSkipKind::MissingInput
            .issue("全せいが未確定で、代用できる両側の柱心間距離も不足しています"));
    }
    let (ps, w_ft, side_columns, mut q2_issue) = if long_term {
        (0.0, 0.0, Vec::new(), None)
    } else {
        match reinforcement(
            model,
            wall,
            &side_elements,
            wall_axis,
            *pwh_ratio,
            *pwv_ratio,
        ) {
            Ok((ratio, stress, columns)) => (ratio, stress, columns, None),
            Err(reason) => (0.0, 0.0, Vec::new(), Some(reason)),
        }
    };
    if let Some(reason) = &geometry_issue {
        q2_issue = Some(
            reason
                .kind
                .issue(format!("壁板内法長さが未確定です（{reason}）")),
        );
    }
    let required_ratio = gravity.map_or(0.0025, |source| source.route.minimum_wall_rebar_ratio());
    let ratio_confirmed = [*pwh_ratio, *pwv_ratio]
        .iter()
        .all(|ratio| ratio.is_some_and(|p| p.is_finite() && p >= required_ratio));
    if gravity.is_some() && !ratio_confirmed {
        return Err(WallSkipKind::InvalidInput.issue(format!(
            "壁の縦筋比と横筋比が下限 {required_ratio:.4} 以上か確認できません"
        )));
    }

    let opening = sepika_core::model::rc_wall_opening_assessment(wall, model)?;
    let trapezoid = (g.lw_top - g.lw_bottom).abs() > 1e-8 * g.lw_bottom.max(g.lw_top);
    if continuous {
        if trapezoid {
            return Err(WallSkipKind::NotImplemented.issue("台形を含む連続耐震壁は未対応です"));
        }
        if let Some(reason) = &geometry_issue {
            return Err(WallSkipKind::MissingInput
                .issue(format!("連続耐震壁の柱寸法が不足しています（{reason}）")));
        }
        if section
            .thickness
            .is_some_and(|t| !t.is_finite() || t <= 0.0)
        {
            return Err(WallSkipKind::InvalidInput.issue("壁厚が不正です"));
        }
        let bottom = frame_girder_element(model, g.bottom)?;
        let top = frame_girder_element(model, g.top)?;
        for member in [bottom, top]
            .into_iter()
            .chain(side_elements.iter().copied())
        {
            if member.end_cond != [sepika_core::model::EndCondition::Fixed; 2]
                || member.end_offsets_mm != [[0.0; 3]; 2]
            {
                return Err(WallSkipKind::InvalidInput.issue(format!(
                    "部材 ID {} の端部条件または偏心により枠梁と柱の一体接続を確認できません",
                    member.id.0
                )));
            }
        }
    }
    let top_a = model.node(g.top[0]).unwrap().coord;
    let top_b = model.node(g.top[1]).unwrap().coord;
    let Some(top_axis) = unit(sub(top_b, top_a)) else {
        return Err(WallSkipKind::InvalidInput.issue("上辺方向を確認できません"));
    };
    let normal = sepika_core::geom::vec3::cross(wall_axis, [0.0, 0.0, 1.0]);
    if wall_axis[2].abs() > 1e-8
        || dot(wall_axis, top_axis) < 1.0 - 1e-8
        || dot(normal, sub(g.top_center, g.bottom_center)).abs() > 1e-8 * g.h
    {
        return Err(WallSkipKind::InvalidInput
            .issue("上下辺が水平・平行で同一鉛直面内にある壁のみ対応します"));
    }
    if trapezoid && opening.is_some() {
        return Err(
            WallSkipKind::InvalidInput.issue("開口がある台形壁は区間内の支配断面を確認できません")
        );
    }
    let opening_reduction = if let Some(assessment) = opening.filter(|_| !continuous) {
        let s = assessment.standard;
        let (r1, r2) = s.reduction_factors();
        let r3 = opening_height_reduction(context, wall, g, s.opening_height_mm)?;
        r1.min(r2).min(r3)
    } else {
        1.0
    };
    let cases = context.reference_cases()?;
    if cases.iter().flat_map(|c| &c.member).any(|load| {
        load.elem == wall.id
            || (side_elements.iter().any(|col| col.id == load.elem)
                && load.dir.iter().take(2).any(|component| *component != 0.0))
    }) {
        return Err(WallSkipKind::InvalidInput
            .issue("壁または側柱に部材荷重があり、同じ壁断面の面内せん断力を確認できません"));
    }
    let axes = local_frame_axes(g.bottom_center, g.top_center, wall_axis)
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?;
    let total = end_shears(forces, axes, wall_axis, trapezoid || gravity.is_some())?;
    let gravity_forces = gravity
        .map(|source| {
            let response = source
                .forces
                .iter()
                .find(|(id, _)| *id == wall.id)
                .ok_or_else(|| WallSkipKind::MissingResponse.issue("壁の対応する長期応答不足"))?;
            end_shears(&response.1.at, axes, wall_axis, true)
        })
        .transpose()?;
    if g.lw_bottom.min(g.lw_top) <= column_inner && geometry_issue.is_none() {
        return Err(
            WallSkipKind::NotApplicable.issue("側柱の範囲が重なり、壁板内法長さが正となりません")
        );
    }
    Ok(Span {
        input: RcWallInput {
            t: *thickness,
            l: g.lw_bottom
                + if geometry_issue.is_some() {
                    0.0
                } else {
                    column_outer
                },
            l_clear: if geometry_issue.is_some() {
                0.0
            } else {
                g.lw_bottom - column_inner
            },
            fc,
            concrete_class: material.concrete_class,
            ps,
            w_ft,
            side_columns,
            opening_reduction,
            q_design: 0.0,
            long_term,
        },
        total,
        gravity_forces,
        geometry_issue,
        q2_issue,
        ratio_confirmed,
        opening_detail: opening.map(|a| a.description()),
    })
}

fn evaluate(
    context: &WallCheckContext<'_>,
    wall: &ElementData,
    g: &WallElementGeometry,
    bindings: &[&WallSideColumnBinding],
    forces: ForcesAt<'_>,
) -> WallResult {
    let span = prepare(context, wall, g, bindings, forces, false)?;
    finish(context, g, span, &[], None)
}

struct Panel {
    id: ElemId,
    geometry: WallElementGeometry,
    span: Span,
}

fn finish(
    context: &WallCheckContext<'_>,
    g: &WallElementGeometry,
    span: Span,
    panels: &[Panel],
    layout: Option<openings::Layout>,
) -> WallResult {
    let Span {
        input,
        total,
        gravity_forces,
        geometry_issue,
        q2_issue,
        ratio_confirmed,
        opening_detail,
    } = span;
    let gravity = context
        .safety
        .transpose()
        .map_err(|(kind, reason)| kind.issue(reason))?;
    let mut results = Vec::new();
    for (end, center_depth) in [g.lw_bottom, g.lw_top].into_iter().enumerate() {
        let mut inp = input.clone();
        if panels.is_empty() {
            inp.l += center_depth - g.lw_bottom;
            if geometry_issue.is_none() {
                inp.l_clear += center_depth - g.lw_bottom;
            }
        }
        let ql = gravity_forces.map(|values| values[end]);
        inp.q_design = ql.zip(gravity).map_or(total[end], |(ql, source)| {
            ql + source.factor * (total[end] - ql)
        });
        let panels_iter = panels.iter().map(|p| &p.span.input);
        let mut result = crate::rc::wall::check_with_panels(
            &inp,
            gravity.is_some(),
            q2_issue.as_ref(),
            panels_iter.chain(panels.is_empty().then_some(&inp)),
        );
        if let Some(q2) = q2_issue
            .as_ref()
            .filter(|_| !inp.long_term && gravity.is_none() && result.is_ok())
        {
            let applicability = if !ratio_confirmed {
                Err(WallSkipKind::InvalidInput
                    .issue("壁の横筋比・縦筋比の下限 0.0025 を確認できません"))
            } else if panels.is_empty() {
                verify_concrete_only_applicability(context.model, g, inp.t)
            } else {
                panels.iter().try_for_each(|p| {
                    verify_concrete_only_applicability(context.model, &p.geometry, inp.t)
                        .map_err(|reason| reason.prefixed(&format!("壁 ID {}: ", p.id.0)))
                })
            };
            if let Err(reason) = applicability {
                result = Err(q2.kind.issue(format!(
                    "Q1による適合の適用条件が未確認です（{reason}。Q2未算定: {}）",
                    q2
                )));
            }
        }
        let location = ["下端", "上端"][end];
        let mut detail = format!(
            "{location} (Z={:.1} mm)",
            [g.bottom_center[2], g.top_center[2]][end]
        );
        if !panels.is_empty() {
            let parts = panels
                .iter()
                .map(|p| {
                    let q = p.span.total[end];
                    let mut part = format!("壁 ID {} Q={q:.1} N", p.id.0);
                    if let Some(ql) = p.span.gravity_forces {
                        part.push_str(&format!(" (QL={:.1} N, QE={:.1} N)", ql[end], q - ql[end]));
                    }
                    part
                })
                .collect::<Vec<_>>();
            detail.push_str(&format!(
                "、連続{}スパン全体の一体検定（壁 ID {} の面内方向）［{}］",
                panels.len(),
                panels[0].id.0,
                parts.join("、")
            ));
        }
        if let Some(reason) = &geometry_issue {
            detail.push_str(&format!(
                "、柱心間距離 {:.1} mmを全せいへ代用（{reason}）",
                inp.l
            ));
        }
        if let Some(description) = &opening_detail {
            detail.push_str(&format!("、{description}"));
        }
        if let Some((ql, source)) = ql.zip(gravity) {
            let qe = total[end] - ql;
            detail.push_str(&format!(
                "、{}、QL={ql:.1} N、QE={qe:.1} N、n={:.3}、QD=QL+nQE",
                source.route.label(),
                source.factor,
            ));
        }
        match &mut result {
            Ok(row) => row.detail = detail,
            Err(issue) => issue.reason.insert_str(0, &format!("{detail}: ")),
        }
        if let Some(layout) = &layout {
            result = layout.check(context, panels, &inp, end, result);
        }
        results.push(result);
    }
    results
        .into_iter()
        .max_by(|a, b| outcome_rank(a).total_cmp(&outcome_rank(b)))
        .expect("上下端の検定")
}

fn outcome_rank(outcome: &WallResult) -> f64 {
    match outcome {
        Ok(row) if row.ratio() > 1.0 => 2.0 + row.ratio(),
        Ok(row) => row.ratio(),
        Err(_) => 2.0,
    }
}

fn end_shears(
    forces: ForcesAt<'_>,
    axes: [[f64; 3]; 3],
    wall_axis: [f64; 3],
    require_both_ends: bool,
) -> Result<[f64; 2], WallIssue> {
    let value = |f: &[f64; 6]| {
        -dot(axes[0], wall_axis) * f[0]
            + dot(axes[1], wall_axis) * f[1]
            + dot(axes[2], wall_axis) * f[2]
    };
    let ends = [0.0, 1.0].map(|x| {
        forces
            .iter()
            .find(|(pos, _)| *pos == x)
            .map(|(_, f)| value(f))
    });
    let q1 = ends[0]
        .or(ends[1])
        .filter(|v| v.is_finite())
        .ok_or_else(|| WallSkipKind::MissingResponse.issue("壁端部の符号付き面内せん断応答不足"))?;
    let q2 = ends[1]
        .or(ends[0])
        .filter(|v| v.is_finite())
        .ok_or_else(|| WallSkipKind::MissingResponse.issue("壁端部の符号付き面内せん断応答不足"))?;
    if require_both_ends && ends.iter().any(Option::is_none) {
        return Err(WallSkipKind::MissingResponse
            .issue("上下端の応答不足により同じ断面の検定結果を確認できません"));
    }
    let scale = q1.abs().max(q2.abs()).max(1.0);
    if forces.iter().any(|(_, f)| {
        let projected = value(f);
        !projected.is_finite() || (projected - q1).abs() > 1e-7 * scale
    }) {
        return Err(WallSkipKind::InvalidInput
            .issue("上下端と部材内の面内せん断力が一定でなく、支配断面を確認できません"));
    }
    Ok([q1, q2])
}

fn verify_concrete_only_applicability(
    model: &Model,
    g: &WallElementGeometry,
    thickness: f64,
) -> Result<(), WallIssue> {
    let bottom = frame_girder(model, g.bottom)?;
    let top = frame_girder(model, g.top)?;
    let bottom_xy = [g.bottom_center[0], g.bottom_center[1]];
    let top_xy = [g.top_center[0], g.top_center[1]];
    let lower = bottom
        .vertical_range(bottom_xy)
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?
        .ok_or_else(|| WallSkipKind::MissingInput.issue("下枠梁上端の高さ不足"))?[1];
    let upper = top
        .vertical_range(top_xy)
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?
        .ok_or_else(|| WallSkipKind::MissingInput.issue("上枠梁下端の高さ不足"))?[0];
    let clear_height = upper - lower;
    if !clear_height.is_finite() || clear_height <= 0.0 {
        return Err(
            WallSkipKind::InvalidInput.issue("壁板の内法高さが有限の正値として確定できません")
        );
    }
    let minimum = 120.0_f64.max(clear_height / 30.0);
    if thickness < minimum {
        return Err(WallSkipKind::InvalidInput.issue(format!(
            "壁板内法高さ {clear_height:.1} mm、壁厚 {thickness:.1} mm は19条7(1)の下限 {minimum:.1} mm 未満です"
        )));
    }
    Ok(())
}

fn frame_girder(
    model: &Model,
    nodes: [sepika_core::ids::NodeId; 2],
) -> Result<sepika_core::model::BeamPlacement, WallIssue> {
    let beam = frame_girder_element(model, nodes)?;
    model
        .calculation_beam_placement(SupportMemberId::Primary(beam.id))
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))
}

fn frame_girder_element(
    model: &Model,
    nodes: [sepika_core::ids::NodeId; 2],
) -> Result<&ElementData, WallIssue> {
    let mut beams = model.elements.iter().filter(|element| {
        element.kind.is_primary_frame_support()
            && (element.nodes.as_slice() == nodes
                || element.nodes.as_slice() == [nodes[1], nodes[0]])
            && model.element_section(element).is_some_and(|section| {
                section.frame_use == Some(sepika_core::model::FrameSectionUse::Girder)
            })
    });
    beams
        .next()
        .filter(|_| beams.next().is_none())
        .ok_or_else(|| WallSkipKind::InvalidInput.issue("枠梁の実配置を一意に確認できません"))
}

fn column_range(
    model: &Model,
    column: &ElementData,
    direction: [f64; 3],
) -> Result<[f64; 2], WallIssue> {
    let placement = model
        .calculation_beam_placement(SupportMemberId::Primary(column.id))
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?;
    let [from, to] = placement
        .section_projection_range_mm(direction)
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?;
    if from.is_finite() && to.is_finite() && from < 0.0 && to > 0.0 {
        Ok([from, to])
    } else {
        Err(WallSkipKind::InvalidInput.issue(format!(
            "側柱 ID {} の沿壁方向寸法が未確定です",
            column.id.0
        )))
    }
}

fn column_properties(
    model: &Model,
    column: &ElementData,
    axis: [f64; 3],
) -> Result<(f64, f64, f64), WallIssue> {
    let fail = |reason: &str| format!("側柱 ID {}: {reason}", column.id.0);
    let placement = model
        .calculation_beam_placement(SupportMemberId::Primary(column.id))
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?;
    use crate::ultimate::rc_props::{rc_bar_props, RcDirection};
    let direction = match &placement.section_shape {
        SectionShape::RcColumnRect { .. } => {
            if dot(axis, placement.axes[1]).abs() >= 1.0 - 1e-9 {
                RcDirection::Strong
            } else if dot(axis, placement.axes[2]).abs() >= 1.0 - 1e-9 {
                RcDirection::Weak
            } else {
                return Err(
                    WallSkipKind::InvalidInput.issue(fail("壁面内方向と柱断面主軸が一致しません"))
                );
            }
        }
        SectionShape::RcColumnCircle { .. } => RcDirection::Strong,
        _ => return Err(WallSkipKind::InvalidInput.issue(fail("側柱の断面と配筋を確認できません"))),
    };
    let props = rc_bar_props(&placement.section_shape, direction, false)
        .filter(|props| props.n_tension > 0)
        .ok_or_else(|| {
            WallSkipKind::MissingInput.issue(fail(
                "面内方向の主筋配筋が不足または不正で、有効せい d を確認できません",
            ))
        })?;
    let (b, d_eff, pw) = (props.b_dir, props.d_eff, props.pw);
    if ![b, d_eff, pw].iter().all(|v| v.is_finite() && *v > 0.0) {
        return Err(WallSkipKind::MissingInput
            .issue(fail("幅・有効せい・帯筋比の有限な正値が不足しています")));
    }
    Ok((b, d_eff, pw))
}

fn reinforcement(
    model: &Model,
    wall: &ElementData,
    sides: &[&ElementData],
    axis: [f64; 3],
    horizontal: Option<f64>,
    vertical: Option<f64>,
) -> Result<(f64, f64, Vec<WallSideColumn>), WallIssue> {
    let ratio = |value: Option<f64>, role: &str| {
        value.filter(|v| v.is_finite() && *v >= 0.0).ok_or_else(|| {
            WallSkipKind::MissingInput.issue(format!("壁{role}筋比の有限な非負値が不足しています"))
        })
    };
    let ps = ratio(horizontal, "横")?.min(2.0 * ratio(vertical, "縦")?);
    let shear_material = model.element_shear_rebar_material(wall);
    wall_rebar_strength(shear_material, "横筋")?;
    let mut columns = Vec::with_capacity(sides.len());
    for &column in sides {
        let fail = |reason: &str| format!("側柱 ID {}: {reason}", column.id.0);
        let (b, d_eff, pw) = column_properties(model, column, axis)?;
        let hoops = model.element_shear_rebar_material(column);
        wall_rebar_strength(hoops, "側柱帯筋")
            .map_err(|issue| issue.prefixed(&format!("側柱 ID {}: ", column.id.0)))?;
        let concrete = model.element_material(column).ok_or_else(|| {
            WallSkipKind::MissingInput.issue(fail("コンクリート材料が未割当です"))
        })?;
        let fc = concrete
            .fc
            .filter(|v| v.is_finite() && *v > 0.0)
            .ok_or_else(|| {
                WallSkipKind::MissingInput.issue(fail("コンクリート強度 Fc が不足しています"))
            })?;
        columns.push(WallSideColumn {
            b,
            d_eff,
            pw,
            w_ft: crate::rc::rebar_allowable_shear(&hoops.unwrap().name, false).ok_or_else(
                || WallSkipKind::InvalidInput.issue("せん断補強筋の許容応力度を確認できません"),
            )?,
            fs: crate::rc::concrete_allowable_shear_class(fc, concrete.concrete_class, false),
        });
    }
    let w_ft = crate::rc::rebar_allowable_shear(&shear_material.unwrap().name, false).ok_or_else(
        || WallSkipKind::InvalidInput.issue("せん断補強筋の許容応力度を確認できません"),
    )?;
    Ok((ps, w_ft, columns))
}

fn opening_height_reduction(
    context: &WallCheckContext<'_>,
    wall: &ElementData,
    g: &WallElementGeometry,
    opening_height_mm: f64,
) -> Result<f64, WallIssue> {
    use sepika_core::model::{
        rc_wall_opening_assessment, wall_element_geometry, wall_is_seismic, ElementKind,
    };
    let model = context.model;
    let mut top_edge = g.top;
    let mut top_center = g.top_center;
    let mut sum_opening_height = opening_height_mm;
    let axis = g.ex_bottom;
    let normal = sepika_core::geom::vec3::cross(axis, [0.0, 0.0, 1.0]);
    let tol = sepika_core::model::DIAPHRAGM_LEVEL_TOL_MM;
    loop {
        let [left, right] = top_edge.map(|node| dot(model.node(node).unwrap().coord, axis));
        let mut upper_walls = model.elements.iter().filter_map(|other| {
            if other.id == wall.id || other.kind != ElementKind::Wall {
                return None;
            }
            let upper = wall_element_geometry(other, model)?;
            if (upper.bottom_center[2] - top_center[2]).abs() > tol
                || dot(normal, sub(upper.bottom_center, top_center)).abs() > tol
                || dot(axis, upper.ex_bottom).abs() < 1.0 - 1e-8
            {
                return None;
            }
            let [a, b] = upper
                .bottom
                .map(|node| dot(model.node(node).unwrap().coord, axis));
            (left.min(right).max(a.min(b)) < left.max(right).min(a.max(b)) - tol)
                .then_some((other, upper))
        });
        let Some((other, upper)) = upper_walls.next() else {
            break;
        };
        if upper_walls.next().is_some()
            || (upper.bottom != top_edge && upper.bottom != [top_edge[1], top_edge[0]])
        {
            return Err(
                WallSkipKind::NotApplicable.issue("上階の壁との連続範囲を一意に確認できません")
            );
        }
        if !wall_is_seismic(other, model) {
            break;
        }
        if let Some(assessment) = rc_wall_opening_assessment(other, model)? {
            sum_opening_height += assessment.standard.opening_height_mm;
        }
        if upper.top_center[2] <= top_center[2] + tol {
            return Err(WallSkipKind::InvalidInput.issue("連層壁の上下階の順序を確認できません"));
        }
        top_edge = upper.top;
        top_center = upper.top_center;
    }
    height_reduction(model, g, top_edge, top_center, sum_opening_height).map(|(r, _)| r)
}

fn height_reduction(
    model: &Model,
    g: &WallElementGeometry,
    top_edge: [sepika_core::ids::NodeId; 2],
    top_center: [f64; 3],
    sum_opening_height: f64,
) -> Result<(f64, bool), WallIssue> {
    let tol = sepika_core::model::DIAPHRAGM_LEVEL_TOL_MM;
    let bottom = frame_girder(model, g.bottom)?;
    let top = frame_girder(model, top_edge)?;
    let bottom_xy = [g.bottom_center[0], g.bottom_center[1]];
    let top_xy = [top_center[0], top_center[1]];
    let bottom_range = bottom
        .vertical_range(bottom_xy)
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?
        .ok_or_else(|| WallSkipKind::MissingInput.issue("下枠梁の上下端寸法不足"))?;
    let top_range = top
        .vertical_range(top_xy)
        .map_err(|reason| WallSkipKind::InvalidInput.issue(reason))?
        .ok_or_else(|| WallSkipKind::MissingInput.issue("上枠梁の上下端寸法不足"))?;
    let base = model
        .stories
        .first()
        .and_then(|story| story.sl_mm())
        .ok_or_else(|| {
            WallSkipKind::InvalidInput
                .issue("最下階のSLが未確定のため、下枠梁の高さ基準を確認できません")
        })?;
    use sepika_core::dof::Dof;
    use sepika_core::model::FrameSectionUse;
    let has_support = |id, dof: Dof| {
        let node = model.node(id).expect("解決済みの壁下端");
        node.restraint.is_fixed(dof)
            || node.support_spring.is_some_and(|spring| {
                let stiffness = spring[dof as usize];
                stiffness.is_finite() && stiffness > 0.0
            })
    };
    let vertical_support = g.bottom.map(|id| has_support(id, Dof::Uz));
    let horizontal_support = g.bottom.map(|id| {
        (g.ex_bottom[0].abs() > 1e-8 && has_support(id, Dof::Ux))
            || (g.ex_bottom[1].abs() > 1e-8 && has_support(id, Dof::Uy))
    });
    let column_continues_below = g.bottom.map(|id| {
        model.elements.iter().any(|element| {
            if !element.kind.is_primary_frame_support()
                || model
                    .element_section(element)
                    .and_then(|section| section.frame_use)
                    != Some(FrameSectionUse::Column)
            {
                return false;
            }
            let [a, b] = element.nodes.as_slice() else {
                return false;
            };
            let other = if *a == id {
                *b
            } else if *b == id {
                *a
            } else {
                return false;
            };
            model
                .node(other)
                .is_some_and(|node| node.coord[2] < g.bottom_center[2] - tol)
        })
    });
    let at_structure_base =
        (g.bottom_center[2] - base).abs() <= tol && (model.base_elevation() - base).abs() <= tol;
    let is_base = if column_continues_below == [false; 2]
        && (at_structure_base
            || (vertical_support == [true; 2] && horizontal_support.contains(&true)))
    {
        true
    } else if column_continues_below == [true; 2]
        && vertical_support == [false; 2]
        && horizontal_support == [false; 2]
    {
        false
    } else {
        return Err(WallSkipKind::InvalidInput
            .issue("下枠梁が基礎梁か上階梁か、節点支持と下階柱の連続から確認できません"));
    };
    let lower = if is_base {
        bottom_range[1]
    } else {
        bottom_range[0]
    };
    let height = top_range[1] - lower;
    if !height.is_finite() || height <= 0.0 || sum_opening_height >= height {
        return Err(WallSkipKind::InvalidInput
            .issue("高さ低減に用いる上下枠の総高さまたは開口高さを確認できません"));
    }
    Ok((1.0 - sum_opening_height / height, is_base))
}
