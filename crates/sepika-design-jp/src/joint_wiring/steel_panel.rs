//! S 造仕口パネルの柱2主軸への検定配線。

use super::common::MemberInfo;
use crate::steel::panel_zone::{s_panel_zone_check, supported_steel_panel_yield, SPanelInput};
use crate::{CheckOutcome, CheckResult};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::girder_column_faces;
use sepika_core::geom::vec3::{cross, dot};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::model::{ElementData, ElementKind, MemberLoadKind, Model};
use sepika_core::panel_zone::{
    inclined_panel_column_sections, member_orientation, panel_column_is_inclined,
    panel_column_moment_axes, panel_joint_planes, resolve_vertical_panel_joint,
    standard_flange_differences, steel_panel_column_sections, BeamFlangePositions,
    MemberOrientation, PanelColumnSection, PanelGeometry, PanelPlane, PanelShapeKind,
    PanelStrengthBasis, PANEL_DIRECTION_TOL,
};
use sepika_core::section_shape::SectionShape;
use sepika_core::structure_kind::{member_structure_kind, StructureKind};
use sepika_solver::statics::linear::{GirderColumnFaceEnds, SteelPanelColumnFaceForce};
use std::collections::HashMap;

#[derive(Default)]
pub(crate) struct PanelFaceInputs<'a> {
    pub columns: Option<&'a [SteelPanelColumnFaceForce]>,
    pub girders: Option<&'a [(ElemId, GirderColumnFaceEnds)]>,
    pub terms: Option<&'a [(LoadCaseId, f64)]>,
}

#[derive(Clone, Copy, Default)]
struct CutSides {
    lower: (f64, usize),
    upper: (f64, usize),
}

impl CutSides {
    fn compatible(self, other: Self) -> bool {
        // 同じ切断面の集中荷重の両側は、二方向で同じ側を使う。
        (self.lower.0 != other.lower.0 || self.lower.1 == other.lower.1)
            && (self.upper.0 != other.upper.0 || self.upper.1 == other.upper.1)
    }
}

type PanelAction = Result<(f64, f64, CutSides), String>;
type ColumnFaceAction = Result<([f64; 2], f64), String>;
type HorizontalPointLoads = HashMap<ElemId, Vec<f64>>;
pub(super) type PanelInputs<'a> = (
    &'a PanelFaceInputs<'a>,
    Option<(
        &'a NodeAdjacency,
        &'a HorizontalPointLoads,
        &'a HorizontalPointLoads,
    )>,
);

use super::{JointCheck, JointKind, PanelAxis, PanelIssue};

enum PanelCheckError {
    Joint(PanelIssue, String),
    Input(String),
}

impl From<String> for PanelCheckError {
    fn from(reason: String) -> Self {
        Self::Input(reason)
    }
}

impl From<&str> for PanelCheckError {
    fn from(reason: &str) -> Self {
        Self::Input(reason.into())
    }
}

/// 鉛直パネル仮定の傾斜柱に、標準形式の断面・材料・基準強度の適用条件を確認する。
fn validate_inclined_panel_column_design(
    model: &Model,
    node: NodeId,
    adopted_id: ElemId,
    members: &[&ElementData],
) -> Result<(), String> {
    let columns: Vec<_> = members
        .iter()
        .copied()
        .filter(|element| {
            element.nodes.iter().take(2).any(|id| *id == node)
                && member_orientation(model, element) == Some(MemberOrientation::Column)
        })
        .collect();
    let [first, second] = columns.as_slice() else {
        return Err("鉛直パネル仮定の検定には上下柱が1本ずつ必要です".into());
    };
    let adopted = model.element(adopted_id).ok_or("採用柱がありません")?;
    let adopted_section = model
        .member_section_at_node(adopted, node)
        .ok_or("採用柱断面がありません")?;
    let geometry =
        PanelGeometry::from_column_axes(adopted_section).ok_or("採用柱のパネル断面がありません")?;
    if !matches!(
        geometry[0].kind,
        PanelShapeKind::H { .. } | PanelShapeKind::SquareBox | PanelShapeKind::Pipe
    ) {
        return Err("H形強軸・正方形等厚・円形のS造標準形式が必要です".into());
    }
    let directions = if matches!(geometry[0].kind, PanelShapeKind::H { .. }) {
        1
    } else {
        2
    };
    let area = adopted_section.resolved_area()?;
    let adopted_axes = panel_column_moment_axes(model, adopted).ok_or("採用柱の主軸が不正です")?;
    let fy_for = |column: &ElementData| -> Result<f64, String> {
        let section = model
            .member_section_at_node(column, node)
            .ok_or("柱断面がありません")?;
        let material = section
            .material
            .and_then(|id| model.materials.get(id.index()));
        if let Some(reason) = material.and_then(|mat| {
            sepika_core::material_grade::steel_product_shape_issue(
                &mat.name,
                section.shape.as_ref(),
            )
        }) {
            return Err(reason);
        }
        let thicknesses = match section.shape.as_ref() {
            Some(SectionShape::SteelH {
                web_thick,
                flange_thick,
                ..
            }) => [*web_thick, *flange_thick],
            Some(SectionShape::SteelBox {
                thick,
                horizontal_thick,
                ..
            }) => [*thick, *horizontal_thick],
            Some(SectionShape::SteelPipe { thick, .. }) => [*thick; 2],
            _ => return Err("S造標準形式の柱断面が必要です".into()),
        };
        if let Some(tp) = section.panel_thickness.filter(|tp| *tp != thicknesses[0]) {
            return Err(format!(
                "柱 ID {} の有効パネル板厚 {tp} mm が実板厚 {} mm と異なり、標準形式の軸耐力を確定できません",
                column.id.0, thicknesses[0]
            ));
        }
        let first = sepika_core::material_grade::resolve_steel_f(material, Some(thicknesses[0]))?;
        let second = sepika_core::material_grade::resolve_steel_f(material, Some(thicknesses[1]))?;
        if first != second {
            return Err("柱断面の抵抗板の基準強度Fが一致しません".into());
        }
        Ok(first)
    };
    let fy = fy_for(adopted)?;
    for column in [first, second] {
        let section = model
            .member_section_at_node(column, node)
            .ok_or("柱断面がありません")?;
        if member_structure_kind(model, column) != StructureKind::S
            || section.shape != adopted_section.shape
            || PanelGeometry::from_column_axes(section)
                .is_none_or(|other| other[..directions] != geometry[..directions])
            || section.resolved_area()? != area
        {
            return Err("上下柱のパネル断面が同じ標準形式ではありません".into());
        }
        if fy_for(column)? != fy {
            return Err("上下柱の基準強度Fが一致しません".into());
        }
        if geometry[0].kind != PanelShapeKind::Pipe {
            let axes = panel_column_moment_axes(model, column).ok_or("柱の主軸が不正です")?;
            if sepika_core::geom::vec3::norm(sepika_core::geom::vec3::cross(
                adopted_axes[0],
                axes[0],
            )) > PANEL_DIRECTION_TOL
            {
                return Err("上下柱のパネル主軸が一致しません".into());
            }
        }
    }
    Ok(())
}

/// 元の梁構面の標準形式を確認し、柱の強軸・弱軸で検定する。
pub(super) fn check_s_panel(
    model: &Model,
    cols: &[&MemberInfo<'_>],
    beams: &[&MemberInfo<'_>],
    nid: NodeId,
    panel_moment: Option<[f64; 2]>,
    (faces, short_term): PanelInputs<'_>,
    out: &mut Vec<JointCheck>,
) {
    let planes = panel_joint_planes(model, nid, &model.elements);
    if planes.is_empty() {
        return;
    }
    let plane_members = |plane: &PanelPlane| {
        model
            .elements
            .iter()
            .filter(move |e| {
                e.nodes.iter().take(2).any(|n| *n == nid)
                    && (member_orientation(model, e) != Some(MemberOrientation::Beam)
                        || plane.beams.iter().any(|p| p.element == e.id))
            })
            .collect::<Vec<_>>()
    };
    let joints = planes
        .iter()
        .map(|plane| resolve_vertical_panel_joint(model, nid, plane_members(plane)))
        .collect::<Vec<_>>();
    let plane_errors = planes
        .iter()
        .zip(&joints)
        .filter_map(|(plane, joint)| {
            joint.as_ref().err().map(|reason| {
                (
                    PanelIssue::new(plane, reason),
                    plane.label(),
                    reason.to_string(),
                )
            })
        })
        .collect::<Vec<_>>();
    let Some(seed) = joints
        .iter()
        .find_map(|joint| joint.as_ref().ok().and_then(|j| *j))
    else {
        append_input_diagnostics(nid, &plane_errors, out);
        return;
    };
    let attached = model
        .elements
        .iter()
        .filter(|e| {
            e.nodes.iter().take(2).any(|n| *n == nid) && member_orientation(model, e).is_some()
        })
        .collect::<Vec<_>>();
    if attached
        .iter()
        .any(|e| !member_structure_kind(model, e).is_steel_like())
    {
        return;
    }
    if attached
        .iter()
        .filter(|e| member_orientation(model, e) == Some(MemberOrientation::Column))
        .count()
        != 2
    {
        if has_panel_action(panel_moment, cols, beams, nid) {
            append_scope_diagnostic(nid, "上下に柱が1本ずつある標準形式の対象外です", out);
        }
        append_input_diagnostics(nid, &plane_errors, out);
        return;
    }
    let Some(column) = model.element(seed.column) else {
        return;
    };
    let geometry = model
        .member_section_at_node(column, nid)
        .and_then(PanelGeometry::from_column_axes);
    let inclined = panel_column_is_inclined(model, column);
    let circular = geometry.is_some_and(|directions| directions[0].kind == PanelShapeKind::Pipe);
    let square = geometry.is_some_and(|directions| directions[0].kind == PanelShapeKind::SquareBox);
    let axes = if inclined && square {
        sepika_core::panel_zone::vertical_panel_moment_axes(model, column)
    } else {
        panel_column_moment_axes(model, column)
    };
    if geometry.is_some_and(|directions| !supported_steel_panel_yield(directions[0])) {
        if has_panel_action(panel_moment, cols, beams, nid) {
            append_scope_diagnostic(nid, "標準形式の対象断面ではありません", out);
        }
        append_input_diagnostics(nid, &plane_errors, out);
        return;
    }
    if inclined && panel_moment.is_some() {
        append_scope_diagnostic(
            nid,
            "傾斜柱の解析MS応答による仕口パネル検定は未対応です。解析MS応答を持たない短期検定の材端力経路を使用してください",
            out,
        );
        append_input_diagnostics(nid, &plane_errors, out);
        return;
    }
    if inclined && short_term.is_none() {
        append_scope_diagnostic(
            nid,
            "傾斜柱の鉛直パネル仮定による材端力検定は短期荷重状態の実境界断面力が必要です",
            out,
        );
        append_input_diagnostics(nid, &plane_errors, out);
        return;
    }
    let face_adjacency = if let Some((adjacency, loads, all_loads)) =
        short_term.filter(|_| panel_moment.is_none())
    {
        let reason = if model.elements.iter().any(|element| {
            element.kind == ElementKind::PanelZone && element.nodes.first() == Some(&nid)
        }) {
            Some("パネル要素のせん断モーメントが未取得です。対象の解析を再実行してください".into())
        } else {
            panel_interior_load(
                model,
                nid,
                seed.column,
                &planes,
                &attached,
                adjacency,
                if inclined { all_loads } else { loads },
                inclined,
            )
                .map(|member| if inclined {
                    format!("部材 ID {} の仕口パネル内に集中部材荷重が作用します。鉛直パネル仮定の材端力経路では設計用モーメントを確定できないため、設計者が別途照査してください", member.0)
                } else {
                    format!("部材 ID {} の仕口パネル内に水平集中部材荷重が作用します。設計者が別途照査してください", member.0)
                })
        };
        if let Some(reason) = reason {
            append_scope_diagnostic(nid, &reason, out);
            append_input_diagnostics(nid, &plane_errors, out);
            return;
        }
        Some((adjacency, inclined))
    } else {
        None
    };
    let mut demands = [0.0; 2];
    let mut axis_results = Vec::new();
    let mut square_ratios = [Vec::new(), Vec::new()];
    for index in 0..if circular { 1 } else { 2 } {
        let unsupported_axis =
            geometry.is_some_and(|directions| !supported_steel_panel_yield(directions[index]));
        let (axis_kind, axis_label) = if circular {
            (PanelAxis::Combined, "合成")
        } else if index == 0 {
            (PanelAxis::Strong, "強軸")
        } else {
            (PanelAxis::Weak, "弱軸")
        };
        let label = format!("パネルゾーン(S) {axis_label}");
        let result = (|| -> Result<_, PanelCheckError> {
            let axes = axes.ok_or("採用柱の曲げ回転軸を解決できません")?;
            let axis = axes[index];
            if inclined && axis[2].abs() > PANEL_DIRECTION_TOL {
                return Err(format!("傾斜柱の鉛直パネル仮定では柱{axis_label}の曲げ回転軸が水平でないため設計用モーメントを確定できません").into());
            }
            let horizontal_length = axis[0].hypot(axis[1]);
            if !horizontal_length.is_finite() || horizontal_length == 0.0 {
                return Err("柱主軸の水平投影方向を解決できません".into());
            }
            let participation_direction = [
                axis[0] / horizontal_length,
                axis[1] / horizontal_length,
                0.0,
            ];
            let participating = planes
                .iter()
                .enumerate()
                .filter(|(_, plane)| {
                    dot(
                        [-plane.axis[1], plane.axis[0], 0.0],
                        participation_direction,
                    )
                    .abs()
                        > PANEL_DIRECTION_TOL
                })
                .collect::<Vec<_>>();
            let sources = if circular {
                planes.iter().enumerate().collect()
            } else if participating.is_empty() {
                if planes.len() != 1 {
                    return Err(
                        "参加する梁構面がなく、単一構面の参照フランジを特定できません".into(),
                    );
                }
                vec![(0, &planes[0])]
            } else {
                participating
            };
            let mut flange = None;
            for &(plane_index, plane) in &sources {
                joints[plane_index]
                    .as_ref()
                    .map_err(|reason| {
                        PanelCheckError::Joint(PanelIssue::new(plane, reason), reason.to_string())
                    })?
                    .ok_or("接合部の採用柱が未解決です")?;
                plane.standard_applicability(nid)?;
                for beam in &plane.beams {
                    let positions = *beam.flanges.as_ref().map_err(Clone::clone)?;
                    if let Some(previous) = flange {
                        let previous: BeamFlangePositions = previous;
                        if !standard_flange_differences(
                            previous.upper - positions.upper,
                            previous.lower - positions.lower,
                        ) {
                            return Err(format!("柱{axis_label}へ集約する梁構面間のフランジ位置が不一致: 上位置差={} mm、下位置差={} mm。段違い接合の標準形式は未対応",previous.upper-positions.upper,previous.lower-positions.lower).into());
                        }
                    } else {
                        flange = Some(positions);
                    }
                }
            }
            let flange = flange.ok_or("梁フランジ位置が未解決です")?;
            let db = flange.db();
            let col = cols.iter().find(|c| c.elem.id == seed.column);
            let column_cuts = || {
                let cuts = if inclined {
                    validate_inclined_panel_column_design(model, nid, seed.column, &attached)?;
                    inclined_panel_column_sections(
                        model,
                        nid,
                        seed.column,
                        flange,
                        attached.iter().copied(),
                    )?
                } else {
                    steel_panel_column_sections(
                        model,
                        nid,
                        seed.column,
                        flange,
                        PanelStrengthBasis::Design,
                        attached.iter().copied(),
                    )?
                };
                Ok::<_, String>(cuts)
            };
            let axes_to_check = if circular {
                &axes[..]
            } else {
                std::slice::from_ref(&axis)
            };
            let actions = if let Some((adjacency, inclined)) = face_adjacency {
                face_actions(
                    model,
                    nid,
                    &sources,
                    cols,
                    beams,
                    column_cuts()?,
                    axes_to_check,
                    db,
                    adjacency,
                    faces,
                    inclined,
                )?
            } else {
                let demand = if let Some(moment) = panel_moment {
                    let analysis_db = planes
                        .iter()
                        .flat_map(|plane| plane.beams.iter())
                        .filter_map(|beam| {
                            model
                                .element(beam.element)
                                .and_then(|e| model.member_section_at_node(e, nid))
                        })
                        .filter_map(|section| {
                            sepika_core::panel_zone::beam_panel_depth(section).ok()
                        })
                        .fold(0.0_f64, f64::max);
                    if (analysis_db - db).abs()
                        > 2.0 * sepika_core::panel_zone::FLANGE_POSITION_TOL_MM
                    {
                        return Err(format!("解析MS応答の共通db={analysis_db} mmと柱{axis_label}のフランジ間距離db={db} mmが不整合です").into());
                    }
                    if circular {
                        moment[0].hypot(moment[1])
                    } else {
                        principal_moments(moment, axes)?[index]
                    }
                } else if circular {
                    let strong =
                        directional_panel_demand(model, cols, beams, nid, &sources, axes[0], db)?;
                    let weak =
                        directional_panel_demand(model, cols, beams, nid, &sources, axes[1], db)?;
                    strong.hypot(weak)
                } else {
                    directional_panel_demand(model, cols, beams, nid, &sources, axis, db)?
                };
                let axial_n = if unsupported_axis {
                    0.0
                } else {
                    mean_panel_axial_n(column_cuts()?, cols, faces.columns)?.abs()
                };
                vec![Ok((demand, axial_n, CutSides::default()))]
            };
            demands[index] = actions
                .iter()
                .filter_map(|action| action.as_ref().ok())
                .map(|(demand, _, _)| demand.abs())
                .fold(0.0, f64::max);
            if unsupported_axis {
                if let Some(Err(reason)) = actions.into_iter().find(Result::is_err) {
                    return Err(reason.into());
                }
                return Ok(None);
            }
            let col = col.ok_or("採用柱の検定用応力が未取得")?;
            let geometry = geometry.ok_or("柱2主軸のパネル諸元が未解決")?[index];
            let thickness = match col.sec.shape.as_ref().unwrap() {
                SectionShape::SteelH {
                    web_thick,
                    flange_thick,
                    ..
                } => [*web_thick, *flange_thick][index],
                SectionShape::SteelBox {
                    thick,
                    horizontal_thick,
                    ..
                } => [*thick, *horizontal_thick][index],
                SectionShape::SteelPipe { thick, .. } => *thick,
                _ => return Err("抵抗板の実板厚が未解決".into()),
            };
            if [
                geometry.dc,
                geometry.tp,
                thickness,
                geometry.effective_volume(db),
                geometry.kappa(),
            ]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.0)
            {
                return Err("パネル寸法・実板厚・実効体積・形状係数は有限の正値が必要です".into());
            }
            let material = col.mat;
            let fy = sepika_core::material_grade::resolve_steel_f(Some(material), Some(thickness))?;
            let area_mm2 = col.sec.area;
            if !area_mm2.is_finite() || area_mm2 <= 0.0 {
                return Err("採用柱の断面積Aは有限の正値 [mm²] が必要です".into());
            }
            let axial_capacity_n = fy * area_mm2;
            if !axial_capacity_n.is_finite() || axial_capacity_n <= 0.0 {
                return Err("採用柱の基準軸耐力F×Aは有限の正値 [N] が必要です".into());
            }
            let mut best: Option<CheckResult> = None;
            let mut missing = None;
            for action in actions {
                let result = action.and_then(|(demand, axial_n, sides)| {
                    let axial_ratio = axial_n / axial_capacity_n;
                    if !axial_ratio.is_finite() || (axial_n > 0.0 && axial_ratio == 0.0) {
                        return Err("パネルの軸力比N/(F×A)を有限の正値で表現できません".into());
                    }
                    let mut result = s_panel_zone_check(&SPanelInput {
                        beam_flanges: Some([flange; 2]),
                        geometry,
                        db,
                        fy,
                        axial_ratio,
                        beam_moment_left: 0.0,
                        beam_moment_right: 0.0,
                        col_shear_upper: 0.0,
                        col_shear_lower: 0.0,
                        design_moment: Some(demand),
                    })?;
                    if square && demand != 0.0 {
                        square_ratios[index].push((sides, result.ratio()));
                    }
                    if inclined {
                        result.basis.push_str("（傾斜柱・鉛直パネル仮定）");
                    }
                    if let Some((plastic_moment, _)) =
                        geometry.steel_plastic_moment(db, fy, area_mm2, axial_ratio, thickness)
                    {
                        result.detail = format!("（参考）全塑性耐力 pMp={plastic_moment:.1} N·mm");
                    }
                    if inclined {
                        let note = "接合部パネルは鉛直と仮定し、耐力・剛性の高さには梁フランジ板厚中心間の鉛直距離db、設計用モーメントには実柱材軸と上下フランジ中心面の交点で回収した実境界断面力を用いています（原典が傾斜柱へ直接適用を明記したものではありません）";
                        result.detail = if result.detail.is_empty() {
                            note.into()
                        } else {
                            format!("{note}。{}", result.detail)
                        };
                    }
                    Ok(result)
                });
                match result {
                    Ok(result)
                        if best
                            .as_ref()
                            .is_none_or(|best| result.ratio() > best.ratio()) =>
                    {
                        best = Some(result)
                    }
                    Ok(_) => {}
                    Err(reason) => {
                        missing.get_or_insert(reason);
                    }
                }
            }
            if let Some(reason) = missing {
                if best.as_ref().is_none_or(CheckResult::ok) {
                    return Err(reason.into());
                }
                out.push(JointCheck::new(
                    nid,
                    JointKind::PanelSeparateReview(axis_kind),
                    format!("{label} 別途照査"),
                    CheckOutcome::Skipped { reason },
                ));
            }
            Ok(best)
        })();
        if unsupported_axis {
            let known_demands = axes.and_then(|axes| {
                panel_moment.and_then(|moment| principal_moments(moment, axes).ok())
            });
            let observed = known_demands.unwrap_or(demands);
            if observed[index].abs() > moment_roundoff(observed)
                || (known_demands.is_none()
                    && result.is_err()
                    && has_panel_action(panel_moment, cols, beams, nid))
            {
                append_scope_diagnostic(nid, "H形弱軸に作用があり標準形式の検定対象外です", out);
            }
            continue;
        }
        let mut issue = None;
        let outcome = match result {
            Ok(Some(result)) => CheckOutcome::Checked(result),
            Ok(None) => continue,
            Err(PanelCheckError::Joint(error, reason)) => {
                issue = Some(error);
                CheckOutcome::Skipped { reason }
            }
            Err(PanelCheckError::Input(reason)) => CheckOutcome::Skipped {
                reason: format!("接合部 ID {} 柱{axis_label}: {reason}", nid.0),
            },
        };
        axis_results.push(JointCheck::new(
            nid,
            JointKind::Panel {
                axis: Some(axis_kind),
                issue,
            },
            label,
            outcome,
        ));
    }
    if square {
        let method = model.stress_cfg.steel_shear_combination;
        if let Some(mut combined) = crate::steel::panel_zone::combined_square_check(
            method,
            square_ratios[0].iter().flat_map(|&(side, first)| {
                square_ratios[1].iter().filter_map(move |&(other, second)| {
                    side.compatible(other).then_some([first, second])
                })
            }),
        ) {
            if inclined {
                combined.basis.push_str("（傾斜柱・鉛直パネル仮定）");
            }
            axis_results.push(JointCheck::new(
                nid,
                JointKind::Panel {
                    axis: Some(PanelAxis::Combined),
                    issue: None,
                },
                "パネルゾーン(S) 合成",
                CheckOutcome::Checked(combined),
            ));
        }
    }
    out.extend(axis_results);
    append_input_diagnostics(nid, &plane_errors, out);
}

fn moment_roundoff(moment: [f64; 2]) -> f64 {
    32.0 * f64::EPSILON * moment[0].abs().max(moment[1].abs())
}

#[allow(clippy::too_many_arguments)]
fn face_actions(
    model: &Model,
    nid: NodeId,
    sources: &[(usize, &PanelPlane)],
    cols: &[&MemberInfo<'_>],
    beams: &[&MemberInfo<'_>],
    cuts: [PanelColumnSection; 2],
    axes: &[[f64; 3]],
    db: f64,
    adjacency: &NodeAdjacency,
    faces: &PanelFaceInputs<'_>,
    inclined: bool,
) -> Result<Vec<PanelAction>, String> {
    let mut beam_moments = [0.0; 2];
    let mut incomplete_beam = None;
    for (_, plane) in sources {
        let normal = [-plane.axis[1], plane.axis[0], 0.0];
        if axes
            .iter()
            .all(|axis| dot(normal, *axis).abs() <= PANEL_DIRECTION_TOL)
        {
            continue;
        }
        for beam in &plane.beams {
            let member = beams
                .iter()
                .find(|beam_info| beam_info.elem.id == beam.element)
                .ok_or("梁の検定用応力が未取得")?;
            let side = usize::from(member.elem.nodes[0] != nid);
            let face = girder_column_faces(model, member.elem, adjacency)
                .ok_or("梁の実柱面が未取得")?[side]
                .clone()?;
            let moment_at = |values: &[f64; 6]| project(model, member, values, 3, normal);
            let moment = match faces.girders {
                Some(rows) => {
                    let (_, ends) = rows
                        .iter()
                        .find(|(id, _)| *id == beam.element)
                        .ok_or("梁の実柱面の保存応力が未取得")?;
                    let saved = ends[side].as_ref().map_err(Clone::clone)?;
                    if saved.face != face {
                        return Err("梁の実柱面と保存応力の評価位置が不一致です".into());
                    }
                    let primary = saved
                        .forces
                        .as_ref()
                        .map_err(Clone::clone)
                        .and_then(moment_at);
                    if let Some(opposite) = &saved.opposite {
                        let opposite = opposite.as_ref().map_err(Clone::clone).and_then(moment_at);
                        // 集中部材荷重は力なので、作用点で曲げモーメントは跳ばない。
                        match (primary, opposite) {
                            (Ok(first), Ok(second)) if first == second => first,
                            (Ok(known), Err(reason)) | (Err(reason), Ok(known)) => {
                                incomplete_beam.get_or_insert(reason);
                                known
                            }
                            (Err(reason), Err(_)) => return Err(reason),
                            (Ok(_), Ok(_)) => {
                                return Err("梁の実柱面の両側で曲げモーメントが不一致です".into())
                            }
                        }
                    } else {
                        primary?
                    }
                }
                None => {
                    let position = face.position_mm / face.length_mm;
                    moment_at(
                        &member
                            .forces
                            .iter()
                            .find(|(xi, _)| *xi == position)
                            .ok_or("梁の実柱面の検定用応力が未取得")?
                            .1,
                    )?
                }
            };
            let end_sign = if side == 0 { -1.0 } else { 1.0 };
            for (total, axis) in beam_moments.iter_mut().zip(axes) {
                *total += end_sign * moment * dot(normal, *axis);
            }
        }
    }
    let column_actions = |cut: PanelColumnSection| -> Result<Vec<ColumnFaceAction>, String> {
        let member = cols
            .iter()
            .find(|column| column.elem.id == cut.element)
            .ok_or("柱の検定用応力が未取得")?;
        let convert = |values: &[f64; 6]| {
            let axial_n = values[0];
            if !axial_n.is_finite() {
                return Err(format!(
                    "柱 ID {} の仕口フランジ位置で軸力は有限値が必要です",
                    cut.element.0
                ));
            }
            let mut corrections = [0.0; 2];
            if inclined {
                // 実境界断面の全体力を、接合節点から実断面位置までの腕で運搬する。
                // 柱軸方向の力は腕と力の外積が零になるため、純軸力の不要な偶力を生じない。
                let i_end_at_node = member.elem.nodes[0] == nid;
                let s_node = if i_end_at_node { 0.0 } else { cut.length_mm };
                let arm = cut.position_mm - s_node;
                let r = cut.axis.map(|value| arm * value);
                if r.iter().any(|value| !value.is_finite()) {
                    return Err(format!(
                        "柱 ID {} の実境界断面位置が非有限です",
                        cut.element.0
                    ));
                }
                let force = global_vector(model, member, values, 0)?;
                let moment_about_node = cross(r, force);
                let eta = if i_end_at_node { -1.0 } else { 1.0 };
                for (correction, axis) in corrections.iter_mut().zip(axes) {
                    let value = -eta * dot(moment_about_node, *axis);
                    if !value.is_finite() {
                        return Err(format!(
                            "柱 ID {} の実境界断面力の運搬モーメントが非有限です",
                            cut.element.0
                        ));
                    }
                    *correction = value;
                }
            } else {
                for (correction, axis) in corrections.iter_mut().zip(axes) {
                    let direction = cross(*axis, [0.0, 0.0, 1.0]);
                    *correction =
                        project(model, member, values, 0, direction)? * cut.axis[2].signum() * db
                            / 2.0;
                }
            }
            Ok((corrections, axial_n))
        };
        match faces.columns {
            Some(rows) => {
                let row = rows
                    .iter()
                    .find(|row| row.element == cut.element && row.position_mm == cut.position_mm)
                    .ok_or("柱の仕口フランジ面の保存応力が未取得")?;
                let sides: Vec<_> = row
                    .forces
                    .iter()
                    .map(|side| side.as_ref().map_err(Clone::clone).and_then(convert))
                    .collect();
                Ok(sides)
            }
            None => {
                let position = cut.position_mm / cut.length_mm;
                let sides = member
                    .forces
                    .iter()
                    .filter(|(xi, _)| *xi == position)
                    .map(|(_, values)| convert(values))
                    .collect::<Vec<_>>();
                if sides.is_empty() {
                    return Err("柱の仕口フランジ面の検定用応力が未取得".into());
                }
                Ok(sides)
            }
        }
    };
    let lower = column_actions(cuts[0])?;
    let upper = column_actions(cuts[1])?;
    let mut actions = Vec::with_capacity(lower.len() * upper.len());
    actions.extend(incomplete_beam.map(Err));
    for (i, low) in lower.iter().enumerate() {
        for (j, up) in upper.iter().enumerate() {
            actions.push((|| {
                let (low_q, low_n) = low.as_ref().map_err(Clone::clone)?;
                let (up_q, up_n) = up.as_ref().map_err(Clone::clone)?;
                let moment: [f64; 2] =
                    std::array::from_fn(|i| beam_moments[i] + low_q[i] + up_q[i]);
                let demand = if axes.len() == 2 {
                    moment[0].hypot(moment[1])
                } else {
                    moment[0]
                };
                let mean = mean_axial_n(*low_n, *up_n)?;
                Ok((
                    demand,
                    mean.abs(),
                    CutSides {
                        lower: (cuts[0].position_mm, i),
                        upper: (cuts[1].position_mm, j),
                    },
                ))
            })());
        }
    }
    Ok(actions)
}

pub(super) fn horizontal_point_loads(
    model: &Model,
    terms: Option<&[(LoadCaseId, f64)]>,
) -> HorizontalPointLoads {
    panel_point_loads(model, terms, true)
}

pub(super) fn all_point_loads(
    model: &Model,
    terms: Option<&[(LoadCaseId, f64)]>,
) -> HorizontalPointLoads {
    panel_point_loads(model, terms, false)
}

fn panel_point_loads(
    model: &Model,
    terms: Option<&[(LoadCaseId, f64)]>,
    horizontal_only: bool,
) -> HorizontalPointLoads {
    let mut loads = HorizontalPointLoads::new();
    let mut combined = HashMap::<(ElemId, u64), [f64; 3]>::new();
    for case in &model.load_cases {
        let factor = terms.map_or(1.0, |terms| {
            terms
                .iter()
                .filter(|(id, _)| *id == case.id)
                .map(|(_, factor)| factor)
                .sum::<f64>()
        });
        if factor == 0.0 {
            continue;
        }
        for load in &case.member {
            let MemberLoadKind::Point { a, p } = load.kind else {
                continue;
            };
            if p == 0.0
                || (horizontal_only && load.dir[0] == 0.0 && load.dir[1] == 0.0)
                || (!horizontal_only && load.dir == [0.0; 3])
            {
                continue;
            }
            if terms.is_none() {
                loads.entry(load.elem).or_default().push(a);
                continue;
            }
            let scale = factor * p / sepika_core::geom::vec3::norm(load.dir);
            let location = if a == 0.0 { 0 } else { a.to_bits() };
            let total = combined.entry((load.elem, location)).or_default();
            total[0] += scale * load.dir[0];
            total[1] += scale * load.dir[1];
            total[2] += scale * load.dir[2];
        }
    }
    for ((element, position), force) in combined {
        let nonzero = if horizontal_only {
            force[0] != 0.0 || force[1] != 0.0
        } else {
            force != [0.0; 3]
        };
        if nonzero {
            loads
                .entry(element)
                .or_default()
                .push(f64::from_bits(position));
        }
    }
    loads
}

#[allow(clippy::too_many_arguments)]
fn panel_interior_load(
    model: &Model,
    node: NodeId,
    adopted_column: ElemId,
    planes: &[PanelPlane],
    attached: &[&ElementData],
    adjacency: &NodeAdjacency,
    loads: &HorizontalPointLoads,
    inclined: bool,
) -> Option<ElemId> {
    if loads.is_empty() {
        return None;
    }
    let interior = |element, at_i, face_mm| {
        loads.get(&element).is_some_and(|positions| {
            positions
                .iter()
                .any(|a| if at_i { *a < face_mm } else { *a > face_mm })
        })
    };
    let has_column_load = attached.iter().any(|member| {
        loads.contains_key(&member.id)
            && member_orientation(model, member) == Some(MemberOrientation::Column)
    });
    for beam in planes.iter().flat_map(|plane| &plane.beams) {
        if loads.contains_key(&beam.element) {
            let member = model.element(beam.element)?;
            let at_i = member.nodes[0] == node;
            if let Some(faces) = girder_column_faces(model, member, adjacency) {
                if let Ok(face) = &faces[usize::from(!at_i)] {
                    if interior(beam.element, at_i, face.position_mm) {
                        return Some(beam.element);
                    }
                }
            }
        }
        if has_column_load {
            let Ok(flanges) = beam.flanges else {
                continue;
            };
            let cuts = if inclined {
                if validate_inclined_panel_column_design(model, node, adopted_column, attached)
                    .is_err()
                {
                    continue;
                }
                inclined_panel_column_sections(
                    model,
                    node,
                    adopted_column,
                    flanges,
                    attached.iter().copied(),
                )
            } else {
                steel_panel_column_sections(
                    model,
                    node,
                    adopted_column,
                    flanges,
                    PanelStrengthBasis::Design,
                    attached.iter().copied(),
                )
            };
            if let Ok(cuts) = cuts {
                for cut in cuts {
                    let member = &model.elements[cut.element_position];
                    if interior(cut.element, member.nodes[0] == node, cut.position_mm) {
                        return Some(cut.element);
                    }
                }
            }
        }
    }
    None
}

fn directional_panel_demand(
    model: &Model,
    cols: &[&MemberInfo<'_>],
    beams: &[&MemberInfo<'_>],
    nid: NodeId,
    sources: &[(usize, &PanelPlane)],
    axis: [f64; 3],
    db: f64,
) -> Result<f64, String> {
    let mut total = 0.0;
    for (_, plane) in sources {
        let normal = [-plane.axis[1], plane.axis[0], 0.0];
        let coefficient = dot(normal, axis);
        if coefficient == 0.0 {
            continue;
        }
        for beam in &plane.beams {
            let member = beams
                .iter()
                .find(|b| b.elem.id == beam.element)
                .ok_or("梁の検定用応力が未取得")?;
            let values = member.end_forces(nid).ok_or("梁の検定用応力が未取得")?;
            let moment = project(model, member, values, 3, normal)?;
            let end_sign = if member.elem.nodes[0] == nid {
                -1.0
            } else {
                1.0
            };
            total += end_sign * moment * coefficient;
        }
    }
    Ok(total + column_correction(model, cols, nid, axis, db)?)
}

fn has_panel_action(
    panel_moment: Option<[f64; 2]>,
    cols: &[&MemberInfo<'_>],
    beams: &[&MemberInfo<'_>],
    nid: NodeId,
) -> bool {
    if let Some(moment) = panel_moment {
        return moment.iter().any(|value| *value != 0.0);
    }
    cols.iter()
        .filter_map(|member| member.end_forces(nid))
        .any(|f| f[1] != 0.0 || f[2] != 0.0)
        || beams
            .iter()
            .filter_map(|member| member.end_forces(nid))
            .any(|f| f[4] != 0.0 || f[5] != 0.0)
}

fn append_scope_diagnostic(node: NodeId, reason: &str, out: &mut Vec<JointCheck>) {
    out.push(JointCheck::new(
        node,
        JointKind::PanelScope,
        "仕口パネル（S） 適用範囲",
        CheckOutcome::Skipped {
            reason: format!("接合部 ID {}: {reason}", node.0),
        },
    ));
}

fn mean_panel_axial_n(
    cuts: [PanelColumnSection; 2],
    columns: &[&MemberInfo<'_>],
    steel_panel_face_forces: Option<&[SteelPanelColumnFaceForce]>,
) -> Result<f64, String> {
    let force = |cut: PanelColumnSection| {
        let missing = || {
            format!(
                "柱 ID {} の仕口フランジ位置 {} mm の軸力が未取得",
                cut.element.0, cut.position_mm
            )
        };
        let value = match steel_panel_face_forces {
            Some(rows) => rows
                .iter()
                .find(|row| row.element == cut.element && row.position_mm == cut.position_mm)
                .ok_or_else(missing)?
                .axial_n
                .clone()?,
            None => {
                let position = cut.position_mm / cut.length_mm;
                columns
                    .iter()
                    .find(|column| column.elem.id == cut.element)
                    .and_then(|column| column.forces.iter().find(|(xi, _)| *xi == position))
                    .ok_or_else(missing)?
                    .1[0]
            }
        };
        if !value.is_finite() {
            return Err(format!(
                "柱 ID {} の仕口フランジ位置で軸力は有限値が必要です",
                cut.element.0
            ));
        }
        Ok(value)
    };
    let first = force(cuts[0])?;
    let second = force(cuts[1])?;
    mean_axial_n(first, second)
}

fn mean_axial_n(first: f64, second: f64) -> Result<f64, String> {
    let mean = first.midpoint(second);
    if mean == 0.0 && first != -second {
        return Err("上下柱の軸力平均の非零値を表現できません".into());
    }
    Ok(mean)
}

fn append_input_diagnostics(
    node: NodeId,
    errors: &[(PanelIssue, String, String)],
    out: &mut Vec<JointCheck>,
) {
    for (issue, plane, reason) in errors {
        if out
            .iter()
            .any(|check| check.node == node && check.skipped_panel_issue() == Some(issue))
        {
            continue;
        }
        out.push(JointCheck::new(
            node,
            JointKind::Panel {
                axis: None,
                issue: Some(issue.clone()),
            },
            format!("パネルゾーン(S) 入力診断 {plane}"),
            CheckOutcome::Skipped {
                reason: reason.clone(),
            },
        ));
    }
}

fn principal_moments(moment: [f64; 2], axes: [[f64; 3]; 2]) -> Result<[f64; 2], String> {
    let determinant = axes[0][0] * axes[1][1] - axes[0][1] * axes[1][0];
    if moment.iter().any(|v| !v.is_finite()) || !determinant.is_finite() || determinant == 0.0 {
        return Err("解析MS応答・柱主軸の逆変換は有限で非退化の入力が必要です".into());
    }
    let principal = [
        (axes[1][1] * moment[0] - axes[1][0] * moment[1]) / determinant,
        (-axes[0][1] * moment[0] + axes[0][0] * moment[1]) / determinant,
    ];
    if principal.iter().any(|v| !v.is_finite()) {
        return Err("柱主軸の解析MS応答が非有限です".into());
    }
    Ok(principal)
}

fn project(
    model: &Model,
    member: &MemberInfo<'_>,
    values: &[f64; 6],
    start: usize,
    direction: [f64; 3],
) -> Result<f64, String> {
    let positions = model
        .primary_frame_axis_ends(member.elem)?
        .unwrap_or_else(|| {
            [
                model.nodes[member.elem.nodes[0].index()].coord,
                model.nodes[member.elem.nodes[1].index()].coord,
            ]
        });
    if values[start..start + 3]
        .iter()
        .chain(member.elem.local_axis.ref_vector.iter())
        .any(|v| !v.is_finite())
    {
        return Err(format!(
            "部材 ID {} の応力・断面参照方向は有限値が必要です",
            member.elem.id.0
        ));
    }
    let frame = sepika_element::transform::LocalFrame::from_nodes(
        positions[0],
        positions[1],
        member.elem.local_axis.ref_vector,
    )
    .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", member.elem.id.0))?;
    let result = (0..3)
        .map(|k| values[start + k] * dot(frame.rot[k], direction))
        .sum::<f64>();
    if !result.is_finite() {
        return Err(format!(
            "部材 ID {} の応力射影が非有限です",
            member.elem.id.0
        ));
    }
    Ok(result)
}

fn global_vector(
    model: &Model,
    member: &MemberInfo<'_>,
    values: &[f64; 6],
    start: usize,
) -> Result<[f64; 3], String> {
    let positions = model
        .primary_frame_axis_ends(member.elem)?
        .unwrap_or_else(|| {
            [
                model.nodes[member.elem.nodes[0].index()].coord,
                model.nodes[member.elem.nodes[1].index()].coord,
            ]
        });
    if values[start..start + 3]
        .iter()
        .chain(member.elem.local_axis.ref_vector.iter())
        .any(|v| !v.is_finite())
    {
        return Err(format!(
            "部材 ID {} の応力・断面参照方向は有限値が必要です",
            member.elem.id.0
        ));
    }
    let frame = sepika_element::transform::LocalFrame::from_nodes(
        positions[0],
        positions[1],
        member.elem.local_axis.ref_vector,
    )
    .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", member.elem.id.0))?;
    let result = std::array::from_fn(|k| {
        (0..3)
            .map(|component| values[start + component] * frame.rot[component][k])
            .sum::<f64>()
    });
    if result.iter().any(|value| !value.is_finite()) {
        return Err(format!(
            "部材 ID {} の応力ベクトルが非有限です",
            member.elem.id.0
        ));
    }
    Ok(result)
}

fn column_correction(
    model: &Model,
    cols: &[&MemberInfo<'_>],
    nid: NodeId,
    axis: [f64; 3],
    db: f64,
) -> Result<f64, String> {
    let mut total = 0.0;
    for element in model.elements.iter().filter(|e| {
        e.nodes.iter().take(2).any(|n| *n == nid)
            && sepika_core::panel_zone::member_orientation(model, e)
                == Some(MemberOrientation::Column)
    }) {
        let member = cols
            .iter()
            .find(|c| c.elem.id == element.id)
            .ok_or("柱の検定用応力が未取得")?;
        let force = member.end_forces(nid).ok_or("柱の検定用応力が未取得")?;
        let normal =
            sepika_core::panel_zone::member_unit_axis(model, element).ok_or("柱材軸が未解決")?;
        if (normal[2].abs() - 1.0).abs() > PANEL_DIRECTION_TOL {
            return Err(
                "非鉛直柱の材端力からの仕口パネル需要組立は未対応です。解析MS応答が必要です".into(),
            );
        }
        let direction = cross(axis, [0.0, 0.0, 1.0]);
        total += project(model, member, force, 0, direction)? * normal[2].signum() * db / 2.0;
    }
    Ok(total)
}

pub(crate) fn validate_steel_panel_inputs(model: &Model) -> Result<(), String> {
    use sepika_core::panel_zone::{member_orientation, MemberOrientation};
    use sepika_core::structure_kind::member_structure_kind;
    for node in &model.nodes {
        let attached = model
            .elements
            .iter()
            .filter(|e| {
                e.nodes.iter().take(2).any(|id| *id == node.id)
                    && member_orientation(model, e).is_some()
            })
            .collect::<Vec<_>>();
        if !attached
            .iter()
            .any(|e| member_orientation(model, e) == Some(MemberOrientation::Beam))
            || attached
                .iter()
                .any(|e| !member_structure_kind(model, e).is_steel_like())
        {
            continue;
        }
        let columns = attached
            .iter()
            .copied()
            .filter(|e| member_orientation(model, e) == Some(MemberOrientation::Column))
            .collect::<Vec<_>>();
        if columns.is_empty() {
            continue;
        }
        let Ok(column) = sepika_core::panel_zone::select_panel_column(model, node.id, &columns)
        else {
            continue;
        };
        let Some(sec) = model.member_section_at_node(column, node.id) else {
            continue;
        };
        let thicknesses = match sec.shape.as_ref() {
            Some(SectionShape::SteelH {
                web_thick,
                flange_thick,
                ..
            }) => vec![*web_thick, *flange_thick],
            Some(SectionShape::SteelBox {
                thick,
                horizontal_thick,
                ..
            }) => vec![*thick, *horizontal_thick],
            Some(SectionShape::SteelPipe { thick, .. }) => {
                vec![*thick]
            }
            None => {
                return Err(format!(
                    "接合部 {} 採用柱 {}: パネル計算に必要な断面形状が未設定です",
                    node.id.0, column.id.0
                ));
            }
            Some(_) => continue,
        };
        let material = sec.material.and_then(|id| model.materials.get(id.index()));
        if material
            .and_then(|mat| crate::steel::scope::steel_design_scope_issue(sec, mat))
            .is_some()
        {
            continue;
        }
        crate::material_strength::section_steel_f(sec, material)
            .map_err(|reason| format!("接合部 {} 採用柱 {}: {reason}", node.id.0, column.id.0))?;
        if sec
            .panel_thickness
            .is_some_and(|t| !t.is_finite() || t <= 0.0)
        {
            return Err(format!(
                "接合部 {} 採用柱 {}: パネル有効板厚は正の有限値 [mm] が必要です",
                node.id.0, column.id.0
            ));
        }
        for thickness in thicknesses {
            if !thickness.is_finite() || thickness <= 0.0 {
                return Err(format!(
                    "接合部 {} 採用柱 {}: 抵抗板の実板厚は正の有限値 [mm] が必要です",
                    node.id.0, column.id.0
                ));
            }
            sepika_core::material_grade::resolve_steel_f(material, Some(thickness)).map_err(
                |reason| format!("接合部 {} 採用柱 {}: {reason}", node.id.0, column.id.0),
            )?;
        }
    }
    Ok(())
}
