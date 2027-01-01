use crate::adjacency::NodeAdjacency;
use crate::geom::vec3::{
    cross, dist, dot, local_frame_axes, local_frame_axes_and_fallback_reference, norm, scale, sub,
    unit,
};
use crate::ids::{ElemId, NodeId};
use crate::model::{BeamPlacement, ElementData, FrameSectionUse, Model, SupportMemberId};
use crate::section_shape::SectionShape;
use crate::structure_kind::{structure_kind_of, StructureKind};

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcColumnGirderFace {
    /// 実材軸i端から検定面までの距離 \[mm\]。
    pub position_mm: f64,
    /// 柱の実材軸長 \[mm\]。
    pub length_mm: f64,
}

pub struct RcColumnGirderFaces {
    /// i/j順。大梁の確認を要しない端はNone、未確定な端は理由付きエラー。
    pub ends: [Option<Result<RcColumnGirderFace, String>>; 2],
    /// 確定した両面が一致または逆転するときはfalse。
    pub has_positive_span: bool,
    /// 検定時に段差がある端の外側の面 \[mm\]。i端からの位置。
    pub outer_mm: [Option<f64>; 2],
    /// i/j端ごとに、フランジ外面を確認したH形鋼大梁のID。
    pub h_girders: [Vec<ElemId>; 2],
}

impl RcColumnGirderFaces {
    pub fn add_outer_stations(&self, length_mm: f64, positions: &mut Vec<f64>) {
        for x in self.outer_mm.iter().flatten() {
            let xi = x / length_mm;
            if !positions.contains(&xi) {
                positions.push(xi);
            }
        }
        positions.sort_by(f64::total_cmp);
    }
}

/// 弾性検定用。段差がある端は最小内法側の面と外側の面を返す。
pub fn rc_column_check_faces(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
) -> Option<RcColumnGirderFaces> {
    let mut distances = [f64::INFINITY; 2];
    let mut faces = girder_faces(model, elem, adjacency, Some(&mut distances), None)?;
    for (side, end) in faces.ends.iter().enumerate() {
        if let Some(Ok(face)) = end {
            let x = if side == 0 {
                distances[side]
            } else {
                face.length_mm - distances[side]
            };
            if x != face.position_mm {
                faces.outer_mm[side] = Some(x);
            }
        }
    }
    Some(faces)
}

/// 柱軸に直交するRC矩形大梁の外面またはH形鋼大梁のフランジ外面の実配置と法線軸の添字。
/// `inward` は柱区間へ向く単位ベクトル。
pub fn aligned_girder(
    model: &Model,
    girder: ElemId,
    inward: [f64; 3],
) -> Result<(BeamPlacement, usize), String> {
    let placement = model.calculation_beam_placement(SupportMemberId::Primary(girder))?;
    let normal = girder_normal(&placement.section_shape, placement.axes, inward, girder)?;
    Ok((placement, normal))
}

fn girder_normal(
    shape: &SectionShape,
    axes: [[f64; 3]; 3],
    inward: [f64; 3],
    girder: ElemId,
) -> Result<usize, String> {
    let normals: &[usize] = match shape {
        SectionShape::RcBeamRect { .. } => &[1, 2],
        // 幅方向の外縁には上下フランジ間の空隙がある。
        SectionShape::SteelH { .. } => &[1],
        _ => &[],
    };
    normals
        .iter()
        .copied()
        .find(|&i| norm(cross(axes[i], inward)) <= 32.0 * f64::EPSILON)
        .ok_or_else(|| {
            format!(
                "大梁 ID {} と柱の接合境界を一つの断面位置で表せません",
                girder.0
            )
        })
}

/// 通常RC柱検定の接続大梁で決まる実材端面。剛域距離や材中央での切り詰めは用いない。
/// 矩形・円形RC柱以外はNone。`adjacency` は同一モデルの主架構線材の隣接関係。
pub fn rc_column_girder_faces(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
) -> Option<RcColumnGirderFaces> {
    girder_faces(model, elem, adjacency, None, None)
}

/// 柱の実材軸 i 端から測った両端の大梁面の位置範囲 \[mm\]。各端とも昇順。
/// 配筋の起点と最大内法用。大梁のない端、未確定な接触、内法の逆転はエラー。
pub fn rc_column_girder_face_ranges_mm(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
) -> Result<[[f64; 2]; 2], String> {
    let faces =
        rc_column_check_faces(model, elem, adjacency).ok_or("RC柱の断面を確認できません")?;
    let [i, j] = faces.ends;
    let i = i.ok_or("柱のi端に接続する大梁がありません")??;
    let j = j.ok_or("柱のj端に接続する大梁がありません")??;
    Ok([
        [faces.outer_mm[0].unwrap_or(i.position_mm), i.position_mm],
        [j.position_mm, faces.outer_mm[1].unwrap_or(j.position_mm)],
    ])
}

/// 部材種別用。対象構面の大梁だけから内側の面を求める。局所yが0、zが1。
pub fn rc_column_plane_faces(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
    plane: usize,
) -> Option<RcColumnGirderFaces> {
    girder_faces(
        model,
        elem,
        adjacency,
        Some(&mut [f64::INFINITY; 2]),
        Some(plane),
    )
}

fn girder_faces(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
    mut minimum_mm: Option<&mut [f64; 2]>,
    plane: Option<usize>,
) -> Option<RcColumnGirderFaces> {
    let sec = model.element_section(elem)?;
    let mat = model.element_material(elem)?;
    let shape = sec.shape.as_ref()?;
    if !elem.kind.is_primary_frame_support()
        || sec.frame_use != Some(FrameSectionUse::Column)
        || structure_kind_of(Some(sec), Some(mat.category)) != StructureKind::Rc
        || !matches!(
            shape,
            SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }
        )
    {
        return None;
    }
    let unknown = |reason: &str| {
        Some(RcColumnGirderFaces {
            ends: std::array::from_fn(|_| Some(Err(reason.into()))),
            has_positive_span: false,
            outer_mm: [None; 2],
            h_girders: Default::default(),
        })
    };
    let &[i, j] = elem.nodes.as_slice() else {
        return unknown("柱の両実材端節点がありません");
    };
    let axes_at_ends = (|| {
        let reference_ends = [
            model.node(i).ok_or("柱のi端節点がありません")?.coord,
            model.node(j).ok_or("柱のj端節点がありません")?.coord,
        ];
        let [a, b] = model
            .primary_frame_axis_ends(elem)?
            .unwrap_or(reference_ends);
        let length_mm = dist(a, b);
        let (span_mm, span_exact) = axis_span_mm(reference_ends, elem.end_offsets_mm);
        if norm(sub(span_mm, sub(b, a))) > 32.0 * f64::EPSILON * length_mm.max(1.0) {
            return Err("実配置で求めた柱の材軸と解析材軸の一致を確認できません".into());
        }
        let axes = local_frame_axes([0.0; 3], span_mm, elem.local_axis.ref_vector)?;
        let zero_normal_components =
            std::array::from_fn(|k| same_axis_coordinate(reference_ends, elem.end_offsets_mm, k));
        let exact_axis = cardinal_axis(axes[0]).filter(|&axis| {
            (0..3)
                .filter(|&k| k != axis)
                .all(|k| zero_normal_components[k])
        });
        let declared_direction = span_exact.then_some(span_mm).or_else(|| {
            exact_axis.map(|axis| std::array::from_fn(|k| if k == axis { 1.0 } else { 0.0 }))
        });
        Ok::<_, String>((
            axes,
            length_mm,
            exact_axis,
            zero_normal_components,
            declared_direction,
        ))
    })();
    let nodes = [i, j];
    let mut h_girders: [Vec<ElemId>; 2] = Default::default();
    let mut faces = std::array::from_fn(|side| {
        let joint = adjacency.elements_at(model, nodes[side]).filter(|other| {
            other.id != elem.id
                && !model
                    .element_section(other)
                    .is_some_and(|section| section.frame_use == Some(FrameSectionUse::Column))
        });
        let mut face_at_joint: Option<FaceAtJoint> = None;
        for other in joint {
            let mut resolve = || {
                let (axes, _, column_axis, zero_normal_components, declared_direction) =
                    axes_at_ends.as_ref().map_err(Clone::clone)?;
                if model
                    .member_section_at_node(other, nodes[side])
                    .and_then(|section| section.frame_use)
                    != Some(FrameSectionUse::Girder)
                {
                    return Err(format!(
                        "接続部材 ID {} の断面・用途が未確認です",
                        other.id.0
                    ));
                }
                let column_shape = model
                    .member_section_at_node(elem, nodes[side])
                    .and_then(|section| section.shape.as_ref())
                    .ok_or("柱の接合端の断面形状がありません")?;
                if [
                    elem.rigid_zone.panel_offset_i,
                    elem.rigid_zone.panel_offset_j,
                ][side]
                    != 0.0
                {
                    return Err("仕口パネルがある端の大梁面と柱の接合境界が未確認です".into());
                }
                let inward = scale(axes[0], if side == 0 { 1.0 } else { -1.0 });
                let offset_mm = elem.end_offsets_mm[side];
                check_continuation(model, elem, adjacency, nodes[side], offset_mm, inward)?;
                let beam = model.calculation_beam_placement_at_node(other, nodes[side])?;
                if column_axis.is_some_and(|axis| {
                    !same_axis_coordinate(beam.reference_ends, beam.end_offsets_mm, axis)
                }) {
                    return Err(format!(
                        "大梁 ID {} の材軸が柱軸に直交しないため接合境界を一つの断面位置で表せません",
                        other.id.0
                    ));
                }
                let (beam_span_mm, beam_span_exact) =
                    axis_span_mm(beam.reference_ends, beam.end_offsets_mm);
                let (mut beam_axes, fallback_reference) = local_frame_axes_and_fallback_reference(
                    [0.0; 3],
                    beam_span_mm,
                    other.local_axis.ref_vector,
                )?;
                let reference = fallback_reference.unwrap_or(other.local_axis.ref_vector);
                if let Some(plane) = plane {
                    let target = [axes[1], axes[2]]
                        .get(plane)
                        .copied()
                        .ok_or("柱の検討方向が不正です")?;
                    let alignment = dot(beam_axes[0], target).abs();
                    if alignment <= 1e-8 {
                        return Ok(None);
                    }
                    if alignment < 1. - 1e-8 {
                        return Err(format!(
                            "斜めの大梁 ID {} の拘束方向が未確定です",
                            other.id.0
                        ));
                    }
                }
                let normal = girder_normal(&beam.section_shape, beam_axes, inward, other.id)?;
                let beam_side = usize::from(other.nodes.first() != Some(&nodes[side]));
                let beam_axis = cardinal_axis(beam_axes[0]).filter(|&axis| {
                    (0..3)
                        .filter(|&k| k != axis)
                        .all(|k| same_axis_coordinate(beam.reference_ends, beam.end_offsets_mm, k))
                });
                let normal_is_parallel = match (beam_axis, declared_direction) {
                    (Some(axis), Some(direction)) => {
                        declared_normal_parallel(axis, normal, reference, *direction)
                    }
                    _ => column_axis.and_then(|axis| {
                        if normal == 2 {
                            Some(reference[axis] == 0.0)
                        } else if (0..3).filter(|&k| k != axis).all(|k| reference[k] == 0.0) {
                            Some(true)
                        } else if beam_span_exact {
                            let u = (axis + 1) % 3;
                            let v = (axis + 2) % 3;
                            equal_products(
                                beam_span_mm[u],
                                reference[v],
                                beam_span_mm[v],
                                reference[u],
                            )
                            .map(|parallel| parallel && reference[axis] != 0.0)
                        } else {
                            None
                        }
                    }),
                };
                if normal_is_parallel == Some(false) {
                    return Err(format!(
                        "大梁 ID {} の断面の外面が柱軸に直交しないため接合境界を一つの断面位置で表せません",
                        other.id.0
                    ));
                }
                let exact_axis = column_axis.filter(|_| normal_is_parallel == Some(true));
                if beam_side == 1 {
                    beam_axes[0] = scale(beam_axes[0], -1.0);
                }
                let face = contact_distance(
                    column_shape,
                    *axes,
                    inward,
                    offset_mm,
                    JointGirder {
                        beam: &beam,
                        axes: beam_axes,
                        length_mm: norm(beam_span_mm),
                        normal,
                        offset_mm: beam.end_offsets_mm[beam_side],
                        exact_axis,
                        zero_normal_components: *zero_normal_components,
                        normal_input: beam_axis.map(|axis| NormalInput {
                            beam_axis: axis,
                            reference,
                            normal,
                        }),
                    },
                )?;
                if matches!(beam.section_shape, SectionShape::SteelH { .. }) {
                    h_girders[side].push(other.id);
                }
                Ok(Some(face))
            };
            match resolve() {
                Ok(None) => continue,
                Ok(Some(face)) => {
                    if let Some(distances) = minimum_mm.as_deref_mut() {
                        if let Some(old) = face_at_joint {
                            if (old.distance_mm - face.distance_mm).abs()
                                <= old.roundoff_mm + face.roundoff_mm
                            {
                                if let Err(reason) = old.confirm_same_plane(face) {
                                    return Some(Err(reason));
                                }
                            }
                        }
                        distances[side] = distances[side].min(face.distance_mm);
                        if face_at_joint.is_some_and(|old| old.distance_mm >= face.distance_mm) {
                            continue;
                        }
                    } else if let Some(other) = face_at_joint {
                        if let Err(reason) = other.confirm_same_plane(face) {
                            return Some(Err(reason));
                        }
                    }
                    face_at_joint = Some(face);
                }
                Err(reason) => return Some(Err(reason)),
            }
        }
        face_at_joint.map(|face| {
            let (_, length_mm, _, _, _) = *axes_at_ends.as_ref().expect("確認済みの柱材軸");
            let position_mm = if side == 0 {
                face.distance_mm
            } else {
                length_mm - face.distance_mm
            };
            Ok(RcColumnGirderFace {
                position_mm,
                length_mm,
            })
        })
    });
    let [i, j] = faces
        .each_ref()
        .map(|end| end.as_ref().and_then(|cut| cut.as_ref().ok()));
    let has_positive_span = i.is_none_or(|cut| cut.position_mm < cut.length_mm)
        && j.is_none_or(|cut| cut.position_mm > 0.0)
        && !matches!((i, j), (Some(i), Some(j)) if i.position_mm >= j.position_mm);
    if !has_positive_span {
        faces =
            std::array::from_fn(|_| Some(Err("両大梁面の間に正の長さの柱区間がありません".into())));
    }
    Some(RcColumnGirderFaces {
        ends: faces,
        has_positive_span,
        outer_mm: [None; 2],
        h_girders,
    })
}

fn check_continuation(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
    node: NodeId,
    offset_mm: [f64; 3],
    inward: [f64; 3],
) -> Result<(), String> {
    for other in adjacency.elements_at(model, node).filter(|other| {
        other.id != elem.id
            && model
                .element_section(other)
                .and_then(|section| section.frame_use)
                == Some(FrameSectionUse::Column)
    }) {
        let &[a, b] = other.nodes.as_slice() else {
            return Err("接続柱の両実材端節点がありません".into());
        };
        model.primary_frame_axis_ends(other)?;
        let reference_ends =
            [a, b].map(|id| model.node(id).map_or([f64::NAN; 3], |node| node.coord));
        let side = usize::from(a != node);
        let (span_mm, _) = axis_span_mm(reference_ends, other.end_offsets_mm);
        let direction = unit(scale(span_mm, if side == 0 { 1.0 } else { -1.0 }));
        if other.end_offsets_mm[side] != offset_mm
            || direction.is_none_or(|dir| {
                norm(cross(dir, inward)) > 32.0 * f64::EPSILON || dot(dir, inward) >= 0.0
            })
        {
            return Err("柱の材軸が連続しない接合です".into());
        }
    }
    Ok(())
}

struct JointGirder<'a> {
    beam: &'a BeamPlacement,
    axes: [[f64; 3]; 3],
    length_mm: f64,
    normal: usize,
    offset_mm: [f64; 3],
    exact_axis: Option<usize>,
    zero_normal_components: [bool; 3],
    normal_input: Option<NormalInput>,
}

#[derive(Clone, Copy, PartialEq)]
struct NormalInput {
    beam_axis: usize,
    reference: [f64; 3],
    normal: usize,
}

#[derive(Clone, Copy, PartialEq)]
struct ProjectedPlaneInput {
    normal: NormalInput,
    offset_mm: [f64; 3],
    half_mm: f64,
}

#[derive(Clone, Copy)]
struct FaceAtJoint {
    distance_mm: f64,
    exact_plane_mm: Option<(f64, f64)>,
    projected_input: Option<ProjectedPlaneInput>,
    roundoff_mm: f64,
}

impl FaceAtJoint {
    fn confirm_same_plane(self, other: Self) -> Result<(), String> {
        let different = "接続大梁によって材端フェースの位置が異なります";
        match (self.exact_plane_mm, other.exact_plane_mm) {
            (Some(a), Some(b)) if a == b => Ok(()),
            (Some(_), Some(_)) => Err(different.into()),
            (None, None)
                if self.projected_input.is_some()
                    && self.projected_input == other.projected_input =>
            {
                Ok(())
            }
            _ if (self.distance_mm - other.distance_mm).abs()
                > self.roundoff_mm + other.roundoff_mm =>
            {
                Err(different.into())
            }
            _ => Err(
                "接続大梁の材端フェースが同じ位置にあることを丸め誤差の範囲で確認できません".into(),
            ),
        }
    }
}

fn contact_distance(
    column: &SectionShape,
    column_axes: [[f64; 3]; 3],
    inward: [f64; 3],
    column_offset_mm: [f64; 3],
    girder: JointGirder<'_>,
) -> Result<FaceAtJoint, String> {
    let (b, d) = match girder.beam.section_shape {
        SectionShape::RcBeamRect { b, d, .. } => (b, d),
        SectionShape::SteelH { width, height, .. } => (width, height),
        _ => unreachable!(),
    };
    let beam_half = [girder.length_mm / 2.0, d / 2.0, b / 2.0];
    let transverse = 3 - girder.normal;
    // 共通節点の絶対座標を先に加えると、接触を左右する微小な偏心が消える。
    let delta = sub(girder.offset_mm, column_offset_mm);
    let axes = [girder.axes[0], girder.axes[transverse]];
    let half = [beam_half[0], beam_half[transverse]];
    let offset = [dot(delta, axes[0]) + half[0], dot(delta, axes[1])];
    let valid = |x: f64| x.is_finite() && x > 0.0;
    let (margin_mm, column_size_mm) = match *column {
        SectionShape::RcColumnCircle { d, .. } => {
            let distance_mm = (offset[0].abs() - half[0])
                .max(0.0)
                .hypot((offset[1].abs() - half[1]).max(0.0));
            (d / 2.0 - distance_mm, d)
        }
        SectionShape::RcColumnRect { b, d, .. } => {
            let cosines = axes.map(|axis| [dot(axis, column_axes[1]), dot(axis, column_axes[2])]);
            let column_half = [d / 2.0, b / 2.0];
            let margins = (0..2)
                .map(|k| {
                    let [c, s] = cosines[k];
                    half[k] + c.abs() * column_half[0] + s.abs() * column_half[1] - offset[k].abs()
                })
                .chain((0..2).map(|k| {
                    let [c, s] = [cosines[0][k], cosines[1][k]];
                    column_half[k] + c.abs() * half[0] + s.abs() * half[1]
                        - (offset[0] * c + offset[1] * s).abs()
                }));
            (
                margins.fold(f64::INFINITY, f64::min),
                if valid(b) && valid(d) {
                    b.max(d)
                } else {
                    f64::NAN
                },
            )
        }
        _ => return Err("柱の接合端は矩形・円形RC柱を指定してください".into()),
    };
    let SupportMemberId::Primary(id) = girder.beam.member else {
        unreachable!()
    };
    if !beam_half.into_iter().all(valid) || !valid(column_size_mm) || !margin_mm.is_finite() {
        return Err(format!(
            "大梁 ID {} の実外形と柱の実材端が正の面積で接触しません",
            id.0
        ));
    }
    let scale_mm = beam_half
        .into_iter()
        .chain(delta.map(f64::abs))
        .fold(column_size_mm.max(1.0), f64::max);
    let roundoff_mm = 32.0 * f64::EPSILON * scale_mm;
    let axial_half_mm = beam_half[girder.normal];
    let normal_coordinates = |offset_mm: [f64; 3]| {
        std::array::from_fn(|k| {
            if girder.zero_normal_components[k] {
                0.0
            } else {
                offset_mm[k]
            }
        })
    };
    let (entry_mm, distance_mm, exact_plane_mm) = if let Some(axis) = girder.exact_axis {
        let center_mm = girder.offset_mm[axis] * inward[axis].signum();
        let end_mm = column_offset_mm[axis] * inward[axis].signum();
        let entry = sum_with_residual(center_mm, -axial_half_mm);
        let exit = sum_with_residual(center_mm, axial_half_mm);
        (
            plane_offset_mm(entry, end_mm),
            plane_offset_mm(exit, end_mm),
            Some(exit),
        )
    } else {
        let center_mm = dot(normal_coordinates(delta), inward);
        (center_mm - axial_half_mm, center_mm + axial_half_mm, None)
    };
    if exact_plane_mm.is_none() && entry_mm.abs().min(distance_mm.abs()) <= roundoff_mm {
        return Err(format!(
            "大梁 ID {} と柱の実材端が柱軸方向で接触することを丸め誤差の範囲で確認できません",
            id.0
        ));
    }
    if !entry_mm.is_finite() || !distance_mm.is_finite() || entry_mm > 0.0 || distance_mm < 0.0 {
        return Err(format!(
            "大梁 ID {} の実外形と柱の実材端が正の面積で接触しません",
            id.0
        ));
    }
    if margin_mm <= roundoff_mm {
        return Err(if margin_mm >= -roundoff_mm {
            format!(
                "大梁 ID {} と柱の実材端が正の面積で接触することを丸め誤差の範囲で確認できません",
                id.0
            )
        } else {
            format!(
                "大梁 ID {} の実外形と柱の実材端が正の面積で接触しません",
                id.0
            )
        });
    }
    Ok(FaceAtJoint {
        distance_mm,
        exact_plane_mm,
        projected_input: girder.normal_input.map(|normal| ProjectedPlaneInput {
            normal,
            offset_mm: normal_coordinates(girder.offset_mm),
            half_mm: axial_half_mm,
        }),
        roundoff_mm,
    })
}

fn cardinal_axis(vector: [f64; 3]) -> Option<usize> {
    (0..3).find(|&axis| {
        vector[axis] != 0.0 && (0..3).all(|other| other == axis || vector[other] == 0.0)
    })
}

fn plane_offset_mm((plane_mm, residual_mm): (f64, f64), end_mm: f64) -> f64 {
    // 柱端を先に引くと、梁の面が柱端に近いときに離隔が丸めで消える。
    let (distance, subtraction_error) = sum_with_residual(plane_mm, -end_mm);
    distance + (residual_mm + subtraction_error)
}

fn axis_span_mm(reference_mm: [[f64; 3]; 2], offset_mm: [[f64; 3]; 2]) -> ([f64; 3], bool) {
    let mut exact = true;
    let span_mm = std::array::from_fn(|k| {
        let (reference, ref_residual) = sum_with_residual(reference_mm[1][k], -reference_mm[0][k]);
        let (offset, offset_residual) = sum_with_residual(offset_mm[1][k], -offset_mm[0][k]);
        let (span, span_residual) = sum_with_residual(reference, offset);
        exact &= ref_residual == 0.0 && offset_residual == 0.0 && span_residual == 0.0;
        span + (span_residual + (ref_residual + offset_residual))
    });
    (span_mm, exact)
}

fn declared_normal_parallel(
    beam_axis: usize,
    normal: usize,
    reference: [f64; 3],
    column: [f64; 3],
) -> Option<bool> {
    if column[beam_axis] != 0.0 {
        return Some(false);
    }
    let u = (beam_axis + 1) % 3;
    let v = (beam_axis + 2) % 3;
    let [n_u, n_v] = if normal == 1 {
        [reference[u], reference[v]]
    } else {
        [-reference[v], reference[u]]
    };
    // 正規化後の照合だけでは、入力から分かる斜交まで許容差に隠れる。
    equal_products(column[u], n_v, column[v], n_u)
}

fn equal_products(a: f64, b: f64, c: f64, d: f64) -> Option<bool> {
    let p = a * b;
    let q = c * d;
    (p.is_finite() && q.is_finite()).then(|| p == q && a.mul_add(b, -p) == c.mul_add(d, -q))
}

fn same_axis_coordinate(
    reference_mm: [[f64; 3]; 2],
    offset_mm: [[f64; 3]; 2],
    axis: usize,
) -> bool {
    let [a, b] = [0, 1].map(|end| sum_with_residual(reference_mm[end][axis], offset_mm[end][axis]));
    a == b
}

fn sum_with_residual(a: f64, b: f64) -> (f64, f64) {
    let sum = a + b;
    let b_in_sum = sum - a;
    (sum, (a - (sum - b_in_sum)) + (b - b_in_sum))
}
