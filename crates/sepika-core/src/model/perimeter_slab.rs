use super::*;

/// 荷重計算と表示が共有する外周スラブの派生形状 `[mm]`。
#[derive(Clone, Debug, PartialEq)]
pub struct PerimeterSlab {
    pub beam: ElemId,
    pub story: StoryId,
    pub boundary: [[f64; 3]; 4],
    pub extent_mm: f64,
    /// 大梁 i 端からの材軸区間（全長比、昇順）。
    pub span: [f64; 2],
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PerimeterSlabError {
    InvalidBoundary(ElemId),
    MissingBeamSection(ElemId),
    MissingColumn { beam: ElemId, node: NodeId },
    MissingColumnUse { beam: ElemId, node: NodeId },
    InvalidColumnDimension { beam: ElemId, node: NodeId },
    EccentricColumn { beam: ElemId, column: ElemId },
}

impl std::fmt::Display for PerimeterSlabError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidBoundary(id) => write!(
                f,
                "外周スラブの大梁 {} の床板割当が未設定または不正です",
                id.0
            ),
            Self::MissingBeamSection(id) => {
                write!(f, "外周スラブの大梁 {} の断面が未解決です", id.0)
            }
            Self::MissingColumn { beam, node } => {
                write!(f, "大梁 {} の端部柱（節点 {}）が未解決です", beam.0, node.0)
            }
            Self::MissingColumnUse { beam, node } => write!(
                f,
                "外周スラブの支持部材 {}: 鉛直の線材（節点 {}）の柱用途を確認できません",
                beam.0, node.0
            ),
            Self::EccentricColumn { beam, column } => write!(
                f,
                "外周スラブの大梁 {}・柱 {}: 非0XYZ偏心柱の外周床幅算定は未対応です",
                beam.0, column.0
            ),
            Self::InvalidColumnDimension { beam, node } => write!(
                f,
                "大梁 {} の端部柱（節点 {}）の直交寸法が不正です",
                beam.0, node.0
            ),
        }
    }
}

impl std::error::Error for PerimeterSlabError {}

fn column_dimension(
    model: &Model,
    beam: &ElementData,
    node: NodeId,
    story: StoryId,
) -> Result<f64, PerimeterSlabError> {
    let layers = model.layers();
    let (target, direction) = layers
        .iter()
        .find(|layer| layer.top == story)
        .map(|l| (l.bottom_sl_mm, -1.))
        .or_else(|| {
            layers
                .first()
                .filter(|l| l.bottom == story)
                .map(|l| (l.top_sl_mm, 1.))
        })
        .ok_or(PerimeterSlabError::MissingColumn {
            beam: beam.id,
            node,
        })?;
    let mut current = node;
    let mut visited = std::collections::HashSet::from([node]);
    let mut column_index = None;
    loop {
        let current_z = model
            .nodes
            .get(current.index())
            .ok_or(PerimeterSlabError::MissingColumn {
                beam: beam.id,
                node,
            })?
            .coord[2];
        if current != node && (current_z - target).abs() <= crate::model::DIAPHRAGM_LEVEL_TOL_MM {
            break;
        }
        let mut adjacent: Vec<_> = model
            .elements
            .iter()
            .enumerate()
            .filter_map(|(index, element)| {
                if element.kind != ElementKind::Beam || element.nodes.len() != 2 {
                    return None;
                }
                let other = if element.nodes[0] == current {
                    element.nodes[1]
                } else if element.nodes[1] == current {
                    element.nodes[0]
                } else {
                    return None;
                };
                let (a, b) = (
                    model.nodes.get(current.index())?,
                    model.nodes.get(other.index())?,
                );
                (crate::geom::is_vertical_axis(a.coord, b.coord)
                    && (b.coord[2] - current_z) * direction > 1e-9)
                    .then_some((index, other))
            })
            .collect();
        if !adjacent.is_empty() {
            adjacent.retain(|(i, _)| {
                model
                    .element_section(&model.elements[*i])
                    .is_some_and(|s| s.require_use(FrameSectionUse::Column).is_ok())
            });
            if adjacent.is_empty() {
                return Err(PerimeterSlabError::MissingColumnUse {
                    beam: beam.id,
                    node: current,
                });
            }
        }
        if adjacent.len() != 1 || !visited.insert(adjacent[0].1) {
            return Err(PerimeterSlabError::MissingColumn {
                beam: beam.id,
                node,
            });
        }
        if column_index.is_none() {
            column_index = Some(adjacent[0].0);
        }
        current = adjacent[0].1;
    }
    let column = &model.elements[column_index.ok_or(PerimeterSlabError::MissingColumn {
        beam: beam.id,
        node,
    })?];
    if column.end_offsets_mm != [[0.0; 3]; 2] {
        return Err(PerimeterSlabError::EccentricColumn {
            beam: beam.id,
            column: column.id,
        });
    }
    let section =
        model
            .member_section_at_node(column, node)
            .ok_or(PerimeterSlabError::MissingColumnUse {
                beam: beam.id,
                node,
            })?;
    let ref_vec = [
        column.local_axis.ref_vector[0],
        column.local_axis.ref_vector[1],
    ];
    let norm = (ref_vec[0] * ref_vec[0] + ref_vec[1] * ref_vec[1]).sqrt();
    if section.width <= 0.0
        || section.depth <= 0.0
        || !section.width.is_finite()
        || !section.depth.is_finite()
        || column
            .local_axis
            .ref_vector
            .iter()
            .any(|value| !value.is_finite())
        || !norm.is_finite()
        || norm <= f64::EPSILON
    {
        return Err(PerimeterSlabError::InvalidColumnDimension {
            beam: beam.id,
            node,
        });
    }
    let u = [ref_vec[0] / norm, ref_vec[1] / norm];
    let a = model
        .nodes
        .get(beam.nodes[0].index())
        .ok_or(PerimeterSlabError::InvalidColumnDimension {
            beam: beam.id,
            node,
        })?
        .coord;
    let b = model
        .nodes
        .get(beam.nodes[1].index())
        .ok_or(PerimeterSlabError::InvalidColumnDimension {
            beam: beam.id,
            node,
        })?
        .coord;
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = (dx * dx + dy * dy).sqrt();
    if len <= f64::EPSILON {
        return Err(PerimeterSlabError::InvalidColumnDimension {
            beam: beam.id,
            node,
        });
    }
    let normal = [-dy / len, dx / len];
    let cross = [-u[1], u[0]];
    Ok(section.depth * (normal[0] * u[0] + normal[1] * u[1]).abs()
        + section.width * (normal[0] * cross[0] + normal[1] * cross[1]).abs())
}

/// 標準床荷重が設定された階の外周スラブ形状を算定する。
pub fn perimeter_slabs(model: &Model) -> Result<Vec<PerimeterSlab>, PerimeterSlabError> {
    perimeter_slabs_matching(model, |_| true)
}

/// 指定した荷重用途の強度が非零の階だけ、外周スラブ形状を算定する。
pub fn perimeter_slabs_for_load(
    model: &Model,
    purpose: Option<LoadPurpose>,
) -> Result<Vec<PerimeterSlab>, PerimeterSlabError> {
    perimeter_slabs_matching(model, |load| load.intensity(purpose) != 0.0)
}

fn exterior_intervals(
    model: &Model,
    beam: &ElementData,
) -> Result<Vec<([f64; 2], usize)>, PerimeterSlabError> {
    let support = SupportMemberId::Primary(beam.id);
    let invalid = || PerimeterSlabError::InvalidBoundary(beam.id);
    let mut intervals = Vec::new();
    let mut cuts = Vec::new();
    for region in &model.floor_assignment_regions.regions {
        for edge in region.boundary.iter().filter(|e| e.support == support) {
            match region.assignment {
                PlateAssignment::NoPlate => continue,
                PlateAssignment::Unset => return Err(invalid()),
                PlateAssignment::Plate(id) => {
                    model.slab(id).ok_or_else(invalid)?;
                }
            }
            let pts = model
                .assignment_region_boundary_coords(&region.boundary)
                .ok_or_else(invalid)?;
            let area = pts
                .iter()
                .zip(pts.iter().cycle().skip(1))
                .map(|(p, q)| p[0] * q[1] - q[0] * p[1])
                .sum::<f64>();
            let [u, v] = edge.span;
            if !area.is_finite()
                || area == 0.
                || u == v
                || ![u, v].iter().all(|t| (0.0..=1.0).contains(t))
            {
                return Err(invalid());
            }
            intervals.push((u.min(v), u.max(v), usize::from((v - u) * area < 0.)));
            cuts.extend([u, v]);
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut exterior: Vec<([f64; 2], usize)> = Vec::new();
    for part in cuts.windows(2) {
        let [lo, hi] = [part[0], part[1]];
        let mut present = [false; 2];
        for &(x, y, side) in &intervals {
            if x < hi && y > lo && std::mem::replace(&mut present[side], true) {
                return Err(invalid());
            }
        }
        if present[0] == present[1] {
            continue;
        }
        let side = usize::from(present[1]);
        if let Some((prev, k)) = exterior.last_mut() {
            if *k == side && prev[1] == lo {
                prev[1] = hi;
                continue;
            }
        }
        exterior.push(([lo, hi], side));
    }
    Ok(exterior)
}
pub(super) fn perimeter_slabs_matching(
    model: &Model,
    includes: impl Fn(&StandardFloorLoad) -> bool,
) -> Result<Vec<PerimeterSlab>, PerimeterSlabError> {
    let mut result = Vec::new();
    for beam in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Beam && e.nodes.len() == 2)
    {
        let Some(a) = model.nodes.get(beam.nodes[0].index()).map(|n| n.coord) else {
            continue;
        };
        let Some(b) = model.nodes.get(beam.nodes[1].index()).map(|n| n.coord) else {
            continue;
        };
        if (a[2] - b[2]).abs() > 1.0 {
            continue;
        }
        let Some(story) = model.stories.iter().find(|s| {
            s.sl_mm().is_some_and(|sl| (sl - a[2]).abs() <= 1.0) && s.standard_floor_load.is_some()
        }) else {
            continue;
        };
        if !story.standard_floor_load.as_ref().is_some_and(&includes) {
            continue;
        }
        let exterior = match model.girder_slab(beam.id).perimeter {
            PerimeterMode::Off => continue,
            PerimeterMode::FullRight => vec![([0., 1.], 0)],
            PerimeterMode::FullLeft => vec![([0., 1.], 1)],
            PerimeterMode::Auto => exterior_intervals(model, beam)?,
        };
        let invalid = || PerimeterSlabError::InvalidBoundary(beam.id);
        if exterior.is_empty() {
            continue;
        }
        if model.element_section(beam).is_none() {
            return Err(PerimeterSlabError::MissingBeamSection(beam.id));
        }
        let dimension = |node| column_dimension(model, beam, node, story.id);
        let free = |node| {
            !model.elements.iter().any(|other| {
                other.id != beam.id
                    && other.kind == ElementKind::Beam
                    && other.nodes.contains(&node)
            })
        };
        let extent = match (dimension(beam.nodes[0]), dimension(beam.nodes[1])) {
            (Ok(a), Ok(b)) => (a + b) / 4.,
            (Ok(a), Err(PerimeterSlabError::MissingColumn { node, .. }))
            | (Err(PerimeterSlabError::MissingColumn { node, .. }), Ok(a))
                if free(node) =>
            {
                a / 2.
            }
            (Err(err), _) | (_, Err(err)) => return Err(err),
        };
        for (span, side) in exterior {
            let [p0, p1] = [span[side], span[1 - side]].map(|t| crate::geom::vec3::lerp(a, b, t));
            let dx = p1[0] - p0[0];
            let dy = p1[1] - p0[1];
            let len = dx.hypot(dy);
            if len <= f64::EPSILON {
                return Err(invalid());
            }
            let n = [dy / len, -dx / len];
            let outside = |p: [f64; 3]| [p[0] + n[0] * extent, p[1] + n[1] * extent, p[2]];
            result.push(PerimeterSlab {
                beam: beam.id,
                story: story.id,
                boundary: [p0, p1, outside(p1), outside(p0)],
                extent_mm: extent,
                span,
            });
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn element(id: u32, nodes: [u32; 2], section: SectionId, ref_vector: [f64; 3]) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: nodes.into_iter().map(NodeId).collect(),
            section: Some(section),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    fn node(id: u32, coord: [f64; 3]) -> Node {
        Node {
            id: NodeId(id),
            coord,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    #[test]
    #[allow(clippy::field_reassign_with_default)]
    fn uses_average_of_different_column_orthogonal_dimensions() {
        let mut model = Model::default();
        model.nodes = vec![
            node(0, [0.0, 0.0, 3000.0]),
            node(1, [6000.0, 0.0, 3000.0]),
            node(2, [6000.0, 4000.0, 3000.0]),
            node(3, [0.0, 4000.0, 3000.0]),
            node(4, [0.0, 0.0, 0.0]),
            node(5, [6000.0, 0.0, 0.0]),
        ];
        model.sections = vec![
            Section {
                id: SectionId(0),
                name: "B".into(),
                frame_use: Some(FrameSectionUse::Girder),
                depth: 400.0,
                width: 200.0,
                ..Section::zero(SectionId(0), "B".into())
            },
            Section {
                id: SectionId(1),
                name: "C".into(),
                frame_use: Some(FrameSectionUse::Column),
                depth: 400.0,
                width: 400.0,
                ..Section::zero(SectionId(1), "C".into())
            },
            Section {
                id: SectionId(2),
                name: "C2".into(),
                frame_use: Some(FrameSectionUse::Column),
                depth: 400.0,
                width: 800.0,
                ..Section::zero(SectionId(2), "C2".into())
            },
        ];
        model.elements = vec![
            element(0, [0, 1], SectionId(0), [0.0, 0.0, 1.0]),
            element(1, [0, 4], SectionId(1), [1.0, 0.0, 0.0]),
            element(2, [1, 5], SectionId(2), [1.0, 0.0, 0.0]),
        ];
        for (i, ends) in [[1, 2], [2, 3], [3, 0]].into_iter().enumerate() {
            let mut e = model.elements[0].clone();
            e.id = ElemId((3 + i) as u32);
            e.nodes = ends.map(NodeId).into_iter().collect();
            model.elements.push(e);
        }
        model.add_enclosed_slab_from_nodes(&[0, 1, 2, 3].map(NodeId), Default::default());
        model.nodes.push(node(6, [6000., 4000., 0.]));
        model.nodes.push(node(7, [0., 4000., 0.]));
        model
            .elements
            .push(element(6, [2, 6], SectionId(1), [1., 0., 0.]));
        model
            .elements
            .push(element(7, [3, 7], SectionId(1), [1., 0., 0.]));

        model.stories.insert(
            0,
            Story::new(StoryId(0), "基部".into(), Some(0.0), Some(0.0)),
        );
        model.stories.push(Story {
            standard_floor_load: Some(StandardFloorLoad {
                dead: 0.005,
                floor: 0.004,
                beam: 0.003,
                frame: 0.006,
                seismic: 0.002,
            }),
            ..Story::new(StoryId(1), "1F".into(), Some(3000.0), Some(0.0))
        });
        let slabs = perimeter_slabs(&model).unwrap();
        assert_eq!(slabs.len(), 4);
        assert_eq!(slabs[0].extent_mm, 300.0);
        let standard = model.stories[1].standard_floor_load.unwrap();
        assert_eq!(standard.intensity(None), 0.005);
        assert_eq!(standard.intensity(Some(LoadPurpose::Floor)), 0.004);
        assert_eq!(standard.intensity(Some(LoadPurpose::Beam)), 0.003);
        assert_eq!(standard.intensity(Some(LoadPurpose::Frame)), 0.006);
        assert_eq!(standard.intensity(Some(LoadPurpose::Seismic)), 0.002);
        assert_eq!(
            standard.intensity(Some(LoadPurpose::Frame)) * slabs[0].extent_mm,
            1.8
        );
        assert_eq!(
            standard.intensity(Some(LoadPurpose::Seismic)) * slabs[0].extent_mm,
            0.6
        );
    }

    #[test]
    #[allow(clippy::field_reassign_with_default)]
    fn projects_column_section_dimensions_onto_beam_normal() {
        let dimensions = |beam_end: [f64; 3], ref_vector: [f64; 3], depth: f64, width: f64| {
            let mut model = Model::default();
            model.nodes = vec![
                node(0, [0.0, 0.0, 0.0]),
                node(1, beam_end),
                node(2, [0.0, 0.0, -3000.0]),
            ];
            model.sections = vec![
                Section {
                    id: SectionId(0),
                    name: "B".into(),
                    frame_use: Some(FrameSectionUse::Girder),
                    depth: 400.0,
                    width: 200.0,
                    ..Section::zero(SectionId(0), "B".into())
                },
                Section {
                    id: SectionId(1),
                    name: "C".into(),
                    frame_use: Some(FrameSectionUse::Column),
                    depth,
                    width,
                    ..Section::zero(SectionId(1), "C".into())
                },
            ];
            model.elements = vec![
                element(0, [0, 1], SectionId(0), [0.0, 0.0, 1.0]),
                element(1, [0, 2], SectionId(1), ref_vector),
            ];
            model.stories = vec![
                Story::new(StoryId(0), "1F".into(), Some(-3000.0), Some(0.0)),
                Story::new(StoryId(1), "2F".into(), Some(0.0), Some(0.0)),
            ];
            column_dimension(&model, &model.elements[0], NodeId(0), StoryId(1))
        };

        assert_eq!(
            dimensions([6000.0, 0.0, 0.0], [1.0, 0.0, 0.0], 400.0, 600.0).unwrap(),
            600.0
        );
        assert_eq!(
            dimensions([0.0, 6000.0, 0.0], [0.0, 1.0, 0.0], 400.0, 600.0).unwrap(),
            600.0
        );
        assert_eq!(
            dimensions([0.0, 6000.0, 0.0], [1.0, 0.0, 0.0], 400.0, 600.0).unwrap(),
            400.0
        );
        assert_eq!(
            dimensions([6000.0, 6000.0, 0.0], [1.0, 1.0, 0.0], 400.0, 600.0).unwrap(),
            600.0
        );
        assert_eq!(
            dimensions([6000.0, 6000.0, 0.0], [1.0, -1.0, 0.0], 400.0, 600.0).unwrap(),
            400.0
        );
        assert_eq!(
            dimensions([6000.0, -6000.0, 0.0], [1.0, -1.0, 0.0], 400.0, 600.0).unwrap(),
            600.0
        );
        assert_eq!(
            dimensions([6000.0, -6000.0, 0.0], [-1.0, 1.0, 0.0], 400.0, 600.0).unwrap(),
            600.0
        );

        for (depth, width, ref_vector) in [
            (0.0, 600.0, [1.0, 0.0, 0.0]),
            (-1.0, 600.0, [1.0, 0.0, 0.0]),
            (400.0, 0.0, [1.0, 0.0, 0.0]),
            (400.0, -1.0, [1.0, 0.0, 0.0]),
            (400.0, 600.0, [f64::NAN, 0.0, 0.0]),
            (400.0, 600.0, [f64::INFINITY, 0.0, 0.0]),
            (400.0, 600.0, [1.0e308, 0.0, 0.0]),
        ] {
            assert_eq!(
                dimensions([6000.0, 0.0, 0.0], ref_vector, depth, width),
                Err(PerimeterSlabError::InvalidColumnDimension {
                    beam: ElemId(0),
                    node: NodeId(0),
                })
            );
        }
    }

    #[test]
    #[allow(clippy::field_reassign_with_default)]
    fn selects_the_column_segment_below_the_target_floor_independent_of_order() {
        let mut model = Model::default();
        model.nodes = vec![
            node(0, [0.0, 0.0, 3000.0]),
            node(1, [6000.0, 0.0, 3000.0]),
            node(2, [0.0, 0.0, 0.0]),
            node(3, [0.0, 0.0, 6000.0]),
            node(4, [3000.0, 3000.0, 0.0]),
        ];
        model.sections = vec![
            Section {
                id: SectionId(0),
                name: "梁".into(),
                frame_use: Some(FrameSectionUse::Girder),
                depth: 300.0,
                width: 300.0,
                ..Section::zero(SectionId(0), "梁".into())
            },
            Section {
                id: SectionId(1),
                name: "下階柱".into(),
                frame_use: Some(FrameSectionUse::Column),
                depth: 400.0,
                width: 400.0,
                ..Section::zero(SectionId(1), "下階柱".into())
            },
            Section {
                id: SectionId(2),
                name: "上階柱".into(),
                frame_use: Some(FrameSectionUse::Column),
                depth: 800.0,
                width: 800.0,
                ..Section::zero(SectionId(2), "上階柱".into())
            },
            Section {
                id: SectionId(3),
                name: "斜材".into(),
                frame_use: Some(FrameSectionUse::Girder),
                depth: 1200.0,
                width: 1200.0,
                ..Section::zero(SectionId(3), "斜材".into())
            },
        ];
        model.elements = vec![
            element(0, [0, 1], SectionId(0), [0.0, 0.0, 1.0]),
            element(1, [0, 3], SectionId(2), [1.0, 0.0, 0.0]),
            element(2, [0, 4], SectionId(3), [1.0, 0.0, 0.0]),
            element(3, [0, 2], SectionId(1), [1.0, 0.0, 0.0]),
        ];
        model.stories = vec![
            Story::new(StoryId(0), "1F".into(), Some(0.0), Some(0.0)),
            Story::new(StoryId(1), "2F".into(), Some(3000.0), Some(0.0)),
        ];
        let expected = column_dimension(&model, &model.elements[0], NodeId(0), StoryId(1));
        model.elements.swap(1, 3);
        assert_eq!(
            column_dimension(&model, &model.elements[0], NodeId(0), StoryId(1)),
            expected
        );
        assert_eq!(expected.unwrap(), 400.0);
    }
}
