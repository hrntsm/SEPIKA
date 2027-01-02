use super::*;
use crate::geom::vec3::dist;
use crate::section_shape::SectionShape;

/// H形鋼柱の両実材端支持と中間横補剛なしを確認したときのモデル条件。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ColumnEndSupports {
    column: EndSupportMember,
    connected_members: Vec<EndSupportMember>,
    constraints: Vec<EndSupportConstraint>,
    girder_torsion: GirderTorsionMode,
    actual_end_positions_mm: [[f64; 3]; 2],
    // 旧記録では、確認時に壁版がなかった場合と、その後に外した場合を区別できない。
    #[serde(default)]
    wall_plates: Option<Vec<EndSupportWallPlate>>,
}

impl ColumnEndSupports {
    /// 確認した両実材端の間隔 \[mm\]。
    pub fn length_mm(&self) -> f64 {
        let [i, j] = self.actual_end_positions_mm;
        dist(i, j)
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct EndSupportMember {
    id: ElemId,
    kind: ElementKind,
    nodes: Vec<EndSupportNode>,
    end_offsets_mm: [[f64; 3]; 2],
    end_cond: [EndCondition; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    elastic: Option<ElasticMember>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    column_base: Option<(usize, BaseSprings)>,
    local_axis: LocalAxis,
    center: EndSupportSection,
    connected_ends: [Option<Box<EndSupportSection>>; 2],
    manual_rigid_lengths_mm: [Option<f64>; 2],
    local_z_mm: [Option<f64>; 2],
    spring: Option<[f64; 6]>,
    damper: Option<DamperProps>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    slab: Option<(SlabAttachment, Option<f64>)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    wall: Option<Box<EndSupportWall>>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct EndSupportWall {
    openings: Vec<WallOpening>,
    area_only_mm2: f64,
    slit: WallSlit,
    multi_opening_mode: Option<MultiOpeningMode>,
}

impl EndSupportWall {
    fn of(model: &Model, openings: &[WallOpening], area_mm2: f64, slit: WallSlit) -> Self {
        Self {
            openings: openings.to_vec(),
            area_only_mm2: if openings.is_empty() { area_mm2 } else { 0. },
            slit,
            multi_opening_mode: (openings.len() == 2).then_some(model.multi_opening_mode),
        }
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct EndSupportWallPlate {
    region: WallPlateAssignmentRegionId,
    wall: EndSupportWall,
    opening_height_uses_beam_tops: bool,
    opening_cuts: Vec<[bool; 8]>,
}

impl EndSupportWallPlate {
    fn connected(model: &Model, column_ends: [NodeId; 2]) -> Vec<Self> {
        if model.wall_plates.is_empty() {
            return vec![];
        }
        let node_at = model.boundary_node_finder();
        let mut plates = vec![];
        for region in &model.wall_assignment_regions.regions {
            let Some(plate) = region
                .assignment
                .plate()
                .and_then(|id| model.wall_plate(id))
            else {
                continue;
            };
            let Some(coords) = model.assignment_region_boundary_coords(&region.boundary) else {
                continue;
            };
            if !coords
                .into_iter()
                .filter_map(&node_at)
                .any(|id| column_ends.contains(&id))
            {
                continue;
            }
            let layout = model.wall_layout(plate.id);
            plates.push(Self {
                region: region.id,
                wall: EndSupportWall::of(model, &plate.openings, 0., plate.slit),
                opening_height_uses_beam_tops: !plate.openings.is_empty()
                    && plate.opening_height_uses_beam_tops,
                opening_cuts: (0..plate.openings.len())
                    .map(|i| {
                        layout
                            .and_then(|row| row.openings.get(i))
                            .map_or([false; 8], |o| o.cuts)
                    })
                    .collect(),
            });
        }
        plates.sort_by_key(|p| p.region);
        plates
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct EndSupportSection {
    section: Option<SectionId>,
    shape: Option<SectionShape>,
    section_dimensions_mm: Option<(f64, f64, Option<f64>)>,
    section_stiffness: Option<EndSupportSectionStiffness>,
    material: Option<MaterialId>,
    material_moduli_mpa: Option<(f64, f64)>,
}

impl EndSupportSection {
    fn of(model: &Model, elem: &ElementData) -> Self {
        let section = model.element_section(elem);
        Self {
            section: elem.section,
            shape: section.and_then(|sec| sec.shape.clone()),
            section_dimensions_mm: section.map(|sec| (sec.depth, sec.width, sec.thickness)),
            section_stiffness: section.map(|sec| EndSupportSectionStiffness {
                area_mm2: sec.area,
                shear_areas_mm2: [sec.as_y, sec.as_z],
                inertias_mm4: [sec.iy, sec.iz],
                torsion_constant_mm4: sec.resolved_j().ok(),
            }),
            material: section.and_then(|sec| sec.material),
            material_moduli_mpa: model
                .element_material(elem)
                .map(|mat| (mat.young, mat.shear_modulus())),
        }
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct EndSupportSectionStiffness {
    area_mm2: f64,
    shear_areas_mm2: [f64; 2],
    inertias_mm4: [f64; 2],
    torsion_constant_mm4: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct EndSupportNode {
    id: NodeId,
    coord: [f64; 3],
    restraint: Dof6Mask,
    support_spring: Option<[f64; 6]>,
}

impl From<&Node> for EndSupportNode {
    fn from(node: &Node) -> Self {
        Self {
            id: node.id,
            coord: node.coord,
            restraint: node.restraint,
            support_spring: node.support_spring,
        }
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct EndSupportConstraint {
    condition: Constraint,
    nodes: Vec<EndSupportNode>,
}

impl EndSupportConstraint {
    fn at(model: &Model, column_ends: [NodeId; 2], constraint: &Constraint) -> Option<Self> {
        let (master, mut participants) = match constraint {
            Constraint::RigidDiaphragm { master, slaves, .. }
            | Constraint::RigidLink { master, slaves, .. } => (*master, slaves.clone()),
            Constraint::Mpc { master, terms } => {
                (*master, terms.iter().map(|&(node, _, _)| node).collect())
            }
        };
        participants.push(master);
        if !column_ends.iter().any(|node| participants.contains(node)) {
            return None;
        }
        participants.sort_by_key(|node| node.0);
        participants.dedup();
        let nodes = participants
            .into_iter()
            .map(|id| model.node(id).map(EndSupportNode::from))
            .collect::<Option<Vec<_>>>()?;
        let condition = match constraint {
            Constraint::RigidDiaphragm {
                story,
                master,
                slaves,
                ..
            } => Constraint::rigid_diaphragm(*story, *master, slaves.clone()),
            _ => constraint.clone(),
        };
        Some(Self { condition, nodes })
    }
}

impl EndSupportMember {
    fn of(model: &Model, elem: &ElementData, column_ends: [NodeId; 2]) -> Option<Self> {
        let nodes = elem
            .nodes
            .iter()
            .map(|id| model.node(*id).map(EndSupportNode::from))
            .collect::<Option<Vec<_>>>()?;
        let connected_ends = std::array::from_fn(|end| {
            if !column_ends.contains(elem.nodes.get(end)?) {
                return None;
            }
            let selected = model.member_at_position(elem, MemberPosition::end(end));
            (selected.section != elem.section)
                .then(|| Box::new(EndSupportSection::of(model, &selected)))
        });
        let zone = elem.rigid_zone;
        Some(Self {
            id: elem.id,
            kind: elem.kind,
            nodes,
            end_offsets_mm: elem.end_offsets_mm,
            end_cond: elem.end_cond,
            elastic: model
                .elastic_members
                .iter()
                .find(|a| a.elem == elem.id)
                .copied(),
            column_base: model.column_base_springs(elem),
            local_axis: elem.local_axis,
            center: EndSupportSection::of(model, elem),
            connected_ends,
            local_z_mm: [
                (zone.sources()[1][0] == ZoneSource::Manual)
                    .then_some(zone.local_z_lengths_mm()[0]),
                (zone.sources()[1][1] == ZoneSource::Manual)
                    .then_some(zone.local_z_lengths_mm()[1]),
            ],
            manual_rigid_lengths_mm: [
                (zone.source_i == ZoneSource::Manual).then_some(zone.length_i),
                (zone.source_j == ZoneSource::Manual).then_some(zone.length_j),
            ],
            spring: elem.spring,
            damper: (elem.kind == ElementKind::Damper)
                .then(|| model.damper_props(elem.id).unwrap_or_default()),
            slab: model
                .is_rc_rect_girder(elem.id)
                .then(|| model.girder_slab(elem.id))
                .and_then(|slab| Some((slab.sides?, slab.bending_factor))),
            wall: model
                .wall_attrs
                .iter()
                .find(|attr| attr.elem == elem.id)
                .filter(|attr| {
                    !attr.openings.is_empty() || attr.opening_area != 0. || attr.slit.any()
                })
                .map(|attr| {
                    Box::new(EndSupportWall::of(
                        model,
                        &attr.openings,
                        attr.opening_area,
                        attr.slit,
                    ))
                }),
        })
    }
}

impl Model {
    /// 柱の現行の端条件を取得する。実材端を解決できない場合は `None`。
    pub fn column_end_supports(&self, elem: &ElementData) -> Option<ColumnEndSupports> {
        let node_ids = elem.nodes.as_slice().try_into().ok()?;
        let column = EndSupportMember::of(self, elem, node_ids)?;
        let actual_end_positions_mm = self
            .primary_frame_axis_ends(elem)
            .ok()?
            .unwrap_or([column.nodes[0].coord, column.nodes[1].coord]);
        let [i, j] = actual_end_positions_mm;
        let length_mm = dist(i, j);
        if !length_mm.is_finite() || length_mm <= 0.0 {
            return None;
        }
        let mut connected_members = self
            .elements
            .iter()
            .filter(|other| {
                other.id != elem.id
                    && other.kind != ElementKind::PanelZone
                    && !self.generated_wall_origins.contains_key(&other.id)
                    && other.nodes.len() >= 2
                    && node_ids.iter().any(|node| other.nodes.contains(node))
            })
            .map(|other| EndSupportMember::of(self, other, node_ids))
            .collect::<Option<Vec<_>>>()?;
        connected_members.sort_by_key(|member| member.id.0);
        let constraints = self
            .constraints
            .iter()
            .filter_map(|constraint| EndSupportConstraint::at(self, node_ids, constraint))
            .collect();
        Some(ColumnEndSupports {
            column,
            connected_members,
            constraints,
            girder_torsion: self.girder_torsion,
            actual_end_positions_mm,
            wall_plates: Some(EndSupportWallPlate::connected(self, node_ids)),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 壁版の開口とスリットは壁展開にかかわらず柱端で照合する() {
        let mut model = assignment_fixture::with_plate(true);
        let mut column = SectionShape::SteelH {
            height: 400.,
            width: 200.,
            web_thick: 8.,
            flange_thick: 13.,
            root_r: Some(0.),
        }
        .to_section(SectionId(0), "柱".into());
        column.frame_use = Some(FrameSectionUse::Column);
        model.elements[1].section = Some(column.id);
        model.elements[1].local_axis.ref_vector = [1., 0., 0.];
        model.sections.push(column);
        let supports = |m: &Model| m.column_end_supports(&m.elements[1]).unwrap();
        let blank = supports(&model);
        model.wall_plates[0].openings.push(WallOpening {
            width: 500.,
            height: 900.,
            offset: Some([500., 400.]),
            reinforcement: None,
        });
        let confirmed = supports(&model);
        assert_ne!(confirmed, blank);
        let mut layout = WallLayout::new(WallPlateId(0));
        layout.openings.push(OpeningLayout {
            mark: "W1".into(),
            ..Default::default()
        });
        model.put_wall_layout(layout);
        model.multi_opening_mode = MultiOpeningMode::Equivalent;
        model.wall_plates[0].opening_weight += 100.;
        assert_eq!(supports(&model), confirmed);

        let mut generated = model.elements[1].clone();
        generated.kind = ElementKind::Wall;
        generated.id = ElemId(4);
        generated.nodes = (0..4).map(NodeId).collect();
        model
            .generated_wall_origins
            .insert(generated.id, WallPlateId(0));
        model.elements.push(generated);
        assert_eq!(supports(&model), confirmed);
        for edit in [
            (|m: &mut Model| m.wall_plates[0].openings[0].height += 100.) as fn(&mut Model),
            |m| m.wall_plates[0].opening_height_uses_beam_tops = true,
            |m| m.wall_plates[0].slit.column_face[1] = true,
            |m| m.wall_plates[0].slit.beam_face[0] = true,
            |m| m.wall_layouts[0].openings[0].cuts[0] = true,
        ] {
            let mut changed = model.clone();
            edit(&mut changed);
            assert_ne!(supports(&changed), confirmed);
        }
        model.wall_layouts.clear();
        model.wall_plates[0].openings.push(WallOpening {
            width: 600.,
            height: 900.,
            offset: Some([2000., 400.]),
            reinforcement: None,
        });
        let two = supports(&model);
        model.multi_opening_mode = MultiOpeningMode::Envelope;
        assert_ne!(supports(&model), two);
    }
}
