//! モデルの参照整合性と、解析・プロジェクト読込時の入力検証。

use super::support_axis::SupportAxes;
use super::*;
use crate::error::CoreError;
use std::collections::{HashMap, HashSet};
use std::fmt::Arguments;

fn check_indices<T>(
    items: &[T],
    collection: &str,
    id_name: &str,
    raw_id: impl Fn(&T) -> u32,
) -> Result<(), CoreError> {
    for (i, item) in items.iter().enumerate() {
        let id = raw_id(item);
        if id as usize != i {
            return Err(CoreError::IndexMismatch(format!(
                "{collection}[{i}] has {id_name}({id})"
            )));
        }
    }
    Ok(())
}

impl Model {
    /// 節点・要素・断面・材料・階・領域・版の添字 ID と、入力・生成記録の参照を検査する。
    /// 二次部材 ID と荷重ケース番号は欠番を許す。断面の未割当・用途・入力完成度は検査しない。
    pub fn validate_reference_ids(&self) -> Result<(), CoreError> {
        self.validate_layout_references()?;
        self.validate_load_case_ids()
            .map_err(CoreError::DuplicateId)?;
        check_indices(&self.nodes, "nodes", "NodeId", |n| n.id.0)?;
        check_indices(&self.elements, "elements", "ElemId", |e| e.id.0)?;
        self.validate_frame_references()?;
        check_indices(&self.stories, "stories", "StoryId", |s| s.id.0)?;
        self.validate_story_and_node_references()?;
        self.validate_region_references()?;
        check_indices(&self.sections, "sections", "SectionId", |s| s.id.0)?;
        check_indices(&self.materials, "materials", "MaterialId", |m| m.id.0)?;
        self.validate_secondary_references()
    }

    fn validate_layout_references(&self) -> Result<(), CoreError> {
        if !self.layout_rules.is_empty() {
            self.layout_order().map_err(CoreError::InvalidInput)?;
        }
        let mut targets = HashSet::new();
        let sources: HashSet<_> = self
            .story_links
            .iter()
            .filter(|l| l.active)
            .map(|l| (l.source, l.item))
            .collect();
        for link in &self.story_links {
            if link.source == link.target
                || link.source.index() >= self.elements.len()
                || link.target.index() >= self.elements.len()
                || !targets.insert((link.target, link.item))
                || (link.active && sources.contains(&(link.target, link.item)))
            {
                return Err(CoreError::InvalidInput(
                    "基準階の部材参照・重複・多段連動を確認してください".into(),
                ));
            }
        }
        self.validate_member_settings()
            .map_err(CoreError::InvalidInput)?;
        for row in &self.wall_layouts {
            if self
                .wall_plates
                .get(row.id.index())
                .is_none_or(|p| p.id != row.id)
            {
                return Err(CoreError::DanglingRef(format!(
                    "壁詳細 → 壁版 #{}",
                    row.id.0
                )));
            }
        }
        self.validate_slab_datum_references()?;
        let mut grouped = HashSet::new();
        let mut axes = SupportAxes::new(self);
        for layout in &self.beam_layouts {
            if !(1..=11).contains(&layout.slots.len())
                || layout.slots.iter().all(Option::is_none)
                || layout.boundary.len() < 3
                || layout.supports().any(|s| axes.axis(s).is_none())
                || layout.slots.iter().flatten().any(|&id| {
                    !grouped.insert(id)
                        || self
                            .secondary_member(id)
                            .is_none_or(|b| b.kind != SecondaryMemberKind::Beam)
                })
            {
                return Err(CoreError::DanglingRef(
                    "小梁の等分グループの位置または支持先".into(),
                ));
            }
        }
        for slab in &self.edge_slabs {
            if self.section(slab.section).is_none()
                || slab.supports().any(|id| self.element(id).is_none())
            {
                return Err(CoreError::DanglingRef(format!(
                    "張出し床板 #{} の支持梁または床断面",
                    slab.beam.0
                )));
            }
        }
        self.validate_splice_refs().map_err(CoreError::InvalidInput)
    }

    fn validate_slab_datum_references(&self) -> Result<(), CoreError> {
        if !self
            .slabs
            .iter()
            .any(|slab| matches!(slab.plate.datum, SlabDatum::Beam(_)))
        {
            return Ok(());
        }
        let mut by_slab = HashMap::with_capacity(self.slabs.len());
        for region in &self.floor_assignment_regions.regions {
            if let Some(id) = region.assignment.plate() {
                // 重複割当の検査前も slab_assignment_region と同じく先頭を使う。
                by_slab.entry(id).or_insert(region);
            }
        }
        for slab in &self.slabs {
            if let SlabDatum::Beam(support) = slab.plate.datum {
                if by_slab
                    .get(&slab.id)
                    .is_none_or(|r| !r.boundary.iter().any(|e| e.support == support))
                {
                    return Err(CoreError::DanglingRef(format!(
                        "床板 {} の基準梁が支持辺にありません",
                        slab.id.0
                    )));
                }
            }
        }
        Ok(())
    }

    fn check_node(&self, owner: Arguments<'_>, id: NodeId) -> Result<(), CoreError> {
        if id.index() >= self.nodes.len() {
            return Err(CoreError::DanglingRef(format!("{owner} -> Node {}", id.0)));
        }
        Ok(())
    }

    fn check_story(&self, owner: Arguments<'_>, id: StoryId) -> Result<(), CoreError> {
        if id.index() >= self.stories.len() {
            return Err(CoreError::DanglingRef(format!("{owner} -> Story {}", id.0)));
        }
        Ok(())
    }

    fn check_section(&self, owner: Arguments<'_>, id: SectionId) -> Result<(), CoreError> {
        if self.sections.get(id.index()).is_none_or(|s| s.id != id) {
            return Err(CoreError::DanglingRef(format!(
                "{owner} -> Section {}",
                id.0
            )));
        }
        Ok(())
    }

    fn validate_frame_references(&self) -> Result<(), CoreError> {
        for elem in &self.elements {
            for &node in &elem.nodes {
                self.check_node(format_args!("Elem {}", elem.id.0), node)?;
            }
            if let Some(section) = elem.section {
                self.check_section(format_args!("Elem {}", elem.id.0), section)?;
            }
        }

        self.validate_wall_attr_refs()?;
        self.validate_steel_design_attr_refs()?;
        self.validate_girder_slab_refs()?;
        self.validate_rc_beam_long_shear_cracking_refs()?;
        self.validate_member_weight_refs()?;
        self.validate_member_hysteresis_attr_refs()?;
        self.validate_member_end_section_ids()?;
        self.validate_damper_attr_refs()?;

        for sec in &self.sections {
            for (role, mid) in [
                ("Material", sec.material),
                ("RebarMaterial", sec.rebar_material),
                ("ShearRebarMaterial", sec.shear_rebar_material),
            ] {
                if let Some(mid) = mid {
                    if mid.index() >= self.materials.len() || self.materials[mid.index()].id != mid
                    {
                        return Err(CoreError::DanglingRef(format!(
                            "Section {} -> {role} {}",
                            sec.id.0, mid.0
                        )));
                    }
                }
            }
        }
        Ok(())
    }

    fn check_constraint(
        &self,
        owner: Arguments<'_>,
        constraint: &Constraint,
    ) -> Result<(), CoreError> {
        match constraint {
            Constraint::RigidDiaphragm {
                story,
                master,
                slaves,
                ..
            } => {
                self.check_story(format_args!("{owner} RigidDiaphragm.story"), *story)?;
                self.check_node(format_args!("{owner} RigidDiaphragm.master"), *master)?;
                for (index, &slave) in slaves.iter().enumerate() {
                    self.check_node(
                        format_args!("{owner} RigidDiaphragm.slaves[{index}]"),
                        slave,
                    )?;
                }
            }
            Constraint::RigidLink { master, slaves, .. } => {
                self.check_node(format_args!("{owner} RigidLink.master"), *master)?;
                for (index, &slave) in slaves.iter().enumerate() {
                    self.check_node(format_args!("{owner} RigidLink.slaves[{index}]"), slave)?;
                }
            }
            Constraint::Mpc { master, terms } => {
                self.check_node(format_args!("{owner} Mpc.master"), *master)?;
                for (index, &(node, _, _)) in terms.iter().enumerate() {
                    self.check_node(format_args!("{owner} Mpc.terms[{index}]"), node)?;
                }
            }
        }
        Ok(())
    }

    fn validate_story_and_node_references(&self) -> Result<(), CoreError> {
        for node in &self.nodes {
            if let Some(story) = node.story {
                self.check_story(format_args!("Node {}.story", node.id.0), story)?;
            }
        }
        for story in &self.stories {
            for (index, &node) in story.node_ids.iter().enumerate() {
                self.check_node(format_args!("Story {}.node_ids[{index}]", story.id.0), node)?;
            }
        }
        for (index, constraint) in self.constraints.iter().enumerate() {
            self.check_constraint(format_args!("constraints[{index}]"), constraint)?;
        }
        for case in &self.load_cases {
            for (index, load) in case.nodal.iter().enumerate() {
                self.check_node(
                    format_args!("LoadCase {}.nodal[{index}]", case.id.0),
                    load.node,
                )?;
                if let LoadSource::SeismicAi(story) = load.source {
                    self.check_story(format_args!("LoadCase {}.nodal[{index}]", case.id.0), story)?;
                }
            }
        }
        for (index, &node) in self.generated_masters.iter().enumerate() {
            self.check_node(format_args!("generated_masters[{index}]"), node)?;
        }
        if let Some(record) = &self.seismic_weight_generation {
            for (index, &(story, _)) in record.calculated_weights.iter().enumerate() {
                self.check_story(
                    format_args!("SeismicWeightGeneration.calculated_weights[{index}]"),
                    story,
                )?;
            }
            for (index, constraint) in record.automatic_diaphragms.iter().enumerate() {
                self.check_constraint(
                    format_args!("SeismicWeightGeneration.automatic_diaphragms[{index}]"),
                    constraint,
                )?;
            }
            for entry in &record.released_nodes {
                self.check_node(format_args!("剛床解除の節点"), entry.node)?;
            }
            for &(master, _) in &record.master_coupling_t_mm {
                self.check_node(format_args!("剛床質量の連成項の代表節点"), master)?;
            }
            for &(master, former) in &record.former_masters {
                self.check_node(format_args!("剛床の専用代表節点"), master)?;
                self.check_node(format_args!("剛床の旧代表節点"), former)?;
            }
            for &(node, story) in &record.automatic_node_stories {
                self.check_node(format_args!("自動所属の節点"), node)?;
                self.check_story(format_args!("自動所属の階"), story)?;
            }
            for (index, &(node, _)) in record.automatic_master_restraints.iter().enumerate() {
                self.check_node(
                    format_args!("SeismicWeightGeneration.automatic_master_restraints[{index}]"),
                    node,
                )?;
            }
        }
        for group in &self.axes {
            for axis in &group.axes {
                for &node in &axis.nodes {
                    self.check_node(format_args!("Axis {}/{}", group.name, axis.name), node)?;
                }
            }
        }
        Ok(())
    }

    fn validate_region_references(&self) -> Result<(), CoreError> {
        check_indices(&self.floor_regions, "floor_regions", "FloorRegionId", |r| {
            r.id.0
        })?;
        for region in &self.floor_regions {
            for &node in &region.boundary {
                self.check_node(format_args!("FloorRegion {}", region.id.0), node)?;
            }
            for &sid in &region.slab_ids {
                if sid.index() >= self.slabs.len() || self.slabs[sid.index()].id != sid {
                    return Err(CoreError::DanglingRef(format!(
                        "FloorRegion {} -> Slab {}",
                        region.id.0, sid.0
                    )));
                }
            }
        }
        check_indices(&self.slabs, "slabs", "SlabId", |s| s.id.0)?;
        check_indices(&self.wall_plates, "wall_plates", "WallPlateId", |p| p.id.0)?;
        check_indices(&self.wall_regions, "wall_regions", "WallRegionId", |r| {
            r.id.0
        })?;
        for region in &self.wall_regions {
            for &id in &region.wall_plate_ids {
                if id.index() >= self.wall_plates.len() {
                    return Err(CoreError::DanglingRef(format!(
                        "WallRegion {} -> WallPlate {}",
                        region.id.0, id.0
                    )));
                }
            }
        }
        for region in &self.wall_regions {
            for &node in &region.boundary {
                self.check_node(format_args!("WallRegion {}", region.id.0), node)?;
            }
        }
        for slab in &self.slabs {
            if let Some(story) = slab.reference_story {
                if story.index() >= self.stories.len() {
                    return Err(CoreError::DanglingRef(format!(
                        "床板 {} -> 基準階 {}",
                        slab.id.0, story.0
                    )));
                }
            }
            if let Some(section) = slab.section() {
                self.check_section(format_args!("Slab {}", slab.id.0), section)?;
            }
        }
        for plate in &self.wall_plates {
            if let Some(section) = plate.section {
                self.check_section(format_args!("WallPlate {}", plate.id.0), section)?;
            }
        }
        Ok(())
    }

    fn validate_secondary_references(&self) -> Result<(), CoreError> {
        for w in &self.secondary_line_weights {
            if !self.beams().any(|b| b.id == w.member) {
                return Err(CoreError::DanglingRef(format!(
                    "付加線重量 -> 小梁 {}",
                    w.member.0
                )));
            }
        }
        for sm in self.beams().chain(self.posts()) {
            if let Some(section) = sm.section {
                self.check_section(
                    format_args!("SecondaryMemberId({}) {:?}", sm.id.0, sm.kind),
                    section,
                )?;
            }
        }
        let mut seen = HashSet::new();
        for sm in self.beams().chain(self.posts()) {
            if !seen.insert(sm.id) {
                return Err(CoreError::DanglingRef(format!(
                    "二次部材の安定 ID が重複しています（{:?}）",
                    sm.id
                )));
            }
        }
        Ok(())
    }

    pub fn validate(&self) -> Result<(), CoreError> {
        self.validate_impl(crate::panel_zone::PanelValidation::Analysis)
    }

    /// プロジェクトの保存モデルを検証する。正方形等厚鋼管パネルの剛性の適用条件は解析時に検証する。
    pub fn validate_for_project_load(&self) -> Result<(), CoreError> {
        self.validate_impl(crate::panel_zone::PanelValidation::ProjectLoad)
    }

    fn validate_impl(
        &self,
        panel_validation: crate::panel_zone::PanelValidation,
    ) -> Result<(), CoreError> {
        self.validate_reference_ids()?;
        self.material_plan
            .validate(self)
            .map_err(CoreError::InvalidInput)?;
        self.validate_story_plans()
            .map_err(CoreError::InvalidInput)?;
        self.validate_column_bases()
            .map_err(CoreError::InvalidInput)?;
        self.foundations
            .validate(self)
            .map_err(CoreError::InvalidInput)?;
        self.validate_wall_primary_materials()
            .map_err(CoreError::InvalidInput)?;
        self.validate_frame_node_counts()?;
        self.validate_section_uses()?;
        self.validate_section_properties()?;
        for section in &self.sections {
            if let Some(shape) = &section.shape {
                let material = |id: crate::ids::MaterialId| &self.materials[id.index()];
                shape
                    .validate_rebar_size_materials(
                        section.rebar_material.map(material),
                        section.shear_rebar_material.map(material),
                    )
                    .map_err(|reason| {
                        CoreError::InvalidInput(format!("断面{}の{reason}", section.name))
                    })?;
            }
        }
        self.validate_member_load_extents()
            .map_err(CoreError::InvalidInput)?;

        self.validate_damper_weights()
            .map_err(CoreError::InvalidInput)?;

        crate::panel_zone::validate_explicit_panel_connections(self, panel_validation)
            .map_err(CoreError::InvalidInput)?;

        if !self.stories.is_empty() {
            let errors = self.story_level_input_diagnostics();
            if !errors.is_empty() {
                return Err(CoreError::InvalidInput(errors.join("\n")));
            }
        }

        self.validate_parent_regions()?;
        self.validate_secondary_member_anchor_ends()?;
        self.validate_plate_assignments()
    }

    fn validate_parent_regions(&self) -> Result<(), CoreError> {
        check_boundaries(
            self.floor_regions
                .iter()
                .map(|r| (r.id.0, r.boundary.clone())),
            "FloorRegion",
            "領域",
        )?;
        check_plate_owners(
            self.wall_regions
                .iter()
                .flat_map(|r| r.wall_plate_ids.iter().map(|p| (r.id.0, p.0))),
            "WallRegion",
            "wall_plate_ids",
            "WallPlate",
        )?;
        check_boundaries(
            self.wall_regions
                .iter()
                .map(|r| (r.id.0, r.boundary.clone())),
            "WallRegion",
            "領域",
        )?;
        check_plate_owners(
            self.floor_regions
                .iter()
                .flat_map(|r| r.slab_ids.iter().map(|s| (r.id.0, s.0))),
            "FloorRegion",
            "slab_ids",
            "Slab",
        )
    }

    fn validate_plate_assignments(&self) -> Result<(), CoreError> {
        let floors = self.floor_assignment_regions.validated_boundaries(self)?;
        let walls = self.wall_assignment_regions.validated_boundaries(self)?;
        if let Some(id) = floors.iter().position(Option::is_none) {
            return Err(CoreError::DanglingRef(format!(
                "Slab {id} はどの床板割当領域にも割り当てられていない"
            )));
        }
        if walls.len() > 1 {
            let node_at = self.boundary_node_finder();
            check_boundaries(
                self.wall_plates
                    .iter()
                    .zip(&walls)
                    .filter_map(|(plate, &boundary)| {
                        let points = self.assignment_region_boundary_coords(boundary?)?;
                        let nodes = points.into_iter().map(&node_at).collect::<Option<_>>()?;
                        Some((plate.id.0, nodes))
                    }),
                "WallPlate",
                "壁版",
            )?;
        }
        if let Some(id) = walls.iter().position(Option::is_none) {
            return Err(CoreError::DanglingRef(format!(
                "WallPlate {id} はどの壁版割当領域にも割り当てられていない"
            )));
        }
        Ok(())
    }

    fn validate_secondary_member_anchor_ends(&self) -> Result<(), CoreError> {
        self.validate_post_distances()
            .map_err(CoreError::InvalidInput)?;
        let members: Vec<_> = self.beams().chain(self.posts()).collect();
        validate_secondary_members(&members)?;
        let mut axes = SupportAxes::new(self);
        for sm in members {
            if let Some((a, b)) = axes.end_points(sm) {
                let actual = [
                    crate::geom::vec3::add(a, sm.end_offsets_mm[0]),
                    crate::geom::vec3::add(b, sm.end_offsets_mm[1]),
                ];
                let length_mm = crate::geom::vec3::dist(actual[0], actual[1]);
                if !actual.iter().flatten().all(|v| v.is_finite())
                    || !length_mm.is_finite()
                    || length_mm <= 0.0
                {
                    return Err(CoreError::InvalidInput(format!(
                        "二次部材 ID {} の実材軸長は有限な正値が必要です",
                        sm.id.0
                    )));
                }
            }
            for anchor in sm.ends.anchors() {
                if let SupportMemberId::Primary(elem) = anchor.support {
                    if self.element(elem).is_none() {
                        return Err(CoreError::DanglingRef(format!(
                            "SecondaryMember {} のアンカーが存在しない要素 ElemId({}) を参照している",
                            sm.id.0, elem.0
                        )));
                    }
                }
            }
        }
        Ok(())
    }
}

fn check_plate_owners(
    assignments: impl Iterator<Item = (u32, u32)>,
    region: &str,
    field: &str,
    plate: &str,
) -> Result<(), CoreError> {
    let mut owners = HashMap::new();
    for (owner, id) in assignments {
        if let Some(previous) = owners.insert(id, owner) {
            let reason = if previous == owner {
                format!("{region} {owner} {field} has {plate}Id({id})")
            } else {
                format!("{plate} {id} は複数の {region}（{previous}・{owner}）から参照されている")
            };
            return Err(CoreError::DuplicateId(reason));
        }
    }
    Ok(())
}

fn check_boundaries(
    boundaries: impl Iterator<Item = (u32, Vec<NodeId>)>,
    name: &str,
    kind: &str,
) -> Result<(), CoreError> {
    let mut seen = HashSet::with_capacity(boundaries.size_hint().0);
    for (id, mut nodes) in boundaries {
        if nodes.is_empty() {
            continue;
        }
        nodes.sort_unstable();
        nodes.dedup();
        if !seen.insert(nodes) {
            return Err(CoreError::DuplicateId(format!(
                "{name} {id} は他の{kind}と同じ境界を持つ"
            )));
        }
    }
    Ok(())
}
