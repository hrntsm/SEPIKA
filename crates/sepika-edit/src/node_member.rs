//! 節点・部材の編集コマンド。

use super::*;
use sepika_core::ids::*;
use sepika_core::model::FrameConnection;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum RunLength {
    #[default]
    Unset,
    Full,
    DirectMm(f64),
}

pub enum EditGirderRun {
    Join {
        members: Vec<ElemId>,
        lengths: [RunLength; 2],
    },
    Separate(ElemId),
}

impl EditCommand for EditGirderRun {
    fn label(&self) -> &str {
        "大梁の検定範囲"
    }
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        let mut runs = m.girder_runs.clone();
        match self {
            Self::Separate(id) => {
                let Some(index) = runs.iter().position(|r| r.members.contains(id)) else {
                    return Box::new(RejectedEdit("一本材を選択してください".into()));
                };
                runs.remove(index);
            }
            Self::Join { members, lengths } => {
                let ordered = match m.order_girders(members) {
                    Ok(ids) => ids,
                    Err(e) => return Box::new(RejectedEdit(e)),
                };
                let mut values = [None; 2];
                for &id in &ordered {
                    if m.girder_run(id).is_some() {
                        return Box::new(RejectedEdit(format!(
                            "#{} は一本材です。変更前に分離してください",
                            id.0
                        )));
                    }
                    if let Some(attr) = m.steel_design_attrs.iter().find(|a| a.elem == id) {
                        for (k, old) in [attr.lk_y_direct, attr.lk_z_direct].into_iter().enumerate()
                        {
                            if old.is_some() && lengths[k] == RunLength::Unset {
                                return Box::new(RejectedEdit(format!(
                                    "{}の元の指定を確認し、全長または直接値を選んでください",
                                    ["強軸", "弱軸"][k]
                                )));
                            }
                        }
                    }
                }
                for (k, v) in lengths.iter().enumerate() {
                    if let RunLength::DirectMm(mm) = v {
                        values[k] = Some(*mm)
                    }
                }
                runs.push(sepika_core::model::GirderRun {
                    members: ordered,
                    buckling_mm: values,
                });
            }
        }
        RestoreRuns(runs).apply(m)
    }
}
struct RestoreRuns(Vec<sepika_core::model::GirderRun>);
impl EditCommand for RestoreRuns {
    fn label(&self) -> &str {
        "大梁の検定範囲"
    }
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        let old = std::mem::replace(&mut m.girder_runs, self.0.clone());
        if let Err(reason) = m.validate_frame_connections() {
            m.girder_runs = old;
            return Box::new(RejectedEdit(reason));
        }
        Box::new(Self(old))
    }
}

pub struct SetFrameConnections(pub Vec<FrameConnection>);

impl EditCommand for SetFrameConnections {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.0 == model.frame_connections {
            return Box::new(Noop);
        }
        let old = std::mem::replace(&mut model.frame_connections, self.0.clone());
        if let Err(reason) = model.validate_frame_connections() {
            model.frame_connections = old;
            return Box::new(RejectedEdit(reason));
        }
        Box::new(Self(old))
    }
    fn label(&self) -> &str {
        "部材の接続条件変更"
    }
}
use sepika_core::model::{
    FloorPlateAssignmentRegions, FloorRegion, SecondaryMember, SecondaryMemberEnds, Slab,
    SupportMemberId, WallPlate, WallPlateAssignmentRegions, WallRegion,
};

/// 位相（節点座標・部材）を変えるコマンドが割当領域を再構築したときの undo 用
/// スナップショット。孤児化した版の除去までを 1 つの Undo 単位に含めるため、
/// 再構築が変更しうる派生データ（床領域・壁領域・割当領域・版）を退避する。
#[derive(Clone)]
struct AssignmentTopology {
    links: Vec<sepika_core::model::StoryLink>,
    connections: Vec<FrameConnection>,
    irregularity: sepika_core::model::IrregularitySettings,
    floor_regions: Vec<FloorRegion>,
    wall_regions: Vec<WallRegion>,
    floor_assignment_regions: FloorPlateAssignmentRegions,
    wall_assignment_regions: WallPlateAssignmentRegions,
    slabs: Vec<Slab>,
    wall_plates: Vec<WallPlate>,
    unassigned_beams: Vec<SecondaryMember>,
    unassigned_posts: Vec<SecondaryMember>,
}

impl AssignmentTopology {
    fn capture(model: &Model) -> Self {
        Self {
            links: model.story_links.clone(),
            connections: model.frame_connections.clone(),
            floor_regions: model.floor_regions.clone(),
            irregularity: model.stress_cfg.irregularity.clone(),
            wall_regions: model.wall_regions.clone(),
            floor_assignment_regions: model.floor_assignment_regions.clone(),
            wall_assignment_regions: model.wall_assignment_regions.clone(),
            slabs: model.slabs.clone(),
            wall_plates: model.wall_plates.clone(),
            unassigned_beams: model.unassigned_beams.clone(),
            unassigned_posts: model.unassigned_posts.clone(),
        }
    }

    fn restore(self, model: &mut Model) {
        model.story_links = self.links;
        model.frame_connections = self.connections;
        model.floor_regions = self.floor_regions;
        model.stress_cfg.irregularity = self.irregularity;
        model.wall_regions = self.wall_regions;
        model.floor_assignment_regions = self.floor_assignment_regions;
        model.wall_assignment_regions = self.wall_assignment_regions;
        model.slabs = self.slabs;
        model.wall_plates = self.wall_plates;
        model.unassigned_beams = self.unassigned_beams;
        model.unassigned_posts = self.unassigned_posts;
    }
}

/// 位相変更コマンドの逆操作。子の逆操作を適用してから、適用前の割当領域と版を
/// 復元する（復元は ID 繰上げ・繰下げの後に来る必要があるため、この順序で行う）。
struct RestoreAssignmentTopology {
    snapshot: AssignmentTopology,
    inverse: Box<dyn EditCommand>,
}

impl EditCommand for RestoreAssignmentTopology {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let redo = self.inverse.apply(model);
        self.snapshot.clone().restore(model);
        redo
    }

    fn apply_candidate(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let redo = self.inverse.apply_candidate(model);
        self.snapshot.clone().restore(model);
        redo
    }

    fn apply_in_transaction(&self, before: &Model, model: &mut Model) -> Box<dyn EditCommand> {
        let redo = self.inverse.apply_in_transaction(before, model);
        self.snapshot.clone().restore(model);
        redo
    }

    fn label(&self) -> &str {
        self.inverse.label()
    }
}

/// 節点座標 `[mm]` と全長追従の区間を変更する。Manual荷重を保持できない最終座標は編集全体を拒否する。
pub struct SetNodeCoord {
    pub node: NodeId,
    pub coord: [f64; 3],
}

pub(crate) fn validate_coordinate_loads(before: &Model, after: &Model) -> Result<(), String> {
    use sepika_core::model::LoadSource;
    for case in &after.load_cases {
        for (index, load) in case.member.iter().enumerate() {
            if load.source != LoadSource::Manual {
                continue;
            }
            let Some(elem) = after.element(load.elem) else {
                continue;
            };
            if !elem.nodes.iter().any(|id| {
                before
                    .node(*id)
                    .zip(after.node(*id))
                    .is_some_and(|(a, b)| a.coord != b.coord)
            }) {
                continue;
            }
            if matches!(
                load.extent,
                sepika_core::model::MemberLoadExtent::Following { .. }
            ) {
                continue;
            }
            let length_mm = after.member_length(elem);
            if let Err(reason) = load.validate_extent(length_mm) {
                return Err(format!(
                    "荷重ケース {} ({}) member[{}] 部材 {} 荷重「{}」: {}",
                    case.id.0, case.name, index, load.elem.0, load.name, reason
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn refresh_full_length_loads(
    model: &mut Model,
    changed: impl Fn(NodeId) -> bool,
) -> Vec<(usize, usize, sepika_core::model::MemberLoad)> {
    use sepika_core::model::{LoadSource, MemberLoadExtent, MemberLoadKind};
    let lengths: std::collections::HashMap<_, _> = model
        .elements
        .iter()
        .filter(|e| e.nodes.iter().copied().any(&changed))
        .map(|e| (e.id, model.member_length(e)))
        .collect();
    let mut loads = Vec::new();
    for (case, lc) in model.load_cases.iter_mut().enumerate() {
        for (index, load) in lc.member.iter_mut().enumerate() {
            if load.source == LoadSource::Manual
                && load.extent == MemberLoadExtent::FullLengthUniform
            {
                if let Some(&length_mm) = lengths.get(&load.elem) {
                    loads.push((case, index, load.clone()));
                    if let MemberLoadKind::Distributed { a, b, .. } = &mut load.kind {
                        *a = 0.0;
                        *b = length_mm;
                    }
                }
            }
        }
    }

    loads
}

struct RestoreNodeCoord {
    following: Vec<(NodeId, [f64; 3])>,
    node: NodeId,
    coord: [f64; 3],
    loads: Vec<(usize, usize, sepika_core::model::MemberLoad)>,
    topology: AssignmentTopology,
}

impl EditCommand for RestoreNodeCoord {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let redo = RestoreNodeCoord {
            following: self
                .following
                .iter()
                .map(|(n, _)| (*n, model.nodes[n.index()].coord))
                .collect(),
            node: self.node,
            coord: model.nodes[self.node.index()].coord,
            loads: self
                .loads
                .iter()
                .map(|(case, index, _)| {
                    (
                        *case,
                        *index,
                        model.load_cases[*case].member[*index].clone(),
                    )
                })
                .collect(),
            topology: AssignmentTopology::capture(model),
        };
        model.nodes[self.node.index()].coord = self.coord;
        for &(n, coord) in &self.following {
            model.nodes[n.index()].coord = coord
        }
        for (case, index, load) in &self.loads {
            model.load_cases[*case].member[*index] = load.clone();
        }
        self.topology.clone().restore(model);
        Box::new(redo)
    }
    fn label(&self) -> &str {
        "節点座標変更"
    }
}

impl EditCommand for SetNodeCoord {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let mut candidate = model.clone();
        let inverse = self.apply_in_transaction(model, &mut candidate);
        if inverse.rejection().is_none() && !inverse.is_noop() {
            *model = candidate;
        }
        inverse
    }

    fn apply_in_transaction(&self, before: &Model, model: &mut Model) -> Box<dyn EditCommand> {
        let inverse = self.apply_candidate(model);
        if inverse.is_noop() || inverse.rejection().is_some() {
            return inverse;
        }
        if let Err(reason) = model.validate_frame_connections() {
            return Box::new(RejectedEdit(reason));
        }
        if let Err(reason) = validate_coordinate_loads(before, model) {
            return Box::new(RejectedEdit(reason));
        }
        let report = model.rebuild_assignment_regions_dropping_orphan_plates();
        if let Some(reason) = report.floor.rejection.or(report.wall.rejection) {
            return Box::new(RejectedEdit(reason));
        }
        inverse
    }

    fn apply_candidate(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Err(reason) = model.validate_assignment_region_identity() {
            return Box::new(RejectedEdit(reason));
        }
        let idx = self.node.index();
        if idx >= model.nodes.len() || model.nodes[idx].id != self.node {
            return Box::new(Noop);
        }
        let old_coord = model.nodes[idx].coord;
        if model
            .frame_connections
            .iter()
            .any(|c| matches!(c,FrameConnection::Attachment{node,..} if *node==self.node))
        {
            return Box::new(RejectedEdit(
                "取付節点は基準位置を変更するか、接続を解除してから移動してください".into(),
            ));
        }
        let topology = AssignmentTopology::capture(model);
        model.nodes[idx].coord = self.coord;
        let following = match model.follow_attachments() {
            Ok(v) => v,
            Err(reason) => return Box::new(RejectedEdit(reason)),
        };
        if sepika_core::geom::vec3::dist(model.nodes[idx].coord, self.coord) > 1e-6 {
            return Box::new(RejectedEdit(format!(
                "節点 #{} の移動先が作図拘束と一致しません",
                self.node.0
            )));
        }
        let loads = refresh_full_length_loads(model, |n| {
            n == self.node || following.iter().any(|(id, _)| *id == n)
        });
        Box::new(RestoreNodeCoord {
            following,
            node: self.node,
            coord: old_coord,
            loads,
            topology,
        })
    }

    fn label(&self) -> &str {
        "節点座標変更"
    }
}

/// 節点拘束（支点条件）変更。逆操作は変更前マスクへの復元。
pub struct SetNodeRestraint {
    pub node: NodeId,
    pub restraint: sepika_core::dof::Dof6Mask,
}

impl EditCommand for SetNodeRestraint {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.node.index();
        if idx >= model.nodes.len() || model.nodes[idx].id != self.node {
            return Box::new(Noop);
        }
        let old = model.nodes[idx].restraint;
        model.nodes[idx].restraint = self.restraint;
        Box::new(SetNodeRestraint {
            node: self.node,
            restraint: old,
        })
    }

    fn label(&self) -> &str {
        "節点拘束変更"
    }
}

/// 節点の支点ばね変更。逆操作は変更前の指定への復元。
///
/// `restraint` で固定されている自由度のばね値は解析側（ソルバー）で無視される
/// （`Node::support_spring` の仕様）。本コマンドは restraint との整合チェックは
/// 行わない（先に固定を解除してからばねを設定する、または逆でもよい）。
/// 負のばね剛性は物理的に無意味なため 0 にクランプする。
pub struct SetNodeSupportSpring {
    pub node: NodeId,
    pub spring: Option<[f64; 6]>,
}

impl EditCommand for SetNodeSupportSpring {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.node.index();
        if idx >= model.nodes.len() || model.nodes[idx].id != self.node {
            return Box::new(Noop);
        }
        let old = model.nodes[idx].support_spring;
        let clamped = self.spring.map(|s| s.map(|v| v.max(0.0)));
        model.nodes[idx].support_spring = clamped;
        Box::new(SetNodeSupportSpring {
            node: self.node,
            spring: old,
        })
    }

    fn label(&self) -> &str {
        "支点ばね変更"
    }
}

/// 節点追加。末尾に `NodeId(len)` で追加する（ID＝配列インデックスの不変条件を維持）。
/// 逆操作は節点削除。
pub struct AddNode {
    pub coord: [f64; 3],
    pub restraint: sepika_core::dof::Dof6Mask,
}

impl AddNode {
    /// 手入力の重複確認用。各軸の差が 1e-9 mm 未満の節点が既にあるか。
    pub fn duplicates_position(&self, model: &Model) -> bool {
        model
            .nodes
            .iter()
            .any(|node| (0..3).all(|k| (node.coord[k] - self.coord[k]).abs() < 1e-9))
    }
}

impl EditCommand for AddNode {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let new_id = NodeId(model.nodes.len() as u32);
        model.nodes.push(sepika_core::model::Node {
            id: new_id,
            coord: self.coord,
            restraint: self.restraint,
            mass: None,
            story: None,
            support_spring: None,
        });
        Box::new(DeleteNode { id: new_id })
    }

    fn label(&self) -> &str {
        "節点追加"
    }
}

/// 節点削除（末尾以外の中間節点も可）。逆操作は [`InsertNode`]。
/// 削除後は ID を繰り上げる。参照されている節点は Noop とする。
pub struct DeleteNode {
    pub id: NodeId,
}

impl EditCommand for DeleteNode {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.nodes.len() || model.nodes[idx].id != self.id {
            return Box::new(Noop);
        }
        if model
            .layout_rules
            .iter()
            .any(|r| r.references_node(self.id))
        {
            return Box::new(RejectedEdit(format!(
                "節点 #{} の作図拘束を解除してください",
                self.id.0
            )));
        }
        if model.elements.iter().any(|e| e.nodes.contains(&self.id))
            || model
                .frame_connections
                .iter()
                .any(|c| matches!(c,FrameConnection::Attachment{node,..} if *node==self.id))
            || model.node_referenced_by_regions_or_plates(self.id)
        {
            return Box::new(Noop);
        }
        let seismic_weight_generation = model.seismic_weight_generation.clone();
        if let Some(record) = &mut model.seismic_weight_generation {
            record.retain_node_references(|node| node != self.id);
        }
        let story_membership = model.stories.iter().map(|s| s.node_ids.clone()).collect();
        for story in &mut model.stories {
            story.node_ids.retain(|n| *n != self.id);
        }
        let generated_master =
            if let Some(pos) = model.generated_masters.iter().position(|n| *n == self.id) {
                model.generated_masters.remove(pos);
                true
            } else {
                false
            };
        let mut axis_membership = Vec::new();
        for (gi, group) in model.axes.iter_mut().enumerate() {
            for (ai, axis) in group.axes.iter_mut().enumerate() {
                if let Some(pos) = axis.nodes.iter().position(|n| *n == self.id) {
                    axis.nodes.remove(pos);
                    axis_membership.push((gi, ai));
                }
            }
        }
        let removed = model.nodes.remove(idx);
        shift_node_ids(model, |id| {
            if id.0 > self.id.0 {
                id.0 -= 1;
            }
        });
        Box::new(InsertNode {
            seismic_weight_generation,
            index: idx,
            coord: removed.coord,
            restraint: removed.restraint,
            mass: removed.mass,
            story: removed.story,
            support_spring: removed.support_spring,
            generated_master,
            axis_membership,
            story_membership,
        })
    }

    fn label(&self) -> &str {
        "節点削除"
    }
}

/// 指定インデックスへ節点を再挿入する（[`DeleteNode`] の逆操作専用）。
pub struct InsertNode {
    pub seismic_weight_generation: Option<sepika_core::model::SeismicWeightGeneration>,
    pub story_membership: Vec<Vec<NodeId>>,
    pub index: usize,
    pub coord: [f64; 3],
    pub restraint: sepika_core::dof::Dof6Mask,
    pub mass: Option<[f64; 6]>,
    pub story: Option<sepika_core::ids::StoryId>,
    pub support_spring: Option<[f64; 6]>,
    pub generated_master: bool,
    pub axis_membership: Vec<(usize, usize)>,
}

impl EditCommand for InsertNode {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let id = NodeId(self.index as u32);
        shift_node_ids(model, |nid| {
            if nid.0 >= id.0 {
                nid.0 += 1;
            }
        });
        model.nodes.insert(
            self.index,
            sepika_core::model::Node {
                id,
                coord: self.coord,
                restraint: self.restraint,
                mass: self.mass,
                story: self.story,
                support_spring: self.support_spring,
            },
        );
        if self.generated_master {
            model.generated_masters.push(id);
            model.generated_masters.sort();
        }
        for &(gi, ai) in &self.axis_membership {
            if let Some(axis) = model.axes.get_mut(gi).and_then(|g| g.axes.get_mut(ai)) {
                let pos = axis.nodes.partition_point(|n| *n < id);
                axis.nodes.insert(pos, id);
            }
        }
        model.seismic_weight_generation = self.seismic_weight_generation.clone();
        for (story, nodes) in model.stories.iter_mut().zip(&self.story_membership) {
            story.node_ids = nodes.clone();
        }
        Box::new(DeleteNode { id })
    }

    fn label(&self) -> &str {
        "節点削除の取り消し"
    }
}

/// モデル内の全ての `NodeId` 参照（節点自身の ID を含む）に `f` を適用する。
/// [`DeleteNode`]／[`InsertNode`] の ID 繰り上げ・繰り下げで共用する。
/// 走査そのものはフィールド定義と同じ core 側（[`Model::visit_node_ids`]）が
/// 単一情報源として持つ（新フィールド追加時の追随漏れを防ぐ）。
fn shift_node_ids(model: &mut Model, f: impl FnMut(&mut NodeId)) {
    model.visit_node_ids(f);
}

/// 部材追加。逆操作は部材削除。
///
/// `elem.id` は `ElemId(model.elements.len())`（末尾の次の添字）と一致し、参照する
/// 節点と指定した断面が実在していること。部材・節点 ID の不整合は `Noop` とする。
pub struct AddMember {
    pub elem: sepika_core::model::ElementData,
}

impl EditCommand for AddMember {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let mut candidate = model.clone();
        let inverse = self.apply_in_transaction(model, &mut candidate);
        if inverse.rejection().is_none() && !inverse.is_noop() {
            *model = candidate;
        }
        inverse
    }

    fn apply_in_transaction(&self, _before: &Model, model: &mut Model) -> Box<dyn EditCommand> {
        let inverse = self.apply_candidate(model);
        if inverse.rejection().is_none() && !inverse.is_noop() {
            let report = model.rebuild_assignment_regions_dropping_orphan_plates();
            if let Some(reason) = report.floor.rejection.or(report.wall.rejection) {
                return Box::new(RejectedEdit(reason));
            }
        }
        inverse
    }

    fn apply_candidate(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Err(reason) = model.validate_assignment_region_identity() {
            return Box::new(RejectedEdit(reason));
        }
        if let Err(error) = self.elem.validate_frame_node_count() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Some(reason) =
            crate::refs::rc_element_section_error(model, &self.elem, self.elem.section)
        {
            return Box::new(RejectedEdit(reason));
        }
        if !crate::refs::new_element_ids_ok(model, &self.elem) {
            return Box::new(Noop);
        }
        if let Err(error) = model.validate_steel_design_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_rc_beam_long_shear_cracking_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_member_weight_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_member_hysteresis_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_member_end_section_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_wall_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_damper_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        let snapshot = AssignmentTopology::capture(model);
        model.elements.push(self.elem.clone());
        Box::new(RestoreAssignmentTopology {
            snapshot,
            inverse: Box::new(DeleteMember { id: self.elem.id }),
        })
    }

    fn label(&self) -> &str {
        "部材追加"
    }
}

/// 制振ダンパー要素の追加（制振部材の力学モデル: Maxwell モデル等）。
/// 要素（`ElementKind::Damper`）と特性（`Model::damper_attrs`）を原子的に追加する。
/// 逆操作は部材削除（`DeleteMember` が側テーブル属性も退避・復元する）。
///
/// `elem` の ID・節点・断面の要件は [`AddMember`] と同じ（crate::refs の規約）。
pub struct AddDamper {
    pub elem: sepika_core::model::ElementData,
    pub props: sepika_core::model::DamperProps,
}

impl EditCommand for AddDamper {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Some(reason) =
            crate::refs::rc_element_section_error(model, &self.elem, self.elem.section)
        {
            return Box::new(RejectedEdit(reason));
        }
        if self.elem.validate_frame_node_count().is_err()
            || !crate::refs::new_element_ids_ok(model, &self.elem)
        {
            return Box::new(Noop);
        }
        if let Err(error) = model.validate_steel_design_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_rc_beam_long_shear_cracking_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_member_weight_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_member_hysteresis_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_member_end_section_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_wall_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_damper_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        let id = self.elem.id;
        model.elements.push(self.elem.clone());
        model.set_damper_props(id, Some(self.props));
        Box::new(DeleteMember { id })
    }

    fn label(&self) -> &str {
        "制振ダンパー追加"
    }
}

/// 部材削除（中間の部材も可）。逆操作は [`InsertMember`]。
pub struct DeleteMember {
    pub id: ElemId,
}

fn detached_secondary_ends(
    model: &Model,
    deleted: ElemId,
) -> Result<Vec<(SecondaryMemberId, SecondaryMemberEnds)>, String> {
    let mut lost_supports = std::collections::HashSet::from([SupportMemberId::Primary(deleted)]);
    loop {
        let before = lost_supports.len();
        for member in model.beams().chain(model.posts()) {
            if member
                .ends
                .anchors()
                .iter()
                .any(|a| lost_supports.contains(&a.support))
            {
                lost_supports.insert(SupportMemberId::Secondary(member.id));
            }
        }
        if lost_supports.len() == before {
            break;
        }
    }
    model
        .beams()
        .chain(model.posts())
        .filter(|member| lost_supports.contains(&SupportMemberId::Secondary(member.id)))
        .map(|member| {
            let (a, b) = model
                .secondary_member_end_points(member)
                .filter(|(a, b)| a.iter().chain(b).all(|v| v.is_finite()))
                .ok_or_else(|| {
                    format!(
                        "部材 {} の削除で支持を失う二次部材 {} の端点座標を解決できません",
                        deleted.0, member.id.0
                    )
                })?;
            Ok((member.id, SecondaryMemberEnds::Detached([a, b])))
        })
        .collect()
}

struct RestoreMemberAndNodes {
    member: ElemId,
    children: CompositeCommand,
}

impl EditCommand for RestoreMemberAndNodes {
    fn label(&self) -> &str {
        "取付材と節点を復元"
    }
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let mut candidate = model.clone();
        let inverse = self.apply_candidate(&mut candidate);
        if inverse.rejection().is_none() {
            *model = candidate
        }
        inverse
    }
    fn apply_candidate(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let inverse = self.children.apply_candidate(model);
        if inverse.rejection().is_some() {
            return inverse;
        }
        // 再削除時は復元後の参照関係を基に自動節点の要否を判定する。
        Box::new(DeleteMember { id: self.member })
    }
}

impl EditCommand for DeleteMember {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let mut candidate = model.clone();
        let inverse = self.apply_in_transaction(model, &mut candidate);
        if inverse.rejection().is_none() && !inverse.is_noop() {
            *model = candidate;
        }
        inverse
    }

    fn apply_in_transaction(&self, _before: &Model, model: &mut Model) -> Box<dyn EditCommand> {
        let inverse = self.apply_candidate(model);
        if inverse.rejection().is_none() && !inverse.is_noop() {
            let report = model.rebuild_assignment_regions_dropping_orphan_plates();
            if let Some(reason) = report.floor.rejection.or(report.wall.rejection) {
                return Box::new(RejectedEdit(reason));
            }
        }
        inverse
    }

    fn apply_candidate(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Err(reason) = model.validate_assignment_region_identity() {
            return Box::new(RejectedEdit(reason));
        }
        let idx = self.id.index();
        if model.girder_run(self.id).is_some() {
            return Box::new(RejectedEdit("削除前に一本材を分離してください".into()));
        }
        if model.layout_rules.iter().any(|r| matches!(r,sepika_core::model::LayoutRule::Direction {reference,target,..} if *reference==self.id || *target==self.id)) {
            return Box::new(RejectedEdit(format!("部材 #{} の方向拘束を解除してください",self.id.0)));
        }
        if model
            .load_cases
            .iter()
            .flat_map(|lc| &lc.member)
            .flat_map(|l| l.extent.positions())
            .any(|p| matches!(p,sepika_core::model::LoadPosition::Member(id) if *id==self.id))
        {
            return Box::new(RejectedEdit("部材荷重の位置指定を解除してください".into()));
        }
        if idx >= model.elements.len() || model.elements[idx].id != self.id {
            return Box::new(Noop);
        }
        if let Err(error) = model.validate_wall_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_damper_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if model.slabs.iter().any(|s| {
            s.plate.datum == sepika_core::model::SlabDatum::Beam(SupportMemberId::Primary(self.id))
        }) {
            return Box::new(RejectedEdit(
                "削除する梁を基準とする床板の上面指定を変更してください".into(),
            ));
        }
        if model
            .beam_layouts
            .iter()
            .any(|g| g.supports().any(|s| s == SupportMemberId::Primary(self.id)))
        {
            return Box::new(RejectedEdit(
                "先に支持先を参照する小梁の等分グループを解除してください".into(),
            ));
        }
        if model
            .edge_slabs
            .iter()
            .any(|slab| slab.supports().any(|id| id == self.id))
        {
            return Box::new(RejectedEdit(
                "支持梁を削除する前に張出し床板を解除してください".into(),
            ));
        }
        let detached = match detached_secondary_ends(model, self.id) {
            Ok(detached) => detached,
            Err(reason) => return Box::new(RejectedEdit(reason)),
        };
        let snapshot = AssignmentTopology::capture(model);
        let mut lost_supports =
            std::collections::HashSet::from([SupportMemberId::Primary(self.id)]);
        for (id, ends) in detached {
            lost_supports.insert(SupportMemberId::Secondary(id));
            if let Some(member) = crate::secondary::find_secondary_mut(model, id) {
                member.ends = ends;
            }
        }
        let mut removed_loads = Vec::new();
        for (lci, lc) in model.load_cases.iter_mut().enumerate() {
            let mut li = 0;
            while li < lc.member.len() {
                if lc.member[li].elem == self.id {
                    removed_loads.push((lci, li, lc.member.remove(li)));
                } else {
                    li += 1;
                }
            }
        }
        let removed_attrs = model.take_elem_attrs(self.id);
        model.floor_assignment_regions.regions.retain(|region| {
            !region
                .boundary
                .iter()
                .any(|edge| lost_supports.contains(&edge.support))
        });
        model.wall_assignment_regions.regions.retain(|region| {
            !region
                .boundary
                .iter()
                .any(|edge| lost_supports.contains(&edge.support))
        });
        if model
            .frame_connections
            .iter()
            .any(|c| matches!(c,FrameConnection::Attachment{host,..} if *host==self.id))
        {
            return Box::new(RejectedEdit(
                "取付先を削除する前に、取付材の接続を解除してください".into(),
            ));
        }
        let removed = model.elements.remove(idx);
        model
            .story_links
            .retain(|l| l.source != self.id && l.target != self.id);
        model.frame_connections.retain(|c| {
            !matches!(c,FrameConnection::Post{member,..} if *member==self.id) && !matches!(
                c,FrameConnection::Crossing{members,..} | FrameConnection::BracePair{members,..} if members.contains(&self.id)
            )
        });
        let mut restore: Vec<Box<dyn EditCommand>> = Vec::new();
        let mut nodes = removed.nodes.to_vec();
        nodes.sort_unstable();
        nodes.dedup();
        for node in nodes.into_iter().rev() {
            let Some(index) = model
                .frame_connections
                .iter()
                .position(|c| matches!(c,FrameConnection::Attachment{node:n,..} if *n==node))
            else {
                continue;
            };
            let generated = matches!(
                model.frame_connections[index],
                FrameConnection::Attachment {
                    generated: true,
                    ..
                }
            );
            if !unused_attachment(model, node) {
                continue;
            }
            model.frame_connections.remove(index);
            if generated {
                let undo = DeleteNode { id: node }.apply(model);
                if undo.is_noop() || undo.rejection().is_some() {
                    return Box::new(RejectedEdit("自動節点の参照を解消できません".into()));
                }
                restore.push(undo)
            }
        }
        for id in model.stress_cfg.irregularity.reference_columns_mut() {
            if *id == self.id {
                *id = ElemId(u32::MAX);
            }
        }
        shift_elem_ids(model, |id| {
            if id.0 > self.id.0 {
                id.0 -= 1;
            }
        });
        restore.reverse();
        restore.push(Box::new(InsertMember {
            index: idx,
            elem: removed,
            member_loads: removed_loads,
            elem_attrs: removed_attrs,
        }));
        Box::new(RestoreAssignmentTopology {
            snapshot,
            inverse: if restore.len() == 1 {
                restore.pop().unwrap()
            } else {
                Box::new(RestoreMemberAndNodes {
                    member: self.id,
                    children: CompositeCommand {
                        label: "部材と取付節点の復元".into(),
                        children: restore,
                    },
                })
            },
        })
    }

    fn label(&self) -> &str {
        "部材削除"
    }
}

/// 指定インデックスへ部材を再挿入する（[`DeleteMember`] の逆操作専用）。
pub struct InsertMember {
    pub index: usize,
    pub elem: sepika_core::model::ElementData,
    /// (荷重ケース index, 荷重 index, 内容)
    pub member_loads: Vec<(usize, usize, sepika_core::model::MemberLoad)>,
    /// 削除時に退避した側テーブル属性。
    pub elem_attrs: sepika_core::model::ElemAttrs,
}

impl EditCommand for InsertMember {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index > model.elements.len() {
            return Box::new(Noop);
        }
        if let Err(error) = model.validate_member_hysteresis_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_member_end_section_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_wall_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if let Err(error) = model.validate_damper_attr_refs() {
            return Box::new(RejectedEdit(error.to_string()));
        }
        let id = ElemId(self.index as u32);
        shift_elem_ids(model, |eid| {
            if eid.0 >= id.0 {
                eid.0 += 1;
            }
        });
        let mut elem = self.elem.clone();
        elem.id = id;
        model.elements.insert(self.index, elem);
        for (lci, li, load) in self.member_loads.iter().rev() {
            if let Some(lc) = model.load_cases.get_mut(*lci) {
                let pos = (*li).min(lc.member.len());
                lc.member.insert(pos, load.clone());
            }
        }
        model.restore_elem_attrs(id, self.elem_attrs.clone());
        Box::new(DeleteMember { id })
    }

    fn label(&self) -> &str {
        "部材削除の取り消し"
    }
}

/// モデル内の全ての `ElemId` 参照に `f` を適用する。
fn shift_elem_ids(model: &mut Model, f: impl FnMut(&mut ElemId)) {
    model.visit_elem_ids(f);
}

/// 何もしないコマンド。
pub struct Noop;

impl EditCommand for Noop {
    fn apply(&self, _model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Noop)
    }

    fn label(&self) -> &str {
        "Noop"
    }

    fn is_noop(&self) -> bool {
        true
    }
}

fn unused_attachment(model: &mut Model, node: NodeId) -> bool {
    let Some(n) = model.node(node) else {
        return false;
    };
    if n.restraint != sepika_core::dof::Dof6Mask::FREE
        || n.mass.is_some()
        || n.support_spring.is_some()
    {
        return false;
    }
    // 節点自身の ID と取付条件も参照として数える。
    let mut refs = 0;
    model.visit_node_ids(|id| refs += usize::from(*id == node));
    refs == 2
}

// 最後の参照が外れるのは部材削除時とは限らない。複合編集の途中では新しい参照がまだ無い。
pub(super) fn prune_unused_attachments(
    before: &Model,
    model: &mut Model,
    inverse: Box<dyn EditCommand>,
) -> Result<Box<dyn EditCommand>, String> {
    let mut pending = model
        .frame_connections
        .iter()
        .filter_map(|c| match c {
            FrameConnection::Attachment {
                node,
                generated: true,
                ..
            } => Some(*node),
            _ => None,
        })
        .collect::<std::collections::BTreeSet<_>>();
    if pending.is_empty() {
        return Ok(inverse);
    }
    for e in &model.elements {
        for id in &e.nodes {
            pending.remove(id);
        }
    }
    pending.retain(|&id| unused_attachment(model, id));
    if pending.is_empty() {
        return Ok(inverse);
    }
    let mut old = before.clone();
    pending.retain(|&id| {
        before
            .frame_connections
            .iter()
            .any(|c| matches!(c,FrameConnection::Attachment{node,generated:true,..} if *node==id))
            && !unused_attachment(&mut old, id)
    });
    if pending.is_empty() {
        return Ok(inverse);
    }
    let original = model.frame_connections.clone();
    model
        .frame_connections
        .retain(|c| !matches!(c,FrameConnection::Attachment{node,..} if pending.contains(node)));
    let mut children = Vec::new();
    for id in pending.into_iter().rev() {
        let restore = DeleteNode { id }.apply(model);
        if restore.is_noop() || restore.rejection().is_some() {
            return Err(format!("自動生成した節点 #{} を解消できません", id.0));
        }
        children.push(restore);
    }
    children.reverse();
    children.push(Box::new(SetFrameConnections(original)));
    let label = inverse.label().to_owned();
    children.push(inverse);
    Ok(Box::new(CompositeCommand { label, children }))
}
