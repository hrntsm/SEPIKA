//! 二次部材（小梁・間柱）と壁領域の編集コマンド（D6: 領域内実体）。

use super::*;
use sepika_core::ids::*;
use sepika_core::model::{
    EndSupport, FloorPlateAssignmentRegions, FloorRegion, MemberLoadKind, SecondaryMember,
    SecondaryMemberEnds, SecondaryMemberKind, SecondaryParent, WallPlateAssignmentRegions,
    WallRegion,
};
use std::collections::HashSet;

/// 二次部材の親領域と版割当領域を幾何から追加する。既存領域・割当・荷重は変更しない。
pub struct DetectPlacementRegions {
    pub kind: SecondaryMemberKind,
}

impl EditCommand for DetectPlacementRegions {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let inverse = match self.kind {
            SecondaryMemberKind::Beam => RemoveDetectedPlacementRegions::Floor(
                model.floor_regions.len(),
                model.floor_assignment_regions.clone(),
            ),
            SecondaryMemberKind::Post => RemoveDetectedPlacementRegions::Wall(
                model.wall_regions.len(),
                model.wall_assignment_regions.clone(),
            ),
        };
        let assignments_added = match model.add_plate_assignment_candidates(self.kind) {
            Ok(added) => added,
            Err(reason) => return Box::new(crate::RejectedEdit(reason)),
        };
        let key = |boundary: &[NodeId]| {
            let mut ids = boundary.to_vec();
            ids.sort_unstable();
            ids
        };
        let (before, after) = match self.kind {
            SecondaryMemberKind::Beam => {
                let scan = sepika_core::region_gen::floor::scan_region_boundaries(model);
                let regions = &mut model.floor_regions;
                let before = regions.len();
                let mut known: HashSet<_> = regions.iter().map(|r| key(&r.boundary)).collect();
                for candidate in scan.boundaries {
                    if known.insert(key(&candidate.boundary)) {
                        regions.push(FloorRegion::new(
                            FloorRegionId(regions.len() as u32),
                            candidate.boundary,
                        ));
                    }
                }
                (before, regions.len())
            }
            SecondaryMemberKind::Post => {
                let scan = sepika_core::region_gen::wall::scan_wall_region_boundaries(model);
                let regions = &mut model.wall_regions;
                let before = regions.len();
                let mut known: HashSet<_> = regions.iter().map(|r| key(&r.boundary)).collect();
                for candidate in scan.boundaries {
                    if known.insert(key(&candidate.boundary)) {
                        regions.push(WallRegion::new(
                            WallRegionId(regions.len() as u32),
                            candidate.boundary,
                        ));
                    }
                }
                (before, regions.len())
            }
        };
        if before == after && !assignments_added {
            Box::new(Noop)
        } else {
            Box::new(inverse)
        }
    }

    fn label(&self) -> &str {
        "配置領域の候補を追加"
    }
}

enum RemoveDetectedPlacementRegions {
    Floor(usize, FloorPlateAssignmentRegions),
    Wall(usize, WallPlateAssignmentRegions),
}

impl EditCommand for RemoveDetectedPlacementRegions {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let kind = match self {
            Self::Floor(before, assignments) => {
                model.floor_regions.truncate(*before);
                model.floor_assignment_regions = assignments.clone();
                SecondaryMemberKind::Beam
            }
            Self::Wall(before, assignments) => {
                model.wall_regions.truncate(*before);
                model.wall_assignment_regions = assignments.clone();
                SecondaryMemberKind::Post
            }
        };
        Box::new(DetectPlacementRegions { kind })
    }

    fn label(&self) -> &str {
        "配置領域の候補追加を取り消し"
    }
}

pub(crate) fn duplicate_boundary_error(
    model: &Model,
    member: &SecondaryMember,
) -> Option<crate::RejectedEdit> {
    let id = model.secondary_boundary_overlap(member)?;
    Some(crate::RejectedEdit(format!(
        "主架構境界の部材 {} と両端の実位置が完全に重複します",
        id.0
    )))
}

fn secondary_offset_error(model: &Model, sm: &SecondaryMember) -> Option<String> {
    let fail = |reason| Some(format!("二次部材 ID {} のXYZ偏心: {reason}", sm.id.0));
    if !sm.end_offsets_mm.iter().flatten().all(|v| v.is_finite()) {
        return fail("各成分に有限値が必要です");
    }
    if let Some((a, b)) = model.secondary_member_end_points(sm) {
        let actual = [
            sepika_core::geom::vec3::add(a, sm.end_offsets_mm[0]),
            sepika_core::geom::vec3::add(b, sm.end_offsets_mm[1]),
        ];
        let length = sepika_core::geom::vec3::dist(actual[0], actual[1]);
        if !actual.iter().flatten().all(|v| v.is_finite()) || !length.is_finite() || length <= 0.0 {
            return fail("実材軸長は有限な正値が必要です");
        }
    }
    None
}

fn beam_id_in_other_regions(model: &Model, id: SecondaryMemberId, skip: FloorRegionId) -> bool {
    model
        .floor_regions
        .iter()
        .any(|r| r.id != skip && r.secondary_beams.iter().any(|sm| sm.id == id))
}

fn post_id_in_other_regions(model: &Model, id: SecondaryMemberId, skip: WallRegionId) -> bool {
    model
        .wall_regions
        .iter()
        .any(|r| r.id != skip && r.posts.iter().any(|sm| sm.id == id))
}

fn relocate_removed(
    old: &[SecondaryMember],
    new_ids: &HashSet<SecondaryMemberId>,
    unassigned: &mut Vec<SecondaryMember>,
) {
    for sm in old {
        if new_ids.contains(&sm.id) {
            continue;
        }
        if unassigned.iter().any(|u| u.id == sm.id) {
            continue;
        }
        unassigned.push(sm.clone());
    }
}

fn take_from_unassigned(
    unassigned: &mut Vec<SecondaryMember>,
    new_ids: &HashSet<SecondaryMemberId>,
) {
    unassigned.retain(|sm| !new_ids.contains(&sm.id));
}

/// 未割当小梁を末尾へ追加する。逆操作は [`DeleteUnassignedBeam`]。
pub struct AddUnassignedBeam {
    pub sm: SecondaryMember,
}

impl EditCommand for AddUnassignedBeam {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Some(reason) =
            crate::refs::rc_secondary_section_error(model, self.sm.kind, self.sm.section)
        {
            return Box::new(crate::RejectedEdit(reason));
        }
        if let Some(reason) = secondary_offset_error(model, &self.sm) {
            return Box::new(crate::RejectedEdit(reason));
        }
        if self.sm.kind != SecondaryMemberKind::Beam
            || model.secondary_member_axis(&self.sm).is_none()
        {
            return Box::new(Noop);
        }
        if model.beams().any(|sm| sm.id == self.sm.id) {
            return Box::new(Noop);
        }
        if let Some(error) = duplicate_boundary_error(model, &self.sm) {
            return Box::new(error);
        }
        let index = model.unassigned_beams.len();
        model.unassigned_beams.push(self.sm.clone());
        Box::new(DeleteUnassignedBeam { index })
    }

    fn label(&self) -> &str {
        "未割当小梁追加"
    }
}

/// 未割当小梁を削除する。
pub struct DeleteUnassignedBeam {
    pub index: usize,
}

impl EditCommand for DeleteUnassignedBeam {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index >= model.unassigned_beams.len() {
            return Box::new(Noop);
        }
        let removed = model.unassigned_beams.remove(self.index);
        Box::new(InsertUnassignedBeam {
            index: self.index,
            sm: removed,
        })
    }

    fn label(&self) -> &str {
        "未割当小梁削除"
    }
}

/// [`DeleteUnassignedBeam`] の逆操作。
struct InsertUnassignedBeam {
    index: usize,
    sm: SecondaryMember,
}

impl EditCommand for InsertUnassignedBeam {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index > model.unassigned_beams.len() {
            return Box::new(Noop);
        }
        model.unassigned_beams.insert(self.index, self.sm.clone());
        Box::new(DeleteUnassignedBeam { index: self.index })
    }

    fn label(&self) -> &str {
        "未割当小梁削除の取り消し"
    }
}

/// 未割当間柱を末尾へ追加する。
pub struct AddUnassignedPost {
    pub sm: SecondaryMember,
}

impl EditCommand for AddUnassignedPost {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Some(reason) =
            crate::refs::rc_secondary_section_error(model, self.sm.kind, self.sm.section)
        {
            return Box::new(crate::RejectedEdit(reason));
        }
        if let Some(reason) = secondary_offset_error(model, &self.sm) {
            return Box::new(crate::RejectedEdit(reason));
        }
        if self.sm.kind != SecondaryMemberKind::Post
            || model.secondary_member_axis(&self.sm).is_none()
        {
            return Box::new(Noop);
        }
        if model.posts().any(|sm| sm.id == self.sm.id) {
            return Box::new(Noop);
        }
        if let Some(error) = duplicate_boundary_error(model, &self.sm) {
            return Box::new(error);
        }
        let index = model.unassigned_posts.len();
        model.unassigned_posts.push(self.sm.clone());
        Box::new(DeleteUnassignedPost { index })
    }

    fn label(&self) -> &str {
        "未割当間柱追加"
    }
}

/// 未割当間柱を削除する。
pub struct DeleteUnassignedPost {
    pub index: usize,
}

impl EditCommand for DeleteUnassignedPost {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index >= model.unassigned_posts.len() {
            return Box::new(Noop);
        }
        DeleteSecondaryMember {
            member: model.unassigned_posts[self.index].id,
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "未割当間柱削除"
    }
}

/// 床領域の小梁リスト（`secondary_beams`）を全置換する。
///
/// 新しいリストに無い旧所属は未割当へ移す（実体を消さない）。
/// 未割当にあった同じ端点は領域側へ移す。他領域との端点重複は Noop。
/// 次回の準備計算（`rebuild_floor_regions`）で D7 により幾何から入れ直される。
pub struct SetFloorRegionSecondaryBeams {
    pub region: FloorRegionId,
    pub beams: Vec<SecondaryMember>,
}

struct RestoreFloorRegionSecondaryBeams {
    region: FloorRegionId,
    beams: Vec<SecondaryMember>,
    unassigned: Vec<SecondaryMember>,
}

impl EditCommand for RestoreFloorRegionSecondaryBeams {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.region.index();
        if idx >= model.floor_regions.len() || model.floor_regions[idx].id != self.region {
            return Box::new(Noop);
        }
        let old_beams = std::mem::replace(
            &mut model.floor_regions[idx].secondary_beams,
            self.beams.clone(),
        );
        let old_unassigned =
            std::mem::replace(&mut model.unassigned_beams, self.unassigned.clone());
        Box::new(RestoreFloorRegionSecondaryBeams {
            region: self.region,
            beams: old_beams,
            unassigned: old_unassigned,
        })
    }

    fn label(&self) -> &str {
        "床領域小梁リスト変更の取り消し"
    }
}

impl EditCommand for SetFloorRegionSecondaryBeams {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        for sm in &self.beams {
            if let Some(error) = model
                .secondary_member(sm.id)
                .is_none()
                .then(|| duplicate_boundary_error(model, sm))
                .flatten()
            {
                return Box::new(error);
            }
            if let Some(reason) = secondary_offset_error(model, sm) {
                return Box::new(crate::RejectedEdit(reason));
            }
            if let Some(reason) =
                crate::refs::rc_secondary_section_error(model, sm.kind, sm.section)
            {
                return Box::new(crate::RejectedEdit(reason));
            }
        }
        let idx = self.region.index();
        if idx >= model.floor_regions.len() || model.floor_regions[idx].id != self.region {
            return Box::new(Noop);
        }
        if !self.beams.iter().all(|sm| {
            sm.kind == SecondaryMemberKind::Beam && model.secondary_member_axis(sm).is_some()
        }) {
            return Box::new(Noop);
        }
        let new_keys: HashSet<_> = self.beams.iter().map(|sm| sm.id).collect();
        if new_keys.len() != self.beams.len() {
            return Box::new(Noop);
        }
        if self
            .beams
            .iter()
            .any(|sm| beam_id_in_other_regions(model, sm.id, self.region))
        {
            return Box::new(Noop);
        }
        let old_beams = std::mem::replace(
            &mut model.floor_regions[idx].secondary_beams,
            self.beams.clone(),
        );
        let old_unassigned = model.unassigned_beams.clone();
        take_from_unassigned(&mut model.unassigned_beams, &new_keys);
        relocate_removed(&old_beams, &new_keys, &mut model.unassigned_beams);
        Box::new(RestoreFloorRegionSecondaryBeams {
            region: self.region,
            beams: old_beams,
            unassigned: old_unassigned,
        })
    }

    fn label(&self) -> &str {
        "床領域小梁リスト変更"
    }
}

/// 床領域内小梁の断面を変更する。
pub struct SetFloorRegionBeamSection {
    pub region: FloorRegionId,
    pub index: usize,
    pub section: Option<SectionId>,
}

/// 小梁・間柱の断面を部材 ID で変更する。`None` は割当解除。
pub struct SetSecondaryMemberSection {
    pub member: SecondaryMemberId,
    pub section: Option<SectionId>,
}

impl EditCommand for SetSecondaryMemberSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(member) = model.secondary_member(self.member) else {
            return Box::new(Noop);
        };
        if let Some(reason) =
            crate::refs::rc_secondary_section_error(model, member.kind, self.section)
        {
            return Box::new(crate::RejectedEdit(format!(
                "SecondaryMemberId({}): {reason}",
                self.member.0
            )));
        }
        if member.section == self.section {
            return Box::new(Noop);
        }
        let old = member.section;
        find_secondary_mut(model, self.member).unwrap().section = self.section;
        Box::new(Self {
            member: self.member,
            section: old,
        })
    }

    fn label(&self) -> &str {
        "二次部材の断面変更"
    }
}

impl EditCommand for SetFloorRegionBeamSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let ri = self.region.index();
        if ri >= model.floor_regions.len() || model.floor_regions[ri].id != self.region {
            return Box::new(Noop);
        }
        if self.index >= model.floor_regions[ri].secondary_beams.len() {
            return Box::new(Noop);
        }
        if let Some(reason) =
            crate::refs::rc_secondary_section_error(model, SecondaryMemberKind::Beam, self.section)
        {
            let id = model.floor_regions[ri].secondary_beams[self.index].id;
            return Box::new(crate::RejectedEdit(format!("{id:?}: {reason}")));
        }
        let old = model.floor_regions[ri].secondary_beams[self.index].section;
        model.floor_regions[ri].secondary_beams[self.index].section = self.section;
        Box::new(SetFloorRegionBeamSection {
            region: self.region,
            index: self.index,
            section: old,
        })
    }

    fn label(&self) -> &str {
        "床領域小梁断面変更"
    }
}

/// 壁領域の表示名変更。
pub struct SetWallRegionName {
    pub id: WallRegionId,
    pub name: String,
}

impl EditCommand for SetWallRegionName {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.wall_regions.len() || model.wall_regions[idx].id != self.id {
            return Box::new(Noop);
        }
        let old = std::mem::replace(&mut model.wall_regions[idx].name, self.name.clone());
        if old == self.name {
            return Box::new(Noop);
        }
        Box::new(SetWallRegionName {
            id: self.id,
            name: old,
        })
    }

    fn label(&self) -> &str {
        "壁領域名変更"
    }
}

/// 壁領域の間柱リスト（`posts`）を全置換する。
///
/// 新しいリストに無い旧所属は未割当へ移す。他領域との端点重複は Noop。
pub struct SetWallRegionPosts {
    pub region: WallRegionId,
    pub posts: Vec<SecondaryMember>,
}

struct RestoreWallRegionPosts {
    region: WallRegionId,
    posts: Vec<SecondaryMember>,
    unassigned: Vec<SecondaryMember>,
}

impl EditCommand for RestoreWallRegionPosts {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.region.index();
        if idx >= model.wall_regions.len() || model.wall_regions[idx].id != self.region {
            return Box::new(Noop);
        }
        let old_posts = std::mem::replace(&mut model.wall_regions[idx].posts, self.posts.clone());
        let old_unassigned =
            std::mem::replace(&mut model.unassigned_posts, self.unassigned.clone());
        Box::new(RestoreWallRegionPosts {
            region: self.region,
            posts: old_posts,
            unassigned: old_unassigned,
        })
    }

    fn label(&self) -> &str {
        "壁領域間柱リスト変更の取り消し"
    }
}

impl EditCommand for SetWallRegionPosts {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        for sm in &self.posts {
            if let Some(error) = model
                .secondary_member(sm.id)
                .is_none()
                .then(|| duplicate_boundary_error(model, sm))
                .flatten()
            {
                return Box::new(error);
            }
            if let Some(reason) = secondary_offset_error(model, sm) {
                return Box::new(crate::RejectedEdit(reason));
            }
            if let Some(reason) =
                crate::refs::rc_secondary_section_error(model, sm.kind, sm.section)
            {
                return Box::new(crate::RejectedEdit(reason));
            }
        }
        let idx = self.region.index();
        if idx >= model.wall_regions.len() || model.wall_regions[idx].id != self.region {
            return Box::new(Noop);
        }
        if !self.posts.iter().all(|sm| {
            sm.kind == SecondaryMemberKind::Post && model.secondary_member_axis(sm).is_some()
        }) {
            return Box::new(Noop);
        }
        let new_keys: HashSet<_> = self.posts.iter().map(|sm| sm.id).collect();
        if new_keys.len() != self.posts.len() {
            return Box::new(Noop);
        }
        if self
            .posts
            .iter()
            .any(|sm| post_id_in_other_regions(model, sm.id, self.region))
        {
            return Box::new(Noop);
        }
        let old_posts = std::mem::replace(&mut model.wall_regions[idx].posts, self.posts.clone());
        let old_unassigned = model.unassigned_posts.clone();
        take_from_unassigned(&mut model.unassigned_posts, &new_keys);
        relocate_removed(&old_posts, &new_keys, &mut model.unassigned_posts);
        Box::new(RestoreWallRegionPosts {
            region: self.region,
            posts: old_posts,
            unassigned: old_unassigned,
        })
    }

    fn label(&self) -> &str {
        "壁領域間柱リスト変更"
    }
}

/// 壁領域内間柱の断面を変更する。
pub struct SetWallRegionPostSection {
    pub region: WallRegionId,
    pub index: usize,
    pub section: Option<SectionId>,
}

impl EditCommand for SetWallRegionPostSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let ri = self.region.index();
        if ri >= model.wall_regions.len() || model.wall_regions[ri].id != self.region {
            return Box::new(Noop);
        }
        if self.index >= model.wall_regions[ri].posts.len() {
            return Box::new(Noop);
        }
        if let Some(reason) =
            crate::refs::rc_secondary_section_error(model, SecondaryMemberKind::Post, self.section)
        {
            let id = model.wall_regions[ri].posts[self.index].id;
            return Box::new(crate::RejectedEdit(format!("{id:?}: {reason}")));
        }
        let old = model.wall_regions[ri].posts[self.index].section;
        model.wall_regions[ri].posts[self.index].section = self.section;
        Box::new(SetWallRegionPostSection {
            region: self.region,
            index: self.index,
            section: old,
        })
    }

    fn label(&self) -> &str {
        "壁領域間柱断面変更"
    }
}

/// 間柱の端部負担率を変更する。安定 ID で対象を探し、負担率は端の並びで指定する。
pub struct SetPostGravityEndShares {
    pub member: SecondaryMemberId,
    pub shares: Option<[f64; 2]>,
}

impl SetPostGravityEndShares {
    /// 鉛直間柱の下端負担率から、部材の始端・終端順に割り当てる。
    pub fn from_lower_share(
        model: &Model,
        post: &SecondaryMember,
        lower_share: f64,
    ) -> Option<Self> {
        let lower = post.vertical_post_lower_end(model)?;
        let mut shares = [1.0 - lower_share; 2];
        shares[lower] = lower_share;
        Some(Self {
            member: post.id,
            shares: Some(shares),
        })
    }
}

impl EditCommand for SetPostGravityEndShares {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(post) = find_secondary_mut(model, self.member) else {
            return Box::new(Noop);
        };
        let old = std::mem::replace(&mut post.gravity_end_shares, self.shares);
        Box::new(Self {
            member: self.member,
            shares: old,
        })
    }

    fn label(&self) -> &str {
        "間柱端部負担率変更"
    }
}

/// 小梁の支持端の取付きを大梁の横補剛から除外する端を指定する。
pub struct SetSecondaryBeamLateralBracingExclusions {
    pub member: SecondaryMemberId,
    pub excluded: [bool; 2],
}

impl EditCommand for SetSecondaryBeamLateralBracingExclusions {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(beam) = find_secondary_mut(model, self.member)
            .filter(|member| member.kind == SecondaryMemberKind::Beam)
        else {
            return Box::new(Noop);
        };
        let old = beam.lateral_bracing_exclusions.unwrap_or_default();
        if old == self.excluded {
            return Box::new(Noop);
        }
        beam.lateral_bracing_exclusions = self
            .excluded
            .iter()
            .any(|&exclude| exclude)
            .then_some(self.excluded);
        Box::new(Self {
            member: self.member,
            excluded: old,
        })
    }

    fn label(&self) -> &str {
        "小梁支持端の横補剛変更"
    }
}

/// 二次部材（小梁・間柱）の端部支持条件を変更する。
///
/// 安定 ID で対象を探し、床領域内・壁領域内・未割当のいずれにあっても設定する。
/// 支持端は現在の端部座標から支持部材アンカーへ再解決し、自由端は片持ちへ変換する
/// （片持ちへの読み替えは、利用者が自由端を指定したときだけ行う）。同じ条件の場合は
/// Noop。
pub struct SetSecondaryMemberEndSupport {
    pub member: SecondaryMemberId,
    pub end_support: [EndSupport; 2],
}

pub(crate) fn find_secondary_mut(
    model: &mut Model,
    id: SecondaryMemberId,
) -> Option<&mut SecondaryMember> {
    if let Some(sm) = model.unassigned_beams.iter_mut().find(|sm| sm.id == id) {
        return Some(sm);
    }
    if let Some(sm) = model.unassigned_posts.iter_mut().find(|sm| sm.id == id) {
        return Some(sm);
    }
    for region in &mut model.floor_regions {
        if let Some(sm) = region.secondary_beams.iter_mut().find(|sm| sm.id == id) {
            return Some(sm);
        }
    }
    for region in &mut model.wall_regions {
        if let Some(sm) = region.posts.iter_mut().find(|sm| sm.id == id) {
            return Some(sm);
        }
    }
    None
}

impl EditCommand for SetSecondaryMemberEndSupport {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let new_supported = [
            self.end_support[0] == EndSupport::Supported,
            self.end_support[1] == EndSupport::Supported,
        ];
        let Some(sm) = model.secondary_member(self.member) else {
            return Box::new(Noop);
        };
        let old_ends = sm.ends;
        let kind = sm.kind;
        if old_ends.resolved_support() == Some(self.end_support) {
            return Box::new(Noop);
        }
        let Some((a, b)) = model.secondary_member_end_points(sm) else {
            return Box::new(Noop);
        };
        let ends = model.secondary_ends_from_coords(self.member, kind, [a, b], new_supported);
        let mut candidate = SecondaryMember {
            display_local_axis: sm.display_local_axis,
            id: self.member,
            end_offsets_mm: sm.end_offsets_mm,
            gravity_end_shares: sm.gravity_end_shares,
            lateral_bracing_exclusions: sm.lateral_bracing_exclusions,
            post_distances: None,
            kind,
            ends,
            section: sm.section,
            name: sm.name.clone(),
        };
        if let Some((start, _)) = model.secondary_member_end_points(&candidate) {
            if sepika_core::geom::vec3::dist(start, b) < sepika_core::geom::vec3::dist(start, a) {
                candidate.display_local_axis = Some(model.secondary_display_axis(sm));
                candidate.reverse_end_attributes();
            }
        }
        if let Some(reason) = secondary_offset_error(model, &candidate) {
            return Box::new(crate::RejectedEdit(reason));
        }
        if !secondary_ends_ok(model, &candidate) {
            return Box::new(Noop);
        }
        ApplySecondaryAction {
            action: SecondaryAction::SetEnds(self.member, candidate),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "二次部材の端部支持条件変更"
    }
}

/// 支持端が親領域（作業範囲）の内部または境界上にあるか。
///
/// 対象は [`SecondaryMemberEnds::Supported`] の 2 端と [`SecondaryMemberEnds::Cantilever`] の
/// 支持端で、支持端を持たない [`SecondaryMemberEnds::Detached`] は `false`。片持ちの
/// 自由端は親領域の内外を判定しない。
pub(crate) fn support_ends_in_parent(
    model: &Model,
    parent: SecondaryParent,
    ends: &SecondaryMemberEnds,
) -> bool {
    match ends {
        SecondaryMemberEnds::Supported([a, b]) => {
            let (Some(p0), Some(p1)) = (model.anchor_point(*a), model.anchor_point(*b)) else {
                return false;
            };
            parent.contains_point(model, p0) && parent.contains_point(model, p1)
        }
        SecondaryMemberEnds::Cantilever { support, .. } => model
            .anchor_point(*support)
            .is_some_and(|p| parent.contains_point(model, p)),
        SecondaryMemberEnds::Detached(_) => false,
    }
}

/// 安定 ID で二次部材が属する親領域。どの領域にも属さなければ
/// [`SecondaryParent::Unassigned`]。
pub(crate) fn secondary_parent_of(model: &Model, id: SecondaryMemberId) -> SecondaryParent {
    if let Some(region) = model.floor_region_of_beam(id) {
        return SecondaryParent::Floor(region.id);
    }
    if let Some(region) = model
        .wall_regions
        .iter()
        .find(|r| r.posts.iter().any(|sm| sm.id == id))
    {
        return SecondaryParent::Wall(region.id);
    }
    SecondaryParent::Unassigned
}

/// 取付き位置表現が `Model::validate` を通るか。`Detached`（支持未解決）は配置を
/// 拒否する対象なので常に不適とする。
pub(crate) fn secondary_ends_ok(model: &Model, candidate: &SecondaryMember) -> bool {
    if matches!(candidate.ends, SecondaryMemberEnds::Detached(_)) {
        return false;
    }
    if !candidate
        .ends
        .anchors()
        .iter()
        .all(|a| model.support_member_axis(a.support).is_some())
    {
        return false;
    }
    let mut all: Vec<&SecondaryMember> = model
        .beams()
        .chain(model.posts())
        .filter(|sm| sm.id != candidate.id)
        .collect();
    all.push(candidate);
    sepika_core::model::validate_secondary_members(&all).is_ok()
}

/// 二次部材を 1 本追加する。端部は支持部材アンカーで与える。
///
/// 親領域（[`SecondaryParent`]）へ追加したうえで割当領域を再構築する。境界が
/// 変わって参照先を失った囲まれた版は取り除かれ、新領域は未設定になる。
/// 追加・再構築・版の除去は 1 つの Undo 単位で、取り消すと適用前へ戻る。
/// 支持が決まらない端（[`SecondaryMemberEnds::Detached`]）、種別に合わない親、
/// 支持端が親領域の内側・境界上にない場合は Noop とし、片持ちへの読み替えはしない。
pub struct PlaceSecondaryMember {
    pub post_distances: Option<[sepika_core::model::PostDistance; 2]>,
    pub parent: SecondaryParent,
    pub kind: SecondaryMemberKind,
    pub ends: SecondaryMemberEnds,
    pub section: Option<SectionId>,
    pub name: String,
}

impl EditCommand for PlaceSecondaryMember {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Some(reason) =
            crate::refs::rc_secondary_section_error(model, self.kind, self.section)
        {
            return Box::new(crate::RejectedEdit(reason));
        }
        if !self.parent.accepts(self.kind) {
            return Box::new(Noop);
        }
        let candidate = SecondaryMember {
            display_local_axis: None,
            id: SecondaryMemberId(u32::MAX),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: self.post_distances,
            lateral_bracing_exclusions: None,
            kind: self.kind,
            ends: self.ends,
            section: self.section,
            name: self.name.clone(),
        };
        if !secondary_ends_ok(model, &candidate)
            || !support_ends_in_parent(model, self.parent, &self.ends)
        {
            return Box::new(Noop);
        }
        if let Some(error) = duplicate_boundary_error(model, &candidate) {
            return Box::new(error);
        }
        let snapshot = snapshot_secondary(model);
        let id = model.alloc_secondary_member_id();
        let action = SecondaryAction::Place {
            parent: self.parent,
            member: SecondaryMember { id, ..candidate },
        };
        if !apply_secondary_action(model, &action) {
            return Box::new(Noop);
        }
        let report = model.rebuild_assignment_regions_dropping_orphan_plates();
        if let Some(reason) = report.floor.rejection.or(report.wall.rejection) {
            restore_secondary(model, snapshot);
            return Box::new(crate::RejectedEdit(reason));
        }
        Box::new(RestoreSecondarySnapshot {
            snapshot,
            redo: action,
        })
    }

    fn label(&self) -> &str {
        "二次部材配置"
    }
}

/// 安定 ID で二次部材を 1 本削除する。割当領域を再構築し、参照先を失った版を
/// 取り除くまでを 1 つの Undo 単位に含める。
pub struct DeleteSecondaryMember {
    pub member: SecondaryMemberId,
}

impl EditCommand for DeleteSecondaryMember {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if model.secondary_member(self.member).is_none() {
            return Box::new(Noop);
        }
        ApplySecondaryAction {
            action: SecondaryAction::Delete(self.member),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "二次部材削除"
    }
}

/// 安定 ID で二次部材の両端（取付き位置）を置き換える。
///
/// 端の移動は `ends` の差し替えで表す。取付き位置表現が不正、支持が決まらない端
/// （[`SecondaryMemberEnds::Detached`]）、または移動先の支持端が現在の所属領域の内側・
/// 境界上にない場合は Noop。配置と同様に割当領域を再構築する。
pub struct SetSecondaryMemberEnds {
    pub member: SecondaryMemberId,
    pub ends: SecondaryMemberEnds,
}

impl EditCommand for SetSecondaryMemberEnds {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(sm) = model.secondary_member(self.member) else {
            return Box::new(Noop);
        };
        if sm.ends == self.ends {
            return Box::new(Noop);
        }
        let candidate = SecondaryMember {
            id: self.member,
            display_local_axis: sm.display_local_axis,
            end_offsets_mm: sm.end_offsets_mm,
            gravity_end_shares: sm.gravity_end_shares,
            lateral_bracing_exclusions: sm.lateral_bracing_exclusions,
            post_distances: None,
            kind: sm.kind,
            ends: self.ends,
            section: sm.section,
            name: sm.name.clone(),
        };
        let parent = secondary_parent_of(model, self.member);
        if let Some(reason) = secondary_offset_error(model, &candidate) {
            return Box::new(crate::RejectedEdit(reason));
        }
        if !secondary_ends_ok(model, &candidate)
            || !support_ends_in_parent(model, parent, &self.ends)
        {
            return Box::new(Noop);
        }
        ApplySecondaryAction {
            action: SecondaryAction::SetEnds(self.member, candidate),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "二次部材の端部移動"
    }
}

/// 二次部材の配置・削除・端部移動のうち、再適用（redo）で繰り返す操作。
#[derive(Clone)]
enum SecondaryAction {
    Place {
        parent: SecondaryParent,
        member: SecondaryMember,
    },
    Delete(SecondaryMemberId),
    SetEnds(SecondaryMemberId, SecondaryMember),
}

/// 割当領域の再構築と孤児版の除去で変化するモデル部分（undo 用）。
#[derive(Clone)]
struct SecondarySnapshot {
    layouts: Vec<sepika_core::model::BeamLayout>,
    weight_assignments: Vec<sepika_core::model::WeightAssignment>,
    secondary_line_weights: Vec<sepika_core::model::SecondaryLineWeight>,
    post_design_inputs: Vec<sepika_core::model::PostDesignInput>,
    floor_regions: Vec<sepika_core::model::FloorRegion>,
    wall_regions: Vec<sepika_core::model::WallRegion>,
    unassigned_beams: Vec<SecondaryMember>,
    unassigned_posts: Vec<SecondaryMember>,
    floor_assignment_regions: sepika_core::model::FloorPlateAssignmentRegions,
    wall_assignment_regions: sepika_core::model::WallPlateAssignmentRegions,
    slabs: Vec<sepika_core::model::Slab>,
    wall_plates: Vec<sepika_core::model::WallPlate>,
    next_secondary_member_id: u32,
}

fn snapshot_secondary(model: &Model) -> SecondarySnapshot {
    SecondarySnapshot {
        layouts: model.beam_layouts.clone(),
        weight_assignments: model.weight_settings.assignments.clone(),
        secondary_line_weights: model.secondary_line_weights.clone(),
        post_design_inputs: model.post_design_inputs.clone(),
        floor_regions: model.floor_regions.clone(),
        wall_regions: model.wall_regions.clone(),
        unassigned_beams: model.unassigned_beams.clone(),
        unassigned_posts: model.unassigned_posts.clone(),
        floor_assignment_regions: model.floor_assignment_regions.clone(),
        wall_assignment_regions: model.wall_assignment_regions.clone(),
        slabs: model.slabs.clone(),
        wall_plates: model.wall_plates.clone(),
        next_secondary_member_id: model.next_secondary_member_id,
    }
}

fn restore_secondary(model: &mut Model, snapshot: SecondarySnapshot) {
    model.beam_layouts = snapshot.layouts;
    model.weight_settings.assignments = snapshot.weight_assignments;
    model.secondary_line_weights = snapshot.secondary_line_weights;
    model.post_design_inputs = snapshot.post_design_inputs;
    model.floor_regions = snapshot.floor_regions;
    model.wall_regions = snapshot.wall_regions;
    model.unassigned_beams = snapshot.unassigned_beams;
    model.unassigned_posts = snapshot.unassigned_posts;
    model.floor_assignment_regions = snapshot.floor_assignment_regions;
    model.wall_assignment_regions = snapshot.wall_assignment_regions;
    model.slabs = snapshot.slabs;
    model.wall_plates = snapshot.wall_plates;
    model.next_secondary_member_id = snapshot.next_secondary_member_id;
}

fn remove_secondary(model: &mut Model, id: SecondaryMemberId) -> bool {
    model
        .weight_settings
        .assignments
        .retain(|a| a.scope.target() != Some(sepika_core::model::SupportMemberId::Secondary(id)));
    model.secondary_line_weights.retain(|i| i.member != id);
    model.post_design_inputs.retain(|i| i.member != id);
    if let Some(pos) = model.unassigned_beams.iter().position(|sm| sm.id == id) {
        model.unassigned_beams.remove(pos);
        return true;
    }
    if let Some(pos) = model.unassigned_posts.iter().position(|sm| sm.id == id) {
        model.unassigned_posts.remove(pos);
        return true;
    }
    for region in &mut model.floor_regions {
        if let Some(pos) = region.secondary_beams.iter().position(|sm| sm.id == id) {
            region.secondary_beams.remove(pos);
            return true;
        }
    }
    for region in &mut model.wall_regions {
        if let Some(pos) = region.posts.iter().position(|sm| sm.id == id) {
            region.posts.remove(pos);
            return true;
        }
    }
    false
}

fn apply_secondary_action(model: &mut Model, action: &SecondaryAction) -> bool {
    if let SecondaryAction::Delete(id) | SecondaryAction::SetEnds(id, _) = action {
        if model.slabs.iter().any(|s| {
            s.plate.datum
                == sepika_core::model::SlabDatum::Beam(
                    sepika_core::model::SupportMemberId::Secondary(*id),
                )
        }) {
            return false;
        }
        if matches!(action, SecondaryAction::Delete(_))
            && model.beam_layouts.iter().any(|g| {
                g.supports()
                    .any(|s| s == sepika_core::model::SupportMemberId::Secondary(*id))
            })
        {
            return false;
        }
        crate::beam_layout::release(model, *id, false);
    }
    match action {
        SecondaryAction::Place { parent, member } => {
            let id = member.id;
            if model.secondary_member(id).is_some() {
                return false;
            }
            let member = member.clone();
            let applied = match parent {
                SecondaryParent::Floor(region) => {
                    let idx = region.index();
                    match model.floor_regions.get_mut(idx) {
                        Some(r) if r.id == *region => {
                            r.secondary_beams.push(member);
                            true
                        }
                        _ => false,
                    }
                }
                SecondaryParent::Wall(region) => {
                    let idx = region.index();
                    match model.wall_regions.get_mut(idx) {
                        Some(r) if r.id == *region => {
                            r.posts.push(member);
                            true
                        }
                        _ => false,
                    }
                }
                SecondaryParent::Unassigned => {
                    if member.kind == SecondaryMemberKind::Beam {
                        model.unassigned_beams.push(member);
                    } else {
                        model.unassigned_posts.push(member);
                    }
                    true
                }
            };
            if applied {
                model.next_secondary_member_id =
                    model.next_secondary_member_id.max(id.0.saturating_add(1));
            }
            applied
        }
        SecondaryAction::Delete(id) => remove_secondary(model, *id),
        SecondaryAction::SetEnds(id, member) => match find_secondary_mut(model, *id) {
            Some(sm) => {
                sm.ends = member.ends;
                sm.post_distances = member.post_distances;
                sm.end_offsets_mm = member.end_offsets_mm;
                sm.display_local_axis = member.display_local_axis;
                sm.gravity_end_shares = member.gravity_end_shares;
                sm.lateral_bracing_exclusions = member.lateral_bracing_exclusions;
                true
            }
            None => false,
        },
    }
}

/// [`SecondarySnapshot`] を復元し、redo で操作を再適用できるようにする逆操作。
struct RestoreSecondarySnapshot {
    snapshot: SecondarySnapshot,
    redo: SecondaryAction,
}

impl EditCommand for RestoreSecondarySnapshot {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        restore_secondary(model, self.snapshot.clone());
        Box::new(ApplySecondaryAction {
            action: self.redo.clone(),
        })
    }

    fn label(&self) -> &str {
        "二次部材編集の取り消し"
    }
}

/// 二次部材操作と割当領域の再構築を実行し、復元用の逆操作を返す。
struct ApplySecondaryAction {
    action: SecondaryAction,
}

impl EditCommand for ApplySecondaryAction {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let snapshot = snapshot_secondary(model);
        if !apply_secondary_action(model, &self.action) {
            return Box::new(Noop);
        }
        let report = model.rebuild_assignment_regions_dropping_orphan_plates();
        if let Some(reason) = report.floor.rejection.or(report.wall.rejection) {
            restore_secondary(model, snapshot);
            return Box::new(crate::RejectedEdit(reason));
        }
        Box::new(RestoreSecondarySnapshot {
            snapshot,
            redo: self.action.clone(),
        })
    }

    fn label(&self) -> &str {
        "二次部材編集の再適用"
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::{ElemId, FloorRegionId, NodeId, WallRegionId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, FloorRegion, ForceRegime, LocalAxis, Node,
        SecondaryMemberAnchor, SlabPlate, SupportMemberId, WallRegion,
    };

    /// 4 辺を柱・梁で囲んだ 1 壁領域のモデル（XY ではなく XZ 面内）。
    fn wall_model() -> Model {
        let mut model = Model::default();
        for (i, (x, z)) in [(0.0, 0.0), (4000.0, 0.0), (4000.0, 3000.0), (0.0, 3000.0)]
            .into_iter()
            .enumerate()
        {
            model.nodes.push(node(i as u32, [x, 0.0, z]));
        }
        for (i, (a, b)) in [(0u32, 3u32), (1, 2), (3, 2), (0, 1)]
            .into_iter()
            .enumerate()
        {
            model.elements.push(beam(i as u32, a, b));
        }
        model.wall_regions.push(WallRegion::new(
            WallRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        ));
        model
    }

    fn node(id: u32, coord: [f64; 3]) -> Node {
        Node {
            id: NodeId(id),
            coord,
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    fn beam(id: u32, a: u32, b: u32) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    fn anchor(elem: u32, position: f64) -> SecondaryMemberAnchor {
        SecondaryMemberAnchor {
            support: SupportMemberId::Primary(ElemId(elem)),
            position,
        }
    }

    /// 4 辺を大梁で囲んだ 1 床領域のモデル。割当領域は 1 面。
    fn square_model() -> Model {
        let mut model = Model::default();
        for (i, (x, y)) in [(0.0, 0.0), (4000.0, 0.0), (4000.0, 4000.0), (0.0, 4000.0)]
            .into_iter()
            .enumerate()
        {
            model.nodes.push(node(i as u32, [x, y, 0.0]));
        }
        for (i, (a, b)) in [(0u32, 1u32), (1, 2), (2, 3), (3, 0)]
            .into_iter()
            .enumerate()
        {
            model.elements.push(beam(i as u32, a, b));
        }
        model.floor_regions.push(FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        ));
        model.rebuild_floor_assignment_regions();
        model
    }

    fn place_beam(model: &mut Model, undo: &mut crate::UndoStack) -> bool {
        undo.run(
            model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Floor(FloorRegionId(0)),
                kind: SecondaryMemberKind::Beam,
                ends: SecondaryMemberEnds::Supported([anchor(0, 0.5), anchor(2, 0.5)]),
                section: None,
                name: "J0".into(),
            }),
        )
    }

    #[test]
    fn 床領域へ小梁を配置すると割当領域が分割される() {
        let mut model = square_model();
        let mut undo = crate::UndoStack::new();
        assert_eq!(model.floor_assignment_regions.regions.len(), 1);

        assert!(place_beam(&mut model, &mut undo));
        assert_eq!(model.beams().count(), 1);
        assert_eq!(model.beams().next().unwrap().id, SecondaryMemberId(0));
        assert_eq!(
            model.floor_assignment_regions.regions.len(),
            2,
            "小梁で 2 面"
        );
        assert!(model
            .floor_assignment_regions
            .regions
            .iter()
            .all(|r| r.assignment.is_unset()));
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        undo.undo(&mut model);
        assert_eq!(model.beams().count(), 0);
        assert_eq!(model.floor_assignment_regions.regions.len(), 1);
        assert!(model.validate().is_ok());

        undo.redo(&mut model);
        assert_eq!(model.beams().count(), 1);
        assert_eq!(
            model.beams().next().unwrap().id,
            SecondaryMemberId(0),
            "redo でも同じ安定 ID"
        );
        assert!(model.validate().is_ok());
    }

    #[test]
    fn 支持が決まらない配置は拒否する() {
        let mut model = square_model();
        let mut undo = crate::UndoStack::new();
        let applied = undo.run(
            &mut model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Floor(FloorRegionId(0)),
                kind: SecondaryMemberKind::Beam,
                ends: SecondaryMemberEnds::Detached([[0.0, 0.0, 0.0], [4000.0, 4000.0, 0.0]]),
                section: None,
                name: String::new(),
            }),
        );
        assert!(!applied, "Detached への読み替えはしない");
        assert_eq!(model.beams().count(), 0);
    }

    #[test]
    fn 存在しない支持部材を指す配置は拒否する() {
        let mut model = square_model();
        let mut undo = crate::UndoStack::new();
        let applied = undo.run(
            &mut model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Floor(FloorRegionId(0)),
                kind: SecondaryMemberKind::Beam,
                ends: SecondaryMemberEnds::Supported([anchor(99, 0.5), anchor(2, 0.5)]),
                section: None,
                name: String::new(),
            }),
        );
        assert!(!applied);
        assert_eq!(model.beams().count(), 0);
    }

    #[test]
    fn 版あり領域の分割で版が除去され新領域は未設定() {
        let mut model = square_model();
        let slab = model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
                SlabPlate::default(),
            )
            .expect("1 面へ割当");
        assert_eq!(model.slabs.len(), 1);

        let mut undo = crate::UndoStack::new();
        assert!(place_beam(&mut model, &mut undo));
        assert_eq!(model.slabs.len(), 0, "参照先を失った囲まれた床板は取り除く");
        assert!(model
            .floor_assignment_regions
            .regions
            .iter()
            .all(|r| r.assignment.is_unset()));
        assert!(model.unset_plate_assignment_regions().0.len() == 2);
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        undo.undo(&mut model);
        assert_eq!(model.slabs.len(), 1, "undo で版が戻る");
        assert!(model.slab_assignment_region(slab).is_some());
        assert!(model.beams().count() == 0);
        assert!(model.validate().is_ok());
    }

    #[test]
    fn 二次部材の削除で領域が統合される() {
        let mut model = square_model();
        let mut undo = crate::UndoStack::new();
        assert!(place_beam(&mut model, &mut undo));
        let id = model.beams().next().unwrap().id;

        assert!(undo.run(&mut model, Box::new(DeleteSecondaryMember { member: id })));
        assert_eq!(model.beams().count(), 0);
        assert_eq!(model.floor_assignment_regions.regions.len(), 1);
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    #[test]
    fn 二次部材の端部を移動すると割当領域が再構築される() {
        let mut model = square_model();
        let mut undo = crate::UndoStack::new();
        assert!(place_beam(&mut model, &mut undo));
        let id = model.beams().next().unwrap().id;

        let ends = SecondaryMemberEnds::Supported([anchor(0, 0.25), anchor(2, 0.5)]);
        assert!(undo.run(
            &mut model,
            Box::new(SetSecondaryMemberEnds { member: id, ends })
        ));
        assert_eq!(model.beams().next().unwrap().ends, ends);
        assert_eq!(model.floor_assignment_regions.regions.len(), 2);
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    /// 床領域の外側に、アンカー先になるだけの大梁を 1 本足す。
    fn add_outside_floor_beam(model: &mut Model) {
        let base = model.nodes.len() as u32;
        model.nodes.push(node(base, [-4000.0, 0.0, 0.0]));
        model.nodes.push(node(base + 1, [-4000.0, 4000.0, 0.0]));
        model.elements.push(beam(base, base, base + 1));
    }

    #[test]
    fn 親領域外の支持部材へアンカーした配置は拒否する() {
        let mut model = square_model();
        add_outside_floor_beam(&mut model);
        let mut undo = crate::UndoStack::new();
        let applied = undo.run(
            &mut model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Floor(FloorRegionId(0)),
                kind: SecondaryMemberKind::Beam,
                ends: SecondaryMemberEnds::Supported([anchor(4, 0.5), anchor(0, 0.5)]),
                section: None,
                name: "J-out".into(),
            }),
        );
        assert!(!applied, "支持端が親領域の外にある配置は拒否する");
        assert_eq!(model.beams().count(), 0);
    }

    #[test]
    fn 親領域内の支持部材へアンカーした配置は成功する() {
        let mut model = square_model();
        let mut undo = crate::UndoStack::new();
        assert!(place_beam(&mut model, &mut undo));
        let j0 = model.beams().next().unwrap().id;

        let applied = undo.run(
            &mut model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Floor(FloorRegionId(0)),
                kind: SecondaryMemberKind::Beam,
                ends: SecondaryMemberEnds::Supported([
                    SecondaryMemberAnchor {
                        support: SupportMemberId::Secondary(j0),
                        position: 0.5,
                    },
                    anchor(1, 0.5),
                ]),
                section: None,
                name: "J1".into(),
            }),
        );
        assert!(applied, "支持端が親領域の内側にある配置は成功する");
        assert_eq!(model.beams().count(), 2);
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    #[test]
    fn 親領域外へ支持端を動かす端部移動は拒否する() {
        let mut model = square_model();
        let mut undo = crate::UndoStack::new();
        assert!(place_beam(&mut model, &mut undo));
        let id = model.beams().next().unwrap().id;
        let before = model.beams().next().unwrap().ends;

        add_outside_floor_beam(&mut model);
        let moved = SecondaryMemberEnds::Supported([anchor(4, 0.5), anchor(2, 0.5)]);
        let applied = undo.run(
            &mut model,
            Box::new(SetSecondaryMemberEnds {
                member: id,
                ends: moved,
            }),
        );
        assert!(!applied, "所属床領域の外へ支持端を動かす端部移動は拒否する");
        assert_eq!(model.beams().next().unwrap().ends, before);
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    #[test]
    fn 壁領域外の支持部材へアンカーした間柱配置は拒否する() {
        let mut model = wall_model();
        let base = model.nodes.len() as u32;
        model.nodes.push(node(base, [-4000.0, 0.0, 0.0]));
        model.nodes.push(node(base + 1, [-4000.0, 0.0, 3000.0]));
        model.elements.push(beam(base, base, base + 1));
        let mut undo = crate::UndoStack::new();
        let applied = undo.run(
            &mut model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Wall(WallRegionId(0)),
                kind: SecondaryMemberKind::Post,
                ends: SecondaryMemberEnds::Supported([anchor(base, 0.5), anchor(3, 0.5)]),
                section: None,
                name: "P-out".into(),
            }),
        );
        assert!(!applied, "支持端が壁領域の外にある配置は拒否する");
        assert_eq!(model.posts().count(), 0);
    }

    #[test]
    fn 壁領域内の支持部材へアンカーした間柱配置は成功する() {
        let mut model = wall_model();
        let mut undo = crate::UndoStack::new();
        let applied = undo.run(
            &mut model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Wall(WallRegionId(0)),
                kind: SecondaryMemberKind::Post,
                ends: SecondaryMemberEnds::Supported([anchor(3, 0.5), anchor(2, 0.5)]),
                section: None,
                name: "P-in".into(),
            }),
        );
        assert!(applied, "支持端が壁領域の内側・境界上にある配置は成功する");
        assert_eq!(model.posts().count(), 1);
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    #[test]
    fn 片持ち間柱は自由端が解決できなくても支持端が親領域にあれば配置できる() {
        let mut model = wall_model();
        model.elements.retain(|e| e.id != ElemId(1));
        let mut undo = crate::UndoStack::new();
        let applied = undo.run(
            &mut model,
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: SecondaryParent::Wall(WallRegionId(0)),
                kind: SecondaryMemberKind::Post,
                ends: SecondaryMemberEnds::Cantilever {
                    support: SecondaryMemberAnchor {
                        support: SupportMemberId::Primary(ElemId(0)),
                        position: 0.5,
                    },
                    free_end_vector: [1000.0, 0.0],
                },
                section: None,
                name: "Pc".into(),
            }),
        );
        assert!(applied, "支持端が壁領域の境界上なら配置できる");
        assert_eq!(model.posts().count(), 1);
        let post = model.posts().next().expect("配置した間柱");
        assert!(
            model.secondary_member_end_points(post).is_none(),
            "構面が一意に決まらず自由端は解決できない"
        );
    }

    #[test]
    fn 大梁削除で孤児化した床板は取り除かれvalidateが通る() {
        let mut model = square_model();
        let slab = model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
                SlabPlate::default(),
            )
            .expect("1 面へ割当");
        assert_eq!(model.slabs.len(), 1);
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        let mut undo = crate::UndoStack::new();
        assert!(undo.run(&mut model, Box::new(crate::DeleteMember { id: ElemId(0) })));
        assert_eq!(model.slabs.len(), 0, "参照先を失った囲まれた床板は取り除く");
        assert!(model.floor_assignment_regions.regions.is_empty());
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        undo.undo(&mut model);
        assert_eq!(model.slabs.len(), 1, "undo で版が戻る");
        assert!(model.slab_assignment_region(slab).is_some());
        assert_eq!(model.elements.len(), 4, "undo で大梁が戻る");
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        undo.redo(&mut model);
        assert_eq!(model.slabs.len(), 0);
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }
}

/// 断面符号共通の小梁接合条件を設定・解除する。逆操作は変更前の条件を復元する。
pub struct SetSecondaryBeamBolts {
    pub symbol: String,
    pub input: Option<sepika_core::model::SecondaryBeamBoltConnection>,
}

impl EditCommand for SetSecondaryBeamBolts {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = model.secondary_beam_bolts.get(&self.symbol).cloned();
        if old == self.input {
            return Box::new(Noop);
        }
        if let Some(input) = &self.input {
            model
                .secondary_beam_bolts
                .insert(self.symbol.clone(), input.clone());
        } else {
            model.secondary_beam_bolts.remove(&self.symbol);
        }
        Box::new(Self {
            symbol: self.symbol.clone(),
            input: old,
        })
    }
    fn label(&self) -> &str {
        "断面符号の小梁端部ボルト接合条件"
    }
}

/// 間柱の独立検定条件を設定・解除する。逆操作は変更前の条件を復元する。
pub struct SetPostDesignInput {
    pub member: SecondaryMemberId,
    pub input: Option<sepika_core::model::PostDesignInput>,
}

impl SetPostDesignInput {
    /// 集中荷重は中央、等分布荷重は全長で初期化する。材軸未解決時の仮の長さは 3000 mm。
    pub fn initial_lateral_load(
        model: &Model,
        post: &SecondaryMember,
        point: bool,
    ) -> MemberLoadKind {
        let span_mm = model
            .secondary_member_axis(post)
            .map(|(_, _, l)| l)
            .unwrap_or(3000.0);
        if point {
            MemberLoadKind::Point {
                a: span_mm / 2.0,
                p: 0.0,
            }
        } else {
            MemberLoadKind::Distributed {
                a: 0.0,
                b: span_mm,
                w1: 0.0,
                w2: 0.0,
            }
        }
    }
}

impl EditCommand for SetPostDesignInput {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if !model.posts().any(|p| p.id == self.member)
            || self.input.as_ref().is_some_and(|i| i.member != self.member)
        {
            return Box::new(Noop);
        }
        let old = model
            .post_design_inputs
            .iter()
            .find(|i| i.member == self.member)
            .cloned();
        if old == self.input {
            return Box::new(Noop);
        }
        model.post_design_inputs.retain(|i| i.member != self.member);
        if let Some(input) = &self.input {
            model.post_design_inputs.push(input.clone());
        }
        Box::new(Self {
            member: self.member,
            input: old,
        })
    }
    fn label(&self) -> &str {
        "間柱の独立検定条件"
    }
}

#[cfg(test)]
mod post_design_tests {
    use super::*;
    use crate::{AddCombination, AddLoadCase, DeleteCombination, DeleteLoadCase};
    use sepika_core::model::{LoadCombination, MemberLoadKind, PostDesignInput, PostLateralLoad};
    #[test]
    fn 間柱の局部横荷重は実長で初期化し未解決時のみ仮の長さを使う() {
        let model = Model::default();
        let mut post = SecondaryMember {
            kind: SecondaryMemberKind::Post,
            ..Default::default()
        };
        assert!(matches!(
            SetPostDesignInput::initial_lateral_load(&model, &post, false),
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 3000.0,
                w1: 0.0,
                w2: 0.0
            }
        ));
        post.ends = SecondaryMemberEnds::Detached([[0.0; 3], [0.0, 0.0, 4200.0]]);
        assert!(matches!(
            SetPostDesignInput::initial_lateral_load(&model, &post, true),
            MemberLoadKind::Point { a: 2100.0, p: 0.0 }
        ));
    }

    #[test]
    fn selected_combination_and_term_survive_deletion_and_undo() {
        let mut m = Model::default();
        m.post_design_inputs.push(PostDesignInput {
            member: SecondaryMemberId(0),
            combinations: vec![(1, true)],
            ..Default::default()
        });
        for name in ["A", "B", "C"] {
            AddCombination {
                combo: LoadCombination {
                    id: sepika_core::ids::LoadCombinationId(0),
                    display_only: false,
                    name: name.into(),
                    terms: Vec::new(),
                },
            }
            .apply(&mut m);
        }
        let undo = DeleteCombination { index: 0 }.apply(&mut m);
        assert_eq!(m.post_design_inputs[0].combinations, vec![(0, true)]);
        assert_eq!(m.combinations[0].name, "B");
        let redo = undo.apply(&mut m);
        assert_eq!(m.post_design_inputs[0].combinations, vec![(1, true)]);
        assert_eq!(m.combinations[1].name, "B");
        redo.apply(&mut m);
        let undo = DeleteCombination { index: 0 }.apply(&mut m);
        assert!(m.post_design_inputs[0].combinations.is_empty());
        undo.apply(&mut m);
        assert_eq!(m.post_design_inputs[0].combinations, vec![(0, true)]);
    }
    #[test]
    fn referenced_case_is_guarded_and_other_case_deletion_shifts_local_load() {
        let mut m = Model::default();
        for name in ["A", "B", "C"] {
            AddLoadCase { name: name.into() }.apply(&mut m);
        }
        m.post_design_inputs.push(PostDesignInput {
            member: SecondaryMemberId(0),
            lateral_loads: vec![PostLateralLoad {
                case: LoadCaseId(1),
                direction: [1.0, 0.0],
                load: MemberLoadKind::Point { a: 100.0, p: 500.0 },
            }],
            ..Default::default()
        });
        assert!(DeleteLoadCase { id: LoadCaseId(1) }.apply(&mut m).is_noop());
        let undo = DeleteLoadCase { id: LoadCaseId(0) }.apply(&mut m);
        assert_eq!(m.post_design_inputs[0].lateral_loads[0].case, LoadCaseId(0));
        assert_eq!(m.load_cases[0].name, "B");
        undo.apply(&mut m);
        assert_eq!(m.post_design_inputs[0].lateral_loads[0].case, LoadCaseId(1));
        assert_eq!(m.load_cases[1].name, "B");
    }
    #[test]
    fn deleting_post_removes_local_conditions_and_undo_redo_preserves_case_references() {
        mod fixture {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-core/tests/support/steel_secondary_post_model.rs"
            ));
        }
        for unassigned in [false, true] {
            let mut m = fixture::steel_post_model();
            m.combinations.clear();
            m.post_design_inputs[0].combinations.clear();
            if unassigned {
                let post = m.wall_regions[0].posts.pop().unwrap();
                m.unassigned_posts.push(post);
            }
            let old = m.post_design_inputs.clone();
            let mut history = crate::UndoStack::new();
            assert!(DeleteLoadCase { id: LoadCaseId(0) }.apply(&mut m).is_noop());
            let command: Box<dyn EditCommand> = if unassigned {
                Box::new(DeleteUnassignedPost { index: 0 })
            } else {
                Box::new(DeleteSecondaryMember {
                    member: SecondaryMemberId(0),
                })
            };
            assert!(history.run(&mut m, command));
            assert!(m.post_design_inputs.is_empty());
            assert!(history.run(&mut m, Box::new(DeleteLoadCase { id: LoadCaseId(0) })));
            history.undo(&mut m);
            history.undo(&mut m);
            assert_eq!(m.post_design_inputs, old);
            assert!(m.secondary_member(SecondaryMemberId(0)).is_some());
            assert!(DeleteLoadCase { id: LoadCaseId(0) }.apply(&mut m).is_noop());
            history.redo(&mut m);
            assert!(m.post_design_inputs.is_empty());
            history.redo(&mut m);
            assert_eq!(m.load_cases[0].name, "LL(架構用)");
        }
    }
}

pub struct SetSecondaryLineWeights(pub Vec<sepika_core::model::SecondaryLineWeight>);
impl EditCommand for SetSecondaryLineWeights {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.secondary_line_weights,
            self.0.clone(),
        )))
    }
    fn label(&self) -> &str {
        "小梁の付加線重量を変更"
    }
}
