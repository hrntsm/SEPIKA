//! 階への複製。ある階の入力を、同じ平面位置の相手へ配る。
//!
//! 実務では下の階で断面・床・荷重を決め、上の階へ同じ設定を配ってから階ごとに
//! 差分を直す。その「配る」操作をまとめたものが [`CopyStory`] である。
//!
//! # 複製の意味
//!
//! 複製は**複製元の状態をそのまま写す**。複製元に「無い」という状態も写すため、
//! [`CopyStory::overwrite`] が真なら複製先の余分（複製元で断面が未割当・床が無い・
//! 荷重が無い相手）は解除・削除される。偽なら複製先が空いているところにだけ入れ、
//! 既存には触れない。どちらでも 2 回実行した結果は 1 回と同じになる（冪等）。
//! 用途不一致で断面を割り当てられない場合、複製先の割当を保持する。
//!
//! # 何を対象にするか
//!
//! 階に属するかどうかは [`Model::input_member_story`]（材端節点のうちもっとも高い節点の
//! 所属階）で判定する。判定の情報源を 1 つに保つため、複製だけ別の規則は持たない。
//! 床基準の階では、階 `2F` に属するのは 1FL→2FL の柱と 2FL の大梁・床になる。
//!
//! # 対応付け
//!
//! **平面位置**で突き合わせる。柱は 1 点、大梁・小梁は両端の 2 点、床は頂点の
//! 並びを使い、いずれも XY 座標が [`PLAN_TOL_MM`] 以内なら同じものとみなす。
//! 節点 ID では対応が取れない（階ごとに別の節点である）ため、座標で突き合わせる
//! ほかない。
//!
//! **手を触れるのは、複製元に対応する相手が見つかったものだけである。** 複製元の
//! 平面の外にある複製先の部材・床・二次部材・荷重には、上書きが真でも触れない。
//! セットバックや張り出しのある建物で、複製元と関係のない場所が消えるのを防ぐ。
//!
//! # 作るもの・作らないもの
//!
//! [`StoryTransfer::with_placement`] を指定すると建物節点と主架構を新設する。
//! 解析区間・自動生成荷重は対象外。連動の対象は主架構の項目ごとに記録する。
//!
//! **断面の中身（寸法・材料）は書き換えない。** 複製先の階名を持つ同じ符号の断面が
//! 既にあれば、寸法が違ってもそれを使う。断面はどの階の部材からでも参照できるため、
//! 中身を書き換えると複製の対象範囲の外にある部材まで変わってしまう。寸法が食い違う
//! 場合は [`CopyStoryReport::mismatched_sections`] で名指しし、利用者が判断する。

mod attributes;
pub use attributes::{SharedSection, StoryAttributes};
mod links;
mod placement;
mod profiles;
mod regions;
mod relations;
#[cfg(test)]
mod tests;
use super::*;
pub(crate) use links::follow_story_links;
use sepika_core::ids::{
    ElemId, FloorPlateAssignmentRegionId, NodeId, SecondaryMemberId, SectionId, SlabId, StoryId,
    WallPlateId,
};
use sepika_core::model::{
    FrameSectionUse, SecondaryMember, SecondaryMemberEnds, SecondaryMemberKind, Section, Slab,
    SlabPlate, SlabUsage,
};
use std::collections::{HashMap, HashSet};

/// 同じ平面位置とみなす座標差 `[mm]`。
pub const PLAN_TOL_MM: f64 = 1.0;

/// 複製する対象。ダイアログのチェックボックスに対応する。
///
/// 既定はすべて偽とする。複製は削除・解除も行うため、何を配るかは利用者が
/// 必ず選ぶ形にする。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CopyTargets {
    /// 部材の断面割当。複製先の階名で断面を複製してから割り当てる。
    pub sections: bool,
    /// 荷重（利用者が入れた節点荷重・部材荷重と、床の面荷重・用途）。
    pub loads: bool,
    /// 床（境界の形）。面荷重・用途は `loads` 側で写す。
    pub slabs: bool,
    /// 二次部材（小梁・間柱）。
    pub secondary: bool,
}

impl CopyTargets {
    pub fn any(self) -> bool {
        self.sections || self.loads || self.slabs || self.secondary
    }
}

/// 複製の結果。ダイアログへ出して、何が配られて何が配られなかったかを示す。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CopyStoryReport {
    pub nodes_created: usize,
    pub members_created: usize,
    pub walls_created: usize,
    pub attributes_changed: usize,
    pub relations_changed: usize,
    pub links_changed: usize,
    /// 断面を割り当てた部材の数。
    pub sections_assigned: usize,
    pub ends_changed: usize,
    pub details: Vec<CopyDetail>,
    /// 複製元が未割当のため断面を解除した部材・床板の数。
    pub sections_cleared: usize,
    /// 新しく作った断面の数。
    pub sections_created: usize,
    /// 新しく作った断面の符号＋階（実行前の見込みで一覧に出す）。
    pub created_sections: Vec<String>,
    /// 既にあった符号＋階の断面をそのまま使った数。
    pub sections_reused: usize,
    /// 使い回した既存断面のうち、寸法・材料が複製元と違うものの符号＋階。
    /// 中身は書き換えないため、食い違いを利用者へ示すために持つ。
    pub mismatched_sections: Vec<String>,
    /// 複製した荷重の件数（節点荷重＋部材荷重）。
    pub loads_copied: usize,
    /// 複製先から取り除いた荷重の件数（同上）。
    pub loads_removed: usize,
    /// 載荷区間が複製先の材長に収まらず配れなかった部材荷重の件数。
    pub loads_unfit: usize,
    /// 新しく作った床の数。
    pub slabs_created: usize,
    /// 既にある床へ属性を上書きした数。
    pub slabs_updated: usize,
    /// 削除した床の数（複製元に同じ位置の床が無いため）。
    pub slabs_deleted: usize,
    /// 新しく作った二次部材の数。
    pub secondary_created: usize,
    /// 既にある二次部材へ属性を上書きした数。
    pub secondary_updated: usize,
    /// 削除した二次部材の数（複製元に同じ位置の二次部材が無いため）。
    pub secondary_deleted: usize,
    /// 複製先に相手が見つからず飛ばした数（部材・床・二次部材の合計）。
    pub skipped: usize,
    /// 用途などの制約により断面を割り当てなかった数。
    pub sections_rejected: usize,
    /// 断面割当を拒否した対象と理由。
    pub section_rejection_reasons: Vec<String>,
    /// 複製全体を適用できない場合の理由。
    pub rejection: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CopyNotice {
    Normal,
    Held,
    Removal,
    DirectBuckling,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CopyDetail {
    pub notice: CopyNotice,
    /// 複製先の新設候補の頂点列 [mm]。面は末尾に始点を含む。
    pub points_mm: Vec<[f64; 3]>,
    pub story: StoryId,
    pub elem: Option<ElemId>,
    pub item: String,
    pub before: String,
    pub after: String,
    pub reason: String,
}

impl CopyDetail {
    fn mark_removal_if(&mut self, removed: bool) {
        if removed {
            self.notice = CopyNotice::Removal;
        }
    }
}

impl CopyStoryReport {
    fn detail(
        &mut self,
        story: StoryId,
        elem: Option<ElemId>,
        item: &str,
        before: String,
        after: String,
        reason: &str,
    ) -> &mut CopyDetail {
        self.details.push(CopyDetail {
            notice: CopyNotice::Normal,
            points_mm: Vec::new(),
            story,
            elem,
            item: item.into(),
            before,
            after,
            reason: reason.into(),
        });
        self.details.last_mut().unwrap()
    }
    fn mark_new(&mut self, mut points: Vec<[f64; 3]>) {
        if points.len() > 2 {
            points.push(points[0]);
        }
        self.details.last_mut().unwrap().points_mm = points;
    }

    fn reject_section(&mut self, reason: String) {
        self.sections_rejected += 1;
        self.section_rejection_reasons.push(reason);
    }

    /// 何か 1 つでも複製したか。
    pub fn changed(&self) -> bool {
        self.attributes_changed
            + self.relations_changed
            + self.nodes_created
            + self.members_created
            + self.walls_created
            + self.links_changed
            > 0
            || self.ends_changed > 0
            || self.sections_assigned > 0
            || self.sections_cleared > 0
            || self.loads_copied > 0
            || self.loads_removed > 0
            || self.slabs_created > 0
            || self.slabs_updated > 0
            || self.slabs_deleted > 0
            || self.secondary_created > 0
            || self.secondary_updated > 0
            || self.secondary_deleted > 0
    }

    /// 入力が減る変更を含むか（削除・解除）。実行前の確認で強調するために使う。
    pub fn removes_input(&self) -> bool {
        self.sections_cleared > 0
            || self.loads_removed > 0
            || self.slabs_deleted > 0
            || self.secondary_deleted > 0
    }

    /// 利用者へ出す 1 行の要約。
    pub fn summary(&self) -> String {
        if let Some(reason) = &self.rejection {
            return reason.clone();
        }
        let mut parts = Vec::new();
        if self.attributes_changed > 0 {
            parts.push(format!("断面・材端・剛域 {} 件", self.attributes_changed));
        }
        if self.relations_changed > 0 {
            parts.push(format!("一本材・配置規則 {} 件", self.relations_changed));
        }
        if self.members_created > 0 || self.walls_created > 0 {
            parts.push(format!(
                "新設　節点 {}・部材 {}・壁版 {}",
                self.nodes_created, self.members_created, self.walls_created
            ));
        }
        if self.links_changed > 0 {
            parts.push(format!("連動設定 {} 件", self.links_changed));
        }
        if self.ends_changed > 0 {
            parts.push(format!("材端条件 {} 部材", self.ends_changed));
        }
        if self.sections_assigned > 0 {
            parts.push(format!(
                "断面 {} 部材（新規 {} ・既存 {}）",
                self.sections_assigned, self.sections_created, self.sections_reused
            ));
        }
        if self.sections_cleared > 0 {
            parts.push(format!("断面の解除 {} 部材", self.sections_cleared));
        }
        if self.loads_copied > 0 {
            parts.push(format!("荷重 {} 件", self.loads_copied));
        }
        if self.loads_removed > 0 {
            parts.push(format!("荷重の削除 {} 件", self.loads_removed));
        }
        if self.loads_unfit > 0 {
            parts.push(format!(
                "材長に収まらず配れなかった荷重 {} 件",
                self.loads_unfit
            ));
        }
        if self.slabs_created + self.slabs_updated > 0 {
            parts.push(format!(
                "床 {} 枚（新規 {} ・更新 {}）",
                self.slabs_created + self.slabs_updated,
                self.slabs_created,
                self.slabs_updated
            ));
        }
        if self.slabs_deleted > 0 {
            parts.push(format!("床の削除 {} 枚", self.slabs_deleted));
        }
        if self.secondary_created + self.secondary_updated > 0 {
            parts.push(format!(
                "二次部材 {} 本（新規 {} ・更新 {}）",
                self.secondary_created + self.secondary_updated,
                self.secondary_created,
                self.secondary_updated
            ));
        }
        if self.secondary_deleted > 0 {
            parts.push(format!("二次部材の削除 {} 本", self.secondary_deleted));
        }
        if parts.is_empty() {
            parts.push("複製したものはありません".to_string());
        }
        let mut s = parts.join("、");
        if self.skipped > 0 {
            s.push_str(&format!(
                "。相手が見つからず {} 件を飛ばしました",
                self.skipped
            ));
        }
        if self.sections_rejected > 0 {
            s.push_str(&format!(
                "。制約により断面を割り当てなかった {} 件",
                self.sections_rejected
            ));
            for reason in &self.section_rejection_reasons {
                s.push('\n');
                s.push_str(reason);
            }
        }
        s
    }
}

/// 1 方向の座標を、許容差以内で 1 つへ畳んだ代表値の列（昇順）。
struct Axis1d {
    reps: Vec<f64>,
}

impl Axis1d {
    fn build(values: impl Iterator<Item = f64>) -> Self {
        let mut v: Vec<f64> = values.collect();
        v.sort_by(f64::total_cmp);
        let mut reps: Vec<f64> = Vec::new();
        for x in v {
            if reps.last().is_none_or(|r| (x - r).abs() > PLAN_TOL_MM) {
                reps.push(x);
            }
        }
        Self { reps }
    }

    /// 値が属する代表の番号。
    fn find(&self, v: f64) -> Option<usize> {
        if self.reps.is_empty() {
            return None;
        }
        let i = self.reps.partition_point(|r| *r < v);
        [i.checked_sub(1), Some(i)]
            .into_iter()
            .flatten()
            .filter(|&k| k < self.reps.len())
            .filter(|&k| (self.reps[k] - v).abs() <= PLAN_TOL_MM)
            .min_by(|&a, &b| {
                (self.reps[a] - v)
                    .abs()
                    .total_cmp(&(self.reps[b] - v).abs())
            })
    }
}

/// 節点座標の正規化と、正規化キーからの逆引き。
struct CoordIndex {
    x: Axis1d,
    y: Axis1d,
    /// 標高の代表値。
    z: Axis1d,
    /// 節点ごとの正規化キー（`model.nodes` と同順）。
    keys: Vec<(usize, usize, usize)>,
    /// 正規化キー → 節点。
    by_key: PlanIndex<(usize, usize, usize), NodeId>,
}

impl CoordIndex {
    fn build(model: &Model) -> Self {
        let ends: Vec<_> = model
            .beams()
            .chain(model.posts())
            .filter_map(|sm| model.secondary_member_end_points(sm))
            .flat_map(|(a, b)| [a, b])
            .collect();
        let axis = |i: usize| {
            Axis1d::build(
                model
                    .nodes
                    .iter()
                    .map(|n| n.coord[i])
                    .chain(ends.iter().map(|p| p[i])),
            )
        };
        let x = axis(0);
        let y = axis(1);
        let z = Axis1d::build(model.nodes.iter().map(|n| n.coord[2]));
        let mut keys = Vec::with_capacity(model.nodes.len());
        for n in &model.nodes {
            let k = (
                x.find(n.coord[0]).unwrap_or(0),
                y.find(n.coord[1]).unwrap_or(0),
                z.find(n.coord[2]).unwrap_or(0),
            );
            keys.push(k);
        }
        let masters: HashSet<_> = model.generated_masters.iter().copied().collect();
        let by_key = PlanIndex::build(
            model
                .nodes
                .iter()
                .zip(&keys)
                .filter(|(n, _)| !masters.contains(&n.id))
                .map(|(n, &key)| (key, n.id)),
        );
        Self {
            x,
            y,
            z,
            keys,
            by_key,
        }
    }

    /// 節点の平面位置（正規化した XY の番号）。
    fn plan(&self, n: NodeId) -> Option<(usize, usize)> {
        self.keys.get(n.index()).map(|&(x, y, _)| (x, y))
    }

    /// 同じ平面位置で標高が `z` の節点。
    fn at(&self, plan: (usize, usize), z: f64) -> Option<NodeId> {
        let zi = self.z.find(z)?;
        self.by_key.get(&(plan.0, plan.1, zi)).copied()
    }
}

/// 材端・頂点 1 点分のキー。
type PointKey = (usize, usize, Height);

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum Height {
    Level(i64),
    FromBottom(u64),
    FromTop(u64),
}

/// 部材・床・二次部材の対応付けキー。
type PlanKey = Vec<PointKey>;
/// 二次部材は種別に加え平面位置で対応付ける。
type SecondaryPlanKey = (SecondaryMemberKind, PlanKey);

/// 階の中での高さの位置。直下階のレベルを 0、当該階のレベルを 1000 とし、
/// あいだは階高に対する比を 1/1000 で量子化する。
fn level_tag(z: f64, bottom: f64, top: f64) -> i64 {
    if (z - bottom).abs() <= PLAN_TOL_MM {
        return 0;
    }
    if (z - top).abs() <= PLAN_TOL_MM {
        return 1000;
    }
    let h = top - bottom;
    if h.abs() < 1e-9 {
        return 500;
    }
    (((z - bottom) / h) * 1000.0).round().clamp(1.0, 999.0) as i64
}

/// 複製元の階から複製先の階へ、選んだ対象を配る。
/// 逆操作はモデル全体の復元とする。
pub struct CopyStory {
    pub from: StoryId,
    pub to: Vec<StoryId>,
    pub targets: CopyTargets,
    /// 複製先の既存を上書きするか。
    ///
    /// 真なら複製元の状態をそのまま写す（置換・追加に加え、複製元に無いものの
    /// 解除・削除も行う）。偽なら複製先が空いているところにだけ入れ、既存には
    /// 触れない。
    pub overwrite: bool,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum CopyMode {
    #[default]
    Off,
    Empty,
    Update,
    Mirror,
    Link,
    Independent,
}

impl CopyMode {
    fn once(self) -> bool {
        matches!(self, Self::Empty | Self::Update | Self::Mirror)
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct CopyModes {
    pub sections: CopyMode,
    pub ends: CopyMode,
    pub loads: CopyMode,
    pub slabs: CopyMode,
    pub secondary: CopyMode,
}

/// 複製元で選択した入力。複製中に床板が削除されても追跡できるよう床は領域で指定する。
#[derive(Clone, Default)]
pub struct StoryScope {
    pub primary: HashSet<ElemId>,
    pub secondary: HashSet<SecondaryMemberId>,
    pub floors: HashSet<FloorPlateAssignmentRegionId>,
    pub walls: HashSet<WallPlateId>,
}

impl StoryScope {
    pub fn is_empty(&self) -> bool {
        self.primary.is_empty()
            && self.secondary.is_empty()
            && self.floors.is_empty()
            && self.walls.is_empty()
    }
}

#[derive(Clone)]
pub struct StoryTransfer {
    from: StoryId,
    to: Vec<StoryId>,
    modes: CopyModes,
    attributes: StoryAttributes,
    scope: Option<StoryScope>,
    held: HashSet<ElemId>,
    legacy: bool,
    placement: bool,
}

impl CopyStory {
    fn transfer(&self) -> StoryTransfer {
        let mode = |on: bool| {
            if !on {
                CopyMode::Off
            } else if self.overwrite {
                CopyMode::Mirror
            } else {
                CopyMode::Empty
            }
        };
        let t = self.targets;
        let mut cmd = StoryTransfer::new(
            self.from,
            self.to.clone(),
            CopyModes {
                sections: mode(t.sections),
                loads: mode(t.loads),
                slabs: mode(t.slabs),
                secondary: mode(t.secondary),
                ..Default::default()
            },
        );
        cmd.legacy = true;
        cmd
    }
    pub fn preview(&self, model: &Model) -> CopyStoryReport {
        self.transfer().preview(model)
    }
}

impl EditCommand for CopyStory {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        self.transfer().apply(model)
    }
    fn label(&self) -> &str {
        "階への複製"
    }
}

impl StoryTransfer {
    pub fn new(from: StoryId, to: Vec<StoryId>, modes: CopyModes) -> Self {
        Self {
            from,
            to,
            modes,
            attributes: StoryAttributes::default(),
            scope: None,
            held: HashSet::new(),
            legacy: false,
            placement: false,
        }
    }
    /// 空いている位置に建物節点・主架構と壁版を新設する。
    pub fn with_placement(mut self, enabled: bool) -> Self {
        self.placement = enabled;
        self
    }
    pub fn with_attributes(mut self, attributes: StoryAttributes) -> Self {
        self.attributes = attributes;
        self
    }
    pub fn only_members(self, ids: impl IntoIterator<Item = ElemId>) -> Self {
        self.only_selected(StoryScope {
            primary: ids.into_iter().collect(),
            ..Default::default()
        })
    }

    pub fn only_selected(mut self, scope: StoryScope) -> Self {
        self.scope = Some(scope);
        self
    }

    fn includes(&self, id: ElemId) -> bool {
        !self.held.contains(&id) && self.scope.as_ref().is_none_or(|s| s.primary.contains(&id))
    }

    fn includes_secondary(&self, id: SecondaryMemberId) -> bool {
        self.scope
            .as_ref()
            .is_none_or(|s| s.secondary.contains(&id))
    }

    fn includes_slab(&self, model: &Model, id: SlabId) -> bool {
        self.scope.as_ref().is_none_or(|s| {
            model
                .slab_assignment_region(id)
                .is_some_and(|r| s.floors.contains(&r.id))
        })
    }

    /// 複製を試したときの結果を、モデルを変えずに求める（ダイアログの事前表示用）。
    ///
    /// 新しく作る断面の一覧も同じ結果（[`CopyStoryReport::created_sections`]）へ含める。
    /// モデルを丸ごと複製して試算するため、一覧のためだけにもう一度走らせない。
    pub fn preview(&self, model: &Model) -> CopyStoryReport {
        match self.copied_model(model) {
            Ok((mut candidate, mut report)) => {
                if let Err(reason) = links::propagate(model, &mut candidate, &mut report, &[]) {
                    report.rejection = Some(reason);
                }
                report
            }
            Err(reason) => CopyStoryReport {
                rejection: Some(reason),
                ..Default::default()
            },
        }
    }

    fn copied_model(&self, model: &Model) -> Result<(Model, CopyStoryReport), String> {
        if matches!(self.modes.slabs, CopyMode::Link | CopyMode::Independent)
            || matches!(self.modes.secondary, CopyMode::Link | CopyMode::Independent)
        {
            return Err("連動対象は主架構の断面・材端回転・部材荷重です".into());
        }
        let mut unique = HashSet::new();
        if !self.legacy
            && model
                .stories
                .get(self.from.index())
                .and_then(|s| s.sl_mm())
                .is_none()
        {
            return Err("複製元の階と SL を確認してください".into());
        }
        if !self.legacy
            && (self.to.is_empty()
                || self.to.iter().any(|&id| {
                    id == self.from
                        || !unique.insert(id)
                        || model
                            .stories
                            .get(id.index())
                            .and_then(|s| s.sl_mm())
                            .is_none()
                }))
        {
            return Err("複製先は元と異なる階を重複なく指定してください".into());
        }
        if self.modes.slabs != CopyMode::Off {
            model
                .validate_member_hysteresis_attr_refs()
                .map_err(|e| e.to_string())?;
            model
                .validate_damper_attr_refs()
                .map_err(|e| e.to_string())?;
        }
        model.validate_section_uses().map_err(|e| e.to_string())?;
        let mut probe = model.clone();
        let report = regions::transfer(model, &mut probe, self)?;
        if let Some(reason) = report.rejection {
            return Err(reason);
        }
        if let Some(reason) = copied_secondary_overlap(model, &probe) {
            return Err(reason);
        }
        if !self.legacy {
            probe.validate_reference_ids().map_err(|e| e.to_string())?;
            probe.validate_assignment_region_identity()?;
            probe.validate_frame_connections()?;
        }
        probe.validate_elastic_members()?;
        probe.validate_section_uses().map_err(|e| e.to_string())?;
        Ok((probe, report))
    }
}

fn copied_secondary_overlap(before: &Model, after: &Model) -> Option<String> {
    after
        .beams()
        .chain(after.posts())
        .filter(|member| before.secondary_member(member.id).is_none())
        .find_map(|member| {
            after.secondary_boundary_overlap(member).map(|id| {
                format!(
                    "複製先で二次部材「{}」が主架構境界の部材 {} と完全に重複します",
                    member.name, id.0
                )
            })
        })
}

impl EditCommand for StoryTransfer {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let (candidate, report) = match self.copied_model(model) {
            Ok(result) => result,
            Err(reason) => return Box::new(crate::RejectedEdit(reason)),
        };
        if !report.changed() {
            if report.sections_rejected != 0 {
                return Box::new(crate::RejectedEdit(report.summary()));
            }
            return Box::new(Noop);
        }
        let before = std::mem::replace(model, candidate);
        let changes = (before.sections.len()..model.sections.len())
            .map(|index| IdChange::SectionInserted(SectionId(index as u32)))
            .collect();
        with_id_changes(Box::new(RestoreModel { old: before }), changes)
    }

    fn label(&self) -> &str {
        "階への複製"
    }
}

/// 複製・連動で追加された断面も含めて復元する。
struct RestoreModel {
    old: Model,
}

impl EditCommand for RestoreModel {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let replaced = std::mem::replace(model, self.old.clone());
        let changes = if model.sections.len() < replaced.sections.len() {
            (model.sections.len()..replaced.sections.len())
                .rev()
                .map(|index| IdChange::SectionRemoved(SectionId(index as u32)))
                .collect()
        } else {
            (replaced.sections.len()..model.sections.len())
                .map(|index| IdChange::SectionInserted(SectionId(index as u32)))
                .collect()
        };
        with_id_changes(Box::new(RestoreModel { old: replaced }), changes)
    }

    fn label(&self) -> &str {
        "階への複製の復元"
    }
}

/// 対応付けの索引。同じキーの相手が 2 つ以上あるキーは、どれを選ぶべきか決められない
/// ため索引から外し、`ambiguous` へ入れる。
///
/// 先に見つかったものを採ると、どれが選ばれるかは要素の並び順しだいになる。
/// 誤って別の部材へ断面や荷重を配るより、飛ばして件数を報告するほうが安全である。
struct PlanIndex<K, T> {
    map: HashMap<K, T>,
    ambiguous: HashSet<K>,
}

impl<K: Eq + std::hash::Hash, T> PlanIndex<K, T> {
    fn build(items: impl Iterator<Item = (K, T)>) -> Self {
        let mut map: HashMap<K, T> = HashMap::new();
        let mut ambiguous = HashSet::new();
        for (k, v) in items {
            if map.remove(&k).is_some() || ambiguous.contains(&k) {
                ambiguous.insert(k);
                continue;
            }
            map.insert(k, v);
        }
        Self { map, ambiguous }
    }

    fn get(&self, k: &K) -> Option<&T> {
        self.map.get(k)
    }

    fn is_ambiguous(&self, k: &K) -> bool {
        self.ambiguous.contains(k)
    }
}

/// 複製 1 回のあいだ使い回す文脈（座標の索引と階の区間）。
struct Ctx {
    stories: Vec<Option<StoryId>>,
    coords: CoordIndex,
    distances: HashMap<NodeId, Height>,
    /// 階ごとの帰属区間 `(下端, 上端)`（`model.stories` と同順）。
    spans: Vec<(f64, f64)>,
}

impl Ctx {
    fn build(model: &Model) -> Self {
        Self {
            stories: model.node_stories(),
            coords: CoordIndex::build(model),
            distances: model
                .frame_connections
                .iter()
                .filter_map(|c| {
                    use sepika_core::model::{AttachmentPosition, FrameConnection};
                    let FrameConnection::Attachment {
                        host,
                        node,
                        position,
                        ..
                    } = c
                    else {
                        return None;
                    };
                    let e = model.element(*host)?;
                    let [i, j] = e.nodes.as_slice() else {
                        return None;
                    };
                    let (a, b) = (model.node(*i)?.coord[2], model.node(*j)?.coord[2]);
                    if a == b {
                        return None;
                    }
                    let (mm, bottom) = match position {
                        AttachmentPosition::FromI(mm) => (*mm, a < b),
                        AttachmentPosition::FromJ(mm) => (*mm, b < a),
                        _ => return None,
                    };
                    Some((
                        *node,
                        if bottom {
                            Height::FromBottom(mm.to_bits())
                        } else {
                            Height::FromTop(mm.to_bits())
                        },
                    ))
                })
                .collect(),
            spans: model.story_spans(),
        }
    }

    fn point_key(&self, model: &Model, story: StoryId, node: NodeId) -> Option<PointKey> {
        let (bottom, top) = *self.spans.get(story.index())?;
        let plan = self.coords.plan(node)?;
        let z = model.nodes.get(node.index())?.coord[2];
        let height = self
            .distances
            .get(&node)
            .copied()
            .unwrap_or_else(|| Height::Level(level_tag(z, bottom, top)));
        Some((plan.0, plan.1, height))
    }

    /// 材端・頂点の並びから対応付けキーを作る（順序の違いを吸収するため整列）。
    fn key(&self, model: &Model, story: StoryId, nodes: &[NodeId]) -> Option<PlanKey> {
        let mut keys: Vec<PointKey> = nodes
            .iter()
            .map(|&n| self.point_key(model, story, n))
            .collect::<Option<Vec<_>>>()?;
        keys.sort_unstable();
        Some(keys)
    }

    fn geometry_key(&self, story: StoryId, points: &[[f64; 3]]) -> Option<PlanKey> {
        let &(bottom, top) = self.spans.get(story.index())?;
        let mut keys = points
            .iter()
            .map(|&[x, y, z]| {
                Some((
                    self.coords.x.find(x)?,
                    self.coords.y.find(y)?,
                    Height::Level(level_tag(z, bottom, top)),
                ))
            })
            .collect::<Option<PlanKey>>()?;
        keys.sort_unstable();
        Some(keys)
    }

    fn secondary_key(&self, m: &Model, story: StoryId, sm: &SecondaryMember) -> Option<PlanKey> {
        let (a, b) = m.secondary_member_end_points(sm)?;
        self.geometry_key(story, &[a, b])
    }

    /// 複製元の節点に対応する複製先の節点（同じ平面位置で標高差 `dz`）。
    fn mapped_node(&self, model: &Model, src: NodeId, dz: f64) -> Option<NodeId> {
        let plan = self.coords.plan(src)?;
        let z = model.nodes.get(src.index())?.coord[2];
        if self.coords.at(plan, z) != Some(src) {
            return None;
        }
        self.coords.at(plan, z + dz)
    }

    /// 複製先の節点が、複製元の階にも対応する節点を持つか。
    fn maps_back(&self, model: &Model, dst: NodeId, dz: f64) -> bool {
        self.mapped_node(model, dst, -dz).is_some()
    }
}

/// 複製の本体。
fn copy_into(
    before: &Model,
    model: &mut Model,
    cmd: &StoryTransfer,
    mut report: CopyStoryReport,
) -> CopyStoryReport {
    let mut held = HashMap::new();
    if cmd.placement || (cmd.scope.is_some() && cmd.modes.secondary.once()) {
        if let Err(reason) = placement::build(model, cmd, &mut report, &mut held) {
            report.rejection = Some(reason);
            return report;
        }
    }
    let ctx = Ctx::build(model);
    let mut transfer = cmd.clone();
    for &to in &cmd.to {
        if to == cmd.from {
            continue;
        }
        transfer.held = held.remove(&to).unwrap_or_default();
        copy_one(model, &ctx, &transfer, to, &mut report);
        if report.rejection.is_some() {
            break;
        }
        if let Err(reason) = attributes::copy(model, &ctx, &transfer, to, &mut report)
            .and_then(|_| profiles::copy_new(before, model, &ctx, &transfer, to, &mut report))
            .and_then(|_| relations::copy(before, model, &ctx, &transfer, to, &mut report))
        {
            report.rejection = Some(reason);
            break;
        }
    }
    report.mismatched_sections.sort();
    report.mismatched_sections.dedup();
    report.created_sections.dedup();
    report
}

fn copy_one(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    report: &mut CopyStoryReport,
) {
    if let Err(reason) = links::configure(model, ctx, cmd, to, report) {
        report.rejection = Some(reason);
        return;
    }
    copy_values(model, ctx, cmd, to, report);
}

fn copy_values(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    report: &mut CopyStoryReport,
) {
    let from = cmd.from;
    let (Some(src_story), Some(dst_story)) = (
        model.stories.get(from.index()),
        model.stories.get(to.index()),
    ) else {
        return;
    };
    let (Some(dst_sl), Some(src_sl)) = (dst_story.sl_mm(), src_story.sl_mm()) else {
        return;
    };
    let dz = dst_sl - src_sl;
    let dst_story_name = dst_story.name.clone();

    if cmd.modes.sections.once() {
        copy_sections(model, ctx, cmd, to, &dst_story_name, report);
    }
    if cmd.modes.ends.once() {
        copy_ends(model, ctx, cmd, to, report);
    }
    let created_slabs = if cmd.modes.slabs != CopyMode::Off {
        copy_slabs(model, ctx, cmd, to, dz, &dst_story_name, report)
    } else {
        Vec::new()
    };
    if !cmd.placement && cmd.scope.is_none() && cmd.modes.secondary != CopyMode::Off {
        copy_secondary(model, ctx, cmd, to, dz, &dst_story_name, report);
    }
    if cmd.modes.loads.once() {
        copy_slab_loads(model, ctx, cmd, to, &created_slabs, report);
        copy_case_loads(model, ctx, cmd, to, dz, report);
    }
}

fn copy_ends(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    report: &mut CopyStoryReport,
) {
    use sepika_core::model::{ElasticMember, ElementKind, EndCondition};
    let dst = members_by_plan(model, ctx, to);
    let src = members_by_plan(model, ctx, cmd.from);
    let mut elastic = model
        .elastic_members
        .iter()
        .map(|a| (a.elem, *a))
        .collect::<std::collections::BTreeMap<_, _>>();
    let mut modified = false;
    for e in &model.elements {
        if e.kind != ElementKind::Beam
            || !cmd.includes(e.id)
            || model.input_member_story(e, &ctx.stories) != Some(cmd.from)
        {
            continue;
        }
        let Some(key) = ctx.key(model, cmd.from, &e.nodes) else {
            continue;
        };
        let Some(&id) = dst.get(&key).filter(|_| !src.is_ambiguous(&key)) else {
            report.skipped += 1;
            report.detail(
                to,
                None,
                "材端条件",
                format!("#{}", e.id.0),
                "除外".into(),
                "対応先なし・重複",
            );
            continue;
        };
        let target = &model.elements[id.index()];
        if target.kind != e.kind
            || key.len() != 2
            || key[0] == key[1]
            || e.local_axis != target.local_axis
            || model.post_restraints(e.id).is_some()
            || model.post_restraints(id).is_some()
        {
            report.skipped += 1;
            report.detail(
                to,
                Some(id),
                "材端条件",
                "".into(),
                "除外".into(),
                "軸・間柱拘束を確認",
            );
            continue;
        }
        let mut source = elastic
            .get(&e.id)
            .copied()
            .unwrap_or_else(|| ElasticMember::new(e.id))
            .rotations;
        if ctx.point_key(model, cmd.from, e.nodes[0]) != ctx.point_key(model, to, target.nodes[0]) {
            source.reverse();
        }
        let mut a = elastic
            .get(&id)
            .copied()
            .unwrap_or_else(|| ElasticMember::new(id));
        let old = a.rotations;
        for (k, end) in source.into_iter().enumerate() {
            for (axis, value) in end.into_iter().enumerate() {
                let cell = &mut a.rotations[k][axis];
                match cmd.modes.ends {
                    CopyMode::Empty
                        if cell.is_some() || target.end_cond[k] != EndCondition::Fixed =>
                    {
                        continue
                    }
                    CopyMode::Mirror => *cell = value,
                    _ if value.is_some() => *cell = value,
                    _ => (),
                }
            }
        }
        if old != a.rotations {
            report.detail(
                to,
                Some(id),
                "材端条件",
                rotation_text(old),
                rotation_text(a.rotations),
                "実端で対応",
            );
            modified = true;
            if a != ElasticMember::new(id) {
                elastic.insert(id, a);
            } else {
                elastic.remove(&id);
            }
            report.ends_changed += 1;
        }
    }
    if modified {
        model.elastic_members = elastic.into_values().collect();
    }
}

fn rotation_text(ends: [[Option<sepika_core::model::EndCondition>; 3]; 2]) -> String {
    use sepika_core::model::EndCondition::*;
    ends.map(|end| {
        end.map(|c| match c {
            None => "継承".into(),
            Some(Fixed) => "剛".into(),
            Some(Pinned) => "ピン".into(),
            Some(SemiRigid { k_theta }) => format!("ばね{k_theta}"),
        })
        .join("/")
    })
    .join("・")
}

/// 階に属する部材を、対応付けキーで引ける索引にする。
fn members_by_plan(model: &Model, ctx: &Ctx, story: StoryId) -> PlanIndex<PlanKey, ElemId> {
    PlanIndex::build(model.elements.iter().filter_map(|e| {
        (model.input_member_story(e, &ctx.stories) == Some(story))
            .then(|| Some((ctx.key(model, story, &e.nodes)?, e.id)))
            .flatten()
    }))
}

/// 階の床板を、対応付けキーで引ける索引にする。
fn slabs_by_plan(model: &Model, ctx: &Ctx, story: StoryId) -> PlanIndex<PlanKey, SlabId> {
    PlanIndex::build(model.slabs.iter().filter_map(|sl| {
        if slab_story(model, ctx, sl) != Some(story) {
            return None;
        }
        let boundary = sl.boundary_coords(model)?;
        Some((ctx.geometry_key(story, &boundary)?, sl.id))
    }))
}

/// 二次部材の格納位置。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum SecondarySlot {
    UnassignedBeam(usize),
    UnassignedPost(usize),
    FloorBeam { region: usize, index: usize },
    WallPost { region: usize, index: usize },
}

fn secondary_at(model: &Model, slot: SecondarySlot) -> Option<&SecondaryMember> {
    match slot {
        SecondarySlot::UnassignedBeam(i) => model.unassigned_beams.get(i),
        SecondarySlot::UnassignedPost(i) => model.unassigned_posts.get(i),
        SecondarySlot::FloorBeam { region, index } => {
            model.floor_regions.get(region)?.secondary_beams.get(index)
        }
        SecondarySlot::WallPost { region, index } => {
            model.wall_regions.get(region)?.posts.get(index)
        }
    }
}

fn secondary_at_mut(model: &mut Model, slot: SecondarySlot) -> Option<&mut SecondaryMember> {
    match slot {
        SecondarySlot::UnassignedBeam(i) => model.unassigned_beams.get_mut(i),
        SecondarySlot::UnassignedPost(i) => model.unassigned_posts.get_mut(i),
        SecondarySlot::FloorBeam { region, index } => model
            .floor_regions
            .get_mut(region)?
            .secondary_beams
            .get_mut(index),
        SecondarySlot::WallPost { region, index } => {
            model.wall_regions.get_mut(region)?.posts.get_mut(index)
        }
    }
}

fn all_secondary_slots(model: &Model) -> Vec<SecondarySlot> {
    let mut out = Vec::new();
    for i in 0..model.unassigned_beams.len() {
        out.push(SecondarySlot::UnassignedBeam(i));
    }
    for i in 0..model.unassigned_posts.len() {
        out.push(SecondarySlot::UnassignedPost(i));
    }
    for (ri, region) in model.floor_regions.iter().enumerate() {
        for ji in 0..region.secondary_beams.len() {
            out.push(SecondarySlot::FloorBeam {
                region: ri,
                index: ji,
            });
        }
    }
    for (ri, region) in model.wall_regions.iter().enumerate() {
        for pi in 0..region.posts.len() {
            out.push(SecondarySlot::WallPost {
                region: ri,
                index: pi,
            });
        }
    }
    out
}

fn secondary_count(model: &Model) -> usize {
    model.unassigned_beams.len()
        + model.unassigned_posts.len()
        + model
            .floor_regions
            .iter()
            .map(|r| r.secondary_beams.len())
            .sum::<usize>()
        + model
            .wall_regions
            .iter()
            .map(|r| r.posts.len())
            .sum::<usize>()
}

/// 階の二次部材を、対応付けキーで引ける索引にする。
fn secondary_by_plan(
    model: &Model,
    ctx: &Ctx,
    story: StoryId,
) -> PlanIndex<SecondaryPlanKey, SecondarySlot> {
    PlanIndex::build(all_secondary_slots(model).into_iter().filter_map(|slot| {
        let sm = secondary_at(model, slot)?;
        if secondary_story(model, ctx, sm) != Some(story) {
            return None;
        }
        let key = ctx.secondary_key(model, story, sm)?;
        Some(((sm.kind, key), slot))
    }))
}

/// 床板の所属階（参照する節点のうちもっとも高い節点の所属階。部材と同じ規則）。
///
/// ここで `None` を返すと複製の対象からも見送り件数からも外れ、利用者からは
/// 「複製したのに床が足りない」理由が見えなくなる。
fn slab_story(model: &Model, ctx: &Ctx, slab: &Slab) -> Option<StoryId> {
    let refs: Vec<sepika_core::ids::NodeId> = match slab.boundary_nodes(model) {
        Some(b) => b,
        None => {
            return slab
                .boundary_coords(model)?
                .iter()
                .map(|p| model.story_at(&ctx.spans, p[2]))
                .max()
                .flatten()
        }
    };
    refs.iter()
        .filter_map(|nid| model.nodes.get(nid.index()))
        .max_by(|a, b| a.coord[2].total_cmp(&b.coord[2]))
        .and_then(|n| ctx.stories.get(n.id.index()).copied().flatten())
}

/// 二次部材の所属階（材端節点のうちもっとも高い節点の所属階）。
///
/// 大梁の材軸中間へアンカーした部材は端に一致する節点を持たないため、材端と同じ
/// レベル（[`sepika_core::geom::LEVEL_TOL_MM`] 以内）の節点から階を引く。ここで
/// `None` を返すと複製の対象からも見送り件数からも外れ、利用者に理由が見えなくなる。
fn secondary_story(model: &Model, ctx: &Ctx, sm: &SecondaryMember) -> Option<StoryId> {
    if let Some(nodes) = secondary_nodes(model, sm) {
        return nodes
            .iter()
            .filter_map(|nid| model.nodes.get(nid.index()))
            .max_by(|a, b| a.coord[2].total_cmp(&b.coord[2]))
            .and_then(|n| ctx.stories.get(n.id.index()).copied().flatten());
    }
    let (a, b) = model.secondary_member_end_points(sm)?;
    let z = a[2].max(b[2]);
    model
        .nodes
        .iter()
        .filter(|n| (n.coord[2] - z).abs() <= sepika_core::geom::LEVEL_TOL_MM)
        .filter_map(|n| ctx.stories.get(n.id.index()).copied().flatten())
        .next()
}

/// 二次部材の両端に一致するモデル節点。対応する節点が無ければ `None`。
fn secondary_nodes(model: &Model, sm: &SecondaryMember) -> Option<[NodeId; 2]> {
    let (a, b) = model.secondary_member_end_points(sm)?;
    let tol = sepika_core::geom::MEMBER_AXIS_TOL_MM;
    let find = |p: [f64; 3]| {
        model
            .nodes
            .iter()
            .find(|n| sepika_core::geom::vec3::dist(n.coord, p) <= tol)
            .map(|n| n.id)
    };
    Some([find(a)?, find(b)?])
}

fn section_label(id: Option<SectionId>) -> String {
    id.map_or_else(|| "未割当".into(), |s| format!("#{}", s.0))
}

/// 断面の割当を配る（部材・床・二次部材）。
fn copy_sections(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) {
    let mut mapped: HashMap<SectionId, SectionId> = HashMap::new();

    let dst = members_by_plan(model, ctx, to);
    let sources = members_by_plan(model, ctx, cmd.from);
    let src: Vec<_> = model
        .elements
        .iter()
        .filter(|e| model.input_member_story(e, &ctx.stories) == Some(cmd.from))
        .filter_map(|e| {
            Some((
                ctx.key(model, cmd.from, &e.nodes)?,
                e.id,
                e.section,
                e.nodes.first().copied(),
            ))
        })
        .collect();
    'members: for (key, src_elem, src_sec, src_i) in src {
        if !cmd.includes(src_elem) {
            continue;
        }
        if sources.is_ambiguous(&key) {
            report.skipped += 1;
            continue;
        }
        let Some(&elem) = dst.get(&key) else {
            report.detail(
                to,
                None,
                "断面",
                format!("#{}", src_elem.0),
                "除外".into(),
                "対応先なし・重複",
            );
            report.skipped += 1;
            continue;
        };
        let Some(target) = model.elements.get(elem.index()) else {
            report.skipped += 1;
            continue;
        };
        if target.kind != model.elements[src_elem.index()].kind {
            report.skipped += 1;
            continue;
        }
        let current = target.section;
        if let Some(sec) = current.filter(|_| cmd.modes.sections == CopyMode::Empty) {
            report.detail(
                to,
                Some(elem),
                "断面",
                model
                    .section(sec)
                    .map_or_else(String::new, |s| s.display_name()),
                "維持".into(),
                "入力済み",
            );
            continue;
        }
        let mut ends = model.member_end_sections(src_elem);
        let mut cutoff = cmd
            .legacy
            .then(|| model.rc_member_cutoff(src_elem))
            .flatten();
        let slit = model.slit_factors(if cmd.legacy { src_elem } else { elem });
        if ends[0] != ends[1] || cutoff.is_some_and(|lengths| lengths.is_asymmetric()) {
            if key.len() != 2 || key[0] == key[1] {
                report.reject_section(format!("部材 {} の両端を区別できません", src_elem.0));
                continue;
            }
            let source = src_i.and_then(|node| ctx.point_key(model, cmd.from, node));
            if source != ctx.point_key(model, to, target.nodes[0]) {
                ends.reverse();
                if let Some(lengths) = &mut cutoff {
                    lengths.reverse();
                }
            }
        }
        if let Some(reason) = crate::refs::rc_element_section_error(model, target, src_sec) {
            report.reject_section(reason);
            continue;
        }
        let Some(next) = resolve_section(
            model,
            cmd,
            &mut mapped,
            src_sec,
            current,
            dst_story_name,
            report,
        ) else {
            continue;
        };
        if let Some(reason) = model
            .elements
            .get(elem.index())
            .and_then(|target| crate::refs::rc_element_section_error(model, target, next))
        {
            report.reject_section(reason);
            continue;
        }
        for id in ends.iter_mut().flatten() {
            match section_for_story(model, &mut mapped, *id, dst_story_name, None, report) {
                Ok(mapped_id) => *id = mapped_id,
                Err(reason) => {
                    report.reject_section(reason);
                    continue 'members;
                }
            }
        }
        if !cmd.legacy {
            cutoff = model.rc_member_cutoff(elem);
            if cmd.modes.sections != CopyMode::Mirror {
                for (side, old) in ends.iter_mut().zip(model.member_end_sections(elem)) {
                    *side = side.or(old);
                }
            }
        }
        if current != next
            || model.member_end_sections(elem) != ends
            || model.rc_member_cutoff(elem) != cutoff
            || model.slit_factors(elem) != slit
        {
            let name = |id: Option<SectionId>| {
                id.and_then(|i| model.section(i))
                    .map_or_else(|| "未割当".into(), |s| s.display_name())
            };
            let previous = model.member_end_sections(elem);
            if current != next {
                report
                    .detail(
                        to,
                        Some(elem),
                        "中央断面",
                        name(current),
                        name(next),
                        if next.is_none() { "解除" } else { "割当" },
                    )
                    .mark_removal_if(next.is_none());
            }
            for (k, title) in ["i 端断面", "j 端断面"].into_iter().enumerate() {
                if previous[k] != ends[k] {
                    report
                        .detail(
                            to,
                            Some(elem),
                            title,
                            name(previous[k]),
                            name(ends[k]),
                            if ends[k].is_none() {
                                "解除"
                            } else {
                                "実端で対応"
                            },
                        )
                        .mark_removal_if(ends[k].is_none());
                }
            }
            count_section_change(current, next, report);
            model.elements[elem.index()].section = next;
            model.set_member_end_sections(elem, ends);
            model.set_rc_member_cutoff(elem, cutoff);
            model.set_slit_factors(elem, slit);
        }
    }

    let src_slabs = slabs_by_plan(model, ctx, cmd.from);
    let dst_slabs = slabs_by_plan(model, ctx, to);
    let src: Vec<(PlanKey, Option<SectionId>)> = model
        .slabs
        .iter()
        .filter(|sl| {
            cmd.includes_slab(model, sl.id) && slab_story(model, ctx, sl) == Some(cmd.from)
        })
        .filter_map(|sl| {
            let boundary = sl.boundary_coords(model)?;
            Some((ctx.geometry_key(cmd.from, &boundary)?, sl.section()))
        })
        .collect();
    for (key, src_sec) in src {
        if src_slabs.is_ambiguous(&key) {
            report.skipped += 1;
            continue;
        }
        let Some(&sid) = dst_slabs.get(&key) else {
            continue;
        };
        let current = model.slabs.get(sid.index()).and_then(|sl| sl.section());
        if cmd.modes.sections != CopyMode::Empty || current.is_none() {
            if let Some(reason) =
                crate::refs::rc_plate_section_error(model, src_sec, FrameSectionUse::Slab, sid)
            {
                report.reject_section(reason);
                continue;
            }
        }
        let Some(next) = resolve_section(
            model,
            cmd,
            &mut mapped,
            src_sec,
            current,
            dst_story_name,
            report,
        ) else {
            continue;
        };
        if let Some(reason) =
            crate::refs::rc_plate_section_error(model, next, FrameSectionUse::Slab, sid)
        {
            report.reject_section(reason);
            continue;
        }
        if let Some(sl) = model.slabs.get_mut(sid.index()) {
            if sl.plate.section != next {
                report
                    .detail(
                        to,
                        None,
                        &format!("床板 #{} 断面", sid.0),
                        section_label(sl.plate.section),
                        section_label(next),
                        if next.is_none() { "解除" } else { "割当" },
                    )
                    .mark_removal_if(next.is_none());
                count_section_change(sl.plate.section, next, report);
                sl.plate.section = next;
            }
        }
    }

    let src_sec_index = secondary_by_plan(model, ctx, cmd.from);
    let dst_sec = secondary_by_plan(model, ctx, to);
    let src: Vec<(SecondaryPlanKey, Option<SectionId>)> = all_secondary_slots(model)
        .into_iter()
        .filter_map(|slot| {
            let sm = secondary_at(model, slot)?;
            if !cmd.includes_secondary(sm.id) || secondary_story(model, ctx, sm) != Some(cmd.from) {
                return None;
            }
            let key = ctx.secondary_key(model, cmd.from, sm)?;
            Some(((sm.kind, key), sm.section))
        })
        .collect();
    for (key, src_sec) in src {
        if src_sec_index.is_ambiguous(&key) {
            report.skipped += 1;
            continue;
        }
        let Some(&slot) = dst_sec.get(&key) else {
            continue;
        };
        let Some(target) = secondary_at(model, slot) else {
            continue;
        };
        let id = target.id;
        let current = target.section;
        if cmd.modes.sections != CopyMode::Empty || current.is_none() {
            if let Some(reason) = crate::refs::rc_secondary_section_error(model, key.0, src_sec) {
                report.reject_section(format!("{id:?}: {reason}"));
                continue;
            }
        }
        let Some(next) = resolve_section(
            model,
            cmd,
            &mut mapped,
            src_sec,
            current,
            dst_story_name,
            report,
        ) else {
            continue;
        };
        if let Some(reason) = crate::refs::rc_secondary_section_error(model, key.0, next) {
            report.reject_section(format!("{id:?}: {reason}"));
            continue;
        }
        let Some(sm) = secondary_at_mut(model, slot) else {
            continue;
        };
        if sm.section != next {
            report
                .detail(
                    to,
                    None,
                    &format!("{} 断面", sm.name),
                    section_label(sm.section),
                    section_label(next),
                    if next.is_none() { "解除" } else { "割当" },
                )
                .mark_removal_if(next.is_none());
            count_section_change(sm.section, next, report);
            sm.section = next;
        }
    }
}

/// 複製元の断面参照を、複製先へ割り当てる参照へ読み替える。
fn resolve_section(
    model: &mut Model,
    cmd: &StoryTransfer,
    mapped: &mut HashMap<SectionId, SectionId>,
    src_sec: Option<SectionId>,
    current: Option<SectionId>,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) -> Option<Option<SectionId>> {
    if cmd.modes.sections == CopyMode::Empty && current.is_some() {
        return None;
    }
    let Some(src_sec) = src_sec else {
        return (cmd.modes.sections == CopyMode::Mirror).then_some(None);
    };
    section_for_story(model, mapped, src_sec, dst_story_name, None, report)
        .ok()
        .map(Some)
}

/// 断面の割当・解除の件数を数える。
fn count_section_change(
    before: Option<SectionId>,
    after: Option<SectionId>,
    report: &mut CopyStoryReport,
) {
    match after {
        Some(_) => report.sections_assigned += 1,
        None if before.is_some() => report.sections_cleared += 1,
        None => {}
    }
}

/// 複製先の階名を持つ断面を返す。無ければ複製元の断面を複製して作る。
fn section_for_story(
    model: &mut Model,
    mapped: &mut HashMap<SectionId, SectionId>,
    src: SectionId,
    dst_story_name: &str,
    required_use: Option<FrameSectionUse>,
    report: &mut CopyStoryReport,
) -> Result<SectionId, String> {
    if let Some(&id) = mapped.get(&src) {
        return Ok(id);
    }
    let Some(src_sec) = model.sections.get(src.index()).cloned() else {
        return Err(format!("断面 {} がありません", src.0));
    };
    if src_sec.floor.is_none() {
        return Ok(src);
    }
    let key = (src_sec.name.as_str(), Some(dst_story_name));
    if let Some(found) = model.sections.iter().find(|s| s.key() == key) {
        if let Some(usage) = required_use {
            found
                .require_use(usage)
                .map_err(|reason| format!("断面「{}」: {reason}", found.display_name()))?;
        }
        report.sections_reused += 1;
        let same_content = Section {
            id: found.id,
            floor: found.floor.clone(),
            ..src_sec.clone()
        } == *found;
        if !same_content {
            report.mismatched_sections.push(found.display_name());
        }
        mapped.insert(src, found.id);
        return Ok(found.id);
    }
    let id = SectionId(model.sections.len() as u32);
    let mut created = Section {
        id,
        floor: Some(dst_story_name.to_string()),
        ..src_sec
    };
    let mut plan = model.material_plan.clone();
    plan.copy_links(src, id);
    plan.refresh(&mut created).inspect_err(|reason| {
        report.rejection.get_or_insert_with(|| reason.clone());
    })?;
    model.material_plan = plan;
    report.created_sections.push(created.display_name());
    model.sections.push(created);
    report.sections_created += 1;
    mapped.insert(src, id);
    Ok(id)
}

fn section_for_new_member(
    model: &mut Model,
    mapped: &mut HashMap<SectionId, SectionId>,
    src: Option<SectionId>,
    story: &str,
    usage: FrameSectionUse,
    target_id: u32,
    report: &mut CopyStoryReport,
) -> Option<SectionId> {
    match section_for_story(model, mapped, src?, story, Some(usage), report) {
        Ok(id) => Some(id),
        Err(reason) => {
            let kind = if usage == FrameSectionUse::Slab {
                "床板"
            } else {
                usage.label()
            };
            report.reject_section(format!("{story} の新規{kind} ID {target_id}: {reason}"));
            None
        }
    }
}

fn mapped_datum(
    model: &Model,
    ctx: &Ctx,
    slab: &Slab,
    from: StoryId,
    to: StoryId,
) -> Option<sepika_core::model::SlabDatum> {
    use sepika_core::model::SlabDatum;
    let SlabDatum::Beam(source) = slab.plate.datum else {
        return Some(slab.plate.datum);
    };
    let (a, b) = model.support_member_axis(source)?;
    let key = ctx.geometry_key(from, &[a, b])?;
    let supports: HashSet<_> = model
        .floor_assignment_regions
        .regions
        .iter()
        .flat_map(|r| r.boundary.iter().map(|b| b.support))
        .filter(|&s| {
            let Some((u, v)) = model.support_member_axis(s) else {
                return false;
            };
            [u, v]
                .iter()
                .all(|p| model.story_at(&ctx.spans, p[2]) == Some(to))
                && ctx.geometry_key(to, &[u, v]).as_ref() == Some(&key)
        })
        .collect();
    (supports.len() == 1).then(|| SlabDatum::Beam(*supports.iter().next().unwrap()))
}

/// 床板（境界の形）を配る。新しく作った床板の ID を返す。
fn copy_regions(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    name: &str,
    report: &mut CopyStoryReport,
) -> Vec<SlabId> {
    let region_key = |story, id| {
        let points = model.floor_assignment_region_coords(id)?;
        if points.is_empty()
            || points
                .iter()
                .any(|p| model.story_at(&ctx.spans, p[2]) != Some(story))
        {
            return None;
        }
        ctx.geometry_key(story, &points)
    };
    let regions = |story| {
        PlanIndex::build(
            model
                .floor_assignment_regions
                .regions
                .iter()
                .filter_map(|r| Some((region_key(story, r.id)?, r.id))),
        )
    };
    let dst = regions(to);
    let src = regions(cmd.from);
    let mut changes = Vec::new();
    for r in &model.floor_assignment_regions.regions {
        if cmd
            .scope
            .as_ref()
            .is_some_and(|s| !s.floors.contains(&r.id))
        {
            continue;
        }
        let Some(key) = region_key(cmd.from, r.id) else {
            continue;
        };
        if src.get(&key) != Some(&r.id) {
            if cmd.scope.is_some() {
                report.skipped += 1;
            }
            continue;
        }
        let Some(&region) = dst.get(&key) else {
            report
                .detail(
                    to,
                    None,
                    "床板",
                    format!("床領域 #{}", r.id.0),
                    "保留".into(),
                    "対応する支持辺なし・重複",
                )
                .notice = CopyNotice::Held;
            report.skipped += 1;
            continue;
        };
        let before = model
            .floor_assignment_regions
            .get(region)
            .unwrap()
            .assignment;
        if cmd.modes.slabs == CopyMode::Empty && !before.is_unset() {
            continue;
        }
        if cmd.modes.slabs == CopyMode::Update && r.assignment.is_unset() {
            continue;
        }
        changes.push((r.id, region));
    }
    if cmd.scope.is_none() {
        report.skipped += src.ambiguous.len();
    }
    let mut created = Vec::new();
    let mut mapped = HashMap::new();
    // 床板の削除で SlabId が変わるので、領域から都度引き直し、新規登録は削除後に行う。
    changes.sort_by_key(|(id, _)| {
        model
            .floor_assignment_regions
            .get(*id)
            .unwrap()
            .assignment
            .plate()
            .is_some()
    });
    for (from, region) in changes {
        let source = model.floor_assignment_regions.get(from).unwrap().assignment;
        let before = model
            .floor_assignment_regions
            .get(region)
            .unwrap()
            .assignment;
        let item = format!("床領域 #{}", region.0);
        let old = if before.is_no_plate() {
            "版なし"
        } else if before.is_unset() {
            "未設定"
        } else {
            "床板あり"
        };
        if let Some(id) = source.plate() {
            let slab = model.slabs[id.index()].clone();
            let Some(datum) = mapped_datum(model, ctx, &slab, cmd.from, to) else {
                report.skipped += 1;
                report
                    .detail(
                        to,
                        None,
                        &item,
                        old.into(),
                        old.into(),
                        "基準梁を対応付けられません",
                    )
                    .notice = CopyNotice::Held;
                continue;
            };
            if let Some(existing) = before.plate() {
                let target = &mut model.slabs[existing.index()];
                let original = target.clone();
                target.plate.datum = datum;
                target.plate.method = slab.method();
                target.plate.one_way = slab.one_way();
                target.reference_story = slab.reference_story.map(|_| to);
                target.vertical_eccentricity_mm = slab.vertical_eccentricity_mm;
                if *target != original {
                    report.slabs_updated += 1;
                    report.detail(
                        to,
                        None,
                        &item,
                        old.into(),
                        "床板あり".into(),
                        "伝達方法・高さを更新",
                    );
                }
                if let Err(reason) = regions::check_slab(model, &slab, existing, false) {
                    report.rejection = Some(reason);
                    return created;
                }
                continue;
            }
            let plate = SlabPlate {
                datum,
                method: slab.method(),
                one_way: slab.one_way(),
                ..Default::default()
            };
            let new = SlabId(model.slabs.len() as u32);
            let inverse = crate::AssignSlabToFloorPlateRegion { region, plate }.apply(model);
            if inverse.is_noop()
                || inverse.rejection().is_some()
                || model.slabs.len() <= new.index()
            {
                report.skipped += 1;
                continue;
            }
            let section = section_for_new_member(
                model,
                &mut mapped,
                slab.section(),
                name,
                FrameSectionUse::Slab,
                new.0,
                report,
            );
            let target = &mut model.slabs[new.index()];
            target.plate.section = section;
            target.reference_story = slab.reference_story.map(|_| to);
            target.vertical_eccentricity_mm = slab.vertical_eccentricity_mm;
            if let Err(reason) = regions::check_slab(model, &slab, new, true) {
                report.rejection = Some(reason);
                return created;
            }
            report.slabs_created += 1;
            created.push(new);
            report.detail(to, None, &item, old.into(), "床板あり".into(), "追加");
            if let Some(points) = model.floor_assignment_region_coords(region) {
                report.mark_new(points);
            }
        } else if before != source {
            let inverse = if source.is_no_plate() {
                crate::SetFloorPlateRegionNoPlate { region }.apply(model)
            } else {
                crate::UnsetFloorPlateRegion { region }.apply(model)
            };
            if inverse.is_noop() || inverse.rejection().is_some() {
                report.skipped += 1;
                continue;
            }
            let delete = before.plate().is_some();
            if delete {
                report.slabs_deleted += 1;
            } else {
                report.slabs_updated += 1;
            }
            report
                .detail(
                    to,
                    None,
                    &item,
                    old.into(),
                    if source.is_no_plate() {
                        "版なし"
                    } else {
                        "未設定"
                    }
                    .into(),
                    if delete {
                        "床板を削除"
                    } else {
                        "割当変更"
                    },
                )
                .mark_removal_if(delete);
        }
    }
    created
}

fn copy_slabs(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    dz: f64,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) -> Vec<SlabId> {
    if !cmd.legacy {
        return copy_regions(model, ctx, cmd, to, dst_story_name, report);
    }
    if cmd.modes.slabs == CopyMode::Mirror {
        let src_keys: HashSet<PlanKey> = model
            .slabs
            .iter()
            .filter(|sl| {
                cmd.includes_slab(model, sl.id) && slab_story(model, ctx, sl) == Some(cmd.from)
            })
            .filter_map(|sl| {
                let boundary = sl.boundary_nodes(model)?;
                ctx.key(model, cmd.from, &boundary)
            })
            .collect();
        let doomed: Vec<SlabId> = model
            .slabs
            .iter()
            .filter(|sl| slab_story(model, ctx, sl) == Some(to))
            .filter(|sl| {
                let Some(boundary) = sl.boundary_nodes(model) else {
                    return false;
                };
                ctx.key(model, to, &boundary)
                    .is_some_and(|k| !src_keys.contains(&k))
                    && boundary.iter().all(|&n| ctx.maps_back(model, n, dz))
            })
            .map(|sl| sl.id)
            .collect();
        for id in doomed.into_iter().rev() {
            let inverse = crate::DeleteSlab { id }.apply(model);
            if !inverse.is_noop() {
                report.slabs_deleted += 1;
            }
        }
    }

    let existing = slabs_by_plan(model, ctx, to);
    let src: Vec<Slab> = model
        .slabs
        .iter()
        .filter(|sl| {
            cmd.includes_slab(model, sl.id) && slab_story(model, ctx, sl) == Some(cmd.from)
        })
        .cloned()
        .collect();
    let mut mapped: HashMap<SectionId, SectionId> = HashMap::new();
    let mut created = Vec::new();
    for sl in src {
        let Some(src_boundary) = sl.boundary_nodes(model) else {
            report.skipped += 1;
            continue;
        };
        let Some(key) = ctx.key(model, cmd.from, &src_boundary) else {
            report.skipped += 1;
            continue;
        };
        if existing.get(&key).is_some() {
            continue;
        }
        if existing.is_ambiguous(&key) {
            report.skipped += 1;
            continue;
        }
        let Some(boundary) = src_boundary
            .iter()
            .map(|n| ctx.mapped_node(model, *n, dz))
            .collect::<Option<Vec<_>>>()
        else {
            report.skipped += 1;
            continue;
        };
        let Some(datum) = mapped_datum(model, ctx, &sl, cmd.from, to) else {
            report.skipped += 1;
            continue;
        };
        let plate = SlabPlate {
            datum,
            method: sl.method(),
            one_way: sl.one_way(),
            ..Default::default()
        };
        // 3点未満でも既存領域に一致し得るため、長さをassertする追加helperより先に照合する。
        let id = match model.assign_enclosed_slab_to_matching_region(&boundary, plate.clone()) {
            Some(id) => id,
            None => model.add_enclosed_slab_from_nodes(&boundary, plate),
        };
        model.slabs[id.index()].plate.section = section_for_new_member(
            model,
            &mut mapped,
            sl.section(),
            dst_story_name,
            FrameSectionUse::Slab,
            id.0,
            report,
        );
        model.slabs[id.index()].reference_story = sl.reference_story.map(|_| to);
        model.slabs[id.index()].vertical_eccentricity_mm = sl.vertical_eccentricity_mm;
        created.push(id);
        report.slabs_created += 1;
    }
    created
}

/// 床の面荷重・用途を配る。
fn copy_slab_loads(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    created: &[SlabId],
    report: &mut CopyStoryReport,
) {
    let src_index = slabs_by_plan(model, ctx, cmd.from);
    let dst = slabs_by_plan(model, ctx, to);
    let src: Vec<(
        PlanKey,
        Vec<sepika_core::model::AreaLoad>,
        Option<SlabUsage>,
    )> = model
        .slabs
        .iter()
        .filter(|sl| {
            cmd.includes_slab(model, sl.id) && slab_story(model, ctx, sl) == Some(cmd.from)
        })
        .filter_map(|sl| {
            let boundary = sl.boundary_coords(model)?;
            Some((
                ctx.geometry_key(cmd.from, &boundary)?,
                sl.plate.loads.clone(),
                sl.plate.usage,
            ))
        })
        .collect();
    for (key, mut loads, mut usage) in src {
        if src_index.is_ambiguous(&key) {
            report.skipped += 1;
            continue;
        }
        let Some(&sid) = dst.get(&key) else {
            report.skipped += 1;
            continue;
        };
        let is_new = created.contains(&sid);
        let Some(sl) = model.slabs.get_mut(sid.index()) else {
            continue;
        };
        let plate = &mut sl.plate;
        if cmd.modes.loads == CopyMode::Update {
            if loads.is_empty() {
                loads = plate.loads.clone();
            }
            usage = usage.or(plate.usage);
        }
        if cmd.modes.loads == CopyMode::Empty
            && !is_new
            && (!plate.loads.is_empty() || plate.usage.is_some())
        {
            continue;
        }
        let changed = plate.loads != loads || plate.usage != usage;
        if changed {
            let removed = loads.is_empty() && !plate.loads.is_empty()
                || usage.is_none() && plate.usage.is_some();
            let label = |n: usize, u: Option<SlabUsage>| {
                format!(
                    "面荷重{n}件・用途{}",
                    if u.is_some() { "あり" } else { "なし" }
                )
            };
            report
                .detail(
                    to,
                    None,
                    &format!("床板 #{} 荷重", sid.0),
                    label(plate.loads.len(), plate.usage),
                    label(loads.len(), usage),
                    if removed { "削除・解除" } else { "更新" },
                )
                .mark_removal_if(removed);
        }
        plate.loads = loads;
        plate.usage = usage;
        if changed && !is_new {
            report.slabs_updated += 1;
        }
    }
}

fn should_delete_copied_secondary(
    model: &Model,
    ctx: &Ctx,
    to: StoryId,
    dz: f64,
    sm: &SecondaryMember,
    src_keys: &HashSet<SecondaryPlanKey>,
) -> bool {
    if secondary_story(model, ctx, sm) != Some(to) {
        return false;
    }
    let Some(nodes) = secondary_nodes(model, sm) else {
        return false;
    };
    let unmatched = ctx
        .key(model, to, &nodes)
        .is_some_and(|k| !src_keys.contains(&(sm.kind, k)));
    let in_src_plan = nodes.iter().all(|&n| ctx.maps_back(model, n, dz));
    unmatched && in_src_plan
}

/// 二次部材（小梁・間柱）の形を配る。
fn copy_secondary(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    dz: f64,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) {
    let supports = (cmd.placement || cmd.scope.is_some())
        .then(|| placement::Supports::build(model, ctx, cmd.from, to));
    let source = secondary_by_plan(model, ctx, cmd.from);
    if cmd.scope.is_none() && cmd.modes.secondary == CopyMode::Mirror {
        let targets = secondary_by_plan(model, ctx, to);
        let mut src_keys: HashSet<SecondaryPlanKey> = all_secondary_slots(model)
            .into_iter()
            .filter_map(|slot| {
                let sm = secondary_at(model, slot)?;
                if secondary_story(model, ctx, sm) != Some(cmd.from) {
                    return None;
                }
                ctx.secondary_key(model, cmd.from, sm).map(|k| (sm.kind, k))
            })
            .collect();
        src_keys.extend(targets.ambiguous);
        for sm in model.beams().chain(model.posts()) {
            if should_delete_copied_secondary(model, ctx, to, dz, sm, &src_keys) {
                report
                    .detail(to, None, "二次部材", sm.name.clone(), "なし".into(), "削除")
                    .notice = CopyNotice::Removal;
            }
        }
        let before = secondary_count(model);
        let delete_beams: Vec<bool> = model
            .unassigned_beams
            .iter()
            .map(|sm| should_delete_copied_secondary(model, ctx, to, dz, sm, &src_keys))
            .collect();
        let mut ji = 0usize;
        model.unassigned_beams.retain(|_| {
            let keep = !delete_beams[ji];
            ji += 1;
            keep
        });
        let delete_posts: Vec<bool> = model
            .unassigned_posts
            .iter()
            .map(|sm| should_delete_copied_secondary(model, ctx, to, dz, sm, &src_keys))
            .collect();
        let mut pi = 0usize;
        model.unassigned_posts.retain(|_| {
            let keep = !delete_posts[pi];
            pi += 1;
            keep
        });
        let region_beam_deletes: Vec<Vec<bool>> = model
            .floor_regions
            .iter()
            .map(|region| {
                region
                    .secondary_beams
                    .iter()
                    .map(|sm| should_delete_copied_secondary(model, ctx, to, dz, sm, &src_keys))
                    .collect()
            })
            .collect();
        for (region, delete) in model.floor_regions.iter_mut().zip(region_beam_deletes) {
            let mut k = 0usize;
            region.secondary_beams.retain(|_| {
                let keep = !delete[k];
                k += 1;
                keep
            });
        }
        let region_post_deletes: Vec<Vec<bool>> = model
            .wall_regions
            .iter()
            .map(|region| {
                region
                    .posts
                    .iter()
                    .map(|sm| should_delete_copied_secondary(model, ctx, to, dz, sm, &src_keys))
                    .collect()
            })
            .collect();
        for (region, delete) in model.wall_regions.iter_mut().zip(region_post_deletes) {
            let mut k = 0usize;
            region.posts.retain(|_| {
                let keep = !delete[k];
                k += 1;
                keep
            });
        }
        report.secondary_deleted += before - secondary_count(model);
    }

    let existing = secondary_by_plan(model, ctx, to);
    let src: Vec<SecondaryMember> = all_secondary_slots(model)
        .into_iter()
        .filter_map(|slot| secondary_at(model, slot))
        .filter(|sm| {
            cmd.includes_secondary(sm.id) && secondary_story(model, ctx, sm) == Some(cmd.from)
        })
        .cloned()
        .collect();
    let mut mapped: HashMap<SectionId, SectionId> = HashMap::new();
    for mut sm in src {
        let nodes = secondary_nodes(model, &sm);
        if nodes.is_none() && !cmd.placement && cmd.scope.is_none() {
            report.skipped += 1;
            continue;
        }
        let Some(plan) = ctx.secondary_key(model, cmd.from, &sm) else {
            report.skipped += 1;
            continue;
        };
        let key = (sm.kind, plan);
        if source.is_ambiguous(&key) {
            report.skipped += 1;
            report.detail(
                to,
                None,
                "二次部材",
                sm.name.clone(),
                "除外".into(),
                "複製元が重複",
            );
            continue;
        }
        if let Some(&slot) = existing.get(&key) {
            if cmd.modes.secondary != CopyMode::Empty && !cmd.legacy {
                let Some(target) = secondary_at(model, slot) else {
                    continue;
                };
                let first = |story, sm: &SecondaryMember| {
                    ctx.geometry_key(story, &[model.secondary_member_end_points(sm)?.0])
                };
                if first(to, target) != first(cmd.from, &sm)
                    || std::mem::discriminant(&sm.ends) != std::mem::discriminant(&target.ends)
                {
                    report.skipped += 1;
                    continue;
                }
                let target = secondary_at_mut(model, slot).unwrap();
                let old = target.clone();
                target.display_local_axis = sm.display_local_axis;
                target.end_offsets_mm = sm.end_offsets_mm;
                target.gravity_end_shares = sm.gravity_end_shares;
                target.lateral_bracing_exclusions = sm.lateral_bracing_exclusions;
                if *target != old {
                    report.secondary_updated += 1;
                    report.detail(
                        to,
                        None,
                        "二次部材",
                        old.name,
                        target.name.clone(),
                        "端部・荷重分担を更新",
                    );
                }
            }
            continue;
        }
        if existing.is_ambiguous(&key) {
            report.skipped += 1;
            continue;
        }
        let (id, ends) = if let Some(supports) = &supports {
            let Some(ends) = supports.ends(sm.ends, &mut sm.post_distances) else {
                report
                    .detail(
                        to,
                        None,
                        "二次部材",
                        sm.name.clone(),
                        "保留".into(),
                        "対応する支持材なし・重複",
                    )
                    .notice = CopyNotice::Held;
                report.skipped += 1;
                continue;
            };
            (model.alloc_secondary_member_id(), ends)
        } else {
            let Some([i, j]) = nodes else { continue };
            let (Some(a), Some(b)) = (ctx.mapped_node(model, i, dz), ctx.mapped_node(model, j, dz))
            else {
                report.skipped += 1;
                continue;
            };
            let supported = [
                true,
                !matches!(sm.ends, SecondaryMemberEnds::Cantilever { .. }),
            ];
            let coords = [a, b].map(|id| model.nodes[id.index()].coord);
            let id = model.alloc_secondary_member_id();
            (
                id,
                model.secondary_ends_from_coords(id, sm.kind, coords, supported),
            )
        };
        if !cmd.legacy && matches!(ends, SecondaryMemberEnds::Detached(_)) {
            report.skipped += 1;
            continue;
        }
        let section = section_for_new_member(
            model,
            &mut mapped,
            sm.section,
            dst_story_name,
            sm.kind.section_use(),
            id.0,
            report,
        );
        let new_sm = SecondaryMember {
            display_local_axis: sm.display_local_axis,
            id,
            end_offsets_mm: sm.end_offsets_mm,
            gravity_end_shares: sm.gravity_end_shares,
            lateral_bracing_exclusions: sm.lateral_bracing_exclusions,
            post_distances: sm.post_distances,
            kind: sm.kind,
            ends,
            section,
            name: sm.name.clone(),
        };
        match sm.kind {
            SecondaryMemberKind::Beam => model.unassigned_beams.push(new_sm),
            SecondaryMemberKind::Post => model.unassigned_posts.push(new_sm),
        }
        report.detail(to, None, "二次部材", "なし".into(), sm.name, "追加");
        if let Some((a, b)) = model
            .secondary_member(id)
            .and_then(|sm| model.secondary_member_end_points(sm))
        {
            report.mark_new(vec![a, b]);
        }
        report.secondary_created += 1;
    }
}

/// 部材荷重を複製先の材長へ合わせる。合わせられない場合は `None`。
fn fit_member_load(
    load: &sepika_core::model::MemberLoad,
    dst_len: f64,
) -> Option<sepika_core::model::MemberLoadKind> {
    let mut candidate = load.clone();
    if candidate.extent == sepika_core::model::MemberLoadExtent::FullLengthUniform {
        if let sepika_core::model::MemberLoadKind::Distributed { w1, w2, .. } = candidate.kind {
            candidate.kind = sepika_core::model::MemberLoadKind::Distributed {
                a: 0.0,
                b: dst_len,
                w1,
                w2,
            };
        }
    }
    candidate.validate_extent(dst_len).ok()?;
    Some(candidate.kind)
}

/// 荷重ケースの節点荷重・部材荷重を配る。
/// 対象は利用者が入れた分（`LoadSource::Manual`）だけとする。
fn copy_case_loads(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    dz: f64,
    report: &mut CopyStoryReport,
) {
    let dst_members = members_by_plan(model, ctx, to);
    let src_members = members_by_plan(model, ctx, cmd.from);
    let src_nodes: Vec<NodeId> = model
        .nodes
        .iter()
        .filter(|n| ctx.stories.get(n.id.index()) == Some(&Some(cmd.from)))
        .map(|n| n.id)
        .collect();
    let node_map: HashMap<NodeId, NodeId> = src_nodes
        .into_iter()
        .filter_map(|n| {
            let target = ctx.mapped_node(model, n, dz)?;
            (ctx.stories.get(target.index()) == Some(&Some(to))
                && ctx.mapped_node(model, target, -dz) == Some(n))
            .then_some((n, target))
        })
        .collect();
    let elem_map: HashMap<ElemId, (ElemId, f64)> = model
        .elements
        .iter()
        .filter(|e| model.input_member_story(e, &ctx.stories) == Some(cmd.from))
        .filter_map(|e| {
            let k = ctx.key(model, cmd.from, &e.nodes)?;
            if src_members.is_ambiguous(&k) {
                return None;
            }
            let &dst = dst_members.get(&k)?;
            let dst_elem = model.elements.get(dst.index())?;
            if e.kind != dst_elem.kind
                || k.len() != 2
                || k[0] == k[1]
                || ctx.point_key(model, cmd.from, e.nodes[0])
                    != ctx.point_key(model, to, dst_elem.nodes[0])
                || e.local_axis != dst_elem.local_axis
            {
                if cmd.includes(e.id) {
                    report
                        .detail(
                            to,
                            Some(dst),
                            "部材荷重",
                            "".into(),
                            "保留".into(),
                            "端順・局所軸・種別を確認",
                        )
                        .notice = CopyNotice::Held;
                    report.skipped += 1;
                }
                return None;
            }
            Some((e.id, (dst, model.member_length(dst_elem))))
        })
        .collect();
    let dst_nodes: HashSet<NodeId> = if cmd.scope.is_some() {
        HashSet::new()
    } else {
        node_map.values().copied().collect()
    };
    let dst_elems: HashSet<ElemId> = elem_map
        .iter()
        .filter(|(src, _)| cmd.includes(**src))
        .map(|(_, (e, _))| *e)
        .collect();

    let mut unfit = 0usize;
    for i in 0..model.load_cases.len() {
        let lc = &model.load_cases[i];
        let mut add_nodal = Vec::new();
        for nl in lc.nodal.iter().filter(|l| !l.source.is_auto()) {
            if let Some(&n) = node_map.get(&nl.node).filter(|_| cmd.scope.is_none()) {
                add_nodal.push(sepika_core::model::NodalLoad {
                    node: n,
                    ..nl.clone()
                });
            } else if cmd.scope.is_none()
                && ctx.stories.get(nl.node.index()) == Some(&Some(cmd.from))
            {
                report.skipped += 1;
                report
                    .detail(
                        to,
                        None,
                        &format!("{} 節点 #{}", lc.name, nl.node.0),
                        "節点荷重".into(),
                        "保留".into(),
                        "対応節点なし・重複",
                    )
                    .notice = CopyNotice::Held;
            }
        }
        let mut add_member = Vec::new();
        let mut blocked = HashSet::new();
        for ml in lc.member.iter().filter(|l| !l.source.is_auto()) {
            if !cmd.includes(ml.elem) {
                continue;
            }
            let Some(&(e, dst_len)) = elem_map.get(&ml.elem) else {
                continue;
            };
            use sepika_core::model::LoadPosition;
            let mut copy = ml.clone();
            let mapped = copy.extent.positions_mut().try_for_each(|pos| {
                match pos {
                    LoadPosition::Node(id) => *id = *node_map.get(id)?,
                    LoadPosition::Member(id) => *id = elem_map.get(id)?.0,
                    _ => {}
                }
                Some(())
            });
            let Ok(kind) = model.resolved_load_kind(e, &copy.extent, &copy.kind) else {
                unfit += 1;
                blocked.insert(e);
                continue;
            };
            if mapped.is_none() {
                unfit += 1;
                blocked.insert(e);
                continue;
            }
            copy.kind = kind;
            match fit_member_load(&copy, dst_len) {
                Some(kind) => add_member.push(sepika_core::model::MemberLoad {
                    elem: e,
                    kind,
                    ..copy
                }),
                None => {
                    unfit += 1;
                    blocked.insert(e);
                }
            }
        }
        let lc = &mut model.load_cases[i];
        let mode = cmd.modes.loads;
        let case = lc.name.clone();
        let mut merge = |target: Option<ElemId>, label: String, before: usize, after: usize| {
            if before == 0 && after == 0 {
                return false;
            }
            let (change, reason) = match (mode, before, after) {
                (CopyMode::Empty, 1.., _) => (false, "入力済み"),
                (CopyMode::Update, _, 0) => (false, "元は未入力"),
                (_, _, 0) => (true, "削除"),
                (_, 0, _) => (true, "追加"),
                _ => (true, "置換"),
            };
            report
                .detail(
                    to,
                    target,
                    &format!("{case} {label}"),
                    format!("{before}件"),
                    if change {
                        format!("{after}件")
                    } else {
                        "維持".into()
                    },
                    reason,
                )
                .mark_removal_if(change && after == 0);
            if change {
                report.loads_removed += before;
                report.loads_copied += after;
            }
            change
        };
        merge_loads(
            cmd.legacy,
            &mut lc.nodal,
            add_nodal,
            &dst_nodes,
            |l| (!l.source.is_auto()).then_some(l.node),
            |n, b, a| merge(None, format!("節点 #{}", n.0), b, a),
        );
        merge_loads(
            cmd.legacy,
            &mut lc.member,
            add_member,
            &dst_elems,
            |l| (!l.source.is_auto()).then_some(l.elem),
            |e, b, a| {
                if blocked.contains(&e) && (!cmd.legacy || b != 0) {
                    return false;
                }
                merge(Some(e), "部材荷重".into(), b, a)
            },
        );
        for id in blocked {
            if !cmd.legacy {
                report
                    .detail(
                        to,
                        Some(id),
                        &format!("{case} 部材荷重"),
                        "既存".into(),
                        "維持".into(),
                        "載荷範囲・参照先不適合、同じ組を保留",
                    )
                    .notice = CopyNotice::Held;
            }
        }
    }
    report.loads_unfit += unfit;
}

fn merge_loads<T: PartialEq, K: Copy + Ord + std::hash::Hash>(
    legacy: bool,
    current: &mut Vec<T>,
    additions: Vec<T>,
    targets: &HashSet<K>,
    key: impl Fn(&T) -> Option<K>,
    mut replace: impl FnMut(K, usize, usize) -> bool,
) {
    let mut groups = std::collections::BTreeMap::<K, (Vec<&T>, Vec<&T>)>::new();
    for l in current.iter() {
        if let Some(id) = key(l).filter(|k| targets.contains(k)) {
            groups.entry(id).or_default().0.push(l);
        }
    }
    for l in &additions {
        if let Some(id) = key(l).filter(|k| targets.contains(k)) {
            groups.entry(id).or_default().1.push(l);
        }
    }
    let changed: HashSet<_> = groups
        .into_iter()
        .filter_map(|(id, (before, after))| {
            ((legacy || before != after) && replace(id, before.len(), after.len())).then_some(id)
        })
        .collect();
    let applies = |l: &T| key(l).is_some_and(|k| changed.contains(&k));
    current.retain(|l| !applies(l));
    current.extend(additions.into_iter().filter(applies));
}
