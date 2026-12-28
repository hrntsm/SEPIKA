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
//! **部材と節点は作らない。** 架構そのものは作成ウィザードか手作業で先に用意されて
//! いる前提で、この機能の役目は断面・荷重・床割りを配ることである。相手が見つから
//! なかった分は件数を [`CopyStoryReport`] で返し、呼び出し側が利用者へ示す。
//!
//! 床と二次部材だけは、必要な節点がそろっていれば新しく作る（複製元にしかない床を
//! 配れないと、床割りを配るという目的が果たせないため）。
//!
//! **断面の中身（寸法・材料）は書き換えない。** 複製先の階名を持つ同じ符号の断面が
//! 既にあれば、寸法が違ってもそれを使う。断面はどの階の部材からでも参照できるため、
//! 中身を書き換えると複製の対象範囲の外にある部材まで変わってしまう。寸法が食い違う
//! 場合は [`CopyStoryReport::mismatched_sections`] で名指しし、利用者が判断する。

use super::*;
use sepika_core::ids::{ElemId, NodeId, SectionId, SlabId, StoryId};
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
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CopyStoryReport {
    /// 断面を割り当てた部材の数。
    pub sections_assigned: usize,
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

impl CopyStoryReport {
    fn reject_section(&mut self, reason: String) {
        self.sections_rejected += 1;
        self.section_rejection_reasons.push(reason);
    }

    /// 何か 1 つでも複製したか。
    pub fn changed(&self) -> bool {
        self.sections_assigned > 0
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
    /// 標高の代表値。
    z: Axis1d,
    /// 節点ごとの正規化キー（`model.nodes` と同順）。
    keys: Vec<(usize, usize, usize)>,
    /// 正規化キー → 節点。
    by_key: HashMap<(usize, usize, usize), NodeId>,
}

impl CoordIndex {
    fn build(model: &Model) -> Self {
        let x = Axis1d::build(model.nodes.iter().map(|n| n.coord[0]));
        let y = Axis1d::build(model.nodes.iter().map(|n| n.coord[1]));
        let z = Axis1d::build(model.nodes.iter().map(|n| n.coord[2]));
        let mut keys = Vec::with_capacity(model.nodes.len());
        let mut by_key = HashMap::new();
        for n in &model.nodes {
            let k = (
                x.find(n.coord[0]).unwrap_or(0),
                y.find(n.coord[1]).unwrap_or(0),
                z.find(n.coord[2]).unwrap_or(0),
            );
            keys.push(k);
            by_key.entry(k).or_insert(n.id);
        }
        Self { z, keys, by_key }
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
type PointKey = (usize, usize, i64);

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

impl CopyStory {
    /// 複製を試したときの結果を、モデルを変えずに求める（ダイアログの事前表示用）。
    ///
    /// 新しく作る断面の一覧も同じ結果（[`CopyStoryReport::created_sections`]）へ含める。
    /// モデルを丸ごと複製して試算するため、一覧のためだけにもう一度走らせない。
    pub fn preview(&self, model: &Model) -> CopyStoryReport {
        match self.copied_model(model) {
            Ok((_, report)) => report,
            Err(reason) => CopyStoryReport {
                rejection: Some(reason),
                ..Default::default()
            },
        }
    }

    fn copied_model(&self, model: &Model) -> Result<(Model, CopyStoryReport), String> {
        if self.targets.slabs {
            model
                .validate_member_hysteresis_attr_refs()
                .map_err(|e| e.to_string())?;
            model
                .validate_damper_attr_refs()
                .map_err(|e| e.to_string())?;
        }
        model.validate_section_uses().map_err(|e| e.to_string())?;
        let mut probe = model.clone();
        let report = copy_into(&mut probe, self);
        if let Some(reason) = report.rejection {
            return Err(reason);
        }
        if let Some(reason) = copied_secondary_overlap(model, &probe) {
            return Err(reason);
        }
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

impl EditCommand for CopyStory {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if !self.targets.any() {
            return Box::new(Noop);
        }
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

/// モデル全体を復元する逆操作（[`CopyStory`] 専用）。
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
    /// 階ごとの帰属区間 `(下端, 上端)`（`model.stories` と同順）。
    spans: Vec<(f64, f64)>,
}

impl Ctx {
    fn build(model: &Model) -> Self {
        Self {
            stories: model.node_stories(),
            coords: CoordIndex::build(model),
            spans: model.story_spans(),
        }
    }

    fn point_key(&self, model: &Model, story: StoryId, node: NodeId) -> Option<PointKey> {
        let (bottom, top) = *self.spans.get(story.index())?;
        let plan = self.coords.plan(node)?;
        let z = model.nodes.get(node.index())?.coord[2];
        Some((plan.0, plan.1, level_tag(z, bottom, top)))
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

    /// 複製元の節点に対応する複製先の節点（同じ平面位置で標高差 `dz`）。
    fn mapped_node(&self, model: &Model, src: NodeId, dz: f64) -> Option<NodeId> {
        let plan = self.coords.plan(src)?;
        let z = model.nodes.get(src.index())?.coord[2] + dz;
        self.coords.at(plan, z)
    }

    /// 複製先の節点が、複製元の階にも対応する節点を持つか。
    fn maps_back(&self, model: &Model, dst: NodeId, dz: f64) -> bool {
        self.mapped_node(model, dst, -dz).is_some()
    }
}

/// 複製の本体。
fn copy_into(model: &mut Model, cmd: &CopyStory) -> CopyStoryReport {
    let mut report = CopyStoryReport::default();
    let ctx = Ctx::build(model);
    for &to in &cmd.to {
        if to == cmd.from {
            continue;
        }
        copy_one(model, &ctx, cmd, to, &mut report);
    }
    report.mismatched_sections.sort();
    report.mismatched_sections.dedup();
    report.created_sections.dedup();
    report
}

fn copy_one(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &CopyStory,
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

    if cmd.targets.sections {
        copy_sections(model, ctx, cmd, to, &dst_story_name, report);
    }
    let created_slabs = if cmd.targets.slabs {
        copy_slabs(model, ctx, cmd, to, dz, &dst_story_name, report)
    } else {
        Vec::new()
    };
    if cmd.targets.secondary {
        copy_secondary(model, ctx, cmd, to, dz, &dst_story_name, report);
    }
    if cmd.targets.loads {
        copy_slab_loads(model, ctx, cmd, to, &created_slabs, report);
        copy_case_loads(model, ctx, cmd, to, dz, report);
    }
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
        let boundary = sl.boundary_nodes(model)?;
        Some((ctx.key(model, story, &boundary)?, sl.id))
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
        let key = ctx.key(model, story, &secondary_nodes(model, sm)?)?;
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
        None => slab.reference_node(model).into_iter().collect(),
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

/// 断面の割当を配る（部材・床・二次部材）。
fn copy_sections(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &CopyStory,
    to: StoryId,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) {
    let mut mapped: HashMap<SectionId, SectionId> = HashMap::new();

    let dst = members_by_plan(model, ctx, to);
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
        let Some(&elem) = dst.get(&key) else {
            report.skipped += 1;
            continue;
        };
        let Some(target) = model.elements.get(elem.index()) else {
            report.skipped += 1;
            continue;
        };
        let current = target.section;
        if !cmd.overwrite && current.is_some() {
            continue;
        }
        let mut ends = model.member_end_sections(src_elem);
        let mut cutoff = model.rc_member_cutoff(src_elem);
        let slit = model.slit_factors(src_elem);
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
        if current != next
            || model.member_end_sections(elem) != ends
            || model.rc_member_cutoff(elem) != cutoff
            || model.slit_factors(elem) != slit
        {
            count_section_change(current, next, report);
            model.elements[elem.index()].section = next;
            model.set_member_end_sections(elem, ends);
            model.set_rc_member_cutoff(elem, cutoff);
            model.set_slit_factors(elem, slit);
        }
    }

    let dst_slabs = slabs_by_plan(model, ctx, to);
    let src: Vec<(PlanKey, Option<SectionId>)> = model
        .slabs
        .iter()
        .filter(|sl| slab_story(model, ctx, sl) == Some(cmd.from))
        .filter_map(|sl| {
            let boundary = sl.boundary_nodes(model)?;
            Some((ctx.key(model, cmd.from, &boundary)?, sl.section()))
        })
        .collect();
    for (key, src_sec) in src {
        let Some(&sid) = dst_slabs.get(&key) else {
            continue;
        };
        let current = model.slabs.get(sid.index()).and_then(|sl| sl.section());
        if cmd.overwrite || current.is_none() {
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
                count_section_change(sl.plate.section, next, report);
                sl.plate.section = next;
            }
        }
    }

    let dst_sec = secondary_by_plan(model, ctx, to);
    let src: Vec<(SecondaryPlanKey, Option<SectionId>)> = all_secondary_slots(model)
        .into_iter()
        .filter_map(|slot| {
            let sm = secondary_at(model, slot)?;
            if secondary_story(model, ctx, sm) != Some(cmd.from) {
                return None;
            }
            let key = ctx.key(model, cmd.from, &secondary_nodes(model, sm)?)?;
            Some(((sm.kind, key), sm.section))
        })
        .collect();
    for (key, src_sec) in src {
        let Some(&slot) = dst_sec.get(&key) else {
            continue;
        };
        let Some(target) = secondary_at(model, slot) else {
            continue;
        };
        let id = target.id;
        let current = target.section;
        if cmd.overwrite || current.is_none() {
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
            count_section_change(sm.section, next, report);
            sm.section = next;
        }
    }
}

/// 複製元の断面参照を、複製先へ割り当てる参照へ読み替える。
fn resolve_section(
    model: &mut Model,
    cmd: &CopyStory,
    mapped: &mut HashMap<SectionId, SectionId>,
    src_sec: Option<SectionId>,
    current: Option<SectionId>,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) -> Option<Option<SectionId>> {
    if !cmd.overwrite && current.is_some() {
        return None;
    }
    let Some(src_sec) = src_sec else {
        return cmd.overwrite.then_some(None);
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

/// 床板（境界の形）を配る。新しく作った床板の ID を返す。
fn copy_slabs(
    model: &mut Model,
    ctx: &Ctx,
    cmd: &CopyStory,
    to: StoryId,
    dz: f64,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) -> Vec<SlabId> {
    if cmd.overwrite {
        let src_keys: HashSet<PlanKey> = model
            .slabs
            .iter()
            .filter(|sl| slab_story(model, ctx, sl) == Some(cmd.from))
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
        .filter(|sl| slab_story(model, ctx, sl) == Some(cmd.from))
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
        let plate = SlabPlate {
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
    cmd: &CopyStory,
    to: StoryId,
    created: &[SlabId],
    report: &mut CopyStoryReport,
) {
    let dst = slabs_by_plan(model, ctx, to);
    let src: Vec<(
        PlanKey,
        Vec<sepika_core::model::AreaLoad>,
        Option<SlabUsage>,
    )> = model
        .slabs
        .iter()
        .filter(|sl| slab_story(model, ctx, sl) == Some(cmd.from))
        .filter_map(|sl| {
            let boundary = sl.boundary_nodes(model)?;
            Some((
                ctx.key(model, cmd.from, &boundary)?,
                sl.plate.loads.clone(),
                sl.plate.usage,
            ))
        })
        .collect();
    for (key, loads, usage) in src {
        let Some(&sid) = dst.get(&key) else {
            report.skipped += 1;
            continue;
        };
        let is_new = created.contains(&sid);
        let Some(sl) = model.slabs.get_mut(sid.index()) else {
            continue;
        };
        let plate = &mut sl.plate;
        if !cmd.overwrite && !is_new && (!plate.loads.is_empty() || plate.usage.is_some()) {
            continue;
        }
        let changed = plate.loads != loads || plate.usage != usage;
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
    cmd: &CopyStory,
    to: StoryId,
    dz: f64,
    dst_story_name: &str,
    report: &mut CopyStoryReport,
) {
    if cmd.overwrite {
        let src_keys: HashSet<SecondaryPlanKey> = all_secondary_slots(model)
            .into_iter()
            .filter_map(|slot| {
                let sm = secondary_at(model, slot)?;
                if secondary_story(model, ctx, sm) != Some(cmd.from) {
                    return None;
                }
                ctx.key(model, cmd.from, &secondary_nodes(model, sm)?)
                    .map(|k| (sm.kind, k))
            })
            .collect();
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
        .filter(|sm| secondary_story(model, ctx, sm) == Some(cmd.from))
        .cloned()
        .collect();
    let mut mapped: HashMap<SectionId, SectionId> = HashMap::new();
    for sm in src {
        let Some(src_nodes) = secondary_nodes(model, &sm) else {
            report.skipped += 1;
            continue;
        };
        let Some(plan) = ctx.key(model, cmd.from, &src_nodes) else {
            report.skipped += 1;
            continue;
        };
        let key = (sm.kind, plan);
        if existing.get(&key).is_some() {
            continue;
        }
        if existing.is_ambiguous(&key) {
            report.skipped += 1;
            continue;
        }
        let (Some(a), Some(b)) = (
            ctx.mapped_node(model, src_nodes[0], dz),
            ctx.mapped_node(model, src_nodes[1], dz),
        ) else {
            report.skipped += 1;
            continue;
        };
        let (Some(ca), Some(cb)) = (
            model.nodes.get(a.index()).map(|n| n.coord),
            model.nodes.get(b.index()).map(|n| n.coord),
        ) else {
            report.skipped += 1;
            continue;
        };
        let supported = match sm.ends {
            SecondaryMemberEnds::Cantilever { .. } => [true, false],
            _ => [true, true],
        };
        let id = model.alloc_secondary_member_id();
        let ends = model.secondary_ends_from_coords(id, sm.kind, [ca, cb], supported);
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
            kind: sm.kind,
            ends,
            section,
            name: sm.name.clone(),
        };
        match sm.kind {
            SecondaryMemberKind::Beam => model.unassigned_beams.push(new_sm),
            SecondaryMemberKind::Post => model.unassigned_posts.push(new_sm),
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
    cmd: &CopyStory,
    to: StoryId,
    dz: f64,
    report: &mut CopyStoryReport,
) {
    let dst_members = members_by_plan(model, ctx, to);
    let src_nodes: Vec<NodeId> = model
        .nodes
        .iter()
        .filter(|n| ctx.stories.get(n.id.index()) == Some(&Some(cmd.from)))
        .map(|n| n.id)
        .collect();
    let node_map: HashMap<NodeId, NodeId> = src_nodes
        .into_iter()
        .filter_map(|n| Some((n, ctx.mapped_node(model, n, dz)?)))
        .collect();
    let elem_map: HashMap<ElemId, (ElemId, f64)> = model
        .elements
        .iter()
        .filter(|e| model.input_member_story(e, &ctx.stories) == Some(cmd.from))
        .filter_map(|e| {
            let k = ctx.key(model, cmd.from, &e.nodes)?;
            let &dst = dst_members.get(&k)?;
            let dst_elem = model.elements.get(dst.index())?;
            Some((e.id, (dst, model.member_length(dst_elem))))
        })
        .collect();
    let dst_nodes: HashSet<NodeId> = node_map.values().copied().collect();
    let dst_elems: HashSet<ElemId> = elem_map.values().map(|(e, _)| *e).collect();

    let mut unfit = 0usize;
    for i in 0..model.load_cases.len() {
        let lc = &model.load_cases[i];
        let mut add_nodal = Vec::new();
        for nl in lc.nodal.iter().filter(|l| !l.source.is_auto()) {
            if let Some(&n) = node_map.get(&nl.node) {
                add_nodal.push(sepika_core::model::NodalLoad {
                    node: n,
                    ..nl.clone()
                });
            }
        }
        let mut add_member = Vec::new();
        for ml in lc.member.iter().filter(|l| !l.source.is_auto()) {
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
                continue;
            };
            if mapped.is_none() {
                unfit += 1;
                continue;
            }
            copy.kind = kind;
            match fit_member_load(&copy, dst_len) {
                Some(kind) => add_member.push(sepika_core::model::MemberLoad {
                    elem: e,
                    kind,
                    ..copy
                }),
                None => unfit += 1,
            }
        }
        let lc = &mut model.load_cases[i];
        if cmd.overwrite {
            let before = lc.nodal.len() + lc.member.len();
            lc.nodal
                .retain(|l| l.source.is_auto() || !dst_nodes.contains(&l.node));
            lc.member
                .retain(|l| l.source.is_auto() || !dst_elems.contains(&l.elem));
            report.loads_removed += before - (lc.nodal.len() + lc.member.len());
        } else {
            let busy_nodes: HashSet<NodeId> = lc
                .nodal
                .iter()
                .filter(|l| !l.source.is_auto())
                .map(|l| l.node)
                .collect();
            let busy_elems: HashSet<ElemId> = lc
                .member
                .iter()
                .filter(|l| !l.source.is_auto())
                .map(|l| l.elem)
                .collect();
            add_nodal.retain(|l| !busy_nodes.contains(&l.node));
            add_member.retain(|l| !busy_elems.contains(&l.elem));
        }
        report.loads_copied += add_nodal.len() + add_member.len();
        lc.nodal.extend(add_nodal);
        lc.member.extend(add_member);
    }
    report.loads_unfit += unfit;
}
