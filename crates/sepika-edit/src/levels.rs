use crate::{
    node_member::{refresh_full_length_loads, validate_coordinate_loads},
    ApplyPreparedModel, EditCommand, RejectedEdit,
};
use sepika_core::{
    ids::{NodeId, StoryId},
    model::*,
};
use std::collections::{HashMap, HashSet};

#[derive(Clone, Copy, PartialEq)]
pub enum LevelScope {
    Above,
    Only,
    Definition,
}

pub enum LevelValue {
    HeightMm(f64),
    FlMm(Option<f64>),
    SlMm(Option<f64>),
    OffsetMm(Option<f64>),
    Plan(StoryPlan),
}

pub struct EditLevels {
    pub story: StoryId,
    pub value: LevelValue,
    pub scope: LevelScope,
}

impl EditLevels {
    fn update(&self, m: &mut Model) -> Result<(), String> {
        let index = self.story.index();
        let start = m.stories.get(index).ok_or("階を選択してください")?;
        let old_fl = start.fl_mm();
        let offset = start.sl_offset_mm;
        match &self.value {
            LevelValue::Plan(p) => {
                if p.story != self.story {
                    return Err("対象階の不一致".into());
                }
                m.story_plans.retain(|x| x.story != self.story);
                if !p.levels.is_empty() || p.groups.is_some() {
                    m.story_plans.push(p.clone());
                }
                m.story_plans.sort_by_key(|p| p.story);
                return m.validate_story_plans();
            }
            LevelValue::HeightMm(height) => {
                let bottom = index
                    .checked_sub(1)
                    .and_then(|i| m.stories[i].fl_mm())
                    .ok_or("直下階の FL が必要です")?;
                m.stories[index].elevation = Some(bottom + height);
            }
            LevelValue::FlMm(mm) => m.stories[index].elevation = *mm,
            LevelValue::OffsetMm(mm) => m.stories[index].sl_offset_mm = *mm,
            LevelValue::SlMm(mm) => {
                m.stories[index].sl_offset_mm = match mm {
                    None => None,
                    Some(v) => Some(v - old_fl.ok_or("先に FL を入力してください")?),
                };
            }
        }
        let current = &m.stories[index];
        if old_fl == current.fl_mm() && offset == current.sl_offset_mm {
            return Err("変更はありません".into());
        }
        if self.scope == LevelScope::Above && index + 1 < m.stories.len() {
            let dz_mm = current
                .sl_mm()
                .zip(old_fl.zip(offset))
                .map(|(new, (fl, d))| new - Story::structural_level_mm(fl, d))
                .or_else(|| current.fl_mm().zip(old_fl).map(|(new, old)| new - old))
                .ok_or("基準が未入力です。階定義のみで設定してください")?;
            for story in &mut m.stories[index + 1..] {
                story.elevation = Some(story.fl_mm().ok_or("上階の FL が未入力です")? + dz_mm);
            }
        }
        let errors = m.story_level_input_diagnostics();
        if !errors.is_empty() {
            return Err(errors.join("\n"));
        }
        Ok(())
    }
    fn candidate(&self, before: &Model) -> Result<Model, String> {
        let mut m = before.clone();
        self.update(&mut m)?;
        if self.scope == LevelScope::Definition && !matches!(self.value, LevelValue::Plan(_)) {
            m.validate_frame_connections()?;
            return Ok(m);
        }
        if !matches!(self.value, LevelValue::Plan(_)) {
            let attachments: HashSet<_> = m
                .frame_connections
                .iter()
                .filter_map(|c| {
                    if let FrameConnection::Attachment { node, .. } = c {
                        Some(*node)
                    } else {
                        None
                    }
                })
                .collect();
            let owners = before.node_stories();
            let mut shifts = HashMap::new();
            for (old, new) in before.stories.iter().zip(&m.stories) {
                if old.sl_mm() != new.sl_mm() {
                    let (a, b) = old
                        .sl_mm()
                        .zip(new.sl_mm())
                        .ok_or("SL が未入力です。階定義のみで設定してください")?;
                    shifts.insert(old.id, b - a);
                }
            }
            for (n, owner) in m.nodes.iter_mut().zip(owners) {
                let Some(story) = owner else { continue };
                let Some(dz) = shifts.get(&story) else {
                    continue;
                };
                if before.on_diaphragm_level(story, n.coord[2]) && !attachments.contains(&n.id) {
                    n.coord[2] += dz;
                }
            }
        }
        m.follow_attachments()?;
        m.validate_frame_connections()?;
        let moved = |id: NodeId| m.nodes[id.index()].coord != before.nodes[id.index()].coord;
        let changed: HashSet<_> = m
            .nodes
            .iter()
            .filter(|n| moved(n.id))
            .map(|n| n.id)
            .collect();
        if !changed.is_empty() {
            let mut occupied = HashMap::new();
            let masters: HashSet<_> = m.generated_masters.iter().copied().collect();
            for n in &m.nodes {
                if masters.contains(&n.id) {
                    continue;
                }
                if !n.coord.into_iter().all(f64::is_finite) {
                    return Err("移動後の節点座標が不正です".into());
                }
                let key = n.coord.map(|v| if v == 0. { 0 } else { v.to_bits() });
                let Some(other) = occupied.insert(key, n.id) else {
                    continue;
                };
                if (changed.contains(&n.id) || changed.contains(&other))
                    && before.nodes[other.index()].coord != before.nodes[n.id.index()].coord
                {
                    return Err(format!(
                        "節点 N{} と N{} が同じ位置になります",
                        n.id.0, other.0
                    ));
                }
            }
            refresh_full_length_loads(&mut m, |n| changed.contains(&n));
            validate_coordinate_loads(before, &m)?;
            m.refresh_load_positions()?;
            let report = m.rebuild_assignment_regions_dropping_orphan_plates();
            if let Some(msg) = report.floor.rejection.or(report.wall.rejection) {
                return Err(msg);
            }
            if m.slabs.len() != before.slabs.len()
                || m.wall_plates.len() != before.wall_plates.len()
            {
                return Err(
                    "移動で床板・壁版の割当が失われます。支持関係を確認してください".into(),
                );
            }
            m.foundations.validate(&m)?;
        }
        Ok(m)
    }
    /// 確定後の階定義と移動する節点の新座標 [mm]。
    pub fn preview(&self, m: &Model) -> Result<LevelPreview, String> {
        let next = self.candidate(m)?;
        let moved = next
            .nodes
            .iter()
            .zip(&m.nodes)
            .filter(|(n, old)| n.coord != old.coord)
            .map(|(n, _)| (n.id, n.coord))
            .collect();
        Ok(LevelPreview {
            stories: next.stories,
            moved,
        })
    }
}
pub struct LevelPreview {
    pub stories: Vec<Story>,
    pub moved: Vec<(NodeId, [f64; 3])>,
}
impl EditCommand for EditLevels {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }
    fn label(&self) -> &str {
        "階と剛床の設定"
    }
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        match self.candidate(m) {
            Ok(next) => Box::new(ApplyPreparedModel {
                prepared: std::mem::replace(m, next),
            }),
            Err(e) => Box::new(RejectedEdit(e)),
        }
    }
}
