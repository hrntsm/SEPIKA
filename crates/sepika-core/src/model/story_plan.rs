use super::*;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AuxiliaryLevel {
    pub name: String,
    /// 基準階の SL からの高さ [mm]。上向き正。
    pub offset_mm: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FloorGroup {
    pub nodes: Vec<NodeId>,
    /// 地震用重量の手入力 [N]。未指定なら所属節点から集計する。
    pub weight_n: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StoryPlan {
    pub story: StoryId,
    pub levels: Vec<AuxiliaryLevel>,
    /// 未指定は従来の自動生成または既存の利用者剛床、空配列は剛床なし。
    pub groups: Option<Vec<FloorGroup>>,
}

impl Story {
    pub fn check_diaphragm_weights(
        name: &str,
        weight_n: f64,
        weights: impl Iterator<Item = Option<f64>>,
    ) -> Result<(), String> {
        let mut total_n = 0.;
        for value in weights {
            total_n += value.filter(|v| v.is_finite() && *v > 0.).ok_or_else(|| {
                format!("{name} の複数剛床には各剛床の有限の正の重量が必要です。")
            })?;
        }
        if !weight_n.is_finite()
            || !total_n.is_finite()
            || (total_n - weight_n).abs() > 1e-9 * weight_n.abs().max(1.0)
        {
            return Err(format!(
                "{name} の剛床重量合計と採用した階重量が一致しません。"
            ));
        }
        Ok(())
    }
}
impl Model {
    pub fn story_plan(&self, story: StoryId) -> Option<&StoryPlan> {
        self.story_plans.iter().find(|p| p.story == story)
    }
    pub fn auxiliary_level_mm(&self, name: &str) -> Option<f64> {
        self.story_plans.iter().find_map(|p| {
            let level = p.levels.iter().find(|v| v.name == name)?;
            let z_mm = self.stories.get(p.story.index())?.sl_mm()? + level.offset_mm;
            z_mm.is_finite().then_some(z_mm)
        })
    }
    pub fn floor_nodes(&self, story: StoryId) -> Vec<NodeId> {
        let generated: HashSet<_> = self.generated_masters.iter().copied().collect();
        self.nodes
            .iter()
            .zip(self.node_stories())
            .filter_map(|(n, s)| {
                (s == Some(story)
                    && !generated.contains(&n.id)
                    && self.on_diaphragm_level(story, n.coord[2]))
                .then_some(n.id)
            })
            .collect()
    }
    pub fn validate_story_plans(&self) -> Result<(), String> {
        let mut ids = HashSet::new();
        let mut names = HashSet::new();
        let mut assigned = HashSet::new();
        for p in &self.story_plans {
            let story = self
                .stories
                .get(p.story.index())
                .filter(|s| s.id == p.story && ids.insert(p.story))
                .ok_or("階別設定の階が不正または重複しています")?;
            for level in &p.levels {
                if level.name.is_empty()
                    || level.name.chars().any(char::is_whitespace)
                    || !names.insert(&level.name)
                    || !level.offset_mm.is_finite()
                    || story
                        .sl_mm()
                        .is_some_and(|z| !(z + level.offset_mm).is_finite())
                {
                    return Err("補助レベルには重複しない名前と有限の高さが必要です".into());
                }
            }
            let Some(groups) = &p.groups else { continue };
            if self.constraints.iter().any(|c| {
                matches!(c,Constraint::RigidDiaphragm{story,..} if *story==p.story)
                    && !self.is_automatic_seismic_diaphragm(c)
            }) {
                return Err(format!(
                    "{} の既存の利用者剛床と階別の剛床設定が重複しています",
                    story.name
                ));
            }
            for g in groups {
                if g.nodes.is_empty() || g.weight_n.is_some_and(|w| !w.is_finite() || w <= 0.) {
                    return Err(format!(
                        "{} の剛床には所属節点と正の重量または自動集計が必要です",
                        story.name
                    ));
                }
                for id in &g.nodes {
                    if self.node(*id).is_none()
                        || self.generated_masters.contains(id)
                        || !assigned.insert(*id)
                    {
                        return Err(format!(
                            "{} の剛床の節点 N{} が不正または重複しています",
                            story.name, id.0
                        ));
                    }
                }
            }
        }
        Ok(())
    }
}
