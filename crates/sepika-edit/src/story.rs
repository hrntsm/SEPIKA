//! 階（[`Story`]）の編集コマンド。
//!
//! 階は利用者が定義するデータであり（`sepika_core::model::story`）、
//! 階名・階レベルの変更、階の追加・削除をここで行う。準備計算が埋める欄
//! （所属節点・地震用重量・主要構造種別）と、剛床（`Constraint::RigidDiaphragm`）は
//! 触らない。階の追加・削除の直後はそれらが古い状態のまま残るため、呼び出し側は
//! 続けて階生成（準備計算）を実行して整合させる。
//!
//! `model.stories` は **`elevation` の昇順**かつ **`StoryId` ＝配列位置**という
//! 2 つの不変条件を持つ。追加・削除はこの両方を保つため、挿入位置を標高から決め、
//! 以降の階の ID を [`Model::visit_story_ids`] で繰り上げる。

use crate::EditCommand;
use sepika_core::ids::{LoadCaseId, StoryId};
use sepika_core::model::{LoadSource, Model, NodalLoad, Story};

pub struct SetStoryFireproof {
    pub story: StoryId,
    pub conditions: sepika_core::model::StoryFireproof,
}

impl EditCommand for SetStoryFireproof {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.conditions.validate().is_err() {
            return Box::new(crate::Noop);
        }
        let Some(story) = model.stories.iter_mut().find(|s| s.id == self.story) else {
            return Box::new(crate::Noop);
        };
        let old = std::mem::replace(&mut story.fireproof, self.conditions);
        Box::new(Self {
            story: self.story,
            conditions: old,
        })
    }
    fn label(&self) -> &str {
        "階共通耐火被覆条件変更"
    }
}

pub struct SetColumnFinishAreaWeight {
    pub story: StoryId,
    pub weight_n_per_mm2: f64,
}

impl EditCommand for SetColumnFinishAreaWeight {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if !self.weight_n_per_mm2.is_finite() || self.weight_n_per_mm2 < 0.0 {
            return Box::new(crate::Noop);
        }
        let Some(story) = model.stories.iter_mut().find(|s| s.id == self.story) else {
            return Box::new(crate::Noop);
        };
        let old = std::mem::replace(&mut story.column_finish_area_weight, self.weight_n_per_mm2);
        Box::new(Self {
            story: self.story,
            weight_n_per_mm2: old,
        })
    }

    fn label(&self) -> &str {
        "RC柱の階共通仕上げ面重量変更"
    }
}

/// 階名・FL・ΔSL を変更する。未入力は保持できるが、非有限値・上下逆転は拒否する。
pub struct SetStoryLevel {
    pub story: StoryId,
    pub name: String,
    pub elevation: Option<f64>,
    pub sl_offset_mm: Option<f64>,
}

/// 階の利用者定義欄の一括復元（[`SetStoryLevel`]・[`AddStory`]・[`DeleteStory`] の逆操作）。
///
/// `model.stories` を丸ごと差し替え、`StoryId` の参照も復元前の対応へ戻す。
pub struct RestoreStoryDefs {
    plans: Vec<sepika_core::model::StoryPlan>,
    weight_assignments: Vec<sepika_core::model::WeightAssignment>,
    pub lumped_skeleton_intervals: Vec<sepika_core::model::LumpedSkeletonInterval>,
    irregularity: sepika_core::model::IrregularitySettings,
    pub seismic_weight_generation: Option<sepika_core::model::SeismicWeightGeneration>,
    pub stories: Vec<Story>,
    /// 復元後の各節点の所属階（`model.nodes` と同順）。
    pub node_story: Vec<Option<StoryId>>,
    pub slab_story: Vec<Option<StoryId>>,
    /// 復元後の拘束（剛床の `story` 参照を含む）。
    pub constraints: Vec<sepika_core::model::Constraint>,
    seismic_nodal_loads: Vec<(LoadCaseId, Vec<NodalLoad>)>,
}

/// 現在の階定義・階参照のスナップショットを撮る。
pub(crate) fn snapshot(model: &Model) -> RestoreStoryDefs {
    RestoreStoryDefs {
        plans: model.story_plans.clone(),
        weight_assignments: model.weight_settings.assignments.clone(),
        lumped_skeleton_intervals: model.lumped_skeleton_intervals.clone(),
        irregularity: model.stress_cfg.irregularity.clone(),
        seismic_weight_generation: model.seismic_weight_generation.clone(),
        stories: model.stories.clone(),
        node_story: model.nodes.iter().map(|n| n.story).collect(),
        slab_story: model.slabs.iter().map(|s| s.reference_story).collect(),
        constraints: model.constraints.clone(),
        seismic_nodal_loads: model
            .load_cases
            .iter()
            .filter(|case| {
                case.nodal
                    .iter()
                    .any(|load| matches!(load.source, LoadSource::SeismicAi(_)))
            })
            .map(|case| (case.id, case.nodal.clone()))
            .collect(),
    }
}

/// 標高昇順へ並べ替え、`StoryId` ＝配列位置になるよう全参照を振り直す。
fn resort_and_renumber(model: &mut Model) {
    let mut order: Vec<usize> = (0..model.stories.len()).collect();
    order.sort_by(|&a, &b| {
        model.stories[a]
            .fl_mm()
            .expect("FL は階追加前に検査済み")
            .total_cmp(&model.stories[b].fl_mm().expect("FL は階追加前に検査済み"))
    });
    let mut remap = vec![StoryId(0); model.stories.len()];
    for (new_idx, &old_idx) in order.iter().enumerate() {
        if let Some(slot) = remap.get_mut(model.stories[old_idx].id.index()) {
            *slot = StoryId(new_idx as u32);
        }
    }
    model.visit_story_ids(|sid| {
        if let Some(&new) = remap.get(sid.index()) {
            *sid = new;
        }
    });
    model.stories.sort_by_key(|s| s.id.0);
}

fn invalid_level_edit(stories: &[Story], index: usize) -> Option<String> {
    let story = &stories[index];
    let owner = format!("階 {} ({})", story.id.0, story.name);
    if story.elevation.is_some_and(|v| !v.is_finite())
        || story.sl_offset_mm.is_some_and(|v| !v.is_finite())
    {
        return Some(format!("{owner}: FL・ΔSL は有限値が必要です"));
    }
    if story.elevation.is_some() && story.sl_offset_mm.is_some() && story.sl_mm().is_none() {
        return Some(format!("{owner}: SL の導出結果が有限値ではありません"));
    }
    for pair in stories
        .windows(2)
        .filter(|pair| pair[0].id == story.id || pair[1].id == story.id)
    {
        for (field, bottom, top) in [
            ("FL", pair[0].fl_mm(), pair[1].fl_mm()),
            ("SL", pair[0].sl_mm(), pair[1].sl_mm()),
        ] {
            if let (Some(bottom), Some(top)) = (bottom, top) {
                let height = top - bottom;
                if !height.is_finite() || height <= 0.0 {
                    return Some(format!(
                        "{owner}: 階 {}・{} の {field} 間高さは有限な正値が必要です",
                        pair[0].id.0, pair[1].id.0
                    ));
                }
            }
        }
    }
    None
}

impl EditCommand for SetStoryLevel {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.story.index();
        if idx >= model.stories.len() || model.stories[idx].id != self.story {
            return Box::new(crate::Noop);
        }
        let before = snapshot(model);
        let story = &mut model.stories[idx];
        story.name = self.name.clone();
        story.elevation = self.elevation;
        story.sl_offset_mm = self.sl_offset_mm;
        if let Some(reason) = invalid_level_edit(&model.stories, idx) {
            model.stories = before.stories;
            return Box::new(crate::RejectedEdit(reason));
        }
        Box::new(before)
    }

    fn label(&self) -> &str {
        "階の設定変更"
    }
}

/// 階を追加する。標高の昇順を保つ位置へ挿入し、以降の階の ID を繰り上げる。
///
/// 既存階の FL が未設定・不正で位置を確定できない場合は、モデルを変更せず拒否する。
/// 所属節点・地震用重量は空のまま追加する（準備計算が埋める）。
pub struct AddStory {
    pub name: String,
    pub elevation: Option<f64>,
    pub sl_offset_mm: Option<f64>,
}

impl EditCommand for AddStory {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let (Some(elevation_mm), Some(sl_offset_mm)) = (self.elevation, self.sl_offset_mm) else {
            return Box::new(crate::RejectedEdit(
                "階追加には FL・ΔSL の入力が必要です".into(),
            ));
        };
        if !elevation_mm.is_finite() || !sl_offset_mm.is_finite() {
            return Box::new(crate::RejectedEdit("FL・ΔSL は有限値が必要です".into()));
        }
        if let Some(story) = model.stories.iter().find(|story| story.fl_mm().is_none()) {
            return Box::new(crate::RejectedEdit(format!(
                "階 {} ({}): FL が未設定または有限値ではないため、階追加位置を確定できません",
                story.id.0, story.name
            )));
        }
        let diagnostics = model.story_level_input_diagnostics();
        if !diagnostics.is_empty() {
            return Box::new(crate::RejectedEdit(diagnostics.join("; ")));
        }
        let index = model
            .stories
            .partition_point(|story| story.fl_mm().unwrap() < elevation_mm);
        let before = snapshot(model);
        model.stories.push(Story::new(
            StoryId(model.stories.len() as u32),
            self.name.clone(),
            Some(elevation_mm),
            Some(sl_offset_mm),
        ));
        resort_and_renumber(model);
        if let Some(reason) = invalid_level_edit(&model.stories, index) {
            before.restore(model);
            return Box::new(crate::RejectedEdit(reason));
        }
        Box::new(before)
    }

    fn label(&self) -> &str {
        "階の追加"
    }
}

/// 階（床）を削除する。節点・部材は残す。基部の階は削除できない。
pub struct DeleteStory {
    pub story: StoryId,
}

impl EditCommand for DeleteStory {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if model.weight_settings.assignments.iter().any(
            |a| matches!(a.scope,sepika_core::model::WeightScope::Story(id,_) if id==self.story),
        ) {
            return Box::new(crate::RejectedEdit(
                "階別の重量条件を先に解除してください".into(),
            ));
        }
        if model
            .girder_profiles
            .iter()
            .any(|rule| rule.story == self.story)
        {
            return Box::new(crate::RejectedEdit(
                "大梁の端部断面長・ハンチ長を指定した階は先に条件を解除してください".into(),
            ));
        }
        let idx = self.story.index();
        if idx >= model.stories.len() || model.stories[idx].id != self.story {
            return Box::new(crate::Noop);
        }
        if idx == 0 {
            return Box::new(crate::Noop);
        }
        let before = snapshot(model);
        if model.story_plan(self.story).is_some() {
            return Box::new(crate::RejectedEdit(
                "補助レベルと個別の剛床設定を先に解除してください".into(),
            ));
        }
        model.stories.remove(idx);
        model
            .stress_cfg
            .irregularity
            .opening_piers
            .remove(&self.story);
        model
            .stress_cfg
            .irregularity
            .walls
            .retain(|w| w.story != self.story);
        model
            .lumped_skeleton_intervals
            .retain(|interval| interval.story != self.story);
        model.constraints.retain(|c| {
            !matches!(
                c,
                sepika_core::model::Constraint::RigidDiaphragm { story, .. } if *story == self.story
            )
        });
        let removed = self.story;
        for case in &mut model.load_cases {
            case.nodal
                .retain(|load| load.source != LoadSource::SeismicAi(removed));
        }
        for slab in &mut model.slabs {
            if slab.reference_story == Some(removed) {
                slab.reference_story = None;
            }
        }
        if let Some(record) = &mut model.seismic_weight_generation {
            record
                .automatic_node_stories
                .retain(|(_, story)| *story != removed);
            record
                .calculated_weights
                .retain(|(story, _)| *story != removed);
            let removed_masters: Vec<_> =
                record
                    .automatic_diaphragms
                    .iter()
                    .filter_map(|constraint| match constraint {
                        sepika_core::model::Constraint::RigidDiaphragm {
                            story, master, ..
                        } if *story == removed => Some(*master),
                        _ => None,
                    })
                    .collect();
            record
                .automatic_master_restraints
                .retain(|(master, _)| !removed_masters.contains(master));
            record.automatic_diaphragms.retain(|constraint| {
                !matches!(constraint, sepika_core::model::Constraint::RigidDiaphragm { story, .. } if *story == removed)
            });
        }
        for node in &mut model.nodes {
            if node.story == Some(removed) {
                node.story = None;
            }
        }
        model.visit_story_ids(|story| {
            if story.0 > removed.0 {
                story.0 -= 1;
            }
        });
        Box::new(before)
    }

    fn label(&self) -> &str {
        "階の削除"
    }
}

impl RestoreStoryDefs {
    fn restore(&self, model: &mut Model) {
        model.story_plans.clone_from(&self.plans);
        model.lumped_skeleton_intervals = self.lumped_skeleton_intervals.clone();
        model.stress_cfg.irregularity = self.irregularity.clone();
        model.seismic_weight_generation = self.seismic_weight_generation.clone();
        model
            .weight_settings
            .assignments
            .clone_from(&self.weight_assignments);
        model.stories = self.stories.clone();
        for (node, story) in model.nodes.iter_mut().zip(self.node_story.iter()) {
            node.story = *story;
        }
        for (slab, story) in model.slabs.iter_mut().zip(&self.slab_story) {
            slab.reference_story = *story;
        }
        model.constraints = self.constraints.clone();
        for case in &mut model.load_cases {
            if let Some((_, loads)) = self
                .seismic_nodal_loads
                .iter()
                .find(|(id, _)| *id == case.id)
            {
                case.nodal.clone_from(loads);
            } else {
                case.nodal
                    .retain(|load| !matches!(load.source, LoadSource::SeismicAi(_)));
            }
        }
    }
}

impl EditCommand for RestoreStoryDefs {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let redo = snapshot(model);
        self.restore(model);
        Box::new(redo)
    }

    fn label(&self) -> &str {
        "階定義の復元"
    }
}
