use super::*;
use sepika_core::ids::{ElemId, SecondaryMemberId, WallPlateId};
use std::collections::BTreeMap;

/// 支持反力の受け先。伝達前の床板や小梁を表さない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum WeightReceiver {
    Member(ElemId),
    Node(NodeId),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum WeightSource {
    Member(ElemId),
    Upstand(ElemId),
    Damper(ElemId),
    Added(NodeId),
    Wall(WallPlateId),
    FullHeightWall(SecondaryMemberId),
    Secondary(WeightReceiver),
    Slab(WeightReceiver),
    Gravity {
        case: LoadCaseId,
        manual: bool,
        receiver: WeightReceiver,
    },
    /// 自動DLから物理質量への置換対象分を引いた残り。仕上げ、配分差等を含む。
    RemainingDead(NodeId),
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WeightPair {
    pub design_n: f64,
    pub physical_n: f64,
}

impl WeightPair {
    /// 要素質量を控除する前の物理質量 \[t\]。
    pub fn mass_t(self) -> f64 {
        sepika_core::units::to_internal::weight_n_to_mass(self.physical_n)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct StoryWeightBreakdown {
    pub story: StoryId,
    pub name: String,
    pub automatic: WeightPair,
    pub override_n: Option<f64>,
    pub entries: Vec<(WeightSource, WeightPair)>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Basis {
    Load,
    MassEquiv,
    Matrix,
}

pub(super) struct Recorder {
    floors: Vec<BTreeMap<WeightSource, WeightPair>>,
    levels: Vec<Option<usize>>,
    auto_dl_n: Vec<f64>,
}

impl Recorder {
    pub fn new(by_story: &[Vec<NodeId>], count: usize) -> Self {
        let mut levels = vec![None; count];
        for (level, nodes) in by_story.iter().enumerate() {
            for id in nodes {
                levels[id.index()] = Some(level);
            }
        }
        Self {
            floors: vec![BTreeMap::new(); by_story.len()],
            levels,
            auto_dl_n: vec![0.; count],
        }
    }

    pub fn add(&mut self, level: usize, source: WeightSource, design_n: f64, physical_n: f64) {
        if design_n != 0. || physical_n != 0. {
            let row = self.floors[level].entry(source).or_default();
            row.design_n += design_n;
            row.physical_n += physical_n;
        }
    }

    pub fn member(&mut self, node: usize, source: WeightSource, basis: Basis, n: f64) {
        if let Some(level) = self.levels[node] {
            match basis {
                Basis::Load => self.add(level, source, n, 0.),
                Basis::MassEquiv => self.add(level, source, 0., n),
                Basis::Matrix => {}
            }
        }
    }

    pub fn gravity(&mut self, node: usize, source: Option<WeightSource>, n: f64) {
        if let Some(level) = self.levels[node] {
            if let Some(source) = source {
                self.add(level, source, n, n);
            } else {
                self.auto_dl_n[node] += n;
            }
        }
    }

    pub fn remaining_dead(&mut self, design_sw: &[f64]) {
        for (i, design_n) in design_sw.iter().enumerate() {
            if let Some(level) = self.levels[i] {
                let remaining_n = self.auto_dl_n[i] - design_n;
                self.add(
                    level,
                    WeightSource::RemainingDead(NodeId(i as u32)),
                    remaining_n,
                    remaining_n,
                );
            }
        }
    }

    pub fn finish(self, result: &StoryGenResult) -> Vec<StoryWeightBreakdown> {
        self.floors
            .into_iter()
            .zip(&result.stories)
            .zip(&result.calculated_weights)
            .map(|((entries, story), &(_, design_n))| StoryWeightBreakdown {
                story: story.id,
                name: story.name.clone(),
                automatic: WeightPair {
                    design_n,
                    physical_n: story
                        .dynamic_mass
                        .as_ref()
                        .expect("生成済みの階質量")
                        .mass_equiv_weight_n,
                },
                override_n: story.weight_override,
                entries: entries.into_iter().collect(),
            })
            .collect()
    }
}
