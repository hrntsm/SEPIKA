//! 静的増分解析での上下大梁・最下層柱脚の初降伏を基準とする層塑性率。

use super::{
    lumped_mass::{LumpedMassResult, StickDim},
    timehistory::ResponseResult,
};
use crate::nonlinear::pushover::{story_reference_node, HingeLevel, PushoverResult, PushoverSign};
use crate::statics::analysis::SeismicDir;
use sepika_core::{
    ids::{ElemId, StoryId},
    model::{ElementKind, FrameSectionUse, Model},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum YieldLocation {
    UpperGirder,
    LowerGirder,
    ColumnBase,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct YieldEnd {
    pub elem: ElemId,
    /// i端が0、j端が1。
    pub end: usize,
    pub location: YieldLocation,
}

/// 当該層の初降伏と同じ確定点で降伏した全対象端。変位は長期解からの増分の絶対値 [mm]。
#[derive(Clone, Debug)]
pub struct StoryFirstYield {
    pub step: u32,
    pub ends: Vec<YieldEnd>,
    pub drift_mm: f64,
}

/// 一方向・一加力符号の確定履歴から作る共通の基準。下層から順に格納する。
#[derive(Debug)]
pub struct StoryYieldBasis {
    pub direction: SeismicDir,
    pub sign: PushoverSign,
    layers: Vec<YieldLayer>,
}

#[derive(Debug)]
struct YieldLayer {
    bottom: StoryId,
    top_xy_mm: [f64; 2],
    first: Option<StoryFirstYield>,
}

impl StoryYieldBasis {
    /// 同じ建物の増分解析から初降伏を抽出する。確定履歴・代表節点・層対応の不整合はエラー。
    pub fn new(model: &Model, po: &PushoverResult) -> Result<Self, String> {
        let layers = model.layers();
        let curve = &po.capacity_curve;
        let history = po
            .confirmed_history
            .as_deref()
            .ok_or("増分解析の確定履歴がありません")?;
        let initial = history.first().ok_or("増分解析の確定点がありません")?;
        let direction = initial.direction;
        let sign = initial.sign;
        if layers.is_empty()
            || curve.len() != po.steps.len()
            || history.len() != curve.len()
            || curve.windows(2).any(|w| w[0].step >= w[1].step)
            || curve.iter().zip(history).any(|(p, h)| {
                p.step != h.step
                    || h.direction != direction
                    || h.sign != sign
                    || h.run_id != initial.run_id
                    || p.story_drift.len() != layers.len()
                    || !p.story_drift.iter().all(|v| v.is_finite())
            })
        {
            return Err("増分解析の方向・確定点・層間変位が不整合です".into());
        }
        let xy = |id: StoryId| {
            let node = story_reference_node(model, &model.stories[id.index()])
                .and_then(|n| model.nodes.get(n.index()))
                .ok_or("階代表節点がありません")?;
            Ok::<_, String>([node.coord[0], node.coord[1]])
        };
        xy(layers[0].bottom)?;
        let mut rows = layers
            .iter()
            .map(|l| {
                Ok(YieldLayer {
                    bottom: l.bottom,
                    top_xy_mm: xy(l.top)?,
                    first: None,
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        let baseline = (po.steps[0].load_factor == 0.0).then_some(&curve[0]);
        let mut seen = std::collections::HashMap::new();
        for h in &po.hinges {
            if h.level == HingeLevel::Crack || !matches!(h.pos, 0.0 | 1.0) {
                continue;
            }
            let end = h.pos as usize;
            let earliest = seen.entry((h.elem, end)).or_insert(u32::MAX);
            if *earliest <= h.step {
                continue;
            }
            *earliest = h.step;
            let element = model
                .element(h.elem)
                .ok_or("ヒンジの部材を参照できません")?;
            if element.kind != ElementKind::Beam || element.nodes.len() != 2 {
                continue;
            }
            let node = |e: usize| model.nodes.get(element.nodes[e].index());
            let Some((a, b)) = node(end).zip(node(1 - end)) else {
                return Err("ヒンジの節点を参照できません".into());
            };
            let Some(floor) = a.story else { continue };
            let girder = b.story == Some(floor) && model.is_girder(h.elem);
            let base = floor == layers[0].bottom
                && b.coord[2] > a.coord[2]
                && model
                    .element_section(element)
                    .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Column));
            if !girder && !base {
                continue;
            }
            let index = curve
                .binary_search_by_key(&h.step, |p| p.step)
                .map_err(|_| "初降伏の確定点がありません")?;
            for (i, l) in layers.iter().enumerate() {
                let location = if base && i == 0 {
                    YieldLocation::ColumnBase
                } else if girder && l.top == floor {
                    YieldLocation::UpperGirder
                } else if girder && i > 0 && l.bottom == floor {
                    YieldLocation::LowerGirder
                } else {
                    continue;
                };
                let first = &mut rows[i].first;
                let source = YieldEnd {
                    elem: h.elem,
                    end,
                    location,
                };
                if let Some(found) = first {
                    if found.step == h.step {
                        found.ends.push(source);
                    }
                    if found.step <= h.step {
                        continue;
                    }
                }
                let zero_mm = baseline.map_or(0.0, |p| p.story_drift[i]);
                let drift_mm = (curve[index].story_drift[i] - zero_mm).abs();
                *first = Some(StoryFirstYield {
                    step: h.step,
                    ends: vec![source],
                    drift_mm,
                });
            }
        }
        Ok(Self {
            direction,
            sign,
            layers: rows,
        })
    }

    /// 下から0始まり。対象材端の初降伏が未記録なら None。
    pub fn first_yield(&self, layer: usize) -> Option<&StoryFirstYield> {
        self.layers.get(layer)?.first.as_ref()
    }

    /// 同じ建物の立体時刻歴から、方向別最大絶対変位を用いて下層順に算定する。
    pub fn for_frame(&self, response: &ResponseResult) -> Result<Vec<FirstYieldDuctility>, String> {
        if response.non_converged_steps != 0 || response.time.is_empty() {
            return Err("立体時刻歴の収束済み応答が必要です".into());
        }
        self.evaluate(&response.peak_reference_drift_mm[self.direction.horizontal_index()])
    }

    /// 同じ建物の質点系時刻歴から算定する。3次元では各階の代表節点位置へ剛床変位を換算する。
    pub fn for_lumped(
        &self,
        result: &LumpedMassResult,
    ) -> Result<Vec<FirstYieldDuctility>, String> {
        let response = result.response.as_ref().ok_or("質点系時刻歴がありません")?;
        let model = &result.model;
        let axis = self.direction.horizontal_index();
        if response.non_converged_steps != 0
            || response.time.is_empty()
            || model
                .stories
                .iter()
                .map(|s| s.story)
                .ne(self.layers.iter().map(|l| l.bottom))
        {
            return Err("質点系の収束済み応答・層対応を確認できません".into());
        }
        if model.dim == StickDim::Planar {
            if model.dir != self.direction {
                return Err("平面質点系と増分解析の方向が異なります".into());
            }
            let peaks: Vec<_> = response.directional[axis]
                .iter()
                .map(|s| s.drift_mm.magnitude)
                .collect();
            return self.evaluate(&peaks);
        }
        let mut peaks = vec![0.0_f64; self.layers.len()];
        if response.floor_disp.len() != response.time.len() || model.spatial.len() != peaks.len() {
            return Err("3次元質点系の階変位・重心位置が不足しています".into());
        }
        for frame in &response.floor_disp {
            if frame.len() != peaks.len() {
                return Err("3次元質点系の階変位が不足しています".into());
            }
            let mut bottom_mm = 0.0;
            for (i, &u) in frame.iter().enumerate() {
                let top_mm = sepika_core::geom::rigid_floor_translation(
                    model.spatial[i].mass_xy,
                    self.layers[i].top_xy_mm,
                    u,
                )[axis];
                if !top_mm.is_finite() {
                    return Err("3次元質点系の代表点変位が非有限です".into());
                }
                peaks[i] = peaks[i].max((top_mm - bottom_mm).abs());
                bottom_mm = top_mm;
            }
        }
        self.evaluate(&peaks)
    }

    fn evaluate(&self, peaks_mm: &[f64]) -> Result<Vec<FirstYieldDuctility>, String> {
        if peaks_mm.len() != self.layers.len() || peaks_mm.iter().any(|p| !p.is_finite() || *p < 0.)
        {
            return Err("全層間変位の最大絶対値が不足・不正です".into());
        }
        Ok(self
            .layers
            .iter()
            .zip(peaks_mm)
            .map(|(layer, &peak_mm)| FirstYieldDuctility {
                peak_mm,
                ductility: layer
                    .first
                    .as_ref()
                    .map(|f| f.drift_mm)
                    .filter(|&mm| mm > 0.0 && mm.is_finite())
                    .map(|mm| peak_mm / mm)
                    .filter(|v| v.is_finite()),
            })
            .collect())
    }
}

/// 静的初降伏を記録した確定点を基準とする層塑性率。未到達・分母ゼロは None。
#[derive(Clone, Copy, Debug)]
pub struct FirstYieldDuctility {
    pub peak_mm: f64,
    pub ductility: Option<f64>,
}
