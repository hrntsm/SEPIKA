//! 部材塑性率（ファイバーモデルの塑性率、構造力学）の追跡。
//!
//! - [`DuctilityRef`] — 塑性率基点ひずみ
//! - [`compute_ductility_refs`] — 全部材の基点ひずみを算定
//! - [`DuctilityTracker`] — 基点曲率・最大応答曲率の追跡と μ 算定
//! - [`update_ductility`] — 全部材のトラッカー更新と μ 配列の返却

use super::types::DuctilityMethod;
use sepika_core::model::Model;
use sepika_element::behavior::{DuctilityProbe, ElementBehavior};

/// 塑性率基点ひずみ（ファイバーモデル（構造力学）の塑性率、方式(1)）。
/// RC 部材は引張 0.01・圧縮 0.005、鉄骨部材は引張・圧縮ともに 0.01。
#[derive(Clone, Copy)]
pub(crate) struct DuctilityRef {
    tens: f64,
    comp: f64,
    independent_ends: bool,
    steel_shape: bool,
}

pub(crate) fn compute_ductility_refs(model: &Model) -> Vec<DuctilityRef> {
    model
        .elements
        .iter()
        .map(|elem| {
            let is_rc = model.element_material(elem).and_then(|m| m.fc).is_some();
            let [i, j] = model
                .member_end_sections(elem.id)
                .map(|id| id.or(elem.section));
            DuctilityRef {
                steel_shape: model
                    .element_section(elem)
                    .is_some_and(|s| s.shape.is_some())
                    && model
                        .element_material(elem)
                        .is_some_and(|m| m.category == sepika_core::model::MaterialCategory::Steel),
                tens: 0.01,
                comp: if is_rc { 0.005 } else { 0.01 },
                independent_ends: i != j
                    || model
                        .element_material(elem)
                        .is_some_and(|m| m.category == sepika_core::model::MaterialCategory::Steel),
            }
        })
        .collect()
}

/// 部材ごとの塑性率トラッカー。塑性率基点曲率（初到達時）と最大応答曲率を追跡し
/// μ=最大応答曲率/基点曲率を算定する（ファイバーモデルの塑性率、構造力学）。
#[derive(Clone, Copy, Default)]
pub(crate) struct DuctilityTracker {
    kappa_max: f64,
    kappa_ref: Option<f64>,
}

impl DuctilityTracker {
    fn update(&mut self, probe: &DuctilityProbe, reached: bool) {
        self.kappa_max = self.kappa_max.max(probe.curvature);
        if reached && self.kappa_ref.is_none() && probe.curvature > 0.0 {
            self.kappa_ref = Some(probe.curvature);
        }
    }
    /// 部材塑性率 μ。基点未到達（塑性率 1 未満）は 0（未評価、本実装の既定）。
    fn mu(&self) -> f64 {
        match self.kappa_ref {
            Some(kr) if kr > 0.0 => (self.kappa_max / kr).max(1.0),
            _ => 0.0,
        }
    }
}

/// 選択された方式で塑性率基点に到達したか判定する。
fn reference_reached(method: DuctilityMethod, probe: &DuctilityProbe, r: &DuctilityRef) -> bool {
    match method {
        DuctilityMethod::ReferenceStrain => {
            probe.max_tension_strain >= r.tens || probe.max_compression_strain >= r.comp
        }
        DuctilityMethod::WeightedAverageJm => probe.jm >= 1.0,
        DuctilityMethod::FirstYield => probe.max_yield_ratio >= 1.0,
    }
}

#[derive(Clone, Copy)]
pub(crate) struct EndState {
    pub mu: [f64; 2],
    pub steel: Option<[sepika_element::behavior::SteelFiberEnd; 2]>,
}

/// 確定ステップで基点と履歴最大値を更新し、各部材の i 端・j 端の μ を返す。
pub(crate) fn update_ductility(
    behaviors: &[Box<dyn ElementBehavior>],
    trackers: &mut [[DuctilityTracker; 2]],
    refs: &[DuctilityRef],
    method: DuctilityMethod,
) -> Vec<EndState> {
    behaviors
        .iter()
        .zip(trackers)
        .zip(refs)
        .map(|((b, tr), r)| {
            if let Some(ends) = b.rc_column_ends() {
                return EndState {
                    mu: ends.map(|e| e.ductility),
                    steel: None,
                };
            }
            let mut probes = if r.independent_ends {
                b.end_ductility_probes()
            } else {
                [b.ductility_probe(); 2]
            };
            let steel = if r.steel_shape {
                b.steel_fiber_ends()
            } else {
                None
            };
            if let Some(ends) = steel {
                for (probe, end) in probes.iter_mut().zip(ends) {
                    if let Some(probe) = probe {
                        probe.jm = end.jm[0].max(end.jm[1]);
                    }
                }
            }
            EndState {
                mu: update_end_trackers(tr, probes, r, method),
                steel,
            }
        })
        .collect()
}

fn update_end_trackers(
    trackers: &mut [DuctilityTracker; 2],
    probes: [Option<DuctilityProbe>; 2],
    r: &DuctilityRef,
    method: DuctilityMethod,
) -> [f64; 2] {
    for (tracker, probe) in trackers.iter_mut().zip(probes) {
        if let Some(probe) = probe {
            tracker.update(&probe, reference_reached(method, &probe, r));
        }
    }
    trackers.each_ref().map(DuctilityTracker::mu)
}

#[test]
fn smaller_curvature_at_a_weaker_end_starts_its_own_ductility_history() {
    let r = DuctilityRef {
        tens: 0.01,
        comp: 0.005,
        independent_ends: true,
        steel_shape: true,
    };
    let mut trackers = [DuctilityTracker::default(); 2];
    let probe = |curvature, max_yield_ratio| {
        Some(DuctilityProbe {
            curvature,
            max_yield_ratio,
            ..Default::default()
        })
    };
    let mut record =
        |probes| update_end_trackers(&mut trackers, probes, &r, DuctilityMethod::FirstYield);
    assert_eq!(record([probe(4e-6, 0.8), probe(1e-6, 1.0)]), [0., 1.]);
    assert_eq!(record([probe(5e-6, 1.0), probe(4e-6, 2.0)]), [1., 4.]);
    assert_eq!(record([probe(1e-5, 1.5), probe(2e-6, 1.0)]), [2., 4.]);
}
