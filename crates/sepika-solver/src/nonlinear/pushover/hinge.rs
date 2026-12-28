//! 曲げヒンジの閾値算定と発生追跡。
//!
//! - [`HingeThreshold`] — 部材の曲げひび割れ・降伏モーメント閾値
//! - [`compute_hinge_thresholds`] — 全部材の閾値を算定
//! - [`track_hinges`] — 各ステップのヒンジ発生・レベルを判定し記録

use super::geom::{recording_face_force, recording_force};
use super::types::{HingeEvent, HingeLevel};
use sepika_core::ids::ElemId;
use sepika_core::material_grade::{
    material_strength_factor_main_rebar, resolve_incremental_steel_strength,
};
use sepika_core::model::{ElementData, MaterialCategory, Model};
use sepika_core::section_shape::SectionShape;
use sepika_core::structure_kind::StructureKind;
use sepika_element::behavior::{Ctx, ElementBehavior, LoadedFrameResponse};
use sepika_section::flexural_strength::{
    member_flexural_yield, section_elastic_modulus, FlexuralStrengthFactors, FlexuralYield,
};

/// 部材塑性率の終局ヒンジ判定値（既定値 4.0）。この値以上のヒンジを Ultimate と分類する。
const ULTIMATE_DUCTILITY: f64 = 4.0;

/// ヒンジ表示判定のモーメント閾値 [N·mm]。
/// RC はひび割れ Mc=κ·√Fc·Ze・降伏 My、鉄骨は全塑性 Mp（Mc=My）。
#[derive(Clone, Copy)]
pub(crate) struct HingeThreshold {
    pub(super) mc_nmm: f64,
    capacity: FlexuralYield,
    directional: Option<sepika_element::factory::DirectionalLimits>,
    pub(super) gravity_moments_nmm: [f64; 2],
}

impl HingeThreshold {
    const DISABLED: Self = Self {
        mc_nmm: 0.,
        capacity: FlexuralYield::Single(0.),
        gravity_moments_nmm: [0.; 2],
        directional: None,
    };

    #[cfg(test)]
    pub(super) fn single_yield_nmm(self) -> f64 {
        let FlexuralYield::Single(my_nmm) = self.capacity else {
            panic!("正負別の判定値には引張側の指定が必要です");
        };
        my_nmm
    }

    fn limits_nmm(self, end: usize, my_nmm: f64, mz_nmm: f64) -> (f64, f64, f64) {
        if let Some(limits) = self.directional {
            let moment = mz_nmm - self.gravity_moments_nmm[1];
            let side = usize::from(moment < 0.0);
            return (moment.abs(), limits.crack_nmm[side], limits.yield_nmm[side]);
        }
        let (moment, limit) = self.demand_and_capacity_nmm(end, my_nmm, mz_nmm);
        (moment, self.mc_nmm.min(limit), limit)
    }

    /// 可撓端の局所材端力から判定対象の曲げ絶対値と降伏耐力 [N·mm] を返す。
    fn demand_and_capacity_nmm(self, end: usize, my_nmm: f64, mz_nmm: f64) -> (f64, f64) {
        let [my0, mz0] = self.gravity_moments_nmm;
        let (my_nmm, mz_nmm) = (my_nmm - my0, mz_nmm - mz0);
        match self.capacity {
            FlexuralYield::RcBeam {
                top_nmm,
                bottom_nmm,
            } => {
                let section_mz_nmm = super::types::MemberStepState::section_moment_nmm(end, mz_nmm);
                (
                    section_mz_nmm.abs(),
                    if section_mz_nmm < 0. {
                        top_nmm
                    } else {
                        bottom_nmm
                    },
                )
            }
            FlexuralYield::Single(limit) => (my_nmm.abs().max(mz_nmm.abs()), limit),
        }
    }
}

/// 部材の曲げヒンジ閾値を算定する。
fn member_moment_thresholds(elem: &ElementData, model: &Model) -> HingeThreshold {
    if sepika_element::frame::beam::is_elastic_wall_girder(model, elem) {
        return HingeThreshold::DISABLED;
    }
    let Some(sec) = elem.section.and_then(|sid| model.sections.get(sid.index())) else {
        return HingeThreshold::DISABLED;
    };
    let mat = model.element_material(elem);
    let rebar_mat = model.element_rebar_material(elem);
    let steel_yield_mpa = if let Some(mat) = mat.filter(|m| m.category == MaterialCategory::Steel) {
        let Ok(strength) = resolve_incremental_steel_strength(sec, mat) else {
            return HingeThreshold::DISABLED;
        };
        Some(strength)
    } else {
        None
    };
    let factors = FlexuralStrengthFactors {
        steel_yield_mpa,
        rebar: rebar_mat
            .map(material_strength_factor_main_rebar)
            .unwrap_or(1.0),
    };
    let ze = section_elastic_modulus(sec);
    let kind = sepika_core::structure_kind::structure_kind_of(Some(sec), mat.map(|m| m.category));
    let capacity = member_flexural_yield(elem, model, factors);
    let fc = mat.and_then(|m| m.fc).unwrap_or(0.0);
    let mc_nmm = match (&sec.shape, kind) {
        (
            Some(
                SectionShape::RcBeamRect { .. }
                | SectionShape::RcColumnRect { .. }
                | SectionShape::RcColumnCircle { .. },
            ),
            _,
        ) => sepika_section::rc_capacity::rc_crack_moment(fc, ze),
        (Some(_), StructureKind::S) => f64::INFINITY,
        _ if fc > 0.0 => sepika_section::rc_capacity::rc_crack_moment(fc, ze),
        _ => f64::INFINITY,
    };
    HingeThreshold {
        mc_nmm,
        capacity,
        gravity_moments_nmm: [0.; 2],
        directional: None,
    }
}

pub(crate) fn compute_hinge_thresholds(model: &Model) -> Vec<[HingeThreshold; 2]> {
    model
        .elements
        .iter()
        .map(|elem| {
            if let Some(ends) = sepika_element::factory::directional_limits(
                elem,
                model,
                sepika_element::factory::StrengthBasis::MaterialStrength,
            ) {
                return ends.map(|limits| HingeThreshold {
                    directional: Some(limits),
                    ..HingeThreshold::DISABLED
                });
            }
            if !model.has_member_end_sections(elem) {
                return [member_moment_thresholds(elem, model); 2];
            }
            sepika_element::factory::hinge_section_positions(elem, model).map(|position| {
                member_moment_thresholds(&model.member_at_position(elem, position), model)
            })
        })
        .collect()
}

pub(crate) fn track_hinges(
    model: &Model,
    behaviors: &[Box<dyn ElementBehavior>],
    responses: &[Option<LoadedFrameResponse>],
    thresholds: &[[HingeThreshold; 2]],
    states: &[super::ductility::EndState],
    step: u32,
    hinges: &mut Vec<HingeEvent>,
) -> Vec<(ElemId, [sepika_element::behavior::SteelFiberEnd; 2])> {
    let mut fibers = Vec::new();
    let ctx = Ctx { model };
    for (i, ((elem, b), response)) in model
        .elements
        .iter()
        .zip(behaviors)
        .zip(responses)
        .enumerate()
    {
        if sepika_element::frame::beam::is_elastic_wall_girder(model, elem) {
            continue;
        }
        if let Some(ends) = states[i].steel {
            for (end_idx, state) in ends.iter().enumerate() {
                if state.jm.iter().any(|jm| *jm >= 1.) {
                    let mu = states[i].mu[end_idx];
                    hinges.push(HingeEvent {
                        step,
                        elem: elem.id,
                        pos: end_idx as f64,
                        level: if mu >= ULTIMATE_DUCTILITY {
                            HingeLevel::Ultimate
                        } else {
                            HingeLevel::Yield
                        },
                        ductility: mu,
                    });
                }
            }
            fibers.push((elem.id, ends));
            continue;
        }
        if let Some(ends) = b.rc_column_ends() {
            for (index, end) in ends.iter().enumerate() {
                let level = if end.ductility >= ULTIMATE_DUCTILITY {
                    HingeLevel::Ultimate
                } else if end.yielded {
                    HingeLevel::Yield
                } else if end.cracked {
                    HingeLevel::Crack
                } else {
                    continue;
                };
                hinges.push(HingeEvent {
                    step,
                    elem: elem.id,
                    pos: index as f64,
                    level,
                    ductility: end.ductility,
                });
            }
            continue;
        }
        let plastic = b
            .steel_end_plasticity()
            .map(|ends| ends.map(|e| e.has_plastic_rotation))
            .or_else(|| {
                let rotations = b.spring_plastic_rotations_rad()?;
                model
                    .element_material(elem)
                    .filter(|mat| mat.category == MaterialCategory::Steel)?;
                Some(rotations.map(|r| {
                    r.abs() > sepika_element::behavior::SteelEndPlasticState::ROTATION_TOLERANCE_RAD
                }))
            });
        if let Some(ends) = plastic {
            for (end_idx, yielded) in ends.into_iter().enumerate() {
                if yielded {
                    hinges.push(HingeEvent {
                        step,
                        elem: elem.id,
                        pos: end_idx as f64,
                        level: HingeLevel::Yield,
                        ductility: states[i].mu[end_idx].max(1.0),
                    });
                }
            }
            continue;
        }
        let f = recording_force(b.as_ref(), response.as_ref(), &ctx);
        let Some(fl) = recording_face_force(model, elem, &f.data, response.as_ref()) else {
            continue;
        };
        for (end_idx, th) in thresholds[i].iter().enumerate() {
            let offset = end_idx * 6;
            let (m_end, mc_nmm, my_nmm) = th.limits_nmm(end_idx, fl[offset + 4], fl[offset + 5]);
            if mc_nmm <= 0.0 || m_end < mc_nmm {
                continue;
            }
            let mu = if states[i].mu[end_idx] > 0.0 {
                states[i].mu[end_idx]
            } else if my_nmm > 0.0 {
                m_end / my_nmm
            } else {
                0.0
            };
            let level = if m_end >= my_nmm {
                if mu >= ULTIMATE_DUCTILITY {
                    HingeLevel::Ultimate
                } else {
                    HingeLevel::Yield
                }
            } else {
                HingeLevel::Crack
            };
            hinges.push(HingeEvent {
                step,
                elem: elem.id,
                pos: end_idx as f64,
                level,
                ductility: mu,
            });
        }
    }
    fibers
}

/// 材端ごとの最高ヒンジレベル・最大塑性率・初出ステップ。
#[derive(Clone, Debug)]
pub struct EndHinge {
    pub elem: ElemId,
    /// 材軸位置が 0.5 以上なら j 端、それ以外は i 端。
    pub end_j: bool,
    pub level: HingeLevel,
    pub max_ductility: f64,
    pub first_step: u32,
}

/// 指定したステップまでの発生履歴を部材番号順、i 端・j 端順に集約する。未指定なら全履歴を使う。
pub fn aggregate_hinges_at(hinges: &[HingeEvent], step: Option<usize>) -> Vec<EndHinge> {
    let mut ends = std::collections::BTreeMap::new();
    for h in hinges
        .iter()
        .filter(|h| step.is_none_or(|limit| h.step as usize <= limit))
    {
        let end_j = h.pos >= 0.5;
        let end = ends.entry((h.elem, end_j)).or_insert(EndHinge {
            elem: h.elem,
            end_j,
            level: h.level,
            max_ductility: h.ductility,
            first_step: h.step,
        });
        end.level = end.level.max(h.level);
        if h.ductility > end.max_ductility {
            end.max_ductility = h.ductility;
        }
        end.first_step = end.first_step.min(h.step);
    }
    ends.into_values().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn directional_limits_follow_local_moment_after_gravity_subtraction() {
        let th = HingeThreshold {
            gravity_moments_nmm: [0., 120e6],
            directional: Some(sepika_element::factory::DirectionalLimits {
                crack_nmm: [50e6, 40e6],
                yield_nmm: [400e6, 200e6],
            }),
            ..HingeThreshold::DISABLED
        };
        assert_eq!(th.limits_nmm(0, 500e6, 60e6), (60e6, 40e6, 200e6));
        assert_eq!(th.limits_nmm(1, 0., 180e6), (60e6, 50e6, 400e6));
    }
    #[test]
    fn rc_beam_selects_tension_reinforcement_at_each_cut_and_ignores_weak_axis() {
        let threshold = HingeThreshold {
            mc_nmm: 50e6,
            gravity_moments_nmm: [0.; 2],
            directional: None,
            capacity: FlexuralYield::RcBeam {
                top_nmm: 400e6,
                bottom_nmm: 200e6,
            },
        };
        for (end, sagging, hogging) in [(0, -250e6, 250e6), (1, 250e6, -250e6)] {
            let check = |mz| threshold.demand_and_capacity_nmm(end, 500e6, mz);
            assert_eq!(check(sagging), (250e6, 200e6));
            assert_eq!(check(hogging), (250e6, 400e6));
            assert_eq!(check(0.).0, 0.);
        }
    }

    fn event(elem: u32, pos: f64, level: HingeLevel, ductility: f64, step: u32) -> HingeEvent {
        HingeEvent {
            step,
            elem: ElemId(elem),
            pos,
            level,
            ductility,
        }
    }

    #[test]
    fn aggregate_hinges_dedups_same_elem_and_end() {
        let hinges = vec![
            event(0, 0.0, HingeLevel::Crack, 1.0, 1),
            event(0, 0.0, HingeLevel::Crack, 1.2, 2),
            event(0, 0.0, HingeLevel::Crack, 1.5, 3),
        ];
        let markers = aggregate_hinges_at(&hinges, None);
        assert_eq!(markers.len(), 1);
    }

    #[test]
    fn aggregate_hinges_picks_highest_level_and_max_ductility() {
        let hinges = vec![
            event(0, 0.0, HingeLevel::Crack, 1.0, 1),
            event(0, 0.0, HingeLevel::Yield, 1.5, 2),
            event(0, 0.0, HingeLevel::Crack, 1.8, 3),
        ];
        let markers = aggregate_hinges_at(&hinges, None);
        assert_eq!(markers.len(), 1);
        assert!(matches!(markers[0].level, HingeLevel::Yield));
        assert!((markers[0].max_ductility - 1.8).abs() < 1e-9);
        let early = aggregate_hinges_at(&hinges, Some(1));
        assert_eq!(early[0].level, HingeLevel::Crack);
        assert_eq!(early[0].max_ductility, 1.0);
    }

    #[test]
    fn aggregate_hinges_keeps_min_step_as_first_step() {
        let hinges = vec![
            event(0, 0.0, HingeLevel::Yield, 1.0, 5),
            event(0, 0.0, HingeLevel::Yield, 1.2, 3),
            event(0, 0.0, HingeLevel::Yield, 1.1, 8),
        ];
        let markers = aggregate_hinges_at(&hinges, None);
        assert_eq!(markers.len(), 1);
        assert_eq!(markers[0].first_step, 3);
    }

    #[test]
    fn aggregate_hinges_separates_by_end() {
        let hinges = vec![
            event(0, 0.2, HingeLevel::Crack, 1.0, 1),
            event(0, 0.8, HingeLevel::Yield, 1.0, 1),
            event(0, 0.5, HingeLevel::Ultimate, 1.0, 1),
        ];
        let markers = aggregate_hinges_at(&hinges, None);
        assert_eq!(markers.len(), 2);
        let i_end = markers.iter().find(|m| !m.end_j).unwrap();
        let j_end = markers.iter().find(|m| m.end_j).unwrap();
        assert!(matches!(i_end.level, HingeLevel::Crack));
        assert!(matches!(j_end.level, HingeLevel::Ultimate));
    }

    #[test]
    fn aggregate_hinges_separates_by_elem() {
        let hinges = vec![
            event(0, 0.0, HingeLevel::Crack, 1.0, 1),
            event(1, 0.0, HingeLevel::Yield, 1.0, 1),
        ];
        let markers = aggregate_hinges_at(&hinges, None);
        assert_eq!(markers.len(), 2);
        assert!(markers.iter().any(|m| m.elem == ElemId(0)));
        assert!(markers.iter().any(|m| m.elem == ElemId(1)));
    }

    #[test]
    fn aggregate_hinges_empty_input() {
        let markers = aggregate_hinges_at(&[], None);
        assert!(markers.is_empty());
    }
}
