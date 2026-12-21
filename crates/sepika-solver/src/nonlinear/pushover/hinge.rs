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
    member_flexural_yield_moment, section_elastic_modulus, FlexuralStrengthFactors,
};

/// 部材塑性率の終局ヒンジ判定値（既定値 4.0）。この値以上のヒンジを Ultimate と分類する。
const ULTIMATE_DUCTILITY: f64 = 4.0;

/// ヒンジ表示判定のモーメント閾値 [N·mm]。
/// RC はひび割れ Mc=κ·√Fc·Ze・降伏 My、鉄骨は全塑性 Mp（Mc=My）。
#[derive(Clone, Copy)]
pub(crate) struct HingeThreshold {
    /// 曲げひび割れモーメント Mc [N·mm]（RC のみ有意。鉄骨は My と同値）。
    pub(crate) mc: f64,
    /// 曲げ降伏モーメント My [N·mm]。
    pub(crate) my: f64,
}

/// 部材の曲げヒンジ閾値を算定する。
fn member_moment_thresholds(elem: &ElementData, model: &Model) -> HingeThreshold {
    if sepika_element::frame::beam::is_elastic_wall_girder(model, elem) {
        return HingeThreshold { mc: 0.0, my: 0.0 };
    }
    let Some(sec) = elem.section.and_then(|sid| model.sections.get(sid.index())) else {
        return HingeThreshold { mc: 0.0, my: 0.0 };
    };
    let mat = model.element_material(elem);
    let rebar_mat = model.element_rebar_material(elem);
    let steel_yield_mpa = if let Some(mat) = mat.filter(|m| m.category == MaterialCategory::Steel) {
        let Ok(strength) = resolve_incremental_steel_strength(sec, mat) else {
            return HingeThreshold { mc: 0.0, my: 0.0 };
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
    match (&sec.shape, kind) {
        (
            Some(SectionShape::RcBeamRect { .. })
            | Some(SectionShape::RcColumnRect { .. })
            | Some(SectionShape::RcColumnCircle { .. }),
            _,
        ) => {
            let fc = mat.and_then(|m| m.fc).unwrap_or(0.0);
            let mc = sepika_section::rc_capacity::rc_crack_moment(fc, ze);
            let my = member_flexural_yield_moment(elem, model, factors);
            HingeThreshold { mc: mc.min(my), my }
        }
        (Some(_shape), StructureKind::S) => {
            let my = member_flexural_yield_moment(elem, model, factors);
            HingeThreshold { mc: my, my }
        }
        _ => {
            let my = member_flexural_yield_moment(elem, model, factors);
            let fc = mat.and_then(|m| m.fc).unwrap_or(0.0);
            let mc = if fc > 0.0 {
                sepika_section::rc_capacity::rc_crack_moment(fc, ze).min(my)
            } else {
                my
            };
            HingeThreshold { mc, my }
        }
    }
}

pub(crate) fn compute_hinge_thresholds(model: &Model) -> Vec<[HingeThreshold; 2]> {
    model
        .elements
        .iter()
        .map(|elem| {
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
        if let Some(ends) = b.steel_end_plasticity() {
            for (end_idx, state) in ends.iter().enumerate() {
                if state.has_plastic_rotation {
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
        let m_i = fl[4].abs().max(fl[5].abs());
        let m_j = fl[10].abs().max(fl[11].abs());
        for (end_idx, m_end) in [m_i, m_j].into_iter().enumerate() {
            let th = thresholds[i][end_idx];
            if th.mc <= 0.0 || m_end < th.mc {
                continue;
            }
            let mu = if states[i].mu[end_idx] > 0.0 {
                states[i].mu[end_idx]
            } else if th.my > 0.0 {
                m_end / th.my
            } else {
                0.0
            };
            let level = if m_end >= th.my {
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
