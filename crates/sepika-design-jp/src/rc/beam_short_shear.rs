use super::beam_slab_qd1::BeamQd1Slab;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::girder_column_face_candidates;
use sepika_core::ids::LoadCaseId;
use sepika_core::model::{ElementData, FrameSectionUse, LoadCaseKind, Model};
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::LoadedFrameSection;
use sepika_solver::common::member_response::StaticMemberLoads;

pub(crate) const QD2_FACTOR: f64 = 1.5;

/// 同じ荷重状態の短期RC梁について照合した部材内断面力。
#[derive(Clone, Debug)]
pub struct RcBeamShortShear {
    pub(super) elastic: Result<ShearExtrema, String>,
    pub(super) mechanism: Result<MechanismRange, String>,
}

#[derive(Clone, Copy, Debug)]
struct EvaluationRange {
    bounds_mm: [f64; 2],
    material_ends: bool,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct ShearExtrema {
    pub mz_range_nmm: [f64; 2],
    pub max_qy_n: f64,
    range: EvaluationRange,
}

impl ShearExtrema {
    pub fn range_detail(self) -> String {
        let span = if self.range.material_ends {
            "実材軸のi端・j端間"
        } else {
            "材端フェース間"
        };
        let [i_mm, j_mm] = self.range.bounds_mm;
        format!("{span} {i_mm:.3}–{j_mm:.3} mm")
    }
}

#[derive(Clone, Debug)]
pub(super) struct MechanismRange {
    evaluation: EvaluationRange,
    supports_mm: [f64; 2],
    gravity: Option<LoadedFrameSection>,
    pub slab: BeamQd1Slab,
}

impl MechanismRange {
    pub fn extrema(
        &self,
        moments_nmm: [f64; 2],
        demand_n: f64,
        q0_n: f64,
    ) -> Result<Option<ShearExtrema>, String> {
        if let Some(gravity) = &self.gravity {
            let candidate = gravity.with_strong_end_moments(moments_nmm)?;
            let full_span = EvaluationRange {
                bounds_mm: self.supports_mm,
                material_ends: true,
            };
            let maxima = recover_extrema(&candidate, full_span, self.supports_mm[1])?;
            let tolerance_n = 64.0 * f64::EPSILON * demand_n.max(maxima.max_qy_n);
            if maxima.max_qy_n - demand_n > tolerance_n {
                return Err(
                    "両端降伏曲げと長期部材荷重に釣り合う最大せん断力がQD1を超えます".into(),
                );
            }
            if demand_n - maxima.max_qy_n > tolerance_n {
                return Ok(None);
            }
            return recover_extrema(&candidate, self.evaluation, self.supports_mm[1]).map(Some);
        }
        if q0_n != 0.0 {
            return Err(
                "QD1の長期荷重項と同じ支点・荷重に対応する曲げ・せん断分布を確認できません".into(),
            );
        }
        let [i_mm, j_mm] = self.supports_mm;
        let [mi_nmm, mj_nmm] = moments_nmm;
        let [a, b] = self.evaluation.bounds_mm.map(|x_mm| {
            let t = (x_mm - i_mm) / (j_mm - i_mm);
            mi_nmm * (1.0 - t) + mj_nmm * t
        });
        Ok(Some(ShearExtrema {
            mz_range_nmm: [a.min(b), a.max(b)],
            max_qy_n: demand_n,
            range: self.evaluation,
        }))
    }
}

type Terms = [(LoadCaseId, f64)];

pub(crate) fn qd2_terms(
    model: &Model,
    selected: Option<&Terms>,
    gravity: Option<&Terms>,
) -> Result<Vec<(LoadCaseId, f64)>, &'static str> {
    let selected = selected.ok_or("短期荷重状態の解析に用いた荷重項が未確認です")?;
    let gravity = gravity.ok_or("地震組合せに対応する重力参照の荷重項が未確認です")?;
    let mut matched = Vec::new();
    let mut amplified = Vec::with_capacity(selected.len());
    for &(id, coefficient) in selected.iter().filter(|(_, c)| *c != 0.0) {
        let case = model
            .load_case(id)
            .ok_or("解析に用いた荷重ケースがありません")?;
        let factor = match case.kind {
            LoadCaseKind::Dead | LoadCaseKind::Live | LoadCaseKind::Snow => {
                matched.push((id, coefficient));
                coefficient
            }
            LoadCaseKind::Seismic => coefficient * QD2_FACTOR,
            _ => return Err("QD2に必要な地震組合せの荷重項を確認できません"),
        };
        amplified.push((id, factor));
    }
    if matched.is_empty()
        || matched.len() == amplified.len()
        || matched.len() != gravity.len()
        || matched
            .iter()
            .any(|term| gravity.iter().filter(|g| *g == term).count() != 1)
    {
        return Err("重力参照の荷重項が地震組合せの重力項と一致しません");
    }
    Ok(amplified)
}

fn evaluation_range(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
    length_mm: f64,
) -> Result<EvaluationRange, String> {
    let &[i, j] = elem.nodes.as_slice() else {
        return Err("梁の実材軸のi端・j端を確認できません".into());
    };
    let physical = girder_column_face_candidates(model, elem, adjacency);
    let nominal = elem.rigid_zone.face_stations(length_mm);
    let position = |side: usize| {
        if let Some(Ok(face)) = physical.as_ref().map(|faces| &faces[side]) {
            return Some(face.position_mm);
        }
        let has_column = adjacency.elements_at(model, [i, j][side]).any(|e| {
            model
                .element_section(e)
                .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Column))
        });
        if has_column {
            None
        } else {
            nominal[side].map(|(_, x_mm)| x_mm)
        }
    };
    match (position(0), position(1)) {
        (Some(i_mm), Some(j_mm)) if i_mm >= j_mm => {
            Err("両材端フェース間に正の長さがありません".into())
        }
        (Some(i_mm), Some(j_mm)) => Ok(EvaluationRange {
            bounds_mm: [i_mm, j_mm],
            material_ends: false,
        }),
        _ => Ok(EvaluationRange {
            bounds_mm: [0.0, length_mm],
            material_ends: true,
        }),
    }
}

fn recover_extrema(
    response: &LoadedFrameSection,
    range: EvaluationRange,
    length_mm: f64,
) -> Result<ShearExtrema, String> {
    let ranges = response.section_force_ranges_mm(range.bounds_mm, length_mm)?;
    Ok(ShearExtrema {
        mz_range_nmm: ranges[5],
        max_qy_n: ranges[1][0].abs().max(ranges[1][1].abs()),
        range,
    })
}

pub(crate) fn recover(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
    selected: (Result<&StaticMemberLoads<'_>, &str>, &MemberForces),
    seismic: Option<GravityResponse<'_>>,
    mechanism_inputs: Option<([f64; 2], Option<BeamQd1Slab>)>,
) -> RcBeamShortShear {
    let length_mm = model.member_length(elem);
    let range = evaluation_range(model, elem, adjacency, length_mm);
    let response = selected
        .0
        .map_err(str::to_owned)
        .and_then(|loads| loads.recover_strong_section_response(elem, selected.1));
    let gravity = seismic
        .as_ref()
        .map(|input| {
            let forces = input
                .forces
                .ok_or("同じ部材の一意の重力参照断面力がありません")?;
            let gravity = input.loads?.recover_strong_section_response(elem, forces)?;
            Ok::<_, String>((gravity, forces))
        })
        .transpose();
    let elastic = (|| {
        let range = range.clone()?;
        let response = response.as_ref().map_err(Clone::clone)?;
        let amplified;
        let response = if let Some(input) = &seismic {
            let loads = input.amplified_loads?;
            let (_, gravity) = gravity
                .as_ref()
                .map_err(Clone::clone)?
                .as_ref()
                .ok_or("地震組合せの重力参照が未確認です")?;
            amplified = loads
                .recover_strong_section_response(elem, &qd2_end_forces(selected.1, gravity))?;
            &amplified
        } else {
            response
        };
        recover_extrema(response, range, length_mm)
    })();
    let mechanism = (|| {
        let (supports_mm, slab) = mechanism_inputs.ok_or("QD1の内法の両境界を確認できません")?;
        let slab = slab.ok_or("QD1の床板筋の寄与を確認できません")?;
        let evaluation = range?;
        response?;
        seismic
            .as_ref()
            .ok_or("地震組合せの重力参照が未確認です")?
            .amplified_loads?;
        let (gravity, _) = gravity?.ok_or("地震組合せの重力参照が未確認です")?;
        if evaluation.bounds_mm[0] < supports_mm[0] || supports_mm[1] < evaluation.bounds_mm[1] {
            return Err("QD1の内法外を含む評価範囲の曲げ・せん断分布を確認できません".into());
        }
        let same_supports = supports_mm == [0.0, length_mm];
        if !same_supports {
            let ranges = gravity.section_force_ranges_mm([0.0, length_mm], length_mm)?;
            if ranges[1] != [0.0; 2] || ranges[5] != [0.0; 2] {
                return Err(
                    "QD1の長期荷重項と同じ支点・荷重に対応する曲げ・せん断分布を確認できません"
                        .into(),
                );
            }
        }
        Ok(MechanismRange {
            evaluation,
            supports_mm,
            gravity: same_supports.then_some(gravity),
            slab,
        })
    })();
    RcBeamShortShear { elastic, mechanism }
}

pub(crate) struct GravityResponse<'a> {
    pub loads: Result<&'a StaticMemberLoads<'a>, &'a str>,
    pub forces: Option<&'a MemberForces>,
    pub amplified_loads: Result<&'a StaticMemberLoads<'a>, &'a str>,
}

pub(super) fn qd2_signed(selected: f64, gravity: f64, factor: f64) -> f64 {
    gravity + factor * (selected - gravity)
}

fn qd2_end_forces(selected: &MemberForces, gravity: &MemberForces) -> MemberForces {
    // 両端の存在と位置は、合成前にそれぞれの応答との釣合いを照合している。
    let at = [0.0, 1.0]
        .into_iter()
        .filter_map(|end| {
            let selected = selected.at.iter().find(|(xi, _)| *xi == end)?.1;
            let gravity = gravity.at.iter().find(|(xi, _)| *xi == end)?.1;
            Some((
                end,
                std::array::from_fn(|i| qd2_signed(selected[i], gravity[i], QD2_FACTOR)),
            ))
        })
        .collect();
    MemberForces { at }
}
