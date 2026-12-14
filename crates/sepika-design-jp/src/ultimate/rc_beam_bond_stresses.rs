use crate::design_position::nominal_design_positions;
use crate::rc::{rc_beam_bar_stresses, rc_member_clear_span};
use crate::MemberForcesAt;
use sepika_core::ids::ElemId;
use sepika_core::load_combo::ultimate_gravity_terms;
use sepika_core::model::{ElementKind, LoadCaseKind};
use sepika_core::section_shape::{RebarPoint, RebarSize, SectionShape};
use sepika_solver::common::member_response::StaticMemberLoads;
use sepika_solver::statics::analysis::ConfirmedStaticResult;

/// 同じ断面・主筋の鉄筋応力度 [N/mm²]。引張正・圧縮負で、加算値は降伏強度による制限前。
#[derive(Clone, Copy, Debug)]
pub struct RcBeamBondBarStress {
    pub position_mm: RebarPoint,
    pub long_term_mpa: f64,
    pub lateral_mpa: f64,
    pub combined_mpa: f64,
}

impl RcBeamBondBarStress {
    /// 確認済みの降伏強度 [N/mm²] を上限とする設計用引張応力度。同じ単位で返し、引張なしは None。
    /// 割増前の和が降伏強度に達する場合は非降伏の条件を満たさない。
    pub fn design_tension_mpa(&self, yield_mpa: f64) -> Result<Option<f64>, &'static str> {
        if ![self.long_term_mpa, self.lateral_mpa, self.combined_mpa]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err("主筋の荷重別応力度または加算値が有限ではありません");
        }
        if !yield_mpa.is_finite() || yield_mpa <= 0.0 {
            return Err("付着照査用の降伏強度を確認できません");
        }
        if (self.long_term_mpa + self.lateral_mpa).abs() >= yield_mpa {
            return Err(super::rc_bond::YIELD_BEFORE_AMPLIFICATION);
        }
        Ok((self.combined_mpa > 0.0).then(|| self.combined_mpa.min(yield_mpa)))
    }
}

/// 実材軸のi端からの全長比と主筋座標順の結果。断面固有の未算定理由を他の位置と分けて保持する。
#[derive(Debug)]
pub struct RcBeamBondStation {
    pub position: f64,
    pub bars: Result<Vec<RcBeamBondBarStress>, String>,
}

/// 同一モデルの保存長期組合せと一方向の地震荷重だけの確定応答から、i端フェース・材中央・j端フェースの応力度を求める。
/// 一段配筋の矩形梁本体に限る。水平割増は1.5以上。曲げ非降伏や照査全体の適合は判定しない。
pub fn rc_beam_bond_stresses(
    long_term: &ConfirmedStaticResult<'_>,
    lateral: &ConfirmedStaticResult<'_>,
    id: ElemId,
    lateral_factor: f64,
) -> Result<Vec<RcBeamBondStation>, String> {
    let model = long_term.model();
    if !std::ptr::eq(model, lateral.model()) {
        return Err("長期と水平の解析モデルが一致しません".into());
    }
    if !lateral_factor.is_finite() || lateral_factor < 1.5 {
        return Err("水平荷重時の割増係数には1.5以上の有限値が必要です".into());
    }
    let mut gravity = long_term.effective_terms().to_vec();
    gravity.retain(|(_, factor)| *factor != 0.0);
    gravity.sort_unstable_by_key(|(case, _)| *case);
    if gravity != ultimate_gravity_terms(model)? {
        return Err("保存した長期架構用組合せと解析の実効係数が一致しません".into());
    }
    let terms = lateral.effective_terms();
    let mut active = terms.iter().filter(|(_, factor)| *factor != 0.0);
    if !active.next().is_some_and(|&(case, factor)| {
        factor.is_finite()
            && model
                .load_case(case)
                .is_some_and(|c| c.kind == LoadCaseKind::Seismic)
    }) || active.next().is_some()
    {
        return Err("水平応答には単一の地震荷重ケースの解析結果が必要です".into());
    }
    let elem = model
        .element(id)
        .filter(|e| e.kind == ElementKind::Beam)
        .ok_or("付着照査の梁を確認できません")?;
    let shape = model
        .element_section(elem)
        .and_then(|s| s.shape.as_ref())
        .ok_or("付着照査の断面を確認できません")?;
    let SectionShape::RcBeamRect { rebar, .. } = shape else {
        return Err("矩形RC梁の断面形状を確認できません".into());
    };
    if !matches!(rebar.top.as_slice(), [n] if *n >= 2)
        || !matches!(rebar.bottom.as_slice(), [n] if *n >= 2)
        || !matches!(rebar.main_dia, RebarSize::Standard(_))
    {
        return Err("上下各一段の異形鉄筋を配置したRC梁が対象です".into());
    }
    let fc = model
        .element_material(elem)
        .and_then(|m| m.fc)
        .ok_or("梁のコンクリート強度を確認できません")?;
    rc_member_clear_span(elem, model).map_err(|e| e.to_string())?;
    let (mut positions, issue) = nominal_design_positions(elem, model.member_length(elem), true);
    if positions.is_empty() {
        return Err(issue.unwrap_or("検定位置を確認できません").into());
    }
    if issue.is_some() {
        positions.push(0.5);
        positions.sort_by(f64::total_cmp);
    }
    let gravity_response = long_term.member_responses()?;
    let seismic_response = lateral.member_responses()?;
    let g = gravity_response.member(id)?;
    let e = seismic_response.member(id)?;
    let gravity_loads = StaticMemberLoads::from_terms(model, Some(long_term.effective_terms()))?;
    let lateral_loads = StaticMemberLoads::from_terms(model, Some(terms))?;
    let forces = |pos, left: [Option<f64>; 6], loads: &StaticMemberLoads<'_>| {
        if pos != 1.0 {
            if let Some(right) = loads.point_load_right_forces(elem, pos, left)? {
                if pos == 0.0 {
                    return MemberForcesAt::from_components(pos, right);
                }
                if [0, 4, 5].into_iter().any(|i| left[i] != right[i]) {
                    return Err("集中荷重の両側で軸力または曲げが異なり、同じ断面の応力度を一意に取得できません".into());
                }
            }
        }
        MemberForcesAt::from_components(pos, left)
    };
    let at = |pos| -> Result<Vec<RcBeamBondBarStress>, String> {
        if let Some(reason) = issue.filter(|_| pos == 0.5) {
            return Err(reason.into());
        }
        let l = forces(pos, g.recorded_section_components(pos)?, &gravity_loads)?;
        let h = forces(pos, e.recorded_section_components(pos)?, &lateral_loads)?;
        let long = rc_beam_bar_stresses(shape, fc, &l)?;
        let horizontal = rc_beam_bar_stresses(shape, fc, &h)?;
        long.into_iter()
            .zip(horizontal)
            .map(|(l, h)| {
                let combined_mpa = l.stress_mpa + lateral_factor * h.stress_mpa;
                if !combined_mpa.is_finite() || l.position_mm != h.position_mm {
                    return Err("同じ主筋の長期・水平荷重時の鉄筋応力度を確認できません".into());
                }
                Ok(RcBeamBondBarStress {
                    position_mm: l.position_mm,
                    long_term_mpa: l.stress_mpa,
                    lateral_mpa: h.stress_mpa,
                    combined_mpa,
                })
            })
            .collect()
    };
    Ok(positions
        .into_iter()
        .map(|position| RcBeamBondStation {
            position,
            bars: at(position),
        })
        .collect())
}
