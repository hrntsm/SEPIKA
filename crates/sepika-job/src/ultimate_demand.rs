//! 終局検定用の部材需要組み立て。

use std::collections::HashMap;

use sepika_core::dof::Dof;
use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::model::{Constraint, ElementKind, Model};
use sepika_design_jp::ultimate::{MemberDemand, StaticBeamBending};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::nonlinear::pushover::story_response::ConfirmedResponseError;

/// 長期架構用組合せと指定符号の地震荷重を独立に解き、非降伏梁の付着を照査する。
/// 前処理済みモデルを渡す。照査結果と長期・水平の組合せ名を返す。
pub fn elastic_beam_bond(
    model: &Model,
    id: ElemId,
    case: LoadCaseId,
    sign: sepika_solver::nonlinear::pushover::PushoverSign,
    conditions: &sepika_design_jp::ultimate::RcBeamBondConditions,
) -> Result<(sepika_design_jp::ultimate::RcBeamBondReport, String, String), String> {
    use sepika_core::model::LoadCombination;
    use sepika_design_jp::ultimate::check_rc_beam_bond_groups;
    use sepika_solver::nonlinear::pushover::PushoverSign;
    use sepika_solver::statics::analysis::Analysis;
    let gravity = model
        .ultimate_gravity_combination
        .and_then(|i| model.combinations.get(i))
        .ok_or("長期架構用組合せを指定してください")?;
    let seismic = model.load_case(case).ok_or("地震荷重を確認できません")?;
    if sepika_solver::statics::analysis::SeismicDir::from_standard_case(seismic).is_none() {
        return Err("選択軸の地震荷重ケースがありません".into());
    }
    if seismic.nodal.is_empty() && seismic.member.is_empty() {
        return Err("地震荷重ケースに荷重がありません".into());
    }
    let direction = match sign {
        PushoverSign::Positive => 1.,
        PushoverSign::Negative => -1.,
    };
    let horizontal = LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: format!("{} {}", seismic.name, sign.label()),
        terms: vec![(case, direction)],
    };
    let analysis = Analysis::prepare(model).map_err(|e| e.to_string())?;
    let long = analysis
        .confirmed_linear_combination(gravity)
        .map_err(|e| e.to_string())?;
    let lateral = analysis
        .confirmed_linear_combination(&horizontal)
        .map_err(|e| e.to_string())?;
    let report = check_rc_beam_bond_groups(&long, &lateral, id, conditions)?;
    Ok((report, gravity.name.clone(), horizontal.name))
}

/// 静的内力の各部材について、せん断力 `|Q|` の最大値を QL マップにする。
pub fn q_long_map_from_member_forces(
    member_forces: &[(ElemId, MemberForces)],
) -> HashMap<ElemId, f64> {
    member_forces
        .iter()
        .map(|(id, mf)| (*id, max_abs_force(mf, 1)))
        .collect()
}

/// 静的内力から終局検定用の部材需要を組み立てる。
///
/// 軸力は引張正の始端値を圧縮正へ変換し、曲げは部材内の最大絶対値を採用する。
/// この入口の結果は静的RC梁では強軸曲げの符号を未確認として扱う。
/// `q_long_by_elem` がない場合は強軸 QL を未設定とする。弱軸 QL は設定しない。
pub fn member_demand_from_static_forces(
    member_forces: &[(ElemId, MemberForces)],
    q_long_by_elem: Option<&HashMap<ElemId, f64>>,
) -> Vec<(ElemId, MemberDemand)> {
    member_forces
        .iter()
        .filter_map(|(id, mf)| {
            Some((
                *id,
                MemberDemand {
                    q_long: q_long_by_elem.and_then(|m| m.get(id).copied()),
                    static_beam_bending: StaticBeamBending::Unverified,
                    ..static_member_demand(mf)?
                },
            ))
        })
        .collect()
}

fn static_member_demand(mf: &MemberForces) -> Option<MemberDemand> {
    Some(MemberDemand {
        n_axial: -mf.at.first()?.1[0],
        mz: max_abs_force(mf, 5),
        my: max_abs_force(mf, 4),
        ..Default::default()
    })
}

fn max_abs_force(mf: &MemberForces, component: usize) -> f64 {
    mf.at
        .iter()
        .map(|(_, force)| force[component].abs())
        .fold(0.0, f64::max)
}

#[derive(Debug)]
pub struct UltimateIssue {
    pub message: String,
    pub needs_analysis: bool,
}

impl From<String> for UltimateIssue {
    fn from(message: String) -> Self {
        Self {
            message,
            needs_analysis: false,
        }
    }
}

#[derive(Debug)]
pub struct DemandError {
    pub needs_analysis: bool,
    member: Option<ElemId>,
    reason: String,
}

impl DemandError {
    pub fn member(id: ElemId, reason: impl Into<String>) -> Self {
        Self {
            needs_analysis: true,
            member: Some(id),
            reason: reason.into(),
        }
    }

    pub fn configuration(reason: impl Into<String>) -> Self {
        Self {
            needs_analysis: false,
            ..Self::from(reason.into())
        }
    }

    pub fn into_issue(self, context: &str) -> UltimateIssue {
        UltimateIssue {
            needs_analysis: self.needs_analysis,
            message: self.with_context(context),
        }
    }

    pub fn with_context(self, context: &str) -> String {
        let member = self
            .member
            .map_or_else(|| "unresolved".to_owned(), |id| id.0.to_string());
        format!("{}; {context} member={member}", self.reason)
    }
}

impl From<String> for DemandError {
    fn from(reason: String) -> Self {
        Self {
            needs_analysis: true,
            member: None,
            reason,
        }
    }
}

impl From<ConfirmedResponseError> for DemandError {
    fn from(error: ConfirmedResponseError) -> Self {
        match error.member {
            Some(id) => Self::member(id, error.reason),
            None => Self::from(error.reason),
        }
    }
}

impl From<&str> for DemandError {
    fn from(reason: &str) -> Self {
        Self::from(reason.to_owned())
    }
}

/// 保存長期termsの同一部材・同一位置6成分から、両軸の QL を含む静的ヒンジ需要を作る。
/// RC矩形梁の強軸曲げは最大絶対値をとる位置の符号と、両符号の有無を保持する。
/// 必要な応力が不完全な場合は理由付きで拒否する。
pub fn complete_ultimate_static_demand<F>(
    model: &sepika_core::model::Model,
    force_of: F,
) -> Result<Vec<(ElemId, MemberDemand)>, UltimateIssue>
where
    F: FnMut(sepika_core::ids::LoadCaseId) -> Result<Vec<(ElemId, MemberForces)>, String>,
{
    let selected = model
        .ultimate_gravity_combination
        .and_then(|index| model.combinations.get(index));
    let selected_terms = selected
        .map(|combination| {
            combination
                .terms
                .iter()
                .map(|(case, factor)| format!("case={} coefficient={factor}", case.0))
                .collect::<Vec<_>>()
                .join(", ")
        })
        .unwrap_or_else(|| "unresolved".into());
    complete_static_demand(model, force_of).map_err(|error| {
        let name = selected.map_or(String::new(), |c| format!("荷重組合せ「{}」 ", c.name));
        error.into_issue(&format!(
            "{name}mode=static_hinge purpose=frame_long selected_terms=[{selected_terms}]"
        ))
    })
}

fn complete_static_demand<F>(
    model: &sepika_core::model::Model,
    mut force_of: F,
) -> Result<Vec<(ElemId, MemberDemand)>, DemandError>
where
    F: FnMut(sepika_core::ids::LoadCaseId) -> Result<Vec<(ElemId, MemberForces)>, String>,
{
    let terms = sepika_design_jp::design_load::ultimate_gravity_terms(model)
        .map_err(DemandError::configuration)?;
    let required: Vec<_> = model
        .elements
        .iter()
        .filter_map(|elem| {
            let kind = sepika_design_jp::ultimate::rc_ultimate_kind(
                model.element_section(elem)?.shape.as_ref()?,
            )?;
            Some((elem.id, kind == sepika_design_jp::MemberKind::Girder))
        })
        .collect();
    let mut first: Option<Vec<(ElemId, MemberForces)>> = None;
    let mut remaining = Vec::new();
    for &(case, factor) in &terms {
        let mut forces = force_of(case).map_err(|reason| {
            format!(
                "gravity_case_missing: case={} factor={} purpose=frame_long: {reason}",
                case.0, factor
            )
        })?;
        forces.retain(|(id, _)| required.iter().any(|(required_id, _)| required_id == id));
        let mut seen = std::collections::HashSet::new();
        for (id, mf) in &forces {
            if !seen.insert(*id) {
                return Err(DemandError::member(
                    *id,
                    format!("gravity_member_duplicate: case={}", case.0),
                ));
            }
            if mf.at.is_empty()
                || mf.at.iter().any(|(xi, f)| {
                    !xi.is_finite() || !(0.0..=1.0).contains(xi) || f.iter().any(|v| !v.is_finite())
                })
                || mf.at.windows(2).any(|rows| rows[0].0 >= rows[1].0)
                || mf.at.first().is_none_or(|r| r.0 != 0.0)
                || mf.at.last().is_none_or(|r| r.0 != 1.0)
            {
                return Err(DemandError::member(
                    *id,
                    format!("gravity_positions_invalid: case={}", case.0),
                ));
            }
        }
        for (id, _) in &required {
            if !seen.contains(id) {
                return Err(DemandError::member(
                    *id,
                    format!("gravity_member_missing: case={} purpose=frame_long", case.0),
                ));
            }
        }
        if let Some(first) = &first {
            if first.len() != forces.len() {
                return Err(format!("gravity_grid_mismatch: case={}", case.0).into());
            }
            let forces = forces.into_iter().collect::<HashMap<_, _>>();
            for (id, mf) in first {
                let other = forces.get(id).ok_or_else(|| {
                    DemandError::member(*id, format!("gravity_member_missing: case={}", case.0))
                })?;
                if mf.at.len() != other.at.len()
                    || mf.at.iter().zip(&other.at).any(|(a, b)| a.0 != b.0)
                {
                    return Err(DemandError::member(
                        *id,
                        format!("gravity_grid_mismatch: case={}", case.0),
                    ));
                }
            }
            remaining.push((forces, factor));
        } else {
            first = Some(forces);
        }
    }
    let mut forces = first.ok_or("gravity_terms_empty: 長期架構用termsがありません")?;
    for (id, member) in &mut forces {
        for (i, (_, values)) in member.at.iter_mut().enumerate() {
            let rows = std::iter::once((*values, terms[0].1))
                .chain(remaining.iter().map(|(case, k)| (case[id].at[i].1, *k)));
            *values = sepika_solver::statics::linear::superpose_section_forces(rows);
        }
    }
    if let Some((member, _)) = forces
        .iter()
        .find(|(_, mf)| mf.at.iter().any(|(_, f)| f.iter().any(|v| !v.is_finite())))
    {
        return Err(DemandError::member(
            *member,
            "gravity_sum_nonfinite: 重力応力の合成値が非有限です",
        ));
    }
    let adjacency = std::cell::OnceCell::new();
    Ok(forces
        .iter()
        .filter_map(|(id, mf)| {
            let mut demand = static_member_demand(mf)?;
            let is_beam = required.contains(&(*id, true));
            let roundoff_nmm = 1e-15 * demand.mz;
            let signed_mz = |xi: f64, moment_nmm: f64| {
                if is_beam
                    && moment_nmm != 0.0
                    && moment_nmm.abs() <= roundoff_nmm
                    && (xi == 0.0 || xi == 1.0)
                    && has_moment_free_end(model, *id, usize::from(xi == 1.0), &terms)
                {
                    0.0
                } else {
                    moment_nmm
                }
            };
            demand.member_section_forces = model.element(*id).and_then(|elem| {
                if !model.has_member_end_sections(elem) {
                    return None;
                }
                let length_mm = model.member_length(elem);
                let positions = sepika_core::face_distance::rc_member_check_positions_mm(
                    model,
                    elem,
                    adjacency.get_or_init(|| {
                        sepika_core::adjacency::NodeAdjacency::primary_frame(model)
                    }),
                    length_mm,
                )?;
                let [i, mid, j] = positions.map(|x_mm| {
                    let xi = x_mm / length_mm;
                    mf.at.iter().find(|(s, _)| *s == xi).map(|(_, f)| {
                        let mut components = *f;
                        components[5] = signed_mz(xi, f[5]);
                        components
                    })
                });
                Some([i?, mid?, j?])
            });
            demand.q_long = Some(max_abs_force(mf, 1));
            demand.q_long_weak = Some(max_abs_force(mf, 2));
            if is_beam {
                let (min, max) = mf
                    .at
                    .iter()
                    .fold((0.0_f64, 0.0_f64), |(min, max), (xi, f)| {
                        let moment_nmm = signed_mz(*xi, f[5]);
                        (min.min(moment_nmm), max.max(moment_nmm))
                    });
                demand.mz = if -min > max { min } else { max };
                if min < 0.0 && max > 0.0 {
                    demand.static_beam_bending = StaticBeamBending::Mixed;
                }
            }
            Some((*id, demand))
        })
        .collect())
}

fn has_moment_free_end(
    model: &Model,
    id: ElemId,
    side: usize,
    terms: &[(LoadCaseId, f64)],
) -> bool {
    let Some(elem) = model.element(id) else {
        return false;
    };
    let [i, j] = elem.nodes.as_slice() else {
        return false;
    };
    let node_id = [*i, *j][side];
    let Some(node) = model.node(node_id) else {
        return false;
    };
    elem.kind == ElementKind::Beam
        && elem.end_offsets_mm[side] == [0.0; 3]
        && [
            elem.rigid_zone.panel_offset_i,
            elem.rigid_zone.panel_offset_j,
        ][side]
            == 0.0
        && [Dof::Rx, Dof::Ry, Dof::Rz]
            .into_iter()
            .all(|dof| !node.restraint.is_fixed(dof))
        && node
            .support_spring
            .is_none_or(|stiffness| stiffness[3..] == [0.0; 3])
        && !model
            .elements
            .iter()
            .any(|other| other.id != id && other.nodes.contains(&node_id))
        && model.wall_plates.iter().all(|plate| {
            plate
                .boundary_nodes(model)
                .is_some_and(|nodes| !nodes.contains(&node_id))
        })
        && !model.constraints.iter().any(|constraint| match constraint {
            Constraint::RigidDiaphragm { master, slaves, .. }
            | Constraint::RigidLink { master, slaves, .. } => {
                *master == node_id || slaves.contains(&node_id)
            }
            Constraint::Mpc { master, terms } => {
                *master == node_id || terms.iter().any(|(node, _, _)| *node == node_id)
            }
        })
        && terms.iter().all(|(case, factor)| {
            *factor == 0.0
                || model.load_case(*case).is_some_and(|case| {
                    case.nodal
                        .iter()
                        .all(|load| load.node != node_id || load.values[3..] == [0.0; 3])
                })
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_element::frame::beam::MemberForces;

    #[test]
    fn confirmed_demand_reports_exactly_one_member_field() {
        for (member, expected) in [(Some(ElemId(17)), "17"), (None, "unresolved")] {
            let error = ConfirmedResponseError {
                member,
                reason: "確定応答エラー".into(),
            };
            let message = DemandError::from(error).with_context("mode=confirmed_total");
            assert_eq!(
                message,
                format!("確定応答エラー; mode=confirmed_total member={expected}")
            );
        }
    }

    #[test]
    fn the_member_id_does_not_come_from_diagnostic_text() {
        let text = "入力名 member=4";
        assert!(DemandError::from(text)
            .with_context("test")
            .ends_with("member=unresolved"));
        assert!(DemandError::member(ElemId(7), text)
            .with_context("test")
            .ends_with("member=7"));
    }

    fn mf(rows: &[(f64, f64, f64, f64)]) -> MemberForces {
        MemberForces {
            at: rows
                .iter()
                .map(|&(p, n, q, m)| (p, [n, q, 0.0, 0.0, 0.0, m]))
                .collect(),
        }
    }

    #[test]
    fn static_none_leaves_ql_unset() {
        let forces = vec![(
            ElemId(0),
            mf(&[
                (0.0, 1000.0, 50_000.0, 1.0e6),
                (1.0, 1000.0, 10_000.0, 2.0e6),
            ]),
        )];
        let demand = member_demand_from_static_forces(&forces, None);
        assert_eq!(demand.len(), 1);
        let (_, d) = &demand[0];
        assert!((d.n_axial + 1000.0).abs() < 1e-12);
        assert!((d.mz - 2.0e6).abs() < 1e-6);
        assert!(d.q_long.is_none());
    }

    #[test]
    fn static_explicit_ql() {
        let forces = vec![(
            ElemId(0),
            mf(&[(0.0, 0.0, 50_000.0, 0.0), (1.0, 0.0, 10_000.0, 0.0)]),
        )];
        let ql = q_long_map_from_member_forces(&forces);
        let demand = member_demand_from_static_forces(&forces, Some(&ql));
        let (_, d) = &demand[0];
        assert_eq!(d.q_long, Some(50_000.0));
    }

    pub(super) fn axial_column(
        force_z: f64,
        reverse_nodes: bool,
        ref_vector: [f64; 3],
    ) -> sepika_core::model::Model {
        use sepika_core::dof::Dof6Mask;
        use sepika_core::ids::{LoadCaseId, MaterialId, NodeId, SectionId};
        use sepika_core::model::*;
        let mut section = Section::zero(SectionId(0), "軸力対照".into());
        section.frame_use = Some(FrameSectionUse::Column);
        section.material = Some(MaterialId(0));
        section.area = 1000.0;
        section.iy = 1e7;
        section.iz = 1e7;
        section.j = 1e6;
        section.as_y = 800.0;
        section.as_z = 800.0;
        section.depth = 100.0;
        section.width = 100.0;
        let mut nodes = vec![NodeId(0), NodeId(1)];
        if reverse_nodes {
            nodes.reverse();
        }
        Model {
            nodes: vec![
                Node {
                    id: NodeId(0),
                    coord: [0.0; 3],
                    restraint: Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(1),
                    coord: [0.0, 0.0, 3000.0],
                    restraint: Dof6Mask::FREE,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
            ],
            elements: vec![ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: nodes.into(),
                section: Some(SectionId(0)),
                local_axis: LocalAxis { ref_vector },
                end_cond: [EndCondition::Fixed; 2],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            }],
            sections: vec![section],
            materials: vec![Material {
                id: MaterialId(0),
                name: "鋼".into(),
                category: MaterialCategory::Steel,
                young: 200000.0,
                poisson: 0.3,
                density: 0.0,
                shear: None,
                fc: None,
                fy: Some(235.0),
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
            }],
            load_cases: vec![LoadCase {
                origin: Default::default(),
                id: LoadCaseId(0),
                name: "鉛直軸力".into(),
                kind: LoadCaseKind::Dead,
                nodal: vec![NodalLoad::manual(
                    NodeId(1),
                    [0.0, 0.0, force_z, 0.0, 0.0, 0.0],
                )],
                member: vec![],
            }],
            ..Default::default()
        }
    }

    #[test]
    fn solved_column_axial_demand_keeps_physical_sign_when_node_order_or_local_axes_change() {
        use sepika_core::ids::LoadCaseId;
        for load_z in [-150000.0, 150000.0, 0.0] {
            for reverse in [false, true] {
                for ref_vector in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
                    let result = crate::compute::compute_linear_static(
                        axial_column(load_z, reverse, ref_vector),
                        LoadCaseId(0),
                    )
                    .unwrap();
                    for (_, forces) in &result.member_forces {
                        for (_, values) in &forces.at {
                            assert!((values[0] - load_z).abs() < 1e-6);
                        }
                    }
                    let demand = member_demand_from_static_forces(&result.member_forces, None);
                    assert_eq!(demand.len(), 1);
                    assert!((demand[0].1.n_axial + load_z).abs() < 1e-6);
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "ultimate565_tests.rs"]
mod gravity_contract_tests;
