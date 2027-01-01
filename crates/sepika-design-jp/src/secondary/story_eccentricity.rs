use std::collections::HashMap;

use sepika_core::ids::{ElemId, StoryId};
use sepika_core::model::{
    is_rc_wall, rc_wall_opening_unresolved_reason, wall_element_geometry, wall_is_seismic,
    ElementData, ElementKind, FrameSectionUse, Model, DIAPHRAGM_LEVEL_TOL_MM,
};
use sepika_core::wall_expand::with_wall_elements;
use sepika_solver::statics::linear::StaticOnce;

use super::additional_walls::{self, RigidityCases};
use super::eccentricity::{eccentricity_with_stiffness, ColumnStiffness, Eccentricity};
use super::eccentricity_analysis::{
    check_cancellation, column_drift_mm, validate_rigidity_column_sections,
};
use super::story_columns::story_layer;
use super::story_metrics::RigidFloorCenters;
use super::story_rigidity::{
    coupling_reason, evaluation_master, story_rigidity_for_eccentricity, EccentricityMethod,
    RigidFloorStoryRigidity, ROUND_OFF,
};

/// 方向間連成層の、直交外力を0とした場合の参考値。設計用Reには採用しない。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReferenceEccentricity {
    pub re_x: f64,
    pub re_y: f64,
}

/// 設計用の偏心率と、適用条件を満たす方向間連成層の参考値。
#[derive(Clone, Debug, PartialEq)]
pub struct StoryEccentricityEvaluation {
    /// 雑壁を指定した場合は加算後。不利側の採用は層指標で方向別に行う。
    pub design: Result<Eccentricity, String>,
    pub rigid_floor: Option<RigidFloorCenters>,
    pub cases: Option<RigidityCases>,
    pub reference: Option<ReferenceEccentricity>,
}

/// EX・EYの順の通常応答と、Ai荷重の合力座標 `[EYのX, EXのY]` \[mm\] を用いる。
/// 設計用Reの算定を保留した方向間連成層のうち、剛床応答を同定できた場合に参考値を返す。
pub fn evaluate_story_eccentricity(
    response: super::story_rigidity::FloorResponse,
    model: &Model,
    story: StoryId,
    ordinary: [&StaticOnce; 2],
    load_resultant_xy_mm: [f64; 2],
) -> StoryEccentricityEvaluation {
    evaluate_with_walls(
        response,
        model,
        story,
        ordinary,
        load_resultant_xy_mm,
        &additional_walls::for_metrics(model),
    )
}

pub(super) fn evaluate_with_walls(
    response: super::story_rigidity::FloorResponse,
    model: &Model,
    story: StoryId,
    ordinary: [&StaticOnce; 2],
    load_resultant_xy_mm: [f64; 2],
    walls: &[sepika_core::model::AdditionalWall],
) -> StoryEccentricityEvaluation {
    let mut cases = None;
    let mut rigid_floor = None;
    let settings = &model.stress_cfg.irregularity;
    let design = match story_rigidity_for_eccentricity(response, model, story, ordinary) {
        Err(reason) => Err(reason),
        Ok(EccentricityMethod::RigidFloor(_))
            if settings.ordinary_eccentricity || walls.iter().any(|w| w.story == story) =>
        {
            Err("通常解析または雑壁加算は方向別剛性が分離できる直交架構に限ります".into())
        }
        Ok(EccentricityMethod::RigidFloor(rigidity)) => {
            let centers = |eccentricity, reference| RigidFloorCenters {
                gravity_mm: load_resultant_xy_mm,
                center_mm: rigidity.center_xy_mm,
                eccentricity,
                reference,
            };
            if let Some(reason) = coupling_reason(story, rigidity) {
                let design = Err(format!("Re: {reason}。設計用偏心率は別途照査してください"));
                let reference = evaluation_master(&with_wall_elements(model), story)
                    .and_then(|_| reference_eccentricity(rigidity, load_resultant_xy_mm))
                    .ok();
                let (reference, rigid_floor) = reference.unzip();
                return StoryEccentricityEvaluation {
                    rigid_floor: rigid_floor.map(|e| centers(e, true)),
                    design,
                    reference,
                    cases,
                };
            }
            independent_rigid_floor_eccentricity(model, story, rigidity, load_resultant_xy_mm)
                .inspect(|e| rigid_floor = Some(centers(e.clone(), false)))
        }
        Ok(method) => {
            directional_eccentricity(model, story, ordinary, load_resultant_xy_mm, method, walls)
                .map(|pair| {
                    let value = pair.added.eccentricity.clone();
                    cases = Some(pair);
                    value
                })
                .map_err(|reason| format!("階{}: {reason}", story.0))
        }
    };
    StoryEccentricityEvaluation {
        design,
        reference: None,
        rigid_floor,
        cases,
    }
}

fn independent_rigid_floor_eccentricity(
    model: &Model,
    story: StoryId,
    rigidity: RigidFloorStoryRigidity,
    load_resultant_xy_mm: [f64; 2],
) -> Result<Eccentricity, String> {
    validate_rigidity_column_sections(model, story).and_then(|has_columns| {
        if !has_columns {
            return Err(format!("階{}の上下階SLを結ぶ対象柱がありません", story.0));
        }
        let [kx, _, ky] = rigidity.translational_stiffness_n_per_mm;
        eccentricity_with_stiffness(
            load_resultant_xy_mm,
            rigidity.center_xy_mm,
            [kx, ky],
            rigidity.torsional_stiffness_nmm,
        )
    })
}

fn reference_eccentricity(
    rigidity: RigidFloorStoryRigidity,
    load_resultant_xy_mm: [f64; 2],
) -> Result<(ReferenceEccentricity, Eccentricity), String> {
    let [kx, kxy, ky] = rigidity.translational_stiffness_n_per_mm;
    let coupling = super::story_rigidity::coupling_ratio(kx, ky, kxy);
    let schur_factor = (1.0 - coupling) * (1.0 + coupling);
    let reference = eccentricity_with_stiffness(
        load_resultant_xy_mm,
        rigidity.center_xy_mm,
        [kx * schur_factor, ky * schur_factor],
        rigidity.torsional_stiffness_nmm,
    )?;
    Ok((
        ReferenceEccentricity {
            re_x: reference.re_x.clone()?,
            re_y: reference.re_y.clone()?,
        },
        reference,
    ))
}

type LayerElementForces = [(ElemId, [f64; 2])];

fn parallel_story<'a>(
    ordinary: &'a StaticOnce,
    story: StoryId,
    direction: &str,
) -> Result<(f64, &'a LayerElementForces), String> {
    let response = ordinary
        .parallel_seismic
        .as_ref()
        .ok_or_else(|| format!("{direction}の並進架構の専用解析結果がありません"))?
        .as_ref()
        .map_err(Clone::clone)?;
    let drift = response
        .story_drifts
        .iter()
        .find(|(id, _)| *id == story)
        .map(|(_, drift)| *drift)
        .filter(|drift| drift.is_finite() && *drift != 0.0)
        .ok_or_else(|| format!("{direction}の並進層間変位が欠損・0・非有限です"))?;
    let forces = response
        .story_element_forces
        .iter()
        .find(|(id, _)| *id == story)
        .ok_or_else(|| format!("{direction}の層切断面の部材水平力がありません"))?
        .1
        .as_deref()
        .map_err(Clone::clone)?;
    Ok((drift, forces))
}

pub(super) fn ordinary_drifts(
    model: &Model,
    story: StoryId,
    result: &StaticOnce,
    axis: usize,
) -> Result<std::collections::BTreeMap<ElemId, f64>, String> {
    let cols = super::story_columns::analysis_story_columns(model, story)?;
    if cols.is_empty() {
        return Err("柱平均に必要な柱がありません".into());
    }
    let mut drifts = std::collections::BTreeMap::new();
    for c in cols {
        let id = *c.segments.last().ok_or("柱脚がありません")?;
        drifts.insert(id, column_drift_mm(&c, result, axis)?);
    }
    Ok(drifts)
}

struct OrdinaryDrift {
    columns: std::collections::BTreeMap<ElemId, f64>,
    mean_mm: f64,
}

impl OrdinaryDrift {
    fn new(
        model: &Model,
        story: StoryId,
        result: &StaticOnce,
        axis: usize,
    ) -> Result<Self, String> {
        let columns = ordinary_drifts(model, story, result, axis)?;
        let mean_mm = columns.values().sum::<f64>() / columns.len() as f64;
        Ok(Self { columns, mean_mm })
    }
    fn drift(
        &self,
        model: &Model,
        e: &ElementData,
        result: &StaticOnce,
        axis: usize,
    ) -> Result<f64, String> {
        let delta = if let Some(&value) = self.columns.get(&e.id) {
            value
        } else if e.kind == ElementKind::Wall {
            let g = wall_element_geometry(e, model).ok_or("壁形状が不明です")?;
            let mut delta = 0.;
            for (a, b) in g.top.into_iter().zip(g.bottom) {
                delta += (result.disp.get(a.index()).ok_or("壁頭変位なし")?[axis]
                    - result.disp.get(b.index()).ok_or("壁脚変位なし")?[axis])
                    * 0.5;
            }
            delta
        } else {
            return Err(format!(
                "部材{}の通常解析の層間変位を特定できません",
                e.id.0
            ));
        };
        check_cancellation(delta, delta - self.mean_mm)
            .map_err(|reason| format!("部材{}: {reason}。並進解析を使用してください", e.id.0))?;
        if delta == 0. || !delta.is_finite() {
            return Err(format!(
                "部材{}の層間変位が0または非有限です。並進解析を使用してください",
                e.id.0
            ));
        }
        Ok(delta)
    }
}

fn ordinary_forces(result: &StaticOnce, story: StoryId) -> Result<&LayerElementForces, String> {
    result
        .seismic_forces
        .as_ref()
        .and_then(|f| f.story_cuts.iter().find(|row| row.0 == story))
        .ok_or("通常解析の層切断力がありません")?
        .1
        .as_deref()
        .map_err(Clone::clone)
}

fn directional_eccentricity(
    model: &Model,
    story: StoryId,
    ordinary: [&StaticOnce; 2],
    load_resultant_xy_mm: [f64; 2],
    method: EccentricityMethod,
    walls: &[sepika_core::model::AdditionalWall],
) -> Result<RigidityCases, String> {
    let layer = story_layer(model, story).ok_or("対象層がありません")?;
    let normal = model.stress_cfg.irregularity.ordinary_eccentricity;
    let response = |axis: usize| -> Result<_, String> {
        let (drift, forces) = parallel_story(ordinary[axis], story, ["EX", "EY"][axis])?;
        if normal {
            Ok((
                drift,
                ordinary_forces(ordinary[axis], story)?,
                Some(OrdinaryDrift::new(model, story, ordinary[axis], axis)?),
            ))
        } else {
            Ok((drift, forces, None))
        }
    };
    let (drift_x, forces_x, x) = response(0)?;
    let (drift_y, forces_y, y) = response(1)?;
    let [force_tol_x, force_tol_y] = [forces_x, forces_y].map(|forces| {
        ROUND_OFF
            * forces
                .iter()
                .flat_map(|(_, force)| force)
                .map(|value| value.abs())
                .fold(0.0, f64::max)
    });
    let model = with_wall_elements(model);
    let mut forces_y_by_element: HashMap<_, _> = forces_y.iter().copied().collect();
    if forces_y_by_element.len() != forces_y.len() {
        return Err("EYの層切断面の部材水平力に重複があります".into());
    }
    let mut stiffnesses = Vec::new();
    let mut transverse = false;
    for &(id, force_x) in forces_x {
        let force_y = forces_y_by_element
            .remove(&id)
            .ok_or_else(|| format!("EX・EYの層切断面で部材{}の記録が一致しません", id.0))?;
        if force_x
            .iter()
            .chain(&force_y)
            .any(|value| !value.is_finite())
        {
            return Err(format!("部材{}の層切断面の水平力が非有限です", id.0));
        }
        let element = model
            .element(id)
            .ok_or_else(|| format!("部材{}がありません", id.0))?;
        // 雑壁の寄与は周辺柱梁に含まれるため、壁要素に残る数値安定用の剛性は加算しない。
        if element.kind == ElementKind::Wall
            && is_rc_wall(element, &model)
            && !wall_is_seismic(element, &model)
            && wall_element_geometry(element, &model).is_some()
            && rc_wall_opening_unresolved_reason(element, &model).is_none()
        {
            continue;
        }
        transverse |= force_x[1].abs() > force_tol_x || force_y[0].abs() > force_tol_y;
        if transverse && matches!(method, EccentricityMethod::IndependentDirections) {
            return Err(format!(
                "部材{}に直交方向の水平力があり、方向別水平剛性を分離できません（EX時のY方向 {:.3e} N、EY時のX方向 {:.3e} N）",
                id.0, force_x[1], force_y[0]
            ));
        }
        let stiffness = |axis: usize,
                         force: f64,
                         tol: f64,
                         parallel: f64,
                         local: &Option<OrdinaryDrift>|
         -> Result<f64, String> {
            if force.abs() <= tol {
                return Ok(0.);
            }
            let drift = match local {
                None => parallel,
                Some(values) => values.drift(&model, element, ordinary[axis], axis)?,
            };
            Ok(force / drift)
        };
        let dx = stiffness(0, force_x[0], force_tol_x, drift_x, &x)?;
        let dy = stiffness(1, force_y[1], force_tol_y, drift_y, &y)?;
        if [dx, dy]
            .iter()
            .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err(format!("部材{}の方向別水平剛性が負または非有限です", id.0));
        }
        if dx == 0.0 && dy == 0.0 {
            continue;
        }
        let pos = resisting_element_position(&model, element, layer.bottom_sl_mm)?;
        stiffnesses.push((id, ColumnStiffness { pos, dx, dy }));
    }
    if !forces_y_by_element.is_empty() {
        return Err("EX・EYの層切断面の部材記録が一致しません".into());
    }
    let warning = match method {
        EccentricityMethod::Directional(Some(reason)) => Some(reason),
        _ if transverse => Some("加力と直交する方向にも部材水平力が生じています".into()),
        _ => None,
    };
    additional_walls::evaluate(
        &model,
        walls,
        story,
        load_resultant_xy_mm,
        &stiffnesses,
        warning,
    )
}

fn resisting_element_position(
    model: &Model,
    element: &ElementData,
    cut_elevation_mm: f64,
) -> Result<[f64; 2], String> {
    let id = element.id.0;
    let [bottom, top] = match element.kind {
        ElementKind::Wall if wall_is_seismic(element, model) => {
            let geometry = wall_element_geometry(element, model)
                .ok_or_else(|| format!("壁{}の上下辺を確認できません", id))?;
            [geometry.bottom_center, geometry.top_center]
        }
        ElementKind::Brace | ElementKind::Beam
            if matches!(element.kind, ElementKind::Brace)
                || model
                    .element_section(element)
                    .is_some_and(|section| section.frame_use == Some(FrameSectionUse::Column)) =>
        {
            let ends = model.primary_frame_axis_ends(element)?;
            let [i, j] = match (ends, element.nodes.as_slice()) {
                (Some(ends), _) => ends,
                (None, [i, j]) => [*i, *j].map(|node| model.nodes[node.index()].coord),
                _ => return Err(format!("部材{}の実材軸を確認できません", id)),
            };
            if i[2] <= j[2] {
                [i, j]
            } else {
                [j, i]
            }
        }
        _ => {
            return Err(format!(
                "部材{}の水平力を柱・耐力壁・筋かいの剛性に帰属できません",
                id
            ))
        }
    };
    let height = top[2] - bottom[2];
    if !height.is_finite() || height <= 0.0 {
        return Err(format!("部材{}の層切断面での作用位置を確認できません", id));
    }
    if !((bottom[2] - DIAPHRAGM_LEVEL_TOL_MM)..=(top[2] + DIAPHRAGM_LEVEL_TOL_MM))
        .contains(&cut_elevation_mm)
    {
        return Err(format!(
            "部材{}の実材軸・壁芯が層切断面と交わりません（切断面高さ {cut_elevation_mm:.3} mm）",
            id
        ));
    }
    let fraction = ((cut_elevation_mm - bottom[2]) / height).clamp(0.0, 1.0);
    Ok([0, 1].map(|axis| bottom[axis] + fraction * (top[axis] - bottom[axis])))
}

#[cfg(test)]
mod tests {
    use super::resisting_element_position;
    use crate::secondary::eccentricity::test_support::build_symmetric_frame;

    #[test]
    fn ordinary_analysis_rejects_torsional_cancellation() {
        use sepika_solver::statics::linear::StaticOnce;
        let (m, story) = build_symmetric_frame(None);
        let mut result = StaticOnce::zero_for_model(&m);
        for (i, u) in result.disp[4..8].iter_mut().enumerate() {
            u[0] = if i < 2 { 0.01 } else { 1.99 };
        }
        let values = super::OrdinaryDrift::new(&m, story, &result, 0).unwrap();
        let first = super::super::story_columns::story_columns(&m, story)
            .into_iter()
            .find(|c| c.top.0 == 4)
            .unwrap();
        let e = m.element(first.top_elem).unwrap();
        assert!(values
            .drift(&m, e, &result, 0)
            .unwrap_err()
            .contains("相殺"));
    }

    #[test]
    fn orthogonal_frame_uses_only_the_loaded_component_of_each_cut() {
        use sepika_core::dof::Dof;
        use sepika_core::ids::{ElemId, NodeId};
        use sepika_core::model::Constraint;
        use sepika_solver::statics::analysis::rigid_floor_response;
        use sepika_solver::statics::linear::{ParallelSeismicResponse, StaticOnce};

        let (mut model, story) = build_symmetric_frame(None);
        for node in &mut model.nodes[4..] {
            node.restraint.set_free(Dof::Uz);
            node.restraint.set_free(Dof::Rz);
        }
        model.constraints.push(Constraint::rigid_diaphragm(
            story,
            NodeId(4),
            vec![NodeId(5), NodeId(6), NodeId(7)],
        ));
        let [mut x, y] = [0, 1].map(|axis| {
            let mut result = StaticOnce::zero_for_model(&model);
            let forces = (0..4)
                .map(|i| {
                    let mut q = [if i % 2 == 0 { 20. } else { -20. }; 2];
                    q[axis] = 100.;
                    (ElemId(i), q)
                })
                .collect();
            result.parallel_seismic = Some(Ok(ParallelSeismicResponse {
                story_drifts: vec![(story, 1.)],
                story_element_forces: vec![(story, Ok(forces))],
            }));
            result
        });
        let evaluate = |x: &StaticOnce| {
            super::evaluate_story_eccentricity(
                rigid_floor_response,
                &model,
                story,
                [x, &y],
                [3600., 4200.],
            )
            .design
        };
        let result = evaluate(&x).unwrap();
        // 一辺6 mの正方形の四隅に等剛性の柱。弾力半径は半対角長。
        assert!((result.re_x.unwrap() - 0.282842712475).abs() < 1e-10);
        assert!((result.re_y.unwrap() - 0.141421356237).abs() < 1e-10);
        let cut = &mut x
            .parallel_seismic
            .as_mut()
            .unwrap()
            .as_mut()
            .unwrap()
            .story_element_forces[0]
            .1;
        cut.as_mut().unwrap()[0].1[0] = -1.;
        assert!(evaluate(&x).unwrap_err().contains("水平剛性が負"));
        x.parallel_seismic = None;
        assert!(evaluate(&x)
            .unwrap_err()
            .contains("専用解析結果がありません"));
    }

    #[test]
    fn parallel_cuts_use_actual_positions_and_warn_without_registered_axes() {
        use sepika_core::ids::{ElemId, NodeId};
        use sepika_core::model::{Constraint, ElementKind};
        use sepika_solver::statics::analysis::rigid_floor_response;
        use sepika_solver::statics::linear::{ParallelSeismicResponse, StaticOnce};

        let (mut model, story) = build_symmetric_frame(None);
        model.axes.clear();
        model.constraints.push(Constraint::rigid_diaphragm(
            story,
            NodeId(4),
            vec![NodeId(5), NodeId(6), NodeId(7)],
        ));
        let mut brace = model.elements[0].clone();
        brace.kind = ElementKind::Brace;
        brace.id = ElemId(model.elements.len() as u32);
        brace.nodes[0] = NodeId(7);
        brace.nodes[1] = NodeId(0);
        let id = brace.id;
        model.elements.push(brace);
        let [x, y] = [0, 1].map(|axis| {
            let mut result = StaticOnce::zero_for_model(&model);
            let mut force_n = [0.; 2];
            force_n[axis] = 100.;
            let mut forces: Vec<_> = (0..4).map(|i| (ElemId(i), force_n)).collect();
            forces.push((id, [100.; 2]));
            result.parallel_seismic = Some(Ok(ParallelSeismicResponse {
                story_drifts: vec![(story, 1.)],
                story_element_forces: vec![(story, Ok(forces))],
            }));
            result
        });
        let evaluate = |model: &super::Model| {
            super::evaluate_story_eccentricity(
                rigid_floor_response,
                model,
                story,
                [&x, &y],
                [3000.; 2],
            )
        };
        // 下端の原点に各方向の剛性が1本分加わる。上下端を逆に入力しても同じ。
        for _ in 0..2 {
            let result = evaluate(&model);
            let cases = result.cases.unwrap();
            assert_eq!(cases.bare.center_mm, [2400.; 2]);
            assert_eq!(cases.bare.eccentricity.kr, 8_640_000_000.);
            assert!(cases.coupling_warning.unwrap().contains("X/Y"));
            model.elements[id.index()].nodes.reverse();
        }
        model.elements[0].end_offsets_mm = [[100., 0., 0.]; 2];
        let cases = evaluate(&model).cases.unwrap();
        assert_eq!(cases.bare.center_mm, [2420., 2400.]);
        assert!(cases.coupling_warning.unwrap().contains("端部偏心"));
    }

    #[test]
    fn story_cut_uses_the_actual_axis_within_the_sl_tolerance_only() {
        let (mut model, _) = build_symmetric_frame(None);
        for (offset_z_mm, cut_z_mm) in [(1.0, 0.0), (-1.0, 3000.0)] {
            model.elements[0].end_offsets_mm = [[20.0, 30.0, offset_z_mm]; 2];
            let position = resisting_element_position(&model, &model.elements[0], cut_z_mm);
            assert_eq!(position, Ok([20.0, 30.0]));
        }
        for (offset_z_mm, cut_z_mm) in [(300.0, 0.0), (1.001, 0.0), (-1.001, 3000.0)] {
            model.elements[0].end_offsets_mm = [[20.0, 30.0, offset_z_mm]; 2];
            let reason =
                resisting_element_position(&model, &model.elements[0], cut_z_mm).unwrap_err();
            assert!(
                reason.contains("部材0") && reason.contains("層切断面と交わりません"),
                "{reason}"
            );
        }
    }
}
