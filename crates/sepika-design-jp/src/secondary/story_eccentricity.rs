use std::collections::HashMap;

use sepika_core::ids::{ElemId, StoryId};
use sepika_core::model::{
    is_rc_wall, rc_wall_opening_unresolved_reason, wall_element_geometry, wall_is_seismic,
    ElementData, ElementKind, FrameSectionUse, Model, DIAPHRAGM_LEVEL_TOL_MM,
};
use sepika_core::wall_expand::with_wall_elements;
use sepika_solver::statics::linear::StaticOnce;

use super::eccentricity::{
    center_of_rigidity, eccentricity, eccentricity_with_stiffness, ColumnStiffness, Eccentricity,
};
use super::eccentricity_analysis::validate_rigidity_column_sections;
use super::story_columns::story_layer;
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
    pub design: Result<Eccentricity, String>,
    pub reference: Option<ReferenceEccentricity>,
}

/// EX・EYの順の通常応答と、Ai荷重の合力座標 `[EYのX, EXのY]` [mm] を用いる。
/// 設計用Reの算定を保留した方向間連成層のうち、剛床応答を同定できた場合に参考値を返す。
pub fn evaluate_story_eccentricity(
    response: super::story_rigidity::FloorResponse,
    model: &Model,
    story: StoryId,
    ordinary: [&StaticOnce; 2],
    load_resultant_xy_mm: [f64; 2],
) -> StoryEccentricityEvaluation {
    let design = match story_rigidity_for_eccentricity(response, model, story, ordinary) {
        Err(reason) => Err(reason),
        Ok(EccentricityMethod::RigidFloor(rigidity)) => {
            if let Some(reason) = coupling_reason(story, rigidity) {
                let design = Err(format!("Re: {reason}。設計用偏心率は別途照査してください"));
                let reference = evaluation_master(&with_wall_elements(model), story)
                    .and_then(|_| reference_eccentricity(rigidity, load_resultant_xy_mm))
                    .ok();
                return StoryEccentricityEvaluation { design, reference };
            }
            independent_rigid_floor_eccentricity(model, story, rigidity, load_resultant_xy_mm)
        }
        Ok(method) => orthogonal_eccentricity(
            model,
            story,
            ordinary,
            load_resultant_xy_mm,
            matches!(method, EccentricityMethod::OrthogonalFrame),
        )
        .map_err(|reason| format!("階{}: {reason}", story.0)),
    };
    StoryEccentricityEvaluation {
        design,
        reference: None,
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
) -> Result<ReferenceEccentricity, String> {
    let [kx, kxy, ky] = rigidity.translational_stiffness_n_per_mm;
    let coupling = super::story_rigidity::coupling_ratio(kx, ky, kxy);
    let schur_factor = (1.0 - coupling) * (1.0 + coupling);
    let reference = eccentricity_with_stiffness(
        load_resultant_xy_mm,
        rigidity.center_xy_mm,
        [kx * schur_factor, ky * schur_factor],
        rigidity.torsional_stiffness_nmm,
    )?;
    Ok(ReferenceEccentricity {
        re_x: reference.re_x?,
        re_y: reference.re_y?,
    })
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

fn orthogonal_eccentricity(
    model: &Model,
    story: StoryId,
    ordinary: [&StaticOnce; 2],
    load_resultant_xy_mm: [f64; 2],
    orthogonal_frame: bool,
) -> Result<Eccentricity, String> {
    let layer = story_layer(model, story).ok_or("対象層がありません")?;
    let (drift_x, forces_x) = parallel_story(ordinary[0], story, "EX")?;
    let (drift_y, forces_y) = parallel_story(ordinary[1], story, "EY")?;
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
        if !orthogonal_frame && (force_x[1].abs() > force_tol_x || force_y[0].abs() > force_tol_y) {
            return Err(format!(
                "部材{}に直交方向の水平力があり、方向別水平剛性を分離できません（EX時のY方向 {:.3e} N、EY時のX方向 {:.3e} N）",
                id.0, force_x[1], force_y[0]
            ));
        }
        let [dx, dy] = [
            (force_x[0], force_tol_x, drift_x),
            (force_y[1], force_tol_y, drift_y),
        ]
        .map(|(force, tol, drift)| {
            if force.abs() <= tol {
                0.0
            } else {
                force / drift
            }
        });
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
        stiffnesses.push(ColumnStiffness { pos, dx, dy });
    }
    if !forces_y_by_element.is_empty() {
        return Err("EX・EYの層切断面の部材記録が一致しません".into());
    }
    let center = center_of_rigidity(&stiffnesses)?;
    eccentricity(&stiffnesses, load_resultant_xy_mm, center)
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
