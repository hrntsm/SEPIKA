//! Ai 地震力に対する剛床回転拘束時の線形応答。

use sepika_core::dof::Dof;
use sepika_core::ids::NodeId;
use sepika_core::model::{standard_seismic_case_axis, Constraint, LoadCase, Model};
use sepika_design_jp::secondary::story_metrics::{self, StoryMetric, StoryMetricsCtx};
use sepika_solver::statics::analysis::{rigid_floor_response, Analysis, SeismicDir};
use sepika_solver::statics::linear::{ParallelSeismicResponse, StaticOnce};
use std::collections::HashSet;

/// 階ごとの層指標を返す。層剛性の記録で評価できない場合に限り剛床応答を補う。
pub fn compute_story_metrics(
    model: &Model,
    dir: SeismicDir,
    ctx: &StoryMetricsCtx<'_>,
) -> Vec<StoryMetric> {
    story_metrics::compute_story_metrics(rigid_floor_response, model, dir, ctx)
}

pub(crate) fn add_seismic_responses<'a>(
    model: &Model,
    analysis: &Analysis<'_>,
    results: impl Iterator<Item = (&'a LoadCase, &'a mut StaticOnce)>,
) {
    let mut rigidity = None;
    let mut cases = results
        .filter_map(|(case, result)| {
            result.story_rigidity = rigidity
                .get_or_insert_with(|| {
                    sepika_design_jp::secondary::story_rigidity::evaluate_story_rigidities(
                        model,
                        |master| analysis.rigid_floor_response(master),
                    )
                })
                .clone();
            standard_seismic_case_axis(&case.name).map(|axis| (case, result, axis))
        })
        .peekable();
    if cases.peek().is_none() {
        return;
    }
    let layers = model.layers();
    let gravity = (model.stress_cfg.irregularity.gravity_center
        != sepika_core::model::GravityCenter::AiResultant)
        .then(|| {
            use sepika_core::model::{
                LoadCaseKind, LoadCombination, DL_CASE_NAME, LL_FRAME_CASE_NAME,
            };
            let case_id = |name, kind| {
                let mut ids = model
                    .load_cases
                    .iter()
                    .filter(|c| c.name == name && c.kind == kind)
                    .map(|c| c.id);
                ids.next()
                    .filter(|_| ids.next().is_none())
                    .ok_or_else(|| format!("標準荷重 {name} を一意に特定できません"))
            };
            let combo = LoadCombination::frame_gravity(
                case_id(DL_CASE_NAME, LoadCaseKind::Dead)?,
                case_id(LL_FRAME_CASE_NAME, LoadCaseKind::Live)?,
            );
            analysis
                .linear_combination(&combo)
                .map_err(|e| e.to_string())
        });
    let mut gravity_centers = Vec::new();
    if let Some(result) = gravity {
        for layer in &layers {
            let center = result.as_ref().map_err(Clone::clone).and_then(|long| {
                use sepika_design_jp::secondary::eccentricity_analysis::center_of_gravity_from_axial;
                center_of_gravity_from_axial(model, layer.top, long)?
                    .ok_or_else(|| "長期軸力による重心が求まりません".to_owned())
            });
            gravity_centers.push((layer.top, center));
        }
    }
    let prepared = parallel_floors(model).and_then(|floors| {
        let analysis =
            Analysis::prepare_with_fixed_rz(model, &floors.fixed_rz).map_err(|e| e.to_string())?;
        Ok((analysis, floors.masters))
    });
    for (case, result, axis) in cases {
        if let Some(forces) = &mut result.seismic_forces {
            forces.gravity_centers.clone_from(&gravity_centers);
        }
        result.parallel_seismic = Some(prepared.as_ref().map_err(Clone::clone).and_then(
            |(analysis, floors)| {
                let (response, story_element_forces) = analysis
                    .linear_static_with_story_element_forces(case)
                    .map_err(|e| e.to_string())?;
                let story_drifts = layers
                    .iter()
                    .map(|layer| {
                        let displacement = |node: Option<NodeId>| {
                            node.map_or(0.0, |id| response.disp[id.index()][axis])
                        };
                        let upper = displacement(floors[layer.top.index()]);
                        let lower = displacement(floors[layer.bottom.index()]);
                        let drift = upper - lower;
                        if !drift.is_finite() {
                            return Err(format!(
                                "層「{}」の並進時の層間変位が非有限です",
                                layer.name
                            ));
                        }
                        Ok((layer.top, drift))
                    })
                    .collect::<Result<_, _>>()?;
                Ok(ParallelSeismicResponse {
                    story_drifts,
                    story_element_forces,
                })
            },
        ));
    }
}

struct ParallelFloors {
    fixed_rz: HashSet<NodeId>,
    masters: Vec<Option<NodeId>>,
}

fn parallel_floors(model: &Model) -> Result<ParallelFloors, String> {
    if model.layers().is_empty() {
        return Err("並進解析の対象となる層がありません".into());
    }
    let connected: HashSet<_> = model
        .elements
        .iter()
        .flat_map(|elem| elem.nodes.iter().copied())
        .collect();
    let mut fixed_rz = HashSet::new();
    let masters = model
        .stories
        .iter()
        .enumerate()
        .map(|(index, story)| {
            let floor_nodes: Vec<_> = model
                .nodes
                .iter()
                .filter(|node| {
                    connected.contains(&node.id)
                        && model.on_diaphragm_level(story.id, node.coord[2])
                })
                .collect();
            let diaphragms: Vec<_> = model.diaphragms_of(story.id).collect();
            match diaphragms.as_slice() {
                [] if index == 0
                    && !floor_nodes.is_empty()
                    && floor_nodes.iter().all(|node| {
                        node.restraint.is_fixed(Dof::Ux) && node.restraint.is_fixed(Dof::Uy)
                    }) =>
                {
                    Ok(None)
                }
                [diaphragm]
                    if !floor_nodes.is_empty()
                        && floor_nodes.iter().all(|node| {
                            node.id == diaphragm.master || diaphragm.slaves.contains(&node.id)
                        }) =>
                {
                    let master = model.node(diaphragm.master).ok_or_else(|| {
                        format!("階「{}」の剛床代表節点が存在しません", story.name)
                    })?;
                    if floor_nodes.iter().any(|node| {
                        [Dof::Ux, Dof::Uy].into_iter().any(|dof| {
                            node.restraint.is_fixed(dof) && !master.restraint.is_fixed(dof)
                        })
                    }) {
                        return Err(format!(
                            "階「{}」に剛床と水平移動を共有しない拘束節点があります",
                            story.name
                        ));
                    }
                    if master.restraint.is_fixed(Dof::Rz) {
                        return Ok(Some(diaphragm.master));
                    }
                    if rotation_is_dependent(model, diaphragm.master) {
                        return Err(format!(
                            "階「{}」の剛床代表節点の回転は別の拘束に従属するため、回転だけを拘束できません",
                            story.name
                        ));
                    }
                    // マスターの Rz が自由度表から消えると従属 Rz の既存連動が外れるため、双方をゼロにする。
                    fixed_rz.insert(diaphragm.master);
                    fixed_rz.extend(diaphragm.slaves);
                    Ok(Some(diaphragm.master))
                }
                _ => Err(format!(
                    "階「{}」を一つの剛床で表せないため、並進解析を算定できません",
                    story.name
                )),
            }
        })
        .collect::<Result<_, _>>()?;
    Ok(ParallelFloors { fixed_rz, masters })
}

fn rotation_is_dependent(model: &Model, node: NodeId) -> bool {
    model.constraints.iter().any(|constraint| match constraint {
        Constraint::Mpc { master, terms } => {
            *master == node && terms.iter().any(|&(_, dof, _)| dof == Dof::Rz)
        }
        Constraint::RigidLink { slaves, dofs, .. } => {
            dofs.is_fixed(Dof::Rz) && slaves.contains(&node)
        }
        Constraint::RigidDiaphragm { slaves, .. } => slaves.contains(&node),
    })
}
