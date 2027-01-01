use super::StoryElementForces;
use crate::common::newton::STATIC_NEWTON;
use crate::nonlinear::pushover::physical_response::PhysicalStep;
use sepika_core::dof::Dof;
use sepika_core::model::{
    wall_element_geometry, wall_is_seismic, ElementKind, Layer, LoadCase, Model,
    WallSideColumnIndex,
};

/// 計算時の層名と耐力壁負担割合の算定結果。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StoryWallShare {
    pub layer_name: String,
    pub bottom_sl_mm: f64,
    pub result: Result<WallShare, String>,
}

/// 標準地震ケースの加力方向での層せん断・壁側せん断 \[N\] と割合。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct WallShare {
    pub total_n: f64,
    pub wall_n: f64,
    pub ratio: f64,
    #[serde(default)]
    pub members: Vec<MemberShearShare>,
}

/// 層切断面上側の符号付き水平力 \[N\] と Ai 層せん断力に対する比。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberShearShare {
    pub element: sepika_core::ids::ElemId,
    pub wall_group: bool,
    pub shear_n: f64,
    pub ratio: f64,
}

/// 加力方向の耐力壁とその端部柱。要素順で返す。
pub fn wall_group_flags(model: &Model, axis: usize) -> Result<Vec<bool>, String> {
    if axis > 1 {
        return Err("水平加力方向が不明です".into());
    }
    let columns = WallSideColumnIndex::build(model);
    let in_direction = |elem: &sepika_core::model::ElementData| {
        wall_is_seismic(elem, model)
            && wall_element_geometry(elem, model).is_some_and(|g| g.ex_bottom[axis].abs() > 1e-6)
    };
    model
        .elements
        .iter()
        .map(|elem| {
            if elem.kind == ElementKind::Wall {
                return Ok(in_direction(elem));
            }
            let bindings = columns.replacement_bindings(elem.id).map_err(|issues| {
                issues
                    .iter()
                    .map(|issue| {
                        sepika_element::factory::wall_side_column_issue_message(issue, None)
                    })
                    .collect::<Vec<_>>()
                    .join("、")
            })?;
            Ok(bindings
                .into_iter()
                .any(|binding| model.element(binding.wall).is_some_and(in_direction)))
        })
        .collect::<Result<Vec<_>, String>>()
}

pub(super) fn recover(
    model: &Model,
    state: &PhysicalStep,
    load: &LoadCase,
    axis: usize,
) -> Vec<StoryWallShare> {
    let groups = wall_group_flags(model, axis);
    let layers = model.layers();
    let layer_forces = assigned_ai_shears(model, &layers, load, axis);
    let node_elevations = cut_node_elevations(model);
    layers
        .into_iter()
        .map(|layer| {
            let z = layer.bottom_sl_mm;
            let result = groups.as_ref().map_err(Clone::clone).and_then(|groups| {
                let shears = layer_forces.as_ref().map_err(Clone::clone)?;
                let elevations = node_elevations.as_ref().map_err(Clone::clone)?;
                let above = |node: usize| elevations[node] > z;
                share_at(model, state, axis, above, groups, shears[layer.index])
            });
            StoryWallShare {
                layer_name: layer.name,
                bottom_sl_mm: z,
                result,
            }
        })
        .collect()
}

pub(super) fn recover_element_forces(
    model: &Model,
    state: &PhysicalStep,
    load: &LoadCase,
    axis: usize,
) -> Vec<StoryElementForces> {
    let layers = model.layers();
    let shears = assigned_ai_shears(model, &layers, load, axis);
    let elevations = cut_node_elevations(model).map(|mut elevations| {
        if let Some(base) = layers.first() {
            // 並進解析の基部は水平固定節点を剛床の代わりに使えるため、同じ SL の許容差を適用する。
            for node in model
                .elements
                .iter()
                .flat_map(|elem| &elem.nodes)
                .filter_map(|id| model.node(*id))
            {
                if node.restraint.is_fixed(Dof::Ux)
                    && node.restraint.is_fixed(Dof::Uy)
                    && model.on_diaphragm_level(base.bottom, node.coord[2])
                {
                    elevations[node.id.index()] = base.bottom_sl_mm;
                }
            }
        }
        elevations
    });
    layers
        .iter()
        .map(|layer| {
            let result = (|| {
                let elevations = elevations.as_ref().map_err(Clone::clone)?;
                let shear = shears.as_ref().map_err(Clone::clone)?[layer.index];
                let above = |node: usize| elevations[node] > layer.bottom_sl_mm;
                let forces: Vec<_> = model.elements.iter().zip(&state.element_nodal)
                    .filter(|(elem, nodal)| crosses_story_cut(elem.kind, nodal, above))
                    .map(|(elem, nodal)| {
                        (elem.id, std::array::from_fn(|d| story_cut_force(nodal, d, above)))
                    })
                    .collect();
                for d in 0..2 {
                    let support = state.support_on(d, above);
                    let applied = if d == axis { shear } else { 0.0 };
                    let sum: f64 = forces.iter().map(|(_, values)| values[d]).sum();
                    let scale: f64 = forces.iter().map(|(_, values)| values[d].abs()).sum();
                    let residual = sum - (applied + support);
                    let tol = STATIC_NEWTON.tol * scale.max(applied.abs()).max(support.abs()).max(1.0);
                    if !residual.is_finite() || residual.abs() > tol {
                        return Err(format!(
                            "層「{}」の並進解析で水平力が釣り合いません（{}方向の残差 {residual:.3} N）",
                            layer.name, if d == 0 { "X" } else { "Y" }
                        ));
                    }
                }
                Ok(forces)
            })();
            (layer.top, result)
        })
        .collect()
}

fn cut_node_elevations(model: &Model) -> Result<Vec<f64>, String> {
    let connected: std::collections::HashSet<_> = model
        .elements
        .iter()
        .flat_map(|elem| elem.nodes.iter().copied())
        .collect();
    let mut elevations: Vec<_> = model.nodes.iter().map(|node| node.coord[2]).collect();
    let mut owner = vec![None; model.nodes.len()];
    for story in &model.stories {
        let sl = story
            .sl_mm()
            .ok_or_else(|| format!("階「{}」の SL を確認できません", story.name))?;
        for diaphragm in model.diaphragms_of(story.id) {
            for node in diaphragm.slaves.iter().copied().chain([diaphragm.master]) {
                let actual = model
                    .node(node)
                    .ok_or_else(|| format!("剛床の節点 {} がありません", node.0))?;
                let virtual_master = node == diaphragm.master && !connected.contains(&node);
                if !virtual_master && !model.on_diaphragm_level(story.id, actual.coord[2]) {
                    if node == diaphragm.master {
                        continue;
                    }
                    return Err(format!(
                        "剛床の従属節点 {} と所属階の SL が一致しません",
                        node.0
                    ));
                }
                if owner[node.index()]
                    .replace(story.id)
                    .is_some_and(|previous| previous != story.id)
                {
                    return Err(format!(
                        "剛床の節点 {} の切断面側を一意に確認できません",
                        node.0
                    ));
                }
                elevations[node.index()] = sl;
            }
        }
    }
    Ok(elevations)
}

fn assigned_ai_shears(
    model: &Model,
    layers: &[Layer],
    load: &LoadCase,
    axis: usize,
) -> Result<Vec<f64>, String> {
    // 剛床代表節点の座標と載荷階の SL が一致しない場合も、Ai の階水平力は所属階に作用する。
    let mut owner = std::collections::HashMap::new();
    for layer in layers {
        let story = model
            .stories
            .get(layer.top.index())
            .filter(|story| story.id == layer.top)
            .ok_or_else(|| format!("層「{}」の直上階を確認できません", layer.name))?;
        let masters: Vec<_> = model.diaphragms_of(story.id).map(|d| d.master).collect();
        let destinations = if masters.is_empty() {
            &story.node_ids
        } else {
            &masters
        };
        for &node in destinations {
            owner
                .entry(node)
                .and_modify(|existing| {
                    if *existing != Some(layer.index) {
                        *existing = None;
                    }
                })
                .or_insert(Some(layer.index));
        }
    }
    let mut forces = vec![0.0; layers.len()];
    for nodal in load.nodal.iter().filter(|nodal| nodal.values[axis] != 0.0) {
        let Some(Some(layer)) = owner.get(&nodal.node) else {
            return Err(format!(
                "Ai 荷重節点 {} の載荷階を一意に確認できません",
                nodal.node.0
            ));
        };
        forces[*layer] += nodal.values[axis];
    }
    let mut total = 0.0;
    for force in forces.iter_mut().rev() {
        total += *force;
        *force = total;
    }
    Ok(forces)
}

fn share_at(
    model: &Model,
    state: &PhysicalStep,
    axis: usize,
    above: impl Fn(usize) -> bool,
    wall_groups: &[bool],
    total_n: f64,
) -> Result<WallShare, String> {
    if !total_n.is_finite() || total_n <= 0.0 {
        return Err("切断面上側の Ai 層せん断力が正値ではありません".into());
    }
    let support = state.support_on(axis, &above);
    let (mut wall_n, mut other_n, mut force_scale) = (0.0, 0.0, 0.0);
    let mut members = Vec::new();
    for ((elem, nodal), &is_wall) in model
        .elements
        .iter()
        .zip(&state.element_nodal)
        .zip(wall_groups)
    {
        if !crosses_story_cut(elem.kind, nodal, &above) {
            continue;
        }
        let force = story_cut_force(nodal, axis, &above);
        members.push(MemberShearShare {
            element: elem.id,
            wall_group: is_wall,
            shear_n: force,
            ratio: force / total_n,
        });
        if is_wall {
            wall_n += force;
        } else {
            other_n += force;
        }
        force_scale += force.abs();
    }
    let residual = wall_n + other_n - (total_n + support);
    let tol = STATIC_NEWTON.tol * force_scale.max(total_n.abs()).max(support.abs()).max(1.0);
    let ratio = wall_n / total_n;
    if !ratio.is_finite() || !residual.is_finite() || residual.abs() > tol {
        return Err(format!(
            "層の水平力が釣り合いません（壁側 {wall_n:.3} N、その他 {other_n:.3} N、Ai 層せん断力 {total_n:.3} N、上側支持反力 {support:.3} N、残差 {residual:.3} N）"
        ));
    }
    Ok(WallShare {
        total_n,
        wall_n,
        ratio,
        members,
    })
}

fn crosses_story_cut(
    kind: ElementKind,
    nodal: &[(usize, [f64; 6])],
    above: impl Fn(usize) -> bool,
) -> bool {
    kind != ElementKind::PanelZone
        && nodal.iter().any(|(node, _)| above(*node))
        && nodal.iter().any(|(node, _)| !above(*node))
}

fn story_cut_force(nodal: &[(usize, [f64; 6])], axis: usize, above: impl Fn(usize) -> bool) -> f64 {
    // Ai ケースは節点載荷だけなので、切断面上側の物理節点での要素力の和で交差要素の合力を回復できる。
    nodal
        .iter()
        .filter(|(node, _)| above(*node))
        .map(|(_, values)| values[axis])
        .sum()
}
