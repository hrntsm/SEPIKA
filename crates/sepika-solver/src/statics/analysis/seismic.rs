//! 地震静的解析（Ai 分布）の荷重生成と解析メソッド。
//!
//! 略算周期・鉄骨造比、階水平力の剛床への分配（多剛床・副剛床の Ci 直接入力）、
//! Ai 分布による層せん断力から節点水平力の荷重ケースを構築する。

use std::collections::{HashMap, HashSet};

use sepika_core::ids::{LoadCaseId, NodeId, StoryId};
use sepika_core::model::{
    standard_seismic_case_axis, DiaphragmRef, Layer, LoadCase, LoadCaseKind, LoadSource, Model,
    NodalLoad, Node, Story, StoryLevelKind, StoryStructure,
};
use sepika_math::solver::SolveError;

use super::config::{AiMode, SeismicCfg, SeismicDir};
use super::Analysis;
use crate::statics::linear::StaticOnce;

/// 標準 EX/EY に再生成済みの正の水平力が欠けているか。
pub fn missing_seismic_horizontal_load(case: &LoadCase) -> bool {
    let Some(axis) = standard_seismic_case_axis(&case.name) else {
        return false;
    };
    !case
        .nodal
        .iter()
        .any(|load| load.source.is_seismic_auto() && load.values[axis] > 0.0)
}

/// 地震・風で荷重が空、または標準 EX/EY の自動水平力が欠けているか。
pub fn is_empty_lateral_case(case: &LoadCase) -> bool {
    (matches!(case.kind, LoadCaseKind::Seismic | LoadCaseKind::Wind)
        && case.nodal.is_empty()
        && case.member.is_empty())
        || missing_seismic_horizontal_load(case)
}

/// 建物高さと鋼造高さ比から求める地震力用の略算周期 \[s\]。
pub fn approximate_period_s(model: &Model) -> f64 {
    sepika_load::ai::approx_t(
        building_height_mm(model) / 1000.0,
        steel_height_ratio(model),
    )
}

/// 標準地震荷重をX、Yの順に返す。両方未生成ならNone、片方向の欠落や不正な荷重はエラー。
pub fn standard_seismic_cases(model: &Model) -> Result<Option<[&LoadCase; 2]>, String> {
    use sepika_core::model::{EX_CASE_NAME, EY_CASE_NAME};
    model.validate_standard_seismic_cases()?;
    let cases = [EX_CASE_NAME, EY_CASE_NAME].map(|name| {
        model
            .load_cases
            .iter()
            .find(|case| case.name == name && !case.nodal.is_empty())
    });
    let [ex, ey] = match cases {
        [Some(x), Some(y)] => [x, y],
        [None, None] => return Ok(None),
        _ => return Err("標準EX・EYのAi地震力が両方向に必要です。".into()),
    };
    validate_standard_seismic_diaphragms(model).map_err(|e| e.to_string())?;
    for (axis, case) in [ex, ey].into_iter().enumerate() {
        if !case.nodal.iter().any(|l| l.values[axis] > 0.0)
            || case.nodal.iter().any(|l| {
                model
                    .nodes
                    .get(l.node.index())
                    .is_none_or(|n| n.id != l.node)
            })
        {
            return Err(format!("{}の水平力または載荷先が不正です。", case.name));
        }
    }
    Ok(Some([ex, ey]))
}

/// 標準 EX/EY は各床レベルの Ai 分布を採用する。
pub fn validate_standard_seismic_diaphragms(model: &Model) -> Result<(), SolveError> {
    if model.stories.iter().any(|story| {
        model
            .diaphragms_of(story.id)
            .any(|diaphragm| diaphragm.ci_override.is_some())
    }) {
        return Err(SolveError::InvalidInput(
            "標準 EX/EY に副剛床の Ci 直接指定は適用できません。Ai を求める床レベルを個別の階として定義し、Ci 直接指定を解除してください。".into(),
        ));
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeismicForceResultant {
    pub total_force_kn: f64,
    pub signed_moment_kn_m: f64,
    pub transverse_coordinate_m: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SeismicLayerResultant {
    /// 層の上端床。
    pub story_id: StoryId,
    pub resultant: Result<SeismicForceResultant, String>,
}

/// 生成済みの標準 EX/EY の合力を下層から順に返す。座標は EX が Y、EY が X `[m]`。
/// 階の確定帰属を持たない荷重や不足した載荷先があれば、影響する層を未算定とする。
pub fn seismic_layer_resultants(model: &Model, case: &LoadCase) -> Vec<SeismicLayerResultant> {
    let axis = standard_seismic_case_axis(&case.name)
        .ok_or_else(|| "標準 EX/EY の荷重ケースではありません。".to_string());
    let axis = axis.and_then(|axis| {
        if case.kind != LoadCaseKind::Seismic || !case.member.is_empty() {
            return Err("標準 EX/EY の節点水平力を確認できません。".into());
        }
        validate_standard_seismic_diaphragms(model).map_err(|error| error.to_string())?;
        Ok(axis)
    });
    collect_seismic_layer_resultants(model, &case.nodal, axis)
}

fn collect_seismic_layer_resultants(
    model: &Model,
    loads: &[NodalLoad],
    axis: Result<usize, String>,
) -> Vec<SeismicLayerResultant> {
    let layers = model.layers();
    let unknown_floor = |reason: String| {
        layers
            .iter()
            .map(|layer| SeismicLayerResultant {
                story_id: layer.top,
                resultant: Err(reason.clone()),
            })
            .collect()
    };
    let axis = match axis {
        Ok(axis) => axis,
        Err(reason) => return unknown_floor(reason),
    };
    let mut by_floor: HashMap<_, Vec<_>> = layers.iter().map(|l| (l.top, Vec::new())).collect();
    for load in loads {
        let LoadSource::SeismicAi(story) = load.source else {
            return unknown_floor("Ai 地震力の載荷階を確認できません。再生成してください。".into());
        };
        let Some(floor_loads) = by_floor.get_mut(&story) else {
            return unknown_floor(format!("Ai 地震力の載荷階 {} が存在しません。", story.0));
        };
        floor_loads.push(load);
    }

    let moment_sign = if axis == 0 { -1.0 } else { 1.0 };
    let mut cumulative = Ok((0.0, 0.0));
    let mut resultants = Vec::with_capacity(layers.len());
    for layer in layers.iter().rev() {
        cumulative = cumulative.and_then(|(force, moment)| {
            let story = model
                .stories
                .get(layer.top.index())
                .filter(|story| story.id == layer.top)
                .ok_or_else(|| format!("載荷階 {} の参照が不正です。", layer.top.0))?;
            let (floor_force, floor_moment) = seismic_floor_force_and_moment(
                model,
                story,
                &by_floor[&layer.top],
                axis,
                moment_sign,
            )
            .map_err(|reason| format!("{}: {reason}", story.name))?;
            Ok((force + floor_force, moment + floor_moment))
        });
        let resultant = cumulative
            .clone()
            .and_then(|(total_force_kn, signed_moment_kn_m)| {
                let transverse_coordinate_m = moment_sign * signed_moment_kn_m / total_force_kn;
                if total_force_kn == 0.0 {
                    return Err("累積 Ai 地震水平力が 0 のため合力位置を求められません。".into());
                }
                if !total_force_kn.is_finite() || !transverse_coordinate_m.is_finite() {
                    return Err("累積 Ai 地震水平力またはモーメントが非有限です。".into());
                }
                Ok(SeismicForceResultant {
                    total_force_kn,
                    signed_moment_kn_m,
                    transverse_coordinate_m,
                })
            });
        resultants.push(SeismicLayerResultant {
            story_id: layer.top,
            resultant,
        });
    }
    resultants.reverse();
    resultants
}

fn seismic_floor_force_and_moment(
    model: &Model,
    story: &Story,
    loads: &[&NodalLoad],
    axis: usize,
    moment_sign: f64,
) -> Result<(f64, f64), String> {
    let mut destinations: HashMap<_, _> = distribute_seismic_forces(model, story, 1.0)?
        .into_iter()
        .collect();
    if loads.is_empty() {
        return Err("Ai 地震力の載荷記録がありません。".into());
    }
    let mut force = 0.0;
    let mut moment = 0.0;
    for load in loads {
        if destinations.remove(&load.node).is_none() {
            return Err(format!(
                "Ai 地震力の載荷先 {} が不一致または重複しています。",
                load.node.0
            ));
        }
        let coordinate_m = model
            .nodes
            .get(load.node.index())
            .filter(|node| node.id == load.node)
            .map(|node| node.coord[1 - axis] / 1000.0)
            .filter(|coordinate| coordinate.is_finite())
            .ok_or_else(|| format!("Ai 地震力の載荷先 {} の座標が不正です。", load.node.0))?;
        let load_n = load.values[axis];
        if !load_n.is_finite()
            || load_n < 0.0
            || load
                .values
                .iter()
                .enumerate()
                .any(|(i, &value)| i != axis && value != 0.0)
        {
            return Err(format!(
                "Ai 地震力の載荷先 {} の荷重成分が不正です。",
                load.node.0
            ));
        }
        let load_kn = load_n / 1000.0;
        force += load_kn;
        moment += moment_sign * coordinate_m * load_kn;
    }
    if destinations.values().any(|fraction| *fraction > 0.0) {
        return Err("Ai 地震力の載荷先の一部が欠けています。".into());
    }
    Ok((force, moment))
}

/// 建物の基部レベル（elevation の基準 0）を求める。
pub fn base_elevation(model: &Model) -> f64 {
    model.base_elevation()
}

/// 地盤面（GL）レベル `[mm]` を求める。
/// 地下階（`StoryLevelKind::Basement`）が定義されているモデルでは、
/// 各地下階の「床レベル + 地盤面からの深さ depth_mm」から GL を復元する
/// （標準地震力入口は各階の共通 GL を検証する。純数値取得は最大値）。
/// 地下階がなければ指定標高を使い、未指定時は最下構造節点レベルを使う。
pub fn ground_elevation(model: &Model) -> f64 {
    ground_elevation_for_layers(model, &model.layers())
}

fn ground_elevation_for_layers(model: &Model, layers: &[Layer]) -> f64 {
    let gl = layers
        .iter()
        .filter_map(|l| match l.level_kind {
            StoryLevelKind::Basement { depth_mm } => Some(l.top_elevation + depth_mm),
            _ => None,
        })
        .fold(f64::NEG_INFINITY, f64::max);
    if gl.is_finite() {
        gl
    } else {
        model
            .load_cfg
            .as_ref()
            .and_then(|c| c.ground_elevation_mm)
            .unwrap_or_else(|| base_elevation(model))
    }
}

/// 各地下床の標高と地盤面からの深さ `[mm]` が、共通 GL を示すことを検証する。
pub fn validate_basement_ground(model: &Model) -> Result<(), SolveError> {
    validate_basement_layers(model, &model.layers())
}

fn validate_basement_layers(model: &Model, layers: &[Layer]) -> Result<(), SolveError> {
    if let Some(gl) = model.load_cfg.as_ref().and_then(|c| c.ground_elevation_mm) {
        if layers
            .iter()
            .any(|l| matches!(l.level_kind, StoryLevelKind::Basement { .. }))
        {
            return Err(SolveError::InvalidInput(
                "地下階がある場合は地盤面 GL の指定を解除し、地下深さを使用してください。".into(),
            ));
        }
        if !gl.is_finite() || layers.first().is_none_or(|l| gl >= l.top_elevation) {
            return Err(SolveError::InvalidInput(
                "地盤面 GL は最下層の上端床より低い有限の標高 [mm] が必要です。".into(),
            ));
        }
    }
    let mut basement_gl_min = f64::INFINITY;
    let mut basement_gl_max = f64::NEG_INFINITY;
    for l in layers {
        if let StoryLevelKind::Basement { depth_mm } = l.level_kind {
            if !depth_mm.is_finite() || depth_mm < 0.0 {
                return Err(SolveError::InvalidInput(format!(
                    "{} の地下深さ [mm] は有限の非負値が必要です。",
                    l.name
                )));
            }
            let gl = l.top_elevation + depth_mm;
            basement_gl_min = basement_gl_min.min(gl);
            basement_gl_max = basement_gl_max.max(gl);
            if !gl.is_finite() || basement_gl_max - basement_gl_min > 0.001 {
                return Err(SolveError::InvalidInput(
                        "地下床レベルと地下深さ H から求める地盤面 GL が一致しません。各地下階の床レベル + H を共通 GL に合わせてください（許容差 0.001 mm）。".into(),
                    ));
            }
        }
    }
    Ok(())
}

/// 建築物の高さ h `[mm]`（略算周期 T = h(0.02+0.01α) の h。令88条・
/// 昭和55年建設省告示第1793号）。
///
/// GL（[`ground_elevation`]）から、PH（塔屋）階を除く最上の一般階の
/// 床レベルまでの高さとする。地下階の深さ・塔屋の高さは h に算入しない。
/// 一般階がない場合は最上階レベルで代用し、負値は 0 にクランプする。
pub fn building_height_mm(model: &Model) -> f64 {
    let layers = model.layers();
    building_height_from_ground(model, &layers, ground_elevation_for_layers(model, &layers))
}

fn building_height_from_ground(model: &Model, layers: &[Layer], gl: f64) -> f64 {
    let top_normal = layers
        .iter()
        .filter(|l| matches!(l.level_kind, StoryLevelKind::Normal))
        .filter_map(|l| model.stories[l.top.index()].fl_mm())
        .fold(f64::NEG_INFINITY, f64::max);
    let top = if top_normal.is_finite() {
        top_normal
    } else {
        model.stories.last().and_then(|s| s.fl_mm()).unwrap_or(gl)
    };
    (top - gl).max(0.0)
}

/// 略算周期 T = h(0.02 + 0.01α) の鉄骨造比 α（令88条・昭和55年建設省告示第1793号）。
///
/// 「柱及び梁の大部分が鉄骨造である階（地階を除く）の高さの合計の h（建築物の高さ）
/// に対する比」。`Story.structure` が `S`（鉄骨造）である地上一般階の階高の合計 ÷
/// 建築物の高さ（[`building_height_mm`]）。RC は分子に算入せず、告示の
/// 「地階を除く」に従い地下階は分子・分母とも算入しない。PH（塔屋）階も
/// 建築物の高さに算入しない扱いに合わせて対象外とする。
///
/// 各一般S層のうち、GL から最上一般床までの範囲に含まれる高さを用いる。
/// 階が定義されていない、または建築物の高さが 0 以下の場合は 0.0 を返す。
pub fn steel_height_ratio(model: &Model) -> f64 {
    let layers = model.layers();
    let gl = ground_elevation_for_layers(model, &layers);
    let total_h = building_height_from_ground(model, &layers, gl);
    if total_h <= 0.0 {
        return 0.0;
    }
    let top = gl + total_h;
    let explicit_gl = model
        .load_cfg
        .as_ref()
        .is_some_and(|cfg| cfg.ground_elevation_mm.is_some());
    let steel_h: f64 = layers
        .iter()
        .filter(|l| matches!(l.level_kind, StoryLevelKind::Normal))
        .filter(|l| matches!(l.structure, StoryStructure::S))
        .map(|l| {
            let bottom = if explicit_gl && l.index == 0 {
                gl
            } else {
                l.bottom_elevation.max(gl)
            };
            (l.top_elevation.min(top) - bottom).max(0.0)
        })
        .sum();
    (steel_h / total_h).clamp(0.0, 1.0)
}

/// 剛床の列（階全体または主系統）へ Pi を重量比で分配する。
fn distribute_pi_over_slice(diaphragms: &[DiaphragmRef<'_>], pi: f64) -> Vec<(NodeId, f64)> {
    let n = diaphragms.len();
    if n == 0 {
        return Vec::new();
    }
    if n == 1 {
        return vec![(diaphragms[0].master, pi)];
    }
    let total_weight: f64 = diaphragms.iter().filter_map(|d| d.weight).sum();
    if total_weight > 0.0 {
        diaphragms
            .iter()
            .map(|d| (d.master, pi * d.weight.unwrap_or(0.0) / total_weight))
            .collect()
    } else {
        let share = pi / n as f64;
        diaphragms.iter().map(|d| (d.master, share)).collect()
    }
}

/// 剛床を持たない階の水平力 Pi を、階に属する節点へ地震用重量の比で分配する。
/// 重み付けは節点の質点質量（[`Node::mass`] の水平成分）とする。質量が
/// 設定されていない、または合計が 0 の階では等分割する（載荷位置は決まらない
/// が、層せん断力の総量は保たれる）。
fn distribute_pi_over_story_nodes(model: &Model, story: &Story, pi: f64) -> Vec<(NodeId, f64)> {
    let nodes: Vec<&Node> = story
        .node_ids
        .iter()
        .filter_map(|nid| model.nodes.get(nid.index()))
        .collect();
    if nodes.is_empty() {
        return Vec::new();
    }
    let mass_of = |n: &Node| n.mass.map(|m| m[0]).unwrap_or(0.0);
    let total: f64 = nodes.iter().map(|n| mass_of(n)).sum();
    if total > 0.0 {
        nodes
            .iter()
            .map(|n| (n.id, pi * mass_of(n) / total))
            .collect()
    } else {
        let share = pi / nodes.len() as f64;
        nodes.iter().map(|n| (n.id, share)).collect()
    }
}

/// 階の主系統（Ai 分布：昭55建告1793号）に用いる地震用重量（副剛床の Ci を
/// 直接入力した場合の扱い）。`ci_override` を持つ剛床の重量は主系統の Ai 分布から
/// 除外する（主剛床は全剛床の Ci に従うが、副剛床は指定 Ci で別途計算するため）。
/// `ci_override` を持つ剛床がなければ `story.seismic_weight` をそのまま返す。
pub(super) fn main_system_weight(model: &Model, story: &Story) -> f64 {
    let total = story.seismic_weight.unwrap_or(0.0);
    let ci_override_weight: f64 = model
        .diaphragms_of(story.id)
        .filter(|d| d.ci_override.is_some())
        .map(|d| d.weight.unwrap_or(0.0))
        .sum();
    (total - ci_override_weight).max(0.0)
}

/// 部分解除では残った剛床と解除節点に、全面解除で水平質量がない場合は節点に重量比で載荷する。
/// 階の水平力 Pi を剛床へ分配する（地震荷重版。副剛床の Ci 直接入力に対応）。
///
/// - `ci_override` を持たない剛床（主系統）: Pi を重量比で分配する
///   （[`distribute_pi_over_slice`] と同じ規則）。
/// - `ci_override` を持つ剛床（副剛床）: Pi の分配対象から除外し、代わりに
///   水平力 = `ci_override` × その剛床の `weight`（`weight=None` なら 0）を
///   別途作用させる（等価震度扱い。上階に同一系統の剛床が積み上がらない
///   副剛床を想定。副剛床の Ci を直接入力した場合の扱い）。
/// - 剛床がない階: [`distribute_pi_over_story_nodes`] で階の節点へ直接分配する。
pub(crate) fn distribute_seismic_forces(
    model: &Model,
    story: &Story,
    pi: f64,
) -> Result<Vec<(NodeId, f64)>, String> {
    let diaphragms: Vec<DiaphragmRef<'_>> = model.diaphragms_of(story.id).collect();
    if let Some(plan) = model.story_plan(story.id).and_then(|p| p.groups.as_deref()) {
        if plan.len() != diaphragms.len()
            || plan.iter().zip(&diaphragms).any(|(g, d)| {
                g.unique_nodes().ne(d.slaves.iter().copied()) || d.ci_override.is_some()
            })
        {
            return Err(format!(
                "{} の剛床の設定が変わりました。準備計算を再実行してください。",
                story.name
            ));
        }
        let partial = matches!(diaphragms.as_slice(), [group] if group.slaves.len() < story.node_ids.iter().filter(|id|
            model.node(**id).is_some_and(|n| model.on_diaphragm_level(story.id,n.coord[2]))).count());
        if partial
            || (plan.is_empty()
                && !story.node_ids.iter().any(|id| {
                    model
                        .node(*id)
                        .and_then(|n| n.mass)
                        .is_some_and(|m| m[0] > 0.)
                }))
        {
            let record = model
                .seismic_weight_generation
                .as_ref()
                .ok_or_else(|| format!("{} の剛床解除後の重量が未生成です。", story.name))?;
            let mut remaining: HashSet<_> = story.node_ids.iter().copied().collect();
            let mut weights = Vec::new();
            if let [d] = diaphragms.as_slice() {
                for id in d.slaves {
                    remaining.remove(id);
                }
                let residual_n = d
                    .weight
                    .ok_or_else(|| format!("{} の残る剛床の重量が未生成です。", story.name))?;
                weights.push((d.master, residual_n));
            }
            for entry in &record.released_nodes {
                if model.node(entry.node).and_then(|n| n.story) != Some(story.id) {
                    continue;
                }
                if !remaining.remove(&entry.node) {
                    return Err(format!(
                        "{} の解除節点 N{} の所属・地震用重量が不正です。",
                        story.name, entry.node.0
                    ));
                }
                weights.push((entry.node, entry.weight_n));
            }
            let total_n = story.seismic_weight.unwrap_or_default();
            Story::check_released_weights(&story.name, total_n, weights.iter().map(|(_, w)| *w))?;
            return Ok(weights
                .into_iter()
                .map(|(id, w)| (id, pi * (w / total_n)))
                .collect());
        }
    }
    if diaphragms.is_empty() {
        return Ok(distribute_pi_over_story_nodes(model, story, pi));
    }
    if diaphragms.iter().all(|d| d.ci_override.is_none()) {
        return Ok(distribute_pi_over_slice(&diaphragms, pi));
    }
    let main_diaphragms: Vec<DiaphragmRef<'_>> = diaphragms
        .iter()
        .filter(|d| d.ci_override.is_none())
        .copied()
        .collect();
    let mut result = distribute_pi_over_slice(&main_diaphragms, pi);
    for d in &diaphragms {
        if let Some(ci) = d.ci_override {
            result.push((d.master, ci * d.weight.unwrap_or(0.0)));
        }
    }
    Ok(result)
}

impl Analysis<'_> {
    /// 階(Story)・地震重量・剛床が未定義の場合は黙ってゼロ結果を返さず、
    /// 何をすべきかを含むエラーを返す。
    pub fn seismic_static(&self, dir: SeismicDir, mode: AiMode) -> Result<StaticOnce, SolveError> {
        self.seismic_static_with(SeismicCfg {
            dir,
            mode,
            ..SeismicCfg::default()
        })
    }

    /// 地震静的解析（設定指定版）。Z・地盤種別・C0 を指定する。
    pub fn seismic_static_with(&self, cfg: SeismicCfg) -> Result<StaticOnce, SolveError> {
        validate_standard_seismic_diaphragms(self.model)?;
        let lc = self.build_seismic_load_case(cfg)?;
        self.solve_standard_seismic(cfg.dir, lc)
            .map(|(result, _)| result)
    }

    /// 地震荷重ケース構築に用いる設計用固有周期 T `[s]` を算定する。
    ///
    /// - `AiMode::Approx`: 略算式 T = h(0.02+0.01α)（令88条・昭和55年建設省
    ///   告示第1793号）。h は建築物の高さ（GL〜PH 階を除く最上階。地下深さ・
    ///   塔屋は含めない）。
    /// - `AiMode::SemiPrecise`: 固有値解析（1 次モード）による周期。
    pub fn seismic_period(&self, mode: AiMode) -> Result<f64, SolveError> {
        match mode {
            AiMode::Approx => Ok(approximate_period_s(self.model)),
            AiMode::SemiPrecise => {
                if let Some(&t) = self.semi_precise_t.get() {
                    return Ok(t);
                }
                let modal = self.eigen(1)?;
                let t = modal
                    .period
                    .first()
                    .copied()
                    .filter(|t| t.is_finite() && *t > 0.0)
                    .ok_or_else(|| {
                        SolveError::InvalidInput("固有値解析の有効な一次周期がありません。".into())
                    })?;
                let _ = self.semi_precise_t.set(t);
                Ok(t)
            }
        }
    }

    /// 地震静的解析の水平力（Ai 分布）を荷重ケースとして構築して返す。
    /// `seismic_static_with` の載荷部分を切り出したもので、主軸の計算
    /// （主軸の計算（構造力学）の P ベクトル）にも用いる。
    pub fn build_seismic_load_case(
        &self,
        cfg: SeismicCfg,
    ) -> Result<sepika_core::model::LoadCase, SolveError> {
        if self.model.stories.is_empty() {
            return Err(SolveError::InvalidInput(
                "階(Story)が定義されていません。地震荷重(Ai分布)には階の定義・地震重量・剛床(ダイアフラム)が必要です。準備計算を実行してください。".into(),
            ));
        }
        let t = self.seismic_period(cfg.mode)?;
        self.build_seismic_load_case_with_period(cfg, t)
    }

    /// 設計用固有周期 T `[s]`（[`Self::seismic_period`] 参照）を受け取り、
    /// Ai 分布・階水平力の算定から荷重ケース構築までを行う。
    pub fn build_seismic_load_case_with_period(
        &self,
        cfg: SeismicCfg,
        t: f64,
    ) -> Result<sepika_core::model::LoadCase, SolveError> {
        build_seismic_load_case_from_model(self.model, cfg, t)
    }

    /// 地震静的解析（設計用固有周期 T 指定版）。
    /// [`Self::seismic_static_with`] と同じ求解を行うが、T を呼び出し側から
    /// 受け取るため固有値解析（SemiPrecise モード）を内部で実行しない。
    pub fn seismic_static_with_period(
        &self,
        cfg: SeismicCfg,
        t: f64,
    ) -> Result<StaticOnce, SolveError> {
        self.seismic_static_with_period_and_case(cfg, t)
            .map(|(result, _)| result)
    }

    /// 指定周期の標準地震静的結果と、解析に用いた自動生成荷重ケースを返す。
    pub fn seismic_static_with_period_and_case(
        &self,
        cfg: SeismicCfg,
        t: f64,
    ) -> Result<(StaticOnce, LoadCase), SolveError> {
        validate_standard_seismic_diaphragms(self.model)?;
        let lc = self.build_seismic_load_case_with_period(cfg, t)?;
        self.solve_standard_seismic(cfg.dir, lc)
    }

    fn solve_standard_seismic(
        &self,
        dir: SeismicDir,
        mut lc: sepika_core::model::LoadCase,
    ) -> Result<(StaticOnce, LoadCase), SolveError> {
        lc.name = match dir {
            SeismicDir::X => sepika_core::model::EX_CASE_NAME,
            SeismicDir::Y => sepika_core::model::EY_CASE_NAME,
        }
        .into();
        Ok((self.solve_and_recover(&lc)?, lc))
    }
}

/// 地震層せん断力の分布（Ai 分布）を、モデルと設計用固有周期 T から算定する
/// （[`Analysis`] を要しないモデル単独版）。
///
/// [`build_seismic_load_case_from_model`] が水平力の荷重ケースを組み立てる前段の
/// 算定部分であり、準備計算での確認表示（α・Ai・Ci・Qi・Pi の一覧）にも用いる。
/// 返り値の各ベクタは [`Model::layers`] と同順（下層→上層）。
pub fn seismic_distribution_for_model(
    model: &Model,
    cfg: SeismicCfg,
    t: f64,
) -> Result<sepika_load::ai::AiDistribution, SolveError> {
    Ok(seismic_distribution_and_layers(model, cfg, t)?.distribution)
}

/// 標準地震力の層別分布と算定に用いた層（下層から上層）、地盤の特性周期 \[s\]、振動特性係数。
pub struct SeismicDistribution {
    pub distribution: sepika_load::ai::AiDistribution,
    pub layers: Vec<Layer>,
    pub tc: f64,
    pub rt: f64,
}

/// 周期 T \[s\] に対して地震荷重生成と同じ検証を行い、採用した係数と層別分布を返す。
pub fn seismic_distribution_and_layers(
    model: &Model,
    cfg: SeismicCfg,
    t: f64,
) -> Result<SeismicDistribution, SolveError> {
    model
        .validate_rc_section_usage()
        .map_err(|e| sepika_math::solver::SolveError::InvalidInput(e.to_string()))?;
    model
        .validate_secondary_section_usage()
        .map_err(|e| sepika_math::solver::SolveError::InvalidInput(e.to_string()))?;
    let SeismicCfg {
        z, soil, c0, mode, ..
    } = cfg;
    if !z.is_finite() || z <= 0.0 {
        return Err(SolveError::InvalidInput(
            "地域係数 Z は有限の正数で入力してください。地域適合は別途確認が必要です。".into(),
        ));
    }
    if !c0.is_finite() || c0 < 0.2 {
        return Err(SolveError::InvalidInput(
            "通常の地震力では標準せん断力係数 C0 は有限値かつ 0.2 以上が必要です。".into(),
        ));
    }
    if !t.is_finite() || t <= 0.0 {
        return Err(SolveError::InvalidInput(
            "設計用周期 T [s] は有限の正数が必要です。".into(),
        ));
    }
    if mode == AiMode::SemiPrecise {
        return Err(SolveError::InvalidInput("固有値周期を用いる地震力は未対応です。告示1793号第2ただし書の初期剛性・地盤/杭の変形を除く条件と採用Rt下限の適用証拠を保存・検証できません。略算を選択してください。".into()));
    }
    let errors = model.story_level_diagnostics();
    if !errors.is_empty() {
        return Err(SolveError::InvalidInput(errors.join("; ")));
    }
    if model
        .stories
        .iter()
        .enumerate()
        .any(|(i, s)| s.id.index() != i)
    {
        return Err(SolveError::InvalidInput(
            "階IDと格納位置が一致しません。".into(),
        ));
    }
    let layers = model.layers();
    if layers.is_empty() {
        return Err(SolveError::InvalidInput(
                "階(Story)が定義されていません。地震荷重(Ai分布)には階の定義・地震重量・剛床(ダイアフラム)が必要です。準備計算を実行してください。".into(),
            ));
    }

    let mut previous_rank = 0;
    validate_basement_layers(model, &layers)?;
    for l in &layers {
        let weight = l.weight.ok_or_else(|| {
            SolveError::InvalidInput(format!("{} の地震用重量が未設定です。", l.name))
        })?;
        if !weight.is_finite() || weight <= 0.0 {
            return Err(SolveError::InvalidInput(format!(
                "{} の地震用重量は有限の正数が必要です（部分的な 0 重量も使用できません）。",
                l.name
            )));
        }
        let rank = match l.level_kind {
            StoryLevelKind::Basement { .. } => 0,
            StoryLevelKind::Normal => 1,
            StoryLevelKind::Penthouse { k } => {
                if !k.is_finite() || k <= 0.0 {
                    return Err(SolveError::InvalidInput(format!(
                        "{} の指定震度 k は有限の正数が必要です。",
                        l.name
                    )));
                }
                2
            }
        };
        if rank < previous_rank {
            return Err(SolveError::InvalidInput(
                "階種別は下から地下→一般→PHの順に定義してください。".into(),
            ));
        }
        previous_rank = rank;
        let story = &model.stories[l.top.index()];
        let diaphragms: Vec<_> = model.diaphragms_of(story.id).collect();
        if diaphragms.len() > 1 {
            Story::check_diaphragm_weights(
                &story.name,
                weight,
                diaphragms.iter().map(|d| d.weight),
            )
            .map_err(SolveError::InvalidInput)?;
        }
        let mut override_weight = 0.0;
        for d in diaphragms {
            if d.weight.is_some_and(|w| !w.is_finite() || w < 0.0)
                || d.ci_override.is_some_and(|c| !c.is_finite() || c < 0.0)
            {
                return Err(SolveError::InvalidInput(format!(
                    "{} の剛床重量・指定Ciは有限の非負値が必要です。",
                    story.name
                )));
            }
            if d.ci_override.is_some() {
                override_weight += d.weight.ok_or_else(|| {
                    SolveError::InvalidInput(format!(
                        "{} の指定Ciを持つ剛床の重量が未設定です。",
                        story.name
                    ))
                })?;
            }
        }
        if !override_weight.is_finite() || override_weight > weight {
            return Err(SolveError::InvalidInput(format!(
                "{} の副剛床重量が階の地震用重量を超えています。",
                story.name
            )));
        }
    }
    if layers
        .iter()
        .any(|l| matches!(l.level_kind, StoryLevelKind::Penthouse { .. }))
    {
        return Err(SolveError::InvalidInput("PH指定震度kによる経路は標準地震力として未検証です。Zを再乗算しない既存の指定震度経路は、通常Aiで計算する塔屋階とも突出部の局部検討とも同一視できません。通常Aiで全体計算する階は一般階として定義し、適用条件を確認してください。".into()));
    }

    let tc = sepika_load::ai::tc_of(soil);
    let rt_val = sepika_load::ai::rt(t, tc);

    let specs: Vec<sepika_load::ai::StorySeismicSpec> = layers
        .iter()
        .map(|l| sepika_load::ai::StorySeismicSpec {
            weight: main_system_weight(model, &model.stories[l.top.index()]),
            ci_weight: l.weight.unwrap_or(0.0),
            level_kind: l.level_kind,
        })
        .collect();
    let distribution = sepika_load::ai::seismic_shear_distribution(&specs, z, rt_val, c0, t);
    if specs.iter().enumerate().any(|(i, s)| {
        matches!(s.level_kind, StoryLevelKind::Normal) && distribution.alpha[i] <= 0.0
    }) {
        return Err(SolveError::InvalidInput("一般層の累積地震用重量比 αi が 0 のため Ai を定義できません。重量と対象層を確認してください。".into()));
    }
    if distribution.clamped_negative_pi {
        return Err(SolveError::InvalidInput("水平外力 Pi に数値誤差を超える負値があり、地震荷重を生成できません。主系統・副剛床の重量と係数を確認してください。".into()));
    }
    let sum_pi: f64 = distribution.pi.iter().sum();
    let base_shear = distribution.qi[0];
    if distribution
        .alpha
        .iter()
        .chain(&distribution.ai)
        .chain(&distribution.ci)
        .chain(&distribution.qi)
        .chain(&distribution.pi)
        .any(|v| !v.is_finite())
        || !sum_pi.is_finite()
        || (sum_pi - base_shear).abs() > 1e-9 * base_shear.abs().max(1.0)
    {
        return Err(SolveError::InvalidInput(
            "地震力が非有限値、または ΣPi と基部層せん断力が不一致です。".into(),
        ));
    }
    Ok(SeismicDistribution {
        distribution,
        layers,
        tc,
        rt: rt_val,
    })
}

/// 地震静的解析の水平力（Ai 分布）荷重ケースを、モデルと設計用固有周期 T から
/// 構築する（[`Analysis`] を要しないモデル単独版）。
///
/// Ai 分布・階水平力の算定は剛性行列・自由度構成に依存しないため、
/// `Analysis::prepare`（K 組立・拘束縮約・分解）なしで呼び出せる。
pub fn build_seismic_load_case_from_model(
    model: &Model,
    cfg: SeismicCfg,
    t: f64,
) -> Result<sepika_core::model::LoadCase, SolveError> {
    let distribution = seismic_distribution_and_layers(model, cfg, t)?;
    seismic_case(model, cfg, &distribution)
}

fn seismic_case(
    model: &Model,
    cfg: SeismicCfg,
    distribution: &SeismicDistribution,
) -> Result<LoadCase, SolveError> {
    let SeismicCfg { dir, mode, .. } = cfg;
    let SeismicDistribution {
        distribution: ai,
        layers,
        ..
    } = distribution;

    let lc_id = LoadCaseId(1001);
    let dir_vec = match dir {
        SeismicDir::X => [1.0, 0.0, 0.0],
        SeismicDir::Y => [0.0, 1.0, 0.0],
    };

    let mut lc = sepika_core::model::LoadCase {
        origin: Default::default(),
        kind: sepika_core::model::LoadCaseKind::Seismic,
        id: lc_id,
        name: format!("seismic_{:?}_{:?}", dir, mode),
        nodal: Vec::new(),
        member: Vec::new(),
    };

    for layer in layers {
        let pi = ai.pi[layer.index];
        let story = &model.stories[layer.top.index()];
        if story
            .node_ids
            .iter()
            .filter_map(|id| model.nodes.get(id.index()))
            .any(|n| n.mass.is_some_and(|m| !m[0].is_finite() || m[0] < 0.0))
        {
            return Err(SolveError::InvalidInput(format!(
                "{} の水平質量は有限の非負値が必要です。",
                story.name
            )));
        }
        let mut destinations = HashSet::new();
        if story.node_ids.iter().any(|id| {
            model.nodes.get(id.index()).is_none_or(|n| n.id != *id) || !destinations.insert(*id)
        }) {
            return Err(SolveError::InvalidInput(format!(
                "{} の節点所属に欠落ID・重複・格納位置不一致があります。",
                story.name
            )));
        }
        let forces =
            distribute_seismic_forces(model, story, pi).map_err(SolveError::InvalidInput)?;
        let expected = pi
            + model
                .diaphragms_of(story.id)
                .filter_map(|d| d.ci_override.map(|ci| ci * d.weight.unwrap_or(0.0)))
                .sum::<f64>();
        let resultant: f64 = forces.iter().map(|(_, share)| share).sum();
        if forces.iter().any(|(node, share)| {
            model.nodes.get(node.index()).is_none_or(|n| n.id != *node)
                || !share.is_finite()
                || *share < 0.0
        }) || !resultant.is_finite()
            || !expected.is_finite()
            || (resultant - expected).abs() > 1e-9 * expected.abs().max(1.0)
        {
            return Err(SolveError::InvalidInput(format!(
                "{} の水平力分配の載荷先・合力が不正です。",
                story.name
            )));
        }
        for (master, share) in forces {
            // 床の力が 0 の場合は、生成記録がない床と区別するため載荷先を保持する。
            if share == 0.0 && resultant > 0.0 {
                continue;
            }
            let f = [dir_vec[0] * share, dir_vec[1] * share, 0.0, 0.0, 0.0, 0.0];
            lc.nodal.push(NodalLoad::seismic_ai(story.id, master, f));
        }
    }

    if !lc
        .nodal
        .iter()
        .any(|load| load.values[dir.horizontal_index()] > 0.0)
    {
        return Err(SolveError::InvalidInput(
                "地震力を作用させる剛床(ダイアフラム)が階に定義されていません。準備計算を実行してください。".into(),
            ));
    }

    Ok(lc)
}

/// 同一の階水平力と節点配分から標準EX・EYを順に作る。方向は両軸、周期は秒。
pub fn build_standard_seismic_cases(
    model: &Model,
    cfg: SeismicCfg,
    t: f64,
) -> Result<[LoadCase; 2], SolveError> {
    standard_cases_with_distribution(model, cfg, t).map(|(cases, _)| cases)
}

/// 標準 EX・EY と、その節点荷重に用いた同一の層別分布を返す。周期は秒。
pub fn standard_cases_with_distribution(
    model: &Model,
    cfg: SeismicCfg,
    t: f64,
) -> Result<([LoadCase; 2], SeismicDistribution), SolveError> {
    validate_standard_seismic_diaphragms(model)?;
    let cfg = SeismicCfg {
        dir: SeismicDir::X,
        ..cfg
    };
    let distribution = seismic_distribution_and_layers(model, cfg, t)?;
    let mut ex = seismic_case(model, cfg, &distribution)?;
    ex.name = sepika_core::model::EX_CASE_NAME.into();
    let mut ey = ex.clone();
    ey.name = sepika_core::model::EY_CASE_NAME.into();
    ey.id = LoadCaseId(1002);
    for load in &mut ey.nodal {
        load.values.swap(0, 1);
    }
    Ok(([ex, ey], distribution))
}
