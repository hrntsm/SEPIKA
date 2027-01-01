//! 立体架構の静的応答から質点系の剛性と骨格を求める。

mod backbone;
pub use backbone::IdentificationSource;

use super::{bending_drifts, LumpedMassModel, StickDim, StoryTrilinear};
use crate::nonlinear::pushover::story_reference_node;
use crate::statics::{analysis::SeismicDir, linear::StaticOnce};
use sepika_core::model::{Layer, Model};
use sepika_element::transform::LocalFrame;
use sepika_math::solver::SolveError;

/// 全層間変形角 \[rad\] と階高 \[mm\] に対応する全層間変位 \[mm\]。
pub fn target_drift_mm(angle_rad: f64, height_mm: f64) -> f64 {
    angle_rad * height_mm
}

/// せん断型の層剛性 [N/mm]。変位の絶対値が 1e-9 mm 未満又は非有限の応答では未算定。
pub fn story_stiffness_n_per_mm(q_n: f64, drift_mm: f64) -> Option<f64> {
    if !drift_mm.is_finite() || drift_mm.abs() < 1e-9 {
        return None;
    }
    let stiffness = q_n.abs() / drift_mm.abs();
    stiffness.is_finite().then_some(stiffness)
}

/// 代表節点の層間変位 \[mm\] を下層から返す。
pub fn story_drifts(model: &Model, res: &StaticOnce, dir: SeismicDir) -> Vec<f64> {
    crate::nonlinear::pushover::story_drifts_by(model, dir, |nid, axis| {
        res.disp.get(nid.index()).map(|d| d[axis])
    })
}

/// 剛床の代表節点変位を平面点 `xy` \[mm\] へ写した層間変位 \[mm\]。
pub fn story_drift_at(
    model: &Model,
    res: &StaticOnce,
    dir: SeismicDir,
    layer: &Layer,
    xy: [f64; 2],
) -> f64 {
    let dir_idx = dir.horizontal_index();
    rigid_floor_disp(model, res, layer.top, xy)[dir_idx]
        - rigid_floor_disp(model, res, layer.bottom, xy)[dir_idx]
}

fn rigid_floor_disp(
    model: &Model,
    res: &StaticOnce,
    story: sepika_core::ids::StoryId,
    xy: [f64; 2],
) -> [f64; 2] {
    let Some((n, u)) = model
        .stories
        .get(story.index())
        .and_then(|st| story_reference_node(model, st))
        .and_then(|nid| model.nodes.get(nid.index()).zip(res.disp.get(nid.index())))
    else {
        return [0.0; 2];
    };
    sepika_core::geom::rigid_floor_translation([n.coord[0], n.coord[1]], xy, [u[0], u[1], u[5]])
}

fn static_drifts_mm(
    model: &Model,
    elastic: &StaticOnce,
    dir: SeismicDir,
    base: &LumpedMassModel,
    layers: &[Layer],
) -> Result<Vec<f64>, SolveError> {
    if base.dim == StickDim::Planar {
        return Ok(story_drifts(model, elastic, dir));
    }
    if base.spatial.len() != layers.len() {
        return Err(SolveError::InvalidInput(
            "剛心位置と層数が一致しません".into(),
        ));
    }
    Ok(layers
        .iter()
        .zip(&base.spatial)
        .map(|(layer, story)| story_drift_at(model, elastic, dir, layer, story.rigidity_xy))
        .collect())
}

/// 柱の最上段又は最下段の部材端軸力の鉛直成分 \[N\]。引張を正とする。
pub fn column_vertical_force_n(
    model: &Model,
    res: &StaticOnce,
    id: sepika_core::ids::ElemId,
    upper: bool,
) -> Result<f64, SolveError> {
    let elem = model
        .element(id)
        .ok_or_else(|| SolveError::InvalidInput(format!("柱 {} がありません", id.0)))?;
    let coord = |i: usize| {
        elem.nodes
            .get(i)
            .and_then(|&nid| model.node(nid))
            .map(|n| n.coord)
            .ok_or_else(|| SolveError::InvalidInput(format!("柱 {} の節点がありません", id.0)))
    };
    let (p0, p1) = (coord(0)?, coord(1)?);
    let frame = LocalFrame::from_nodes(p0, p1, elem.local_axis.ref_vector)
        .map_err(|e| SolveError::InvalidInput(e.into()))?;
    let forward = p1[2] > p0[2];
    let force = res
        .member_forces
        .iter()
        .find(|(key, _)| *key == id)
        .and_then(|(_, f)| {
            if upper == forward {
                f.at.last()
            } else {
                f.at.first()
            }
        })
        .ok_or_else(|| SolveError::InvalidInput(format!("柱 {} の軸力がありません", id.0)))?
        .1[0];
    let n = force * frame.rot[0][2].abs();
    if !n.is_finite() {
        return Err(SolveError::InvalidInput(format!(
            "柱 {} の鉛直軸力が不正です: {}",
            id.0, n
        )));
    }
    Ok(n)
}

/// 層を貫く鉛直柱1本の応答。軸力は引張正、鉛直軸変形は伸び正。
pub struct ColumnAxialResponse {
    pub top_xy_mm: [f64; 2],
    pub bottom_xy_mm: [f64; 2],
    pub top_force_n: f64,
    pub bottom_force_n: f64,
    pub elongation_mm: f64,
}

/// 柱の軸力と伸縮から層の曲げ剛性 [N·mm²] を求める。正の仕事と剛性を要する。
pub fn story_bending_rigidity_n_mm2(
    columns: &[ColumnAxialResponse],
    height_mm: f64,
    dir: SeismicDir,
) -> Result<f64, SolveError> {
    if columns.is_empty() {
        return Err(SolveError::InvalidInput(
            "曲げ剛性を算定する柱がありません".into(),
        ));
    }
    let axis = dir.horizontal_index();
    let sign = if dir == SeismicDir::X { -1.0 } else { 1.0 };
    let origin_mm = columns.iter().map(|c| c.top_xy_mm[axis]).sum::<f64>() / columns.len() as f64;
    let mut mb_nmm = 0.0;
    let mut mt_nmm = 0.0;
    let mut work_nmm = 0.0;
    for c in columns {
        mt_nmm += sign * c.top_force_n * (c.top_xy_mm[axis] - origin_mm);
        mb_nmm += sign * c.bottom_force_n * (c.bottom_xy_mm[axis] - origin_mm);
        work_nmm += 0.5 * (c.bottom_force_n + c.top_force_n) * c.elongation_mm;
    }
    let moment_nmm = 0.5 * (mb_nmm + mt_nmm);
    let theta_rad = work_nmm / moment_nmm;
    let ei_n_mm2 = height_mm * moment_nmm / theta_rad;
    if !height_mm.is_finite()
        || height_mm <= 0.0
        || !moment_nmm.is_finite()
        || moment_nmm == 0.0
        || !work_nmm.is_finite()
        || work_nmm <= 0.0
        || !ei_n_mm2.is_finite()
        || ei_n_mm2 <= 0.0
    {
        return Err(SolveError::InvalidInput(format!("{dir:?}方向の曲げ剛性を算定できません: h={height_mm} mm, Mb={mb_nmm} Nmm, Mt={mt_nmm} Nmm, ΣNΔuz={work_nmm} Nmm, Δθ={theta_rad} rad, EI={ei_n_mm2} Nmm²")));
    }
    Ok(ei_n_mm2)
}

/// 曲げ変位を控除した線形せん断骨格を下層から返す。階高 \[mm\]、曲げ剛性 [N·mm²]、層せん断力 \[N\]。
pub fn linear_bending_skeletons(
    model: &Model,
    elastic: &StaticOnce,
    dir: SeismicDir,
    base: &LumpedMassModel,
    height_mm: &[f64],
    ei_n_mm2: &[f64],
    shears_n: &[f64],
) -> Result<Vec<StoryTrilinear>, SolveError> {
    let bending_mm = bending_drifts(height_mm, ei_n_mm2, shears_n)?;
    let layers = model.layers();
    let total_mm = static_drifts_mm(model, elastic, dir, base, &layers)?;
    if bending_mm.len() != layers.len() {
        return Err(SolveError::InvalidInput(
            "曲げ変位と層数が一致しません".into(),
        ));
    }
    layers.iter().enumerate().map(|(i, layer)| {
        let q_n = shears_n[i];
        let ds_mm = total_mm[i] - bending_mm[i];
        let k_n_per_mm = q_n / ds_mm;
        if !k_n_per_mm.is_finite() || k_n_per_mm <= 0.0 || q_n * ds_mm <= 0.0 {
            return Err(SolveError::InvalidInput(format!("階 {}: 正のせん断剛性を算定できません: Q={} N, δ={} mm, δb={} mm, δs={} mm, Ks={} N/mm",layer.name,q_n,total_mm[i],bending_mm[i],ds_mm,k_n_per_mm)));
        }
        Ok(StoryTrilinear::elastic(k_n_per_mm))
    }).collect()
}

#[test]
fn story_stiffness_checks_drift_magnitude_and_finiteness() {
    assert_eq!(story_stiffness_n_per_mm(-300.0, 2.0), Some(150.0));
    assert_eq!(story_stiffness_n_per_mm(1e-9, -1e-9), Some(1.0));
    for drift in [0.0, 0.999e-9, f64::NAN, f64::INFINITY] {
        assert_eq!(story_stiffness_n_per_mm(1.0, drift), None);
    }
}
