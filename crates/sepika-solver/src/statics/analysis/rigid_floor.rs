//! 剛床マスターの面内柔性から求める剛心と並進・ねじり剛性。

use super::{Analysis, Model, NodeId};
use crate::statics::linear::RigidFloorStoryRigidity;

const ROUND_OFF: f64 = 512.0 * f64::EPSILON;

impl Analysis<'_> {
    /// 指定節点の X・Y・Rz が独立なとき、基準剛性による剛心と剛性を返す。
    pub fn rigid_floor_response(&self, master: NodeId) -> Result<RigidFloorStoryRigidity, String> {
        let flexibility = self
            .nodal_planar_flexibility(master)
            .map_err(|e| e.to_string())?;
        rigidity_from_flexibility(self.model.nodes[master.index()].coord, flexibility)
    }
}

/// 剛性因子を保持しない単独照査で、壁展開済みモデルの剛床応答を求める。
pub fn rigid_floor_response(
    model: &Model,
    master: NodeId,
) -> Result<RigidFloorStoryRigidity, String> {
    Analysis::prepare(model)
        .map_err(|e| e.to_string())?
        .rigid_floor_response(master)
}

fn rigidity_from_flexibility(
    origin_mm: [f64; 3],
    c: [[f64; 3]; 3],
) -> Result<RigidFloorStoryRigidity, String> {
    if !(0..3).all(|i| c[i][i].is_finite() && c[i][i] > 0.0) {
        return Err("3自由度の柔性行列の対角項が正の有限値ではありません".into());
    }
    for (i, j) in [(0, 1), (0, 2), (1, 2)] {
        let scale_i = c[i][i].sqrt();
        let scale_j = c[j][j].sqrt();
        let reciprocal_difference = (c[i][j] - c[j][i]) / scale_i / scale_j;
        if !reciprocal_difference.is_finite() || reciprocal_difference.abs() > ROUND_OFF {
            return Err("3自由度の柔性応答が相反性を満たしません".into());
        }
    }
    let rz = c[2][2];
    let [ux_mm, uy_mm] = [c[0][2], c[1][2]];
    let center_xy_mm = [origin_mm[0] - uy_mm / rz, origin_mm[1] + ux_mm / rz];
    let torsional_stiffness_nmm = rz.recip();
    let cxx = c[0][0] - ux_mm * (ux_mm / rz);
    let cyy = c[1][1] - uy_mm * (uy_mm / rz);
    let cxy = (0.5 * c[0][1] + 0.5 * c[1][0]) - ux_mm * (uy_mm / rz);
    let rho = cxy / cxx.sqrt() / cyy.sqrt();
    let determinant = 1.0 - rho * rho;
    if !(cxx > c[0][0] * ROUND_OFF && cyy > c[1][1] * ROUND_OFF && determinant > ROUND_OFF) {
        return Err("回転を除いた並進柔性を正定値として同定できません".into());
    }
    let kx = (cxx * determinant).recip();
    let ky = (cyy * determinant).recip();
    let kxy = -rho * kx.sqrt() * ky.sqrt();
    if center_xy_mm
        .into_iter()
        .chain([torsional_stiffness_nmm, kx, kxy, ky])
        .any(|x| !x.is_finite())
    {
        return Err("剛心の座標又は層剛性が非有限です".into());
    }
    Ok(RigidFloorStoryRigidity {
        center_xy_mm,
        torsional_stiffness_nmm,
        translational_stiffness_n_per_mm: [kx, kxy, ky],
    })
}
