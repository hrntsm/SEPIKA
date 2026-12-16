//! 詳細記録から求める部材の荷重変形関係。
use super::ThRecording;
use sepika_core::geom::vec3::dist as member_len3;
use sepika_element::frame::beam::MemberForces;
use sepika_element::transform::LocalFrame;

/// 記録節点と未変形時の材軸両端の座標 [mm]。
pub struct MemberAxisEndpoints {
    elem_idx: usize,
    pub p_i: [f64; 3],
    pub p_j: [f64; 3],
    n0: usize,
    n1: usize,
    offsets: [[f64; 3]; 2],
    ref_vector: [f64; 3],
}

/// 部材の材軸端点。解析時の要素順を指定する。耐震壁では上下辺中点を使う。
pub fn member_axis_endpoints(
    elem_idx: usize,
    model: &sepika_core::model::Model,
) -> Option<MemberAxisEndpoints> {
    use sepika_core::model::ElementKind;
    use sepika_element::wall::wall_element::wall_element_geometry;

    let elem = model.elements.get(elem_idx)?;
    let ref_vector = elem.local_axis.ref_vector;
    if matches!(elem.kind, ElementKind::Wall) && elem.nodes.len() >= 4 {
        let g = wall_element_geometry(elem, model)?;
        let n0 = g.bottom[0].index();
        let n1 = g.top[0].index();
        model.nodes.get(n0)?;
        model.nodes.get(n1)?;
        if g.h < 1e-9 {
            return None;
        }
        return Some(MemberAxisEndpoints {
            offsets: [[0.0; 3]; 2],
            elem_idx,
            ref_vector,
            p_i: g.bottom_center,
            p_j: g.top_center,
            n0,
            n1,
        });
    }
    if elem.nodes.len() < 2 {
        return None;
    }
    let n0 = elem.nodes[0].index();
    let n1 = elem.nodes[1].index();
    let axis = crate::common::member_recording::MemberAxis::resolve(model, elem).ok()?;
    let [p_i, p_j] = axis.ends;
    Some(MemberAxisEndpoints {
        offsets: axis.offsets,
        elem_idx,
        p_i,
        p_j,
        n0,
        n1,
        ref_vector,
    })
}

impl MemberAxisEndpoints {
    pub fn has_force_recording(&self, rec: &ThRecording) -> bool {
        rec.member_forces
            .iter()
            .any(|frame| frame.get(self.elem_idx).is_some_and(Option::is_some))
    }

    pub fn is_zero_length(&self) -> bool {
        member_len3(self.p_i, self.p_j) < 1e-9
    }

    /// 引張正の変位 [mm] と軸力 [N]。零長では全体座標系の X/Y/Z (0/1/2) を指定する。
    /// 内力または変位の記録が欠けるときは返さない。
    pub fn axial_point(&self, rec: &ThRecording, component: usize, f: usize) -> Option<[f64; 2]> {
        let mf = rec.member_forces.get(f)?.get(self.elem_idx)?.as_ref()?;
        let disp = rec.node_disp.get(f)?;
        let [d_i, d_j] = sepika_element::frame::eccentric::end_displacements(
            [*disp.get(self.n0)?, *disp.get(self.n1)?],
            self.offsets,
        );
        let (delta, axis) = if self.is_zero_length() {
            if component >= 3 {
                return None;
            }
            (d_j[component] - d_i[component], component)
        } else {
            (axial_relative_disp(self.p_i, self.p_j, d_i, d_j), 0)
        };
        Some([delta, mf.at.first()?.1[axis]])
    }

    /// i 端と j 端の [弦からの回転角 (rad), 節点端モーメント (N·mm)]。axis_z が偽なら局所 y 軸。
    /// 記録が不足する場合や局所座標を設定できない場合は返さない。
    pub fn flexural_points(
        &self,
        rec: &ThRecording,
        axis_z: bool,
        f: usize,
    ) -> Option<([f64; 2], [f64; 2])> {
        let mf = rec.member_forces.get(f)?.get(self.elem_idx)?.as_ref()?;
        let (mi, mj) = end_moments(mf, axis_z)?;
        let disp = rec.node_disp.get(f)?;
        let [di, dj] = sepika_element::frame::eccentric::end_displacements(
            [*disp.get(self.n0)?, *disp.get(self.n1)?],
            self.offsets,
        );
        let (ry_i, rz_i, ry_j, rz_j) =
            beam_end_rotations(self.p_i, self.p_j, self.ref_vector, di, dj)?;
        let (theta_i, theta_j) = if axis_z { (rz_i, rz_j) } else { (ry_i, ry_j) };
        Some(([theta_i, mi], [theta_j, mj]))
    }
}

fn axial_relative_disp(p_i: [f64; 3], p_j: [f64; 3], d_i: [f64; 6], d_j: [f64; 6]) -> f64 {
    let len = member_len3(p_i, p_j);
    if len < 1e-9 {
        return 0.0;
    }
    let ex = [
        (p_j[0] - p_i[0]) / len,
        (p_j[1] - p_i[1]) / len,
        (p_j[2] - p_i[2]) / len,
    ];
    let du = [d_j[0] - d_i[0], d_j[1] - d_i[1], d_j[2] - d_i[2]];
    du[0] * ex[0] + du[1] * ex[1] + du[2] * ex[2]
}

fn beam_end_rotations(
    p_i: [f64; 3],
    p_j: [f64; 3],
    ref_vector: [f64; 3],
    d_i: [f64; 6],
    d_j: [f64; 6],
) -> Option<(f64, f64, f64, f64)> {
    let length = member_len3(p_i, p_j);
    if length < 1e-9 {
        return Some((0.0, 0.0, 0.0, 0.0));
    }
    let frame = LocalFrame::from_nodes(p_i, p_j, ref_vector).ok()?;
    Some(crate::common::member_recording::end_rotations(
        &frame, length, d_i, d_j,
    ))
}

// 断面内力から節点端モーメントに戻すときは i 端だけ符号が逆になる。
fn end_moments(mf: &MemberForces, axis_z: bool) -> Option<(f64, f64)> {
    let i_at = mf
        .at
        .iter()
        .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))?;
    let j_at = mf
        .at
        .iter()
        .max_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))?;
    let idx = if axis_z { 5 } else { 4 };
    Some((-i_at.1[idx], j_at.1[idx]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axial_relative_disp_rigid_translation_is_zero() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d = [5.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!((axial_relative_disp(p_i, p_j, d, d)).abs() < 1e-9);
    }

    /// j 端だけ材軸方向(X)へ 2mm 動けば δ=+2mm（引張伸び）。
    #[test]
    fn axial_relative_disp_elongation_positive() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0; 6];
        let d_j = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let delta = axial_relative_disp(p_i, p_j, d_i, d_j);
        assert!((delta - 2.0).abs() < 1e-9);
    }

    /// 材軸に直交する変位は軸方向相対変位に寄与しない。
    #[test]
    fn axial_relative_disp_transverse_disp_ignored() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0; 6];
        let d_j = [0.0, 3.0, 0.0, 0.0, 0.0, 0.0];
        assert!(axial_relative_disp(p_i, p_j, d_i, d_j).abs() < 1e-9);
    }

    /// ゼロ長部材は 0 を返す（材軸が定まらない防御的ケース）。
    #[test]
    fn axial_relative_disp_zero_length_returns_zero() {
        let p = [1.0, 2.0, 3.0];
        let d = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert_eq!(axial_relative_disp(p, p, [0.0; 6], d), 0.0);
    }

    // ref_vector=[0,1,0]のX軸材ではey=全体Y・ez=全体Zとなり、回転成分の手計算をそのまま比較できる。

    /// 剛体並進（弦回転も端部回転もゼロ）なら材端回転もゼロ。
    #[test]
    fn beam_end_rotations_rigid_translation_is_zero() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0];
        let (ry_i, rz_i, ry_j, rz_j) = beam_end_rotations(p_i, p_j, [0.0, 1.0, 0.0], d, d).unwrap();
        assert!(ry_i.abs() < 1e-9);
        assert!(rz_i.abs() < 1e-9);
        assert!(ry_j.abs() < 1e-9);
        assert!(rz_j.abs() < 1e-9);
    }

    /// 弦回転どおりに材端が回転していれば（弦に沿った素直な傾き、曲げなし）、
    /// 弦成分が打ち消し合い材端回転（たわみ角）はゼロになる。
    #[test]
    fn beam_end_rotations_matching_chord_cancels() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        // j 端を Y 方向へ 10mm 変位（弦回転 = 10/1000 = 0.01 rad、Z軸=ez まわり）。
        // 両端の節点回転（Z軸まわり）も同じ弦回転角にしておくと、曲率ゼロの
        // 剛体的な傾きになり、たわみ角は両端とも 0 になるはず。
        let chord = 10.0 / 1000.0;
        let d_i = [0.0, 0.0, 0.0, 0.0, 0.0, chord];
        let d_j = [0.0, 10.0, 0.0, 0.0, 0.0, chord];
        let (_, rz_i, _, rz_j) = beam_end_rotations(p_i, p_j, [0.0, 1.0, 0.0], d_i, d_j).unwrap();
        assert!(rz_i.abs() < 1e-9, "rz_i={rz_i}");
        assert!(rz_j.abs() < 1e-9, "rz_j={rz_j}");
    }

    /// 弦は動かず材端だけ回転していれば、その回転がそのままたわみ角になる。
    #[test]
    fn beam_end_rotations_pure_end_rotation() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0; 6];
        let d_j = [0.0, 0.0, 0.0, 0.0, 0.0, 0.02];
        let (_, rz_i, _, rz_j) = beam_end_rotations(p_i, p_j, [0.0, 1.0, 0.0], d_i, d_j).unwrap();
        assert!(rz_i.abs() < 1e-9);
        assert!((rz_j - 0.02).abs() < 1e-9);
    }

    #[test]
    fn zero_length_spring_loop_uses_global_translation_and_force_components() {
        let recording = ThRecording {
            frame_time: vec![0.0],
            node_disp: vec![vec![
                [1.0, 2.0, 3.0, 0.0, 0.0, 0.0],
                [3.0, 6.0, 0.0, 0.0, 0.0, 0.0],
            ]],
            member_forces: vec![vec![Some(MemberForces {
                at: vec![(0.0, [1000.0, 2000.0, -3000.0, 0.0, 0.0, 0.0])],
            })]],
            ..Default::default()
        };
        for (component, expected) in [(0, [2.0, 1000.0]), (1, [4.0, 2000.0]), (2, [-3.0, -3000.0])]
        {
            assert_eq!(
                MemberAxisEndpoints {
                    offsets: [[0.0; 3]; 2],
                    elem_idx: 0,
                    n0: 0,
                    n1: 1,
                    p_i: [0.0; 3],
                    p_j: [0.0; 3],
                    ref_vector: [0.0; 3]
                }
                .axial_point(&recording, component, 0),
                Some(expected)
            );
        }
    }

    #[test]
    fn end_moments_follow_station_order_and_require_both_displacements() {
        let axis = MemberAxisEndpoints {
            offsets: [[0.0; 3]; 2],
            elem_idx: 0,
            n0: 0,
            n1: 1,
            p_i: [0.0; 3],
            p_j: [1000.0, 0.0, 0.0],
            ref_vector: [0.0, 1.0, 0.0],
        };
        let mut rec = ThRecording {
            member_forces: vec![vec![Some(MemberForces {
                at: vec![
                    (1.0, [0.0, 0.0, 0.0, 0.0, 200.0, -300.0]),
                    (0.0, [0.0, 0.0, 0.0, 0.0, 400.0, -500.0]),
                ],
            })]],
            node_disp: vec![vec![[0.0; 6], [0.0, 0.0, 0.0, 0.0, 0.01, -0.02]]],
            ..Default::default()
        };
        assert_eq!(
            axis.flexural_points(&rec, false, 0),
            Some(([0.0, -400.0], [0.01, 200.0]))
        );
        assert_eq!(
            axis.flexural_points(&rec, true, 0),
            Some(([0.0, 500.0], [-0.02, -300.0]))
        );
        rec.node_disp[0].pop();
        assert!(axis.flexural_points(&rec, true, 0).is_none());
        assert!(axis.axial_point(&rec, 0, 0).is_none());
    }

    #[test]
    fn 不正な参照方向の梁端回転は生成しない() {
        assert!(beam_end_rotations(
            [0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [f64::NAN, 0.0, 0.0],
            [0.0; 6],
            [0.0; 6],
        )
        .is_none());
    }
}
