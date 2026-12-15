use crate::behavior::LocalMat;
use sepika_core::ids::NodeId;
use sepika_core::model::{ElementData, Model};

/// 2節点線材の材端幾何。梁用途では実材軸端を用い、不足・不正を拒否する。
/// その他の既存要素で節点IDが範囲外なら原点を用いる。
#[derive(Clone, Copy, Debug)]
pub(crate) struct EndGeometry {
    /// 両端の節点 ID（i 端, j 端）。
    pub(crate) nodes: [NodeId; 2],
    /// 両端の材端座標 \[mm\]（i 端, j 端）。
    pub(crate) coords: [[f64; 3]; 2],
    /// 初期材軸長\[mm\]。
    pub(crate) length: f64,
}

impl EndGeometry {
    /// 要素データとモデルから端部幾何を求める。
    pub(crate) fn of_element(data: &ElementData, model: &Model) -> Self {
        Self::try_of_element(data, model).unwrap_or_else(|reason| panic!("{reason}"))
    }

    pub(crate) fn try_of_element(data: &ElementData, model: &Model) -> Result<Self, String> {
        let resolved = model.primary_frame_axis_ends(data)?;
        let nodes = [data.nodes[0], data.nodes[1]];
        let coords = resolved.unwrap_or_else(|| {
            nodes.map(|n| {
                model
                    .nodes
                    .get(n.index())
                    .map(|node| node.coord)
                    .unwrap_or([0.0; 3])
            })
        });
        Ok(Self {
            nodes,
            coords,
            length: sepika_core::geom::vec3::dist(coords[0], coords[1]),
        })
    }

    /// i 端から j 端へ向かう局所座標系。
    pub(crate) fn local_frame(&self, ref_vec: [f64; 3]) -> Result<LocalFrame, &'static str> {
        LocalFrame::from_nodes(self.coords[0], self.coords[1], ref_vec)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LocalFrame {
    pub rot: [[f64; 3]; 3],
}

impl LocalFrame {
    /// 局所 x は i→j、局所 y は断面参照方向の直交成分、局所 z は右手系とする。
    /// 有限な零・平行参照方向は全体 X/Y で補い、非有限・基底不能は理由付きエラーを返す。
    pub fn from_nodes(
        p_i: [f64; 3],
        p_j: [f64; 3],
        ref_vec: [f64; 3],
    ) -> Result<Self, &'static str> {
        sepika_core::geom::vec3::local_frame_axes(p_i, p_j, ref_vec).map(|rot| Self { rot })
    }

    fn make_r12(&self) -> Vec<f64> {
        let n = 12;
        let mut r = vec![0.0; n * n];
        for b in 0..4 {
            let base = b * 3;
            for i in 0..3 {
                for j in 0..3 {
                    r[(base + i) * n + (base + j)] = self.rot[i][j];
                }
            }
        }
        r
    }

    fn make_r12_transpose(&self) -> Vec<f64> {
        let n = 12;
        let mut rt = vec![0.0; n * n];
        for b in 0..4 {
            let base = b * 3;
            for i in 0..3 {
                for j in 0..3 {
                    rt[(base + i) * n + (base + j)] = self.rot[j][i];
                }
            }
        }
        rt
    }

    pub fn to_global(&self, k_local: &LocalMat) -> LocalMat {
        let n = 12;
        let rt = self.make_r12_transpose();
        let r = self.make_r12();
        let mut tmp = vec![0.0; n * n];
        for i in 0..n {
            for j in 0..n {
                let mut s = 0.0;
                for k in 0..n {
                    s += k_local.get(i, k) * r[k * n + j];
                }
                tmp[i * n + j] = s;
            }
        }
        let mut kg = LocalMat::zeros(n);
        for i in 0..n {
            for j in 0..n {
                let mut s = 0.0;
                for k in 0..n {
                    s += rt[i * n + k] * tmp[k * n + j];
                }
                kg.set(i, j, s);
            }
        }
        kg
    }

    pub fn to_local(&self, k_global: &LocalMat) -> LocalMat {
        let r = self.make_r12();
        let rt = self.make_r12_transpose();
        let mut tmp = vec![0.0; 144];
        for i in 0..12 {
            for j in 0..12 {
                for k in 0..12 {
                    tmp[i * 12 + j] += r[i * 12 + k] * k_global.get(k, j);
                }
            }
        }
        let mut local = LocalMat::zeros(12);
        for i in 0..12 {
            for j in 0..12 {
                let value = (0..12).map(|k| tmp[i * 12 + k] * rt[k * 12 + j]).sum();
                local.set(i, j, value);
            }
        }
        local
    }

    pub fn rotate_to_global(&self, v_local: &[f64; 12]) -> [f64; 12] {
        let rt = self.make_r12_transpose();
        let mut vg = [0.0; 12];
        for i in 0..12 {
            let mut s = 0.0;
            for j in 0..12 {
                s += rt[i * 12 + j] * v_local[j];
            }
            vg[i] = s;
        }
        vg
    }

    pub fn rotate_to_local(&self, v_global: &[f64; 12]) -> [f64; 12] {
        let r = self.make_r12();
        let mut vl = [0.0; 12];
        for i in 0..12 {
            let mut s = 0.0;
            for j in 0..12 {
                s += r[i * 12 + j] * v_global[j];
            }
            vl[i] = s;
        }
        vl
    }

    /// 全体座標系の要素変位から、局所座標系の材端力 `f_local = K_local·(R·u)` を返す。
    ///
    /// `u_elem` が 12 成分に満たない場合は `None`。
    pub(crate) fn local_end_forces(&self, k_local: &LocalMat, u_elem: &[f64]) -> Option<[f64; 12]> {
        Some(self.local_end_forces_12(k_local, u_elem.first_chunk()?))
    }

    pub(crate) fn local_end_forces_12(&self, k_local: &LocalMat, u_elem: &[f64; 12]) -> [f64; 12] {
        let u_local = self.rotate_to_local(u_elem);
        let mut f_local = [0.0; 12];
        for (i, fi) in f_local.iter_mut().enumerate() {
            let mut s = 0.0;
            for (j, &uj) in u_local.iter().enumerate() {
                s += k_local.get(i, j) * uj;
            }
            *fi = s;
        }
        f_local
    }
}

/// 先頭12自由度に元行列を配置した `out` に、偏心または仕口パネルによる剛性・質量の連成項を加える。
/// `coupling` は変位変換の追加成分 `(内側の行, 要素側の列, 係数)`。
pub(crate) fn add_offset_matrix_terms(
    original: &LocalMat,
    out: &mut LocalMat,
    coupling: &[(usize, usize, f64)],
) {
    for &(row, col, coefficient) in coupling {
        for i in 0..12 {
            out.set(i, col, out.get(i, col) + original.get(i, row) * coefficient);
            out.set(col, i, out.get(col, i) + coefficient * original.get(row, i));
        }
    }
    for &(row_i, col_i, coefficient_i) in coupling {
        for &(row_j, col_j, coefficient_j) in coupling {
            let term = coefficient_i * original.get(row_i, row_j) * coefficient_j;
            out.set(col_i, col_j, out.get(col_i, col_j) + term);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::LocalFrame;

    #[test]
    fn local_frame_rotates_member_load_and_force_components_with_reversed_and_rotated_axes() {
        let i = [0.0; 3];
        let j = [0.0, 0.0, 3000.0];
        let frame = LocalFrame::from_nodes(i, j, [1.0, 0.0, 0.0]).unwrap();
        let mut global = [0.0; 12];
        global[0..3].copy_from_slice(&[2.0, 3.0, 5.0]);
        global[6..9].copy_from_slice(&[-7.0, 11.0, 13.0]);
        let local = frame.rotate_to_local(&global);
        assert_eq!(&local[0..3], &[5.0, 2.0, 3.0]);
        assert_eq!(&local[6..9], &[13.0, -7.0, 11.0]);
        assert_eq!(frame.rotate_to_global(&local), global);

        let reversed = LocalFrame::from_nodes(j, i, [1.0, 0.0, 0.0]).unwrap();
        assert_eq!(&reversed.rotate_to_local(&global)[0..3], &[-5.0, 2.0, -3.0]);
        let rotated = LocalFrame::from_nodes(i, j, [0.0, 1.0, 0.0]).unwrap();
        assert_eq!(&rotated.rotate_to_local(&global)[0..3], &[5.0, 3.0, -2.0]);
    }

    #[test]
    fn local_frame_rejects_invalid_reference_before_load_or_force_rotation() {
        for component in 0..3 {
            for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let mut reference = [1.0, 0.0, 0.0];
                reference[component] = value;
                assert_eq!(
                    LocalFrame::from_nodes([0.0; 3], [0.0, 0.0, 3000.0], reference).unwrap_err(),
                    "断面参照方向に非有限値があります"
                );
            }
        }
    }
}
