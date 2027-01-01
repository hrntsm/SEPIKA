//! 梁の端部変位から表示用の変位を補間する。
use crate::transform::LocalFrame;
use sepika_core::geom::vec3::dist;

/// 軸方向は線形、曲げは Euler–Bernoulli 梁の Hermite 3 次補間を用いる。
/// せん断変形を含む要素の解析応答の復元には使用しない。
pub struct BeamDeflection {
    /// 要素ローカル系（`rot` 行 = ex, ey, ez）。
    frame: LocalFrame,
    /// 部材長。
    l: f64,
    /// 未変形材軸の始点・終点（グローバル）。
    p_i: [f64; 3],
    p_j: [f64; 3],
    /// i 端のローカル端部変位 `[ux, uy, uz, ry, rz]`。
    ui: [f64; 5],
    /// j 端のローカル端部変位 `[ux, uy, uz, ry, rz]`。
    uj: [f64; 5],
}

impl BeamDeflection {
    /// 端点座標 \[mm\] と全体座標系の端部変位 [mm, rad] から構成する。局所軸が定まらない場合は `None`。
    pub fn new(
        p_i: [f64; 3],
        p_j: [f64; 3],
        d_i: [f64; 6],
        d_j: [f64; 6],
        ref_vector: [f64; 3],
    ) -> Option<Self> {
        let l = dist(p_i, p_j);
        let frame = LocalFrame::from_nodes(p_i, p_j, ref_vector).ok()?;
        let g = [
            d_i[0], d_i[1], d_i[2], d_i[3], d_i[4], d_i[5], d_j[0], d_j[1], d_j[2], d_j[3], d_j[4],
            d_j[5],
        ];
        let u = frame.rotate_to_local(&g);
        Some(Self {
            frame,
            l,
            p_i,
            p_j,
            ui: [u[0], u[1], u[2], u[4], u[5]],
            uj: [u[6], u[7], u[8], u[10], u[11]],
        })
    }

    /// 材軸比 ξ∈\[0,1\] での全体座標系の並進変位 \[mm\] を無倍率で返す。
    pub fn disp_at(&self, xi: f64) -> [f64; 3] {
        let l = self.l;
        let n1 = 1.0 - 3.0 * xi * xi + 2.0 * xi * xi * xi;
        let n2 = l * (xi - 2.0 * xi * xi + xi * xi * xi);
        let n3 = 3.0 * xi * xi - 2.0 * xi * xi * xi;
        let n4 = l * (-xi * xi + xi * xi * xi);
        let [uxi, uyi, uzi, ryi, rzi] = self.ui;
        let [uxj, uyj, uzj, ryj, rzj] = self.uj;
        let ux = (1.0 - xi) * uxi + xi * uxj;
        let uy = n1 * uyi + n2 * rzi + n3 * uyj + n4 * rzj;
        let uz = n1 * uzi - n2 * ryi + n3 * uzj - n4 * ryj;
        let r = &self.frame.rot;
        [
            r[0][0] * ux + r[1][0] * uy + r[2][0] * uz,
            r[0][1] * ux + r[1][1] * uy + r[2][1] * uz,
            r[0][2] * ux + r[1][2] * uy + r[2][2] * uz,
        ]
    }

    /// 材軸比 ξ∈\[0,1\] での座標に表示倍率を掛けた変位を加えて返す \[mm\]。
    pub fn point_at(&self, xi: f64, scale: f64) -> [f64; 3] {
        let dg = self.disp_at(xi);
        [
            self.p_i[0] + (self.p_j[0] - self.p_i[0]) * xi + dg[0] * scale,
            self.p_i[1] + (self.p_j[1] - self.p_i[1]) * xi + dg[1] * scale,
            self.p_i[2] + (self.p_j[2] - self.p_i[2]) * xi + dg[2] * scale,
        ]
    }

    /// 変形後の座標 \[mm\] を両端を含め等分して返す。分割数が 0 なら両端のみ。
    pub fn polyline(&self, scale: f64, segments: usize) -> Vec<[f64; 3]> {
        let seg = segments.max(1);
        (0..=seg)
            .map(|k| self.point_at(k as f64 / seg as f64, scale))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 変形曲線の端部は節点変位に一致する() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0, 1.0, 0.0, 0.0, 0.0, 0.001];
        let d_j = [2.0, 3.0, 0.0, 0.0, 0.0, -0.002];
        let scale = 2.0;
        let poly = BeamDeflection::new(p_i, p_j, d_i, d_j, [0.0, 0.0, 1.0])
            .unwrap()
            .polyline(scale, 12);
        assert_eq!(poly.len(), 13);
        for k in 0..3 {
            assert!(
                (poly[0][k] - (p_i[k] + scale * d_i[k])).abs() < 1e-6,
                "i端 axis{k}: {}",
                poly[0][k]
            );
            assert!(
                (poly[12][k] - (p_j[k] + scale * d_j[k])).abs() < 1e-6,
                "j端 axis{k}: {}",
                poly[12][k]
            );
        }
    }

    #[test]
    fn 不正な参照方向の梁曲線は生成しない() {
        assert!(BeamDeflection::new(
            [0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [0.0; 6],
            [0.0; 6],
            [f64::NAN, 0.0, 0.0],
        )
        .is_none());
    }

    #[test]
    fn 端部回転で中央がたわむ() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0, 0.0, 0.0, 0.0, 0.0, 0.01];
        let d_j = [0.0, 0.0, 0.0, 0.0, 0.0, -0.01];
        let poly = BeamDeflection::new(p_i, p_j, d_i, d_j, [0.0, 1.0, 0.0])
            .unwrap()
            .polyline(1.0, 12);
        let mid = poly[6];
        assert!((mid[0] - 500.0).abs() < 1e-6, "中央 x={}", mid[0]);
        assert!(
            mid[1].abs() > 1.0,
            "中央のたわみが小さすぎる: dy={}",
            mid[1]
        );
        assert!(poly[0][1].abs() < 1e-9 && poly[12][1].abs() < 1e-9);
    }

    #[test]
    fn 梁変形後曲線の端点は節点変位に一致し中央は弦から外れる() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [6000.0, 0.0, 0.0];
        let d_i = [0.0, 0.0, 0.0, 0.0, 0.0, 0.01];
        let d_j = [0.0, 0.0, 0.0, 0.0, 0.0, -0.01];
        let scale = 2.0;
        let bd = BeamDeflection::new(p_i, p_j, d_i, d_j, [0.0, 0.0, 1.0]).unwrap();
        let a = bd.point_at(0.0, scale);
        let b = bd.point_at(1.0, scale);
        for k in 0..3 {
            assert!(
                (a[k] - (p_i[k] + scale * d_i[k])).abs() < 1e-6,
                "端点i k={k}"
            );
            assert!(
                (b[k] - (p_j[k] + scale * d_j[k])).abs() < 1e-6,
                "端点j k={k}"
            );
        }
        let mid = bd.point_at(0.5, scale);
        let chord_mid = [
            (a[0] + b[0]) * 0.5,
            (a[1] + b[1]) * 0.5,
            (a[2] + b[2]) * 0.5,
        ];
        let dev = ((mid[0] - chord_mid[0]).powi(2)
            + (mid[1] - chord_mid[1]).powi(2)
            + (mid[2] - chord_mid[2]).powi(2))
        .sqrt();
        assert!((dev - 30.0).abs() < 1e-9, "中央の変位 [mm] = {dev}");
    }
}
