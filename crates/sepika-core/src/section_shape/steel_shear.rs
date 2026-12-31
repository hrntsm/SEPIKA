//! 二軸対称な鋼断面のエネルギー等価せん断面積。断面内の座標は幅、せいの順。
use super::SectionShape;
use std::{cell::RefCell, collections::HashMap, f64::consts::FRAC_PI_4};

pub const STEEL_SHEAR_POISSON: f64 = 0.3;
const CURL: f64 = STEEL_SHEAR_POISSON / (1.0 + STEEL_SHEAR_POISSON);

type Areas = Option<[f64; 2]>;
type Cache = HashMap<(bool, [u64; 5]), Areas>;

impl SectionShape {
    /// 標準ポアソン比で弾性解を確認できる場合の `[Asy, Asz]`（mm²）。
    pub fn elastic_shear_areas_mm2(&self) -> Areas {
        let (is_box, dims) = match *self {
            Self::SteelRoundBar { dia } if dia.is_finite() && dia > 0. => {
                return Some([self.calc_area() * 6. / (7. + CURL * CURL); 2]);
            }
            Self::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                root_r: Some(r),
            } => (false, [height, width, web_thick, flange_thick, r]),
            Self::SteelBox {
                height,
                width,
                thick,
                horizontal_thick,
                corner_r: Some(r),
            } if thick == horizontal_thick && (r == 0. || r > thick) => {
                (true, [height, width, thick, thick, r])
            }
            _ => return None,
        };
        thread_local! { static CACHE: RefCell<Cache> = RefCell::default(); }
        let key = (is_box, dims.map(f64::to_bits));
        CACHE.with_borrow_mut(|cache| {
            if cache.len() >= 256 {
                cache.clear();
            }
            *cache.entry(key).or_insert_with(|| {
                let p = self.rounded_steel_properties().ok()??;
                let [h, b, tw, tf, r] = dims;
                if !is_box && (h <= 2. * (tf + r) || b <= tw + 2. * r) {
                    return None;
                }
                let mut last: Areas = None;
                for n in [3, 6, 10] {
                    let areas = solve(is_box, dims, n, [p.iz, p.iy])?;
                    if let Some(prev) = last {
                        if areas
                            .into_iter()
                            .zip(prev)
                            .all(|(a, b)| a > 0. && a < p.area && (a / b - 1.).abs() < 0.0005)
                        {
                            return Some(areas);
                        }
                    }
                    last = Some(areas);
                }
                None
            })
        })
    }
}

// 第1象限をウェブ下端から上フランジまで、板厚方向の内縁から外縁へ分割する。
fn mesh(is_box: bool, [h, b, tw, tf, r]: [f64; 5], n: usize) -> Vec<[f64; 2]> {
    let (h, b) = (h / 2., b / 2.);
    let (outer, inner) = if is_box { (b, b - tw) } else { (0., tw / 2.) };
    let (cx, cy) = if is_box {
        (b - r.max(tw), h - r.max(tf))
    } else {
        (inner + r, h - tf - r)
    };
    let mut points = Vec::new();
    let steps = 2 * n;
    let mut row = |a: [f64; 2], z: [f64; 2]| {
        for j in 0..=steps {
            let t = j as f64 / steps as f64;
            let t = if r == 0. { t * t } else { t };
            points.push([a[0] + (z[0] - a[0]) * t, a[1] + (z[1] - a[1]) * t]);
        }
    };
    let straight = steps * 4;
    for i in 0..if cy == 0. { 0 } else { straight } {
        let t = 1. - (1. - i as f64 / straight as f64).powi(2);
        row([inner, t * cy], [outer, t * if r == 0. { h } else { cy }]);
    }
    if r > 0. {
        for i in 0..2 * steps {
            let u = i as f64 / steps as f64;
            let (sin, cos) = (u * FRAC_PI_4).sin_cos();
            if is_box {
                let arc = |radius: f64| [cx + radius * cos, cy + radius * sin];
                row(arc(r - tw), arc(r));
            } else {
                let edge = if u <= 1. {
                    [0., cy + (h - cy) * u]
                } else {
                    [cx * (u - 1.), h]
                };
                row([cx - r * cos, cy + r * sin], edge);
            }
        }
    }
    for i in 0..=if is_box && cx == 0. { 0 } else { straight } {
        let t = (i as f64 / straight as f64).powi(2);
        let x = |start: f64| {
            if is_box {
                start * (1. - t)
            } else {
                start + (b - start) * t
            }
        };
        row([x(cx), h - tf], [x(if r == 0. { outer } else { cx }), h]);
    }
    points
}

fn basis(s: f64) -> ([f64; 3], [f64; 3]) {
    (
        [s * (s - 1.) / 2., 1. - s * s, s * (s + 1.) / 2.],
        [s - 0.5, -2. * s, s + 0.5],
    )
}

fn solve(is_box: bool, dims: [f64; 5], n: usize, inertia_mm4: [f64; 2]) -> Areas {
    let p = mesh(is_box, dims, n);
    let stride = 2 * n + 1;
    let band = stride * 2 + 3;
    let mut k = vec![0.; p.len() * band];
    let mut load = vec![[0.; 2]; p.len()];
    let g = (0.6_f64).sqrt();
    let gauss = [(-g, 5. / 9.), (0., 8. / 9.), (g, 5. / 9.)];
    for i in (0..p.len() / stride - 1).step_by(2) {
        for j in (0..stride - 1).step_by(2) {
            let ids: [usize; 9] = std::array::from_fn(|l| (i + l / 3) * stride + j + l % 3);
            for (s, ws) in gauss {
                let (a, da) = basis(s);
                for (t, wt) in gauss {
                    let (b, db) = basis(t);
                    let mut x = [0.; 2];
                    let mut ds = [0.; 2];
                    let mut dt = [0.; 2];
                    let mut grad = [[0.; 2]; 9];
                    let mut phi = [0.; 9];
                    for (l, &id) in ids.iter().enumerate() {
                        let (m, q) = (l / 3, l % 3);
                        phi[l] = a[m] * b[q];
                        grad[l] = [da[m] * b[q], a[m] * db[q]];
                        for d in 0..2 {
                            x[d] += p[id][d] * phi[l];
                            ds[d] += p[id][d] * grad[l][0];
                            dt[d] += p[id][d] * grad[l][1];
                        }
                    }
                    let jac = ds[0] * dt[1] - ds[1] * dt[0];
                    if (if is_box { -jac } else { jac }) <= 0. {
                        return None;
                    }
                    let weight = jac.abs() * ws * wt;
                    for (l, &id) in ids.iter().enumerate() {
                        let [u, v] = grad[l];
                        grad[l] = [(u * dt[1] - v * ds[1]) / jac, (v * ds[0] - u * dt[0]) / jac];
                        for (f, coord) in load[id].iter_mut().zip(x) {
                            *f += weight * phi[l] * coord;
                        }
                        for m in 0..=l {
                            k[ids[m] * band + id - ids[m]] +=
                                weight * (grad[l][0] * grad[m][0] + grad[l][1] * grad[m][1]);
                        }
                    }
                }
            }
        }
    }
    let mut areas = [0.; 2];
    for d in 0..2 {
        // 勾配場と回転場は直交する。回転場のポテンシャルは自由面で 0。
        let work = |axis: usize, rot: bool| {
            let rhs: Vec<_> = p
                .iter()
                .enumerate()
                .map(|(i, x)| {
                    let free_surface = i % stride == 0
                        || (i % stride == stride - 1
                            && (is_box || x[0] > 0. || x[1] == dims[0] / 2.))
                        || (!is_box && i >= p.len() - stride);
                    if x[axis] == 0. || (rot && free_surface) {
                        None
                    } else {
                        Some(load[i][axis])
                    }
                })
                .collect();
            compliance(k.clone(), band, rhs)
        };
        let energy = work(d, false)? + CURL * CURL * work(1 - d, true)?;
        areas[d] = inertia_mm4[d].powi(2) / (4. * energy);
    }
    Some(areas)
}

// 上三角帯のみ保持し、対称消去で fᵀK⁻¹f を得る。固定した自由度は消去に含めない。
fn compliance(mut k: Vec<f64>, band: usize, mut rhs: Vec<Option<f64>>) -> Option<f64> {
    let mut work = 0.;
    for i in 0..rhs.len() {
        let Some(f) = rhs[i] else { continue };
        let (row, tail) = k[i * band..].split_at_mut(band);
        if row[0] <= 0. || !row[0].is_finite() {
            return None;
        }
        work += f * f / row[0];
        let end = band.min(rhs.len() - i);
        for j in 1..end {
            let Some(g) = rhs[i + j].as_mut() else {
                continue;
            };
            let scale = row[j] / row[0];
            if scale == 0. {
                continue;
            }
            *g -= scale * f;
            for (v, u) in tail[(j - 1) * band..].iter_mut().zip(&row[j..end]) {
                *v -= scale * u;
            }
        }
    }
    Some(work)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solid_and_annular_circle_match_elastic_solutions() {
        let solid = SectionShape::SteelRoundBar { dia: 40. };
        let ring = SectionShape::SteelBox {
            height: 300.,
            width: 300.,
            thick: 12.,
            horizontal_thick: 12.,
            corner_r: Some(150.),
        };
        for (shape, expected, tol) in [(solid, 1068.9848828, 1e-7), (ring, 5444.20325, 0.1)] {
            for a in shape.elastic_shear_areas_mm2().unwrap() {
                assert!((a - expected).abs() < tol, "{a}");
            }
        }
    }

    #[test]
    fn rounded_girder_and_column_match_boundary_element_analysis() {
        let h = SectionShape::SteelH {
            height: 400.,
            width: 200.,
            web_thick: 8.,
            flange_thick: 13.,
            root_r: Some(13.),
        };
        let square = SectionShape::SteelBox {
            height: 300.,
            width: 300.,
            thick: 12.,
            horizontal_thick: 12.,
            corner_r: Some(30.),
        };
        let [weak, strong] = h.elastic_shear_areas_mm2().unwrap();
        assert!((weak - 4554.39).abs() < 0.6 && (strong - 3087.20).abs() < 0.2);
        let [a, b] = square.elastic_shear_areas_mm2().unwrap();
        assert!((a - 5855.16).abs() < 0.1 && (a - b).abs() < 1e-5);
    }
}
