use super::FiberBeam;
use crate::behavior::SteelFiberEnd;

#[derive(Default)]
struct SectionIndex {
    area_mm2: f64,
    axial: f64,
    weights: [f64; 2],
    moments: [f64; 2],
}

impl SectionIndex {
    fn add(&mut self, eps0: f64, bending: [f64; 2], area_mm2: f64, fy_mpa: f64, eps_y: f64) {
        let signed_ratio = (eps0 + bending[0] + bending[1]) / eps_y;
        self.area_mm2 += area_mm2;
        self.axial += area_mm2 * signed_ratio;
        for (axis, strain) in bending.into_iter().enumerate() {
            let w = fy_mpa * area_mm2 * (eps0 + strain).abs();
            self.weights[axis] += w;
            self.moments[axis] += w * signed_ratio.abs();
        }
    }

    fn indices(&self) -> ([f64; 2], f64) {
        let jm = [0, 1].map(|i| {
            if self.weights[i] > 0.0 {
                self.moments[i] / self.weights[i]
            } else {
                0.0
            }
        });
        (jm, self.axial / self.area_mm2)
    }
}

impl FiberBeam {
    pub(super) fn steel_indices(&self) -> Option<[SteelFiberEnd; 2]> {
        let mut ends = [SteelFiberEnd::default(); 2];
        for (gi, (gp, station)) in self
            .gauss_points
            .iter()
            .zip(&self.hinge.stations)
            .enumerate()
        {
            let row = 3 * gi;
            let [eps0, ky, kz] = std::array::from_fn(|i| self.hinge.trial_eta[row + i]);
            let mut section = SectionIndex::default();
            for (f, mat) in gp.section.fibers.iter().zip(&gp.mats) {
                if f.material != 2 || mat.reference_strain() <= 0.0 || mat.reference_stress() <= 0.0
                {
                    return None;
                }
                section.add(
                    eps0,
                    [ky * f.z, -kz * f.y],
                    f.area,
                    mat.reference_stress(),
                    mat.reference_strain(),
                );
            }
            if section.area_mm2 <= 0.0 {
                return None;
            }
            let (jm, jn) = section.indices();
            let end = &mut ends[station.end];
            if jn.abs() > end.jn.abs() {
                end.jn = jn;
            }
            for (axis, value) in jm.into_iter().enumerate() {
                if !station.active[axis + 1] {
                    continue;
                }
                let k = row + 1 + axis;
                let rotation = self.hinge.trial_plastic[k];
                end.rotation_rad[axis] += rotation;
                end.increment_rad[axis] += rotation - self.hinge.committed_plastic[k];
                // 軸伸縮だけで曲げ塑性化を記録しない。別の積分点の回転とも組み合わせない。
                if rotation.abs() > 1e-12 {
                    end.jm[axis] = end.jm[axis].max(value);
                }
            }
        }
        Some(ends)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn symmetric_pure_bending_does_not_cancel_or_yield_axially() {
        let mut index = SectionIndex::default();
        for sign in [-1., 1.] {
            index.add(0., [sign * 0.002, 0.], 10., 400., 0.002);
        }
        assert_eq!(index.indices(), ([1., 0.], 0.));
    }
    #[test]
    fn biaxial_strain_changes_the_weighted_yield_ratio() {
        let mut index = SectionIndex::default();
        for y in [-1., 1.] {
            for z in [-1., 1.] {
                index.add(0.001, [0.002 * y, 0.001 * z], 10., 400., 0.002);
            }
        }
        let (jm, jn) = index.indices();
        // 四隅のひずみ比は -1, 0, 1, 2。重みは一方向が 1:1:3:3、他方が 0:2:0:2。
        assert_eq!(jm, [1.25, 1.]);
        assert_eq!(jn, 0.5);
    }
}
