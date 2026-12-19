use super::{resolve, Comp, LoadedFrameSection};
use sepika_core::model::MemberLoadKind;

/// 断面力を三次 Bernstein 形式で保持する。制御値の範囲は区間内の断面力を包含する。
pub(in crate::frame) struct ShearSpan([[f64; 6]; 4]);

impl ShearSpan {
    pub(in crate::frame) fn bounds(&self) -> ([f64; 2], [f64; 2], [[f64; 2]; 2]) {
        let max_abs = |i: usize| {
            self.0
                .iter()
                .map(|point| point[i].abs())
                .fold(0.0, f64::max)
        };
        let bounds = |i: usize| {
            self.0
                .iter()
                .map(|point| point[i])
                .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], value| {
                    [lo.min(value), hi.max(value)]
                })
        };
        let [axial_lo, axial_hi] = bounds(0);
        (
            [max_abs(1), max_abs(2)],
            [-axial_hi, -axial_lo],
            [bounds(5), bounds(4)],
        )
    }

    pub(in crate::frame) fn bisect(&self) -> [Self; 2] {
        let [a, b, c, d] = self.0;
        let mid = |x: [f64; 6], y: [f64; 6]| std::array::from_fn(|i| x[i].midpoint(y[i]));
        let [e, f, g] = [mid(a, b), mid(b, c), mid(c, d)];
        let [h, i] = [mid(e, f), mid(f, g)];
        let m = mid(h, i);
        [Self([a, e, h, m]), Self([m, i, g, d])]
    }
}

impl LoadedFrameSection {
    /// 可撓面と同じ計算用座標の集中荷重 [N]。局所軸、i/j端の順。合計を有限値で表せなければ理由を返す。
    pub(in crate::frame) fn flex_face_point_loads(&self) -> [Result<[f64; 3], String>; 2] {
        [0, 1].map(|end| {
            let [y, z] = self.map.arms_mm.map(|arm| {
                if end == 0 {
                    arm[0]
                } else {
                    self.map.length_mm - arm[1]
                }
            });
            let axial = if self.map.arms_mm[0] == self.map.arms_mm[1] {
                y
            } else if end == 0 {
                0.
            } else {
                self.map.length_mm
            };
            let faces = [axial, y, z];
            let mut force = [0.0; 3];
            for load in &self.map.loads {
                let MemberLoadKind::Point { a, p } = load.kind else {
                    continue;
                };
                if p == 0.0 {
                    continue;
                }
                for (i, comp) in resolve(load, &self.map.frame).into_iter().enumerate() {
                    if let Some(Comp::Point { p, .. }) = comp {
                        if a == faces[i] {
                            force[i] += p;
                        }
                    }
                }
            }
            if force.into_iter().all(f64::is_finite) {
                Ok(force)
            } else {
                Err("可撓面の集中荷重の合計が非有限です".into())
            }
        })
    }

    /// 荷重端・方向別の可撓端・配筋切替位置で分割した各区間の中点 [mm] と断面力。
    pub(in crate::frame) fn flex_shear_spans(
        &self,
        boundaries_mm: Option<[f64; 2]>,
    ) -> Result<Vec<(f64, ShearSpan)>, String> {
        let ranges = self.map.arms_mm.map(|[i, j]| [i, self.map.length_mm - j]);
        let left = ranges[0][0].min(ranges[1][0]);
        let right = ranges[0][1].max(ranges[1][1]);
        let mut breaks: Vec<_> = ranges.into_iter().flatten().collect();
        if let Some(boundaries) = boundaries_mm {
            breaks.extend(boundaries.into_iter().filter(|&x| left < x && x < right));
        }
        for load in &self.map.loads {
            let edges = match load.kind {
                MemberLoadKind::Point { a, .. } => [a, a],
                MemberLoadKind::Distributed { a, b, .. } => [a, b],
            };
            breaks.extend(edges.into_iter().filter(|&x| left < x && x < right));
        }
        breaks.sort_by(f64::total_cmp);
        breaks.dedup();
        breaks
            .windows(2)
            .filter(|ab| ranges.iter().any(|[i, j]| ab[0] >= *i && ab[1] <= *j))
            .map(|range| {
                let a = range[0];
                let b = range[1];
                let mid = a.midpoint(b);
                if !(a < mid && mid < b) {
                    return Err("可撓区間の近接した荷重境界を丸め誤差から区別できません".into());
                }
                let mut start = self.at_mm(a)?;
                for load in &self.map.loads {
                    if !matches!(load.kind, MemberLoadKind::Point { a: x, .. } if x == a) {
                        continue;
                    }
                    for (i, comp) in resolve(load, &self.map.frame).into_iter().enumerate() {
                        if let Some(Comp::Point { p, .. }) = comp {
                            start[i] += if i == 0 { -p } else { p };
                        }
                    }
                }
                let end = self.at_mm(b)?;
                let half = self.at_mm(mid)?;
                let length_mm = b - a;
                let mut control = [
                    start,
                    std::array::from_fn(|i| match i {
                        4 => start[4] - length_mm * start[2] / 3.0,
                        5 => start[5] + length_mm * start[1] / 3.0,
                        _ => (4.0 * half[i] - end[i]) / 3.0,
                    }),
                    std::array::from_fn(|i| match i {
                        4 => end[4] + length_mm * end[2] / 3.0,
                        5 => end[5] - length_mm * end[1] / 3.0,
                        _ => (4.0 * half[i] - start[i]) / 3.0,
                    }),
                    end,
                ];
                for (axis, [i, j]) in ranges.into_iter().enumerate() {
                    if a < i || b > j {
                        for point in &mut control {
                            point[1 + axis] = 0.;
                            point[5 - axis] = 0.;
                        }
                    }
                }
                if !control.iter().flatten().all(|v| v.is_finite()) {
                    return Err("可撓区間のせん断応答を有限値として確認できません".into());
                }
                Ok((mid, ShearSpan(control)))
            })
            .collect()
    }
}
