use super::{distributed_intensity, resolve, Comp, LoadedFrameSection, MemberLoadKind};
use crate::transform::LocalFrame;

/// 実材軸の区間 \[mm\] と、区間内の N・Qy・Qz \[N\] の2次係数（区間座標 0〜1 の昇べき順）。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct FrameForceInterval {
    pub range_mm: [f64; 2],
    pub coefficients_n: [[f64; 3]; 3],
    /// 区間始端の内側の Mz、My [N·mm]。
    #[serde(default)]
    pub start_moment_nmm: Option<[f64; 2]>,
}

/// 実材軸の範囲内における断面力の区分多項式。軸力も同じ切断面の符号規約を使う。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct FrameForceProfile {
    pub intervals: Vec<FrameForceInterval>,
}

/// 各断面力の最小・最大と、それを生じる実材軸i端からの距離 \[mm\]。
pub struct FrameForceExtrema {
    pub values: [[f64; 2]; 6],
    pub positions_mm: [[f64; 2]; 6],
}

/// 指定範囲の内側だけで断面力を回復できない理由。
#[derive(Debug)]
pub enum InnerSectionForceError {
    PointLoadSideUnconfirmed,
    Unavailable(String),
}

impl LoadedFrameSection {
    /// 部材荷重の境界と各成分の極値位置を含む断面力 [N, N·mm] を i 端からの距離 \[mm\] 順に返す。
    /// 区間の内側を採り、集中荷重点では同一位置に i 端側・j 端側の順で記録する。
    pub fn section_force_samples_mm(
        &self,
        divisions: usize,
    ) -> Result<Vec<(f64, [f64; 6])>, String> {
        let length_mm = self.length_mm();
        let (profile, starts) = self.section_force_profile_mm([0., length_mm], length_mm)?;
        let extrema = self.section_force_extrema(&profile, &starts, false, None)?;
        let mut samples = Vec::new();
        for (interval, start) in profile.intervals.iter().zip(starts) {
            let [a, b] = interval.range_mm;
            if samples.last() != Some(&(a, start)) {
                samples.push((a, start));
            }
            if interval
                .coefficients_n
                .iter()
                .any(|[_, l, q]| *l != 0. || *q != 0.)
            {
                let mut positions = (1..divisions)
                    .map(|i| a + (b - a) * (i as f64 / divisions as f64))
                    .chain(extrema.positions_mm.into_iter().flatten())
                    .filter(|&x| a < x && x < b)
                    .collect::<Vec<_>>();
                positions.sort_by(f64::total_cmp);
                positions.dedup();
                for x in positions {
                    samples.push((x, self.at_mm(x)?));
                }
            }
            samples.push((b, self.at_mm(b)?));
        }
        Ok(samples)
    }

    /// 実材軸i端からの指定区間 \[mm\] の内側に、相殺前の非零横方向部材荷重が作用するかを返す。
    pub fn has_transverse_member_load_on_interval(&self, interval_mm: [f64; 2]) -> bool {
        let [_, y, z] = self.interior_load_components(interval_mm);
        y || z
    }

    /// 開区間内で相殺前に作用する部材荷重の有無を局所 x、y、z 順に返す。
    pub(crate) fn interior_load_components(&self, [lo, hi]: [f64; 2]) -> [bool; 3] {
        let mut active = [false; 3];
        for load in &self.map.loads {
            for (axis, component) in resolve(load, self.frame()).into_iter().enumerate() {
                active[axis] |= match component {
                    Some(Comp::Point { a, p }) => lo < a && a < hi && p != 0.0,
                    Some(Comp::Dist { a, b, w1, w2 }) => {
                        a < b && a < hi && lo < b && (w1 != 0.0 || w2 != 0.0)
                    }
                    None => false,
                };
            }
        }
        active
    }

    /// 実材軸の全長で一定と確認した局所 y・z のせん断力 \[N\]。i 端側の切断規約を用いる。
    pub fn constant_section_shear_n(&self) -> [Option<f64>; 2] {
        if self.verify_load_projections().is_err() {
            return [None; 2];
        }
        std::array::from_fn(|axis| {
            let component = axis + 1;
            let varies =
                self.map
                    .loads
                    .iter()
                    .any(|load| match resolve(load, self.frame())[component] {
                        Some(Comp::Point { p, .. }) => p != 0.0,
                        Some(Comp::Dist { w1, w2, .. }) => w1 != 0.0 || w2 != 0.0,
                        None => false,
                    });
            let i = self.node_force_local[component];
            let j = -self.node_force_local[6 + component];
            let magnitude = i.abs().max(j.abs());
            (!varies
                && i.is_finite()
                && j.is_finite()
                && (i - j).abs() <= 64.0 * f64::EPSILON * magnitude)
                .then_some(if i.abs() >= j.abs() { i } else { j })
        })
    }

    /// 部材荷重を回復する全長軸の局所基底。
    pub fn frame(&self) -> &LocalFrame {
        self.map.frame()
    }

    /// 計算に採用した部材荷重の方向成分について、非零の強度がゼロに丸められたらエラー。
    pub fn verify_load_projections(&self) -> Result<(), String> {
        for load in &self.map.loads {
            let specified = match load.kind {
                MemberLoadKind::Point { p, .. } => [p, 0.0],
                MemberLoadKind::Distributed { w1, w2, .. } => [w1, w2],
            };
            if specified == [0.0; 2] {
                continue;
            }
            for comp in resolve(load, self.frame()).into_iter().flatten() {
                let recovered = match comp {
                    Comp::Point { p, .. } => [p, 0.0],
                    Comp::Dist { w1, w2, .. } => [w1, w2],
                };
                if specified
                    .into_iter()
                    .zip(recovered)
                    .any(|(input, output)| input != 0.0 && output == 0.0)
                {
                    return Err(
                        "部材荷重の局所軸成分が回復時に保持されることを確認できません".into(),
                    );
                }
            }
        }
        Ok(())
    }

    /// 実材軸i端からの距離と実材軸長 \[mm\] を使い、区間のN・Qy・Qz \[N\] と各区間始端の内側断面力 [N, N·mm] を返す。
    /// 集中荷重点の左右の値はそれぞれの区間の端点に対応する。
    pub fn section_force_profile_mm(
        &self,
        [lo, hi]: [f64; 2],
        length_mm: f64,
    ) -> Result<(FrameForceProfile, Vec<[f64; 6]>), String> {
        let stored_mm = self.map.length_mm();
        let tol_mm = 32.0 * f64::EPSILON * stored_mm.max(1.0);
        if !length_mm.is_finite()
            || (stored_mm - length_mm).abs() > tol_mm
            || !(0.0 <= lo && lo < hi && hi <= length_mm)
        {
            return Err("実材軸長または断面力の評価区間が部材荷重応答の全長と一致しません".into());
        }
        let hi = if hi == length_mm { stored_mm } else { hi };
        if !(lo < hi && hi <= stored_mm) {
            return Err("断面力の評価区間が部材荷重応答の全長区間外です".into());
        }
        self.verify_load_projections()?;

        let mut breaks = vec![lo, hi];
        breaks.extend(
            self.moment_jumps
                .iter()
                .map(|j| j.x_mm)
                .filter(|&x| lo < x && x < hi),
        );
        let mut distributed = [vec![], vec![], vec![]];
        for load in &self.map.loads {
            let edges = match load.kind {
                MemberLoadKind::Point { a, p } if p != 0.0 => [a, a],
                MemberLoadKind::Distributed { a, b, w1, w2 } if w1 != 0.0 || w2 != 0.0 => {
                    for (spans, comp) in distributed.iter_mut().zip(resolve(load, self.frame())) {
                        if let Some(Comp::Dist { a, b, w1, w2 }) = comp {
                            spans.push((a, b, w1, w2));
                        }
                    }
                    [a, b]
                }
                _ => continue,
            };
            breaks.extend(edges.into_iter().filter(|&x| lo < x && x < hi));
        }
        breaks.sort_by(f64::total_cmp);
        breaks.dedup();
        let mut intervals = Vec::with_capacity(breaks.len() - 1);
        let mut interval_starts = Vec::with_capacity(breaks.len() - 1);
        for limits in breaks.windows(2) {
            let [a, b] = [limits[0], limits[1]];
            let width_mm = b - a;
            let mut start = self.at_mm(a)?;
            for (force, jump) in start.iter_mut().zip(self.point_load_jump(a)) {
                *force += jump;
            }
            if let Some(jump) = self.moment_jumps.iter().find(|jump| jump.x_mm == a) {
                for (m, delta) in start[3..].iter_mut().zip(jump.delta_nmm) {
                    *m += delta;
                }
            }
            let mut coefficients_n = [[0.0; 3]; 3];
            for (axis, spans) in distributed.iter().enumerate() {
                let [w_a, w_b] = spans
                    .iter()
                    .filter(|&&(lo, hi, _, _)| lo <= a && b <= hi)
                    .fold([0.0, 0.0], |[w_a, w_b], &(lo, hi, w1, w2)| {
                        [
                            w_a + distributed_intensity(lo, hi, w1, w2, a),
                            w_b + distributed_intensity(lo, hi, w1, w2, b),
                        ]
                    });
                let sign = if axis == 0 { -1.0 } else { 1.0 };
                let linear = sign * width_mm * w_a;
                let quadratic = sign * width_mm * (0.5 * w_b - 0.5 * w_a);
                if (linear != 0.0 || quadratic != 0.0) && (a.midpoint(b) == a || a.midpoint(b) == b)
                {
                    return Err("分布荷重区間の内部の極値を確認できません".into());
                }
                if ![start[axis], linear, quadratic]
                    .into_iter()
                    .all(f64::is_finite)
                {
                    return Err("荷重区間の断面力の係数が非有限です".into());
                }
                coefficients_n[axis] = [start[axis], linear, quadratic];
            }
            intervals.push(FrameForceInterval {
                range_mm: [a, b],
                coefficients_n,
                start_moment_nmm: Some([start[5], start[4]]),
            });
            interval_starts.push(start);
        }
        Ok((FrameForceProfile { intervals }, interval_starts))
    }

    /// 実材軸i端からの距離と実材軸長［mm］を指定し、区間内の各断面力の最小・最大を返す。
    /// 成分順は N, Qy, Qz, Mx, My, Mz［N, N·mm］。集中荷重点では部材が存在する各側を含む。
    pub fn section_force_ranges_mm(
        &self,
        positions_mm: [f64; 2],
        length_mm: f64,
    ) -> Result<[[f64; 2]; 6], String> {
        let (profile, starts) = self.section_force_profile_mm(positions_mm, length_mm)?;
        self.section_force_extrema(&profile, &starts, true, None)
            .map(|extrema| extrema.values)
    }

    /// 実材軸i端からの距離で指定した区間内の極値と位置。成分順はN, Qy, Qz, Mx, My, Mz。
    /// 強軸曲げが同値となる極値では、指定した条件を満たす位置を優先する。
    pub fn section_force_extrema_mm(
        &self,
        positions_mm: [f64; 2],
        length_mm: f64,
        prefer_mz_position: impl Fn(f64) -> bool,
    ) -> Result<FrameForceExtrema, String> {
        let (profile, starts) = self.section_force_profile_mm(positions_mm, length_mm)?;
        self.section_force_extrema(&profile, &starts, true, Some(&prefer_mz_position))
    }

    /// 実材軸上の指定区間 \[mm\] の断面力を返す。境界は内側のみ、内部集中荷重点は両側を含む。
    /// 梁面の丸め幅には幾何の座標スケール \[mm\] を使う。確定した実材軸端には丸め幅を適用しない。
    pub fn inner_section_force_profile_and_ranges_mm(
        &self,
        positions_mm: [f64; 2],
        length_mm: f64,
        geometry_scale_mm: [f64; 2],
        confirmed_axis_ends: [bool; 2],
    ) -> Result<(FrameForceProfile, [[f64; 2]; 6]), InnerSectionForceError> {
        let stored_mm = self.map.length_mm();
        let [lo, mut hi] = positions_mm;
        if hi == length_mm {
            hi = stored_mm;
        }
        if !geometry_scale_mm
            .into_iter()
            .all(|scale| scale.is_finite() && scale > 0.0)
        {
            return Err(InnerSectionForceError::Unavailable(
                "実梁面の幾何計算の座標スケールを確認できません".into(),
            ));
        }
        let tol_mm =
            geometry_scale_mm.map(|scale| 32.0 * f64::EPSILON * stored_mm.max(scale).max(1.0));
        let confirmed_axis_ends = [
            confirmed_axis_ends[0] && lo == 0.0,
            confirmed_axis_ends[1] && hi == stored_mm,
        ];
        if self.map.loads.iter().any(|load| {
            let MemberLoadKind::Point { a, p } = load.kind else {
                return false;
            };
            p != 0.0
                && [lo, hi]
                    .into_iter()
                    .zip(tol_mm)
                    .zip(confirmed_axis_ends)
                    .any(|((face_mm, tol_mm), axis_end)| !axis_end && (a - face_mm).abs() <= tol_mm)
        }) {
            return Err(InnerSectionForceError::PointLoadSideUnconfirmed);
        }
        let (profile, starts) = self
            .section_force_profile_mm(positions_mm, length_mm)
            .map_err(InnerSectionForceError::Unavailable)?;
        let extrema = self
            .section_force_extrema(&profile, &starts, false, None)
            .map_err(InnerSectionForceError::Unavailable)?;
        Ok((profile, extrema.values))
    }

    fn section_force_extrema(
        &self,
        profile: &FrameForceProfile,
        starts: &[[f64; 6]],
        include_outer_faces: bool,
        prefer_mz_position: Option<&dyn Fn(f64) -> bool>,
    ) -> Result<FrameForceExtrema, String> {
        let mut ranges = [[f64::INFINITY, f64::NEG_INFINITY]; 6];
        let mut positions_mm = [[0.0; 2]; 6];
        let mut include = |x_mm, values: [f64; 6]| {
            if !values.into_iter().all(f64::is_finite) {
                return Err("区間内の断面力が非有限です".to_owned());
            }
            for (axis, (([min, max], [min_at, max_at]), value)) in ranges
                .iter_mut()
                .zip(&mut positions_mm)
                .zip(values)
                .enumerate()
            {
                let preferred = |previous| {
                    axis == 5
                        && prefer_mz_position
                            .is_some_and(|prefer| prefer(x_mm) && !prefer(previous))
                };
                if value < *min || value == *min && preferred(*min_at) {
                    *min = value;
                    *min_at = x_mm;
                }
                if value > *max || value == *max && preferred(*max_at) {
                    *max = value;
                    *max_at = x_mm;
                }
            }
            Ok(())
        };
        if include_outer_faces {
            let lo = profile.intervals.first().unwrap().range_mm[0];
            let hi = profile.intervals.last().unwrap().range_mm[1];
            if lo > 0.0 && self.has_point_load_at(lo) {
                include(lo, self.at_mm(lo)?)?;
            }
            if hi < self.map.length_mm() && self.has_point_load_at(hi) {
                include(hi, self.forces_at_mm(hi, true))?;
            }
        }
        for (interval, start) in profile.intervals.iter().zip(starts) {
            let [a, b] = interval.range_mm;
            let width_mm = b - a;
            include(a, *start)?;
            include(b, self.at_mm(b)?)?;
            if start[5] != 0.0 && interval.coefficients_n[1] == [0.0; 3] {
                if let Some(prefer) = prefer_mz_position {
                    let x_mm = (0.25_f64).mul_add(width_mm, a);
                    let other_mm = (0.75_f64).mul_add(width_mm, a);
                    for x_mm in [x_mm, other_mm]
                        .into_iter()
                        .filter(|&x_mm| a < x_mm && x_mm < b && prefer(x_mm))
                        .take(1)
                    {
                        include(x_mm, self.at_mm(x_mm)?)?;
                    }
                }
            }
            for (axis, [constant, linear, quadratic]) in
                interval.coefficients_n.into_iter().enumerate()
            {
                let mut include_at = |t: f64| {
                    let x_mm = t.mul_add(width_mm, a);
                    if 0.0 < t && t < 1.0 && a < x_mm && x_mm < b {
                        include(x_mm, self.at_mm(x_mm)?)?;
                    }
                    Ok::<_, String>(())
                };
                if quadratic != 0.0 {
                    include_at(-0.5 * linear / quadratic)?;
                }
                if axis != 0 && (linear != 0.0 || quadratic != 0.0) {
                    let coeff = [quadratic, linear, constant];
                    let scale = coeff.into_iter().map(f64::abs).fold(0.0, f64::max);
                    let scaled = coeff.map(|c| c / scale);
                    if coeff
                        .into_iter()
                        .zip(scaled)
                        .any(|(c, s)| c != 0.0 && s == 0.0)
                    {
                        return Err("曲げの極値を決めるせん断力の係数を保持できません".into());
                    }
                    let [q2, q1, q0] = scaled;
                    // 逆符号を含む荷重では、区間端せん断の符号だけで曲げの極値を特定できない。
                    for t in super::strong_bending::quadratic_roots(q2, q1, q0)
                        .into_iter()
                        .flatten()
                    {
                        include_at(t)?;
                    }
                }
            }
        }
        Ok(FrameForceExtrema {
            values: ranges,
            positions_mm,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::member_load::FrameDeadLoadMap;
    use sepika_core::ids::ElemId;
    use sepika_core::model::MemberLoad;

    fn section(
        length_mm: f64,
        qy_i_n: f64,
        loads: impl IntoIterator<Item = MemberLoadKind>,
    ) -> LoadedFrameSection {
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let loads: Vec<_> = loads
            .into_iter()
            .map(|kind| MemberLoad::manual(ElemId(0), frame.rot[1], kind))
            .collect();
        let map = FrameDeadLoadMap::new(&loads, &frame, length_mm, 0.0, 0.0).unwrap();
        let mut nodal = [0.0; 12];
        nodal[1] = qy_i_n;
        LoadedFrameSection::new(map, nodal)
    }

    #[test]
    fn 応力の記録点に等分位置以外の曲げ極値と分布荷重の境界を含む() {
        let beam = section(
            1000.,
            3.,
            [MemberLoadKind::Distributed {
                a: 100.,
                b: 900.,
                w1: -0.01,
                w2: -0.01,
            }],
        );
        let points = beam.section_force_samples_mm(4).unwrap();
        let force = |mm: f64| {
            points
                .iter()
                .find(|(x, _)| (*x - mm).abs() < 1e-9)
                .unwrap()
                .1
        };
        assert_eq!(force(100.)[1], 3.);
        assert_eq!(force(900.)[1], -5.);
        assert!(force(400.)[1].abs() < 1e-9);
        assert!((force(400.)[5] - 750.).abs() < 1e-8);
    }

    #[test]
    fn strong_moment_extrema_can_represent_an_outside_station_on_a_constant_span() {
        let length_mm = 1_000.0;
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let map = FrameDeadLoadMap::new(&[], &frame, length_mm, 0.0, 0.0).unwrap();
        let mut nodal = [0.0; 12];
        nodal[5] = 1e6;
        nodal[11] = -1e6;
        let section = LoadedFrameSection::new(map, nodal);
        let result = section
            .section_force_extrema_mm([0.0, length_mm], length_mm, |x_mm| {
                ![0.0, 500.0, 1000.0].contains(&x_mm)
            })
            .unwrap();
        assert_eq!(result.values[5][0].abs(), 1e6);
        assert_eq!(result.values[5][0], result.values[5][1]);
        assert_eq!(result.positions_mm[5], [250.0; 2]);
    }

    #[test]
    fn rc_column_table_axial_uses_nodal_end_before_the_end_point_load() {
        let length_mm = 1_000.0;
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let point = MemberLoad::manual(
            ElemId(0),
            frame.rot[0],
            MemberLoadKind::Point { a: 0.0, p: -30.0 },
        );
        let map = FrameDeadLoadMap::new(&[point], &frame, length_mm, 0.0, 0.0).unwrap();
        let mut nodal = [0.0; 12];
        nodal[0] = 130.0;
        nodal[6] = -100.0;
        let column = LoadedFrameSection::new(map, nodal);

        assert_eq!(column.max_nodal_end_compression_n(), Some(130.0));
        assert_eq!(column.inward_end_forces().axial.unwrap(), [100.0; 2]);
        let (_, ranges) = column
            .inner_section_force_profile_and_ranges_mm(
                [0.0, length_mm],
                length_mm,
                [length_mm; 2],
                [true; 2],
            )
            .unwrap();
        assert_eq!(ranges[0], [-100.0; 2]);
    }

    #[test]
    fn rc_column_clear_span_uses_only_inward_face_sections_and_both_sides_of_inner_point_loads() {
        let column = section(
            1_000.0,
            300_000.0,
            [
                MemberLoadKind::Point {
                    a: 200.0,
                    p: -80_000.0,
                },
                MemberLoadKind::Point {
                    a: 500.0,
                    p: -20_000.0,
                },
                MemberLoadKind::Point {
                    a: 800.0,
                    p: 160_000.0,
                },
            ],
        );
        let faces = [200.0, 800.0];
        assert!(matches!(
            column.inner_section_force_profile_and_ranges_mm(
                faces,
                1_000.0,
                [1_000.0; 2],
                [false; 2]
            ),
            Err(InnerSectionForceError::PointLoadSideUnconfirmed)
        ));
        let inward = [200.000_001, 799.999_999];
        let (profile, ranges) = column
            .inner_section_force_profile_and_ranges_mm(inward, 1_000.0, [1_000.0; 2], [false; 2])
            .unwrap();
        assert_eq!(ranges[1], [200_000.0, 220_000.0]);
        let [first, second] = profile.intervals.as_slice() else {
            panic!("内法内の集中荷重点で区間を分けます");
        };
        assert_eq!(first.range_mm, [inward[0], 500.0]);
        assert_eq!(first.coefficients_n[1], [220_000.0, 0.0, 0.0]);
        assert_eq!(second.range_mm, [500.0, inward[1]]);
        assert_eq!(second.coefficients_n[1], [200_000.0, 0.0, 0.0]);
        assert_eq!(
            column.section_force_ranges_mm(faces, 1_000.0).unwrap()[1],
            [200_000.0, 360_000.0]
        );
    }

    #[test]
    fn rc_column_holds_clear_span_shear_when_rounding_obscures_which_side_has_the_point_load() {
        let length_mm = 3000.3;
        let j_face_mm = length_mm - 300.1;
        let point_mm = 2700.2;
        assert_ne!(j_face_mm, point_mm);
        let column = section(
            length_mm,
            220_000.0,
            [MemberLoadKind::Point {
                a: point_mm,
                p: 80_000.0,
            }],
        );
        assert!(matches!(
            column.inner_section_force_profile_and_ranges_mm(
                [300.0, j_face_mm],
                length_mm,
                [length_mm; 2],
                [false; 2]
            ),
            Err(InnerSectionForceError::PointLoadSideUnconfirmed)
        ));
        assert_eq!(
            column
                .section_force_ranges_mm([300.0, j_face_mm], length_mm)
                .unwrap()[1],
            [220_000.0, 300_000.0]
        );
        assert!(matches!(
            column.inner_section_force_profile_and_ranges_mm(
                [300.0, point_mm],
                length_mm,
                [length_mm; 2],
                [false; 2]
            ),
            Err(InnerSectionForceError::PointLoadSideUnconfirmed)
        ));
    }

    #[test]
    fn rc_column_uses_geometry_scale_to_detect_an_ambiguous_face_at_large_coordinates() {
        let length_mm = 303_000.4 - 300_000.1;
        let j_face_mm = length_mm - 300.1;
        let point_mm = 2700.2;
        let column = section(
            length_mm,
            220_000.0,
            [MemberLoadKind::Point {
                a: point_mm,
                p: 80_000.0,
            }],
        );
        assert!(column
            .inner_section_force_profile_and_ranges_mm(
                [300.0, j_face_mm],
                length_mm,
                [length_mm; 2],
                [false; 2]
            )
            .is_ok());
        assert!(matches!(
            column.inner_section_force_profile_and_ranges_mm(
                [300.0, j_face_mm],
                length_mm,
                [303_000.4; 2],
                [false; 2]
            ),
            Err(InnerSectionForceError::PointLoadSideUnconfirmed)
        ));
        assert!(matches!(
            column.inner_section_force_profile_and_ranges_mm(
                [300.0, point_mm],
                length_mm,
                [303_000.4; 2],
                [false; 2]
            ),
            Err(InnerSectionForceError::PointLoadSideUnconfirmed)
        ));
    }

    #[test]
    fn shear_at_interval_start_keeps_the_jump_after_balancing_the_preceding_force() {
        let response = section(
            1_000.0,
            1e16,
            [
                MemberLoadKind::Point { a: 200.0, p: -1e16 },
                MemberLoadKind::Point { a: 500.0, p: 1.0 },
            ],
        );
        assert_eq!(
            response
                .section_force_ranges_mm([500.0, 800.0], 1_000.0)
                .unwrap()[1],
            [0.0, 1.0]
        );
        let (profile, ranges) = response
            .inner_section_force_profile_and_ranges_mm(
                [499.0, 800.0],
                1_000.0,
                [1_000.0; 2],
                [false; 2],
            )
            .unwrap();
        assert_eq!(profile.intervals[1].coefficients_n[1], [1.0, 0.0, 0.0]);
        assert_eq!(ranges[1][1], 1.0);
    }

    #[test]
    fn rc_column_confirms_both_axis_ends_and_keeps_two_adjacent_interior_loads_distinct() {
        let length_mm = 1_000.0;
        let left_mm = 500.0_f64;
        let right_mm = left_mm.next_up();
        let column = section(
            length_mm,
            20.0,
            [
                MemberLoadKind::Point { a: 0.0, p: 5.0 },
                MemberLoadKind::Point {
                    a: left_mm,
                    p: 10.0,
                },
                MemberLoadKind::Point {
                    a: right_mm,
                    p: 20.0,
                },
                MemberLoadKind::Point {
                    a: length_mm,
                    p: 30.0,
                },
            ],
        );
        let (profile, ranges) = column
            .inner_section_force_profile_and_ranges_mm(
                [0.0, length_mm],
                length_mm,
                [length_mm; 2],
                [true; 2],
            )
            .unwrap();
        assert_eq!(ranges[1], [25.0, 55.0]);
        assert_eq!(profile.intervals.len(), 3);
        assert_eq!(profile.intervals[1].range_mm, [left_mm, right_mm]);
        assert_eq!(profile.intervals[1].coefficients_n[1], [35.0, 0.0, 0.0]);
    }

    #[test]
    fn clear_span_uses_net_exterior_load_at_each_position() {
        let load = |a, b, w| MemberLoadKind::Distributed { a, b, w1: w, w2: w };
        let response = |second_point_mm, second_distribution_end_mm| {
            section(
                1_000.0,
                0.0,
                [
                    MemberLoadKind::Point { a: 100.0, p: 200.0 },
                    MemberLoadKind::Point {
                        a: second_point_mm,
                        p: -200.0,
                    },
                    load(0.0, 500.0, 5.0),
                    load(0.0, 100.0, -5.0),
                    load(100.0, second_distribution_end_mm, -5.0),
                ],
            )
        };
        let support = [200.0, 800.0];
        let (_, q0_n) = response(100.0, 250.0).simple_strong_span(support).unwrap();
        // 250～500 mmの分布だけが残り、i端側反力は1250×(800−375)/600。
        assert!((q0_n - 885.416_666_666_667).abs() < 1e-9);
        for unresolved in [response(120.0, 250.0), response(100.0, 150.0)] {
            assert!(matches!(
                unresolved.simple_strong_span(support),
                Err(super::super::StrongSpanIssue::ExteriorLoadTransfer)
            ));
        }
    }

    #[test]
    fn point_load_inside_member_retains_two_sides_at_end_of_evaluation_range() {
        let response = section(
            1_000.0,
            30.0,
            [
                MemberLoadKind::Point { a: 0.0, p: -40.0 },
                MemberLoadKind::Point { a: 500.0, p: 50.0 },
                MemberLoadKind::Point {
                    a: 1_000.0,
                    p: -100.0,
                },
            ],
        );
        let ranges = response
            .section_force_ranges_mm([0.0, 1_000.0], 1_000.0)
            .unwrap();
        assert_eq!(ranges[1], [-10.0, 40.0]);
        assert_eq!(ranges[5], [-5_000.0, 15_000.0]);
        assert_eq!(
            response
                .section_force_ranges_mm([0.0, 500.0], 1_000.0)
                .unwrap()[1],
            [-10.0, 40.0]
        );
        assert_eq!(
            response
                .section_force_ranges_mm([500.0, 1_000.0], 1_000.0)
                .unwrap()[1],
            [-10.0, 40.0]
        );
        assert_eq!(
            response
                .section_force_ranges_mm([500.0_f64.next_up(), 1_000.0], 1_000.0)
                .unwrap()[1],
            [40.0; 2]
        );
        assert_eq!(
            response
                .section_force_ranges_mm([500.0_f64.next_down(), 1_000.0], 1_000.0)
                .unwrap()[1],
            [-10.0, 40.0]
        );
    }

    #[test]
    fn signed_trapezoid_recovers_interior_shear_and_both_opposite_bending_extrema() {
        let response = section(
            4_000.0,
            -6_000.0,
            [MemberLoadKind::Distributed {
                a: 0.0,
                b: 4_000.0,
                w1: 8.0,
                w2: -8.0,
            }],
        );
        let ranges = response
            .section_force_ranges_mm([400.0, 3_600.0], 4_000.0)
            .unwrap();
        // Q = -6000 + 8x - x²/500。Qの極大は x=2000、Mの極値は x=1000, 3000 mm。
        for (actual, expected) in ranges[1].into_iter().chain(ranges[5]).zip([
            -3_120.0,
            2_000.0,
            -2_666_666.666_666_667,
            0.0,
        ]) {
            assert!((actual - expected).abs() < 1e-7, "{actual} != {expected}");
        }
    }

    #[test]
    fn force_ranges_use_the_same_direction_cutoff_as_the_nodal_loads() {
        let frame = LocalFrame::from_nodes([0.0; 3], [1_000.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let load = |dir| {
            MemberLoad::manual(
                ElemId(0),
                dir,
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 300.0,
                    w1: 1.0,
                    w2: 1.0,
                },
            )
        };
        let map = |dir| FrameDeadLoadMap::new(&[load(dir)], &frame, 1_000.0, 0.0, 0.0).unwrap();
        let perpendicular = map([0.0, 1.0, 0.0]);
        let near_perpendicular = map([1e-16, 1.0, 0.0]);
        assert_eq!(perpendicular.flex_load(), near_perpendicular.flex_load());
        let range = [400.0, 900.0];
        for map in [perpendicular, near_perpendicular] {
            let response = LoadedFrameSection::new(map, [0.0; 12]);
            assert_eq!(
                response.section_force_ranges_mm(range, 1_000.0).unwrap()[0],
                [0.0; 2]
            );
        }
    }
}
