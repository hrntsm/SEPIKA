use super::{FiberBeam, GaussPoint, HingeState, HINGE_SLOTS};
use crate::frame::{member_load::LoadedFrameSection, rigid_arm};

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Station {
    pub end: usize,
    pub x_mm: f64,
    pub weight_mm: f64,
    pub active: [bool; 3],
    lever_mm: [f64; 3],
}

impl Station {
    pub fn end(end: usize, weight_mm: f64) -> Self {
        Self {
            end,
            x_mm: 0.,
            weight_mm,
            active: [true; 3],
            lever_mm: [0.; 3],
        }
    }

    pub fn partition(
        length_mm: f64,
        arms: [[f64; 2]; 2],
        lp: [[f64; 2]; 2],
        points: &mut Vec<GaussPoint>,
    ) -> Result<Vec<Self>, String> {
        let mut stations: Vec<_> = (0..2).map(|end| Self::end(end, lp[0][end])).collect();
        if arms[0] == arms[1] {
            return Ok(stations);
        }
        let zones = [0, 1].map(|axis| {
            let [i, j] = arms[axis];
            let right = length_mm - j;
            [[i, i + lp[axis][0]], [right - lp[axis][1], right]]
        });
        let mut cuts: Vec<_> = zones.into_iter().flatten().flatten().collect();
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let mut assigned = [false; 2];
        for pair in cuts.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let ends = zones.map(|ranges| ranges.iter().position(|[i, j]| a >= *i && b <= *j));
            let active = [true, ends[1].is_some(), ends[0].is_some()];
            // 逆側の材端から延びた塑性化域同士が重なる区間は、両側の代表断面で長さを折半する。
            let both = ends[0].is_some() && ends[1].is_some() && ends[0] != ends[1];
            for (end, x_mm) in [a, b].into_iter().enumerate() {
                if !ends.contains(&Some(end)) {
                    continue;
                }
                let distance = if end == 0 { x_mm } else { length_mm - x_mm };
                let station = Self {
                    end,
                    x_mm,
                    active,
                    weight_mm: if both { (b - a) / 2. } else { b - a },
                    lever_mm: [0., arms[1][end] - distance, distance - arms[0][end]],
                };
                let xi = 2. * x_mm / length_mm - 1.;
                if x_mm == zones[0][end][end] && ends[0] == Some(end) {
                    stations[end] = station;
                    points[end].xi = xi;
                    assigned[end] = true;
                } else {
                    let point = points[end].fresh(xi);
                    points.push(point);
                    stations.push(station);
                }
            }
        }
        if !assigned.into_iter().all(|ok| ok) {
            return Err("強軸可撓端の塑性化域を区別できません".into());
        }
        Ok(stations)
    }

    pub fn restrict(&self, mut d: [[f64; 3]; 3], d0: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
        for a in 0..3 {
            if !self.active[a] {
                for b in 0..3 {
                    d[a][b] = 0.;
                    d[b][a] = 0.;
                }
                d[a][a] = d0[a][a];
            }
        }
        d
    }

    // 断面力を求める写像と塑性変形を戻す転置写像で、同じせん断力の腕を用いる。
    pub(super) fn terms(&self, c: usize) -> [(usize, f64); 2] {
        let sign = if self.end == 0 { -1. } else { 1. };
        [
            (HINGE_SLOTS[3 * self.end + c], sign),
            (6 * self.end + [0, 2, 1][c], self.lever_mm[c]),
        ]
    }

    pub fn project(&self, c: usize, f: &[f64; 12]) -> f64 {
        if !self.active[c] {
            return 0.;
        }
        let [(i, s), (j, d)] = self.terms(c);
        s * f[i] + d * f[j]
    }
}

impl HingeState {
    pub(super) fn elastic_displacement(&self, u: &[f64; 12], p: &[f64]) -> [f64; 12] {
        let mut out = *u;
        for (index, station) in self.stations.iter().enumerate() {
            for c in 0..3 {
                if station.active[c] {
                    for (slot, v) in station.terms(c) {
                        out[slot] -= v * p[index * 3 + c];
                    }
                }
            }
        }
        out
    }

    pub(super) fn projected_stiffness(&self) -> Vec<[f64; 12]> {
        self.stations
            .iter()
            .flat_map(|station| {
                (0..3).map(move |c| {
                    let [(i, s), (k, d)] = station.terms(c);
                    if !station.active[c] {
                        return [0.; 12];
                    }
                    std::array::from_fn(|j| s * self.k_el.get(i, j) + d * self.k_el.get(k, j))
                })
            })
            .collect()
    }
}

impl FiberBeam {
    pub(super) fn station_loads(&self) -> Result<Vec<f64>, String> {
        let mut loads = vec![0.; 3 * self.hinge.stations.len()];
        let Some(map) = &self.member_load_state.trial_load_map else {
            return Ok(loads);
        };
        if self.local_z_mm.is_none() {
            for (a, load) in loads.iter_mut().enumerate() {
                *load = -self.hinge.stations[a / 3].project(a % 3, map.flex_load());
            }
            return Ok(loads);
        }
        let f = rigid_arm::to_node_force_by_axis(map.flex_load(), self.arms_mm());
        let reaction = std::array::from_fn(|i| -f[i] - map.rigid_node_load()[i]);
        let section = LoadedFrameSection::new(map.clone(), reaction);
        for (i, station) in self.hinge.stations.iter().enumerate() {
            let [n, _, _, _, my, mz] =
                section.at_section_face_mm(station.x_mm, self.length, station.end == 0)?;
            for (c, value) in [n?, my?, mz?].into_iter().enumerate() {
                if station.active[c] {
                    loads[i * 3 + c] = value;
                }
            }
        }
        Ok(loads)
    }
}
