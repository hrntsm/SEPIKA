use super::*;
use serde::{Deserialize, Serialize};

type Point = [f64; 3];
type Rect = [f64; 4];

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OpeningLayout {
    pub mark: String,
    /// 左上・右上から上、左下・右下から下、左下・左上から左、右下・右上から右。
    pub cuts: [bool; 8],
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum WallAlignment {
    #[default]
    Center,
    Offset(f64),
    /// 始端柱の正側・負側の面に壁の同じ側の面を合わせる。
    Face {
        positive: bool,
    },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WallLayout {
    pub id: WallPlateId,
    pub alignment: WallAlignment,
    pub openings: Vec<OpeningLayout>,
    /// 直接配置した雑壁の矩形 [始端, 下端, 終端, 上端]（mm）。
    pub rectangles_mm: Vec<Rect>,
}

impl WallLayout {
    pub fn new(id: WallPlateId) -> Self {
        Self {
            id,
            alignment: WallAlignment::Center,
            openings: vec![],
            rectangles_mm: vec![],
        }
    }
    pub fn divided(&self) -> bool {
        !self.rectangles_mm.is_empty() || self.openings.iter().any(|o| o.cuts.contains(&true))
    }
    fn empty(&self) -> bool {
        self.alignment == WallAlignment::Center
            && !self.divided()
            && self.openings.iter().all(|o| o.mark.is_empty())
    }
}

#[derive(Clone, Debug)]
pub struct WallPart {
    pub name: &'static str,
    pub area_mm2: f64,
    pub label: Point,
    /// 始端柱、終端柱、下梁、上梁の順。
    pub connected: [bool; 4],
    pub(crate) cells_mm: Vec<Rect>,
}

#[derive(Clone, Debug)]
pub struct WallDiagram {
    pub corners: [Point; 4],
    pub normal: Point,
    pub offset_mm: f64,
    pub width_mm: f64,
    pub height_mm: f64,
    pub boundary_indices: [usize; 4],
    pub slits: Vec<[Point; 2]>,
    pub parts: Vec<WallPart>,
}

impl WallDiagram {
    /// 開口を除く壁体の矩形ごとに、偏心反映後の壁心面の四隅 \[mm\] を返す。
    pub fn material_faces_mm(&self) -> impl Iterator<Item = [Point; 4]> + '_ {
        self.parts
            .iter()
            .flat_map(|p| &p.cells_mm)
            .map(|&r| self.rectangle(r))
    }

    /// 外周との連続した取付区間。柱は下端、梁は始端柱を原点とする（mm）。
    pub fn contacts_mm(&self, part: &WallPart, side: usize) -> Vec<[f64; 2]> {
        if !part.connected.get(side).copied().unwrap_or(false) {
            return vec![];
        }
        let mut spans = part
            .cells_mm
            .iter()
            .filter_map(|&[x, z, r, t]| match side {
                0 if x == 0. => Some([z, t]),
                1 if r == self.width_mm => Some([z, t]),
                2 if z == 0. => Some([x, r]),
                3 if t == self.height_mm => Some([x, r]),
                _ => None,
            })
            .collect::<Vec<_>>();
        spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut merged: Vec<[f64; 2]> = vec![];
        for [a, b] in spans {
            if let Some(last) = merged.last_mut().filter(|s| s[1] == a) {
                last[1] = b
            } else {
                merged.push([a, b])
            }
        }
        merged
    }

    pub fn point(&self, x_mm: f64, z_mm: f64) -> Point {
        let [a, b, _, _] = self.corners;
        [
            a[0] + (b[0] - a[0]) * x_mm / self.width_mm,
            a[1] + (b[1] - a[1]) * x_mm / self.width_mm,
            a[2] + z_mm,
        ]
    }
    pub fn rectangle(&self, [x, z, r, t]: Rect) -> [Point; 4] {
        [
            self.point(x, z),
            self.point(r, z),
            self.point(r, t),
            self.point(x, t),
        ]
    }
    fn panel(&self, rects: &[Rect], outer: [bool; 4]) -> WallPart {
        let mut connected = [false; 4];
        let mut area_mm2 = 0.;
        let mut largest = 0.;
        let mut label = self.corners[0];
        let mut bounds = [self.width_mm, self.height_mm, 0.0_f64, 0.0_f64];
        for &[x, z, r, t] in rects {
            let area = (r - x) * (t - z);
            area_mm2 += area;
            if area > largest {
                largest = area;
                label = self.point((x + r) / 2., (z + t) / 2.);
            }
            bounds = [
                bounds[0].min(x),
                bounds[1].min(z),
                bounds[2].max(r),
                bounds[3].max(t),
            ];
            for (i, touches) in [x == 0., r == self.width_mm, z == 0., t == self.height_mm]
                .into_iter()
                .enumerate()
            {
                connected[i] |= touches && !outer[i];
            }
        }
        let [x, z, r, t] = bounds;
        let name = if z == 0. && t < self.height_mm {
            "腰壁"
        } else if z > 0. && t == self.height_mm {
            "垂れ壁"
        } else if x > 0. && r < self.width_mm {
            "方立壁"
        } else if x > 0. || r < self.width_mm {
            "袖壁"
        } else {
            "壁版"
        };
        WallPart {
            name,
            area_mm2,
            label,
            connected,
            cells_mm: rects.to_vec(),
        }
    }
}

impl Model {
    pub fn wall_layout(&self, id: WallPlateId) -> Option<&WallLayout> {
        self.wall_layouts.iter().find(|r| r.id == id)
    }
    pub fn take_wall_layout(&mut self, id: WallPlateId) -> Option<WallLayout> {
        let i = self.wall_layouts.iter().position(|r| r.id == id)?;
        Some(self.wall_layouts.remove(i))
    }
    pub fn put_wall_layout(&mut self, row: WallLayout) {
        self.take_wall_layout(row.id);
        if !row.empty() {
            self.wall_layouts.push(row);
            self.wall_layouts.sort_by_key(|r| r.id);
        }
    }

    pub fn validate_wall_layouts(&self) -> Result<(), String> {
        self.check_wall_layout_analysis()
    }
    pub fn needs_wall_segments(&self) -> bool {
        self.wall_layouts
            .iter()
            .any(|r| r.divided() || self.wall_arm_mm(r.id) != Ok([0.; 3]))
    }
    pub fn wall_divided(&self, id: WallPlateId) -> bool {
        self.wall_layout(id).is_some_and(WallLayout::divided)
    }
    pub fn wall_arm_mm(&self, id: WallPlateId) -> Result<Point, String> {
        if self
            .wall_layout(id)
            .is_none_or(|r| r.alignment == WallAlignment::Center)
        {
            return Ok([0.; 3]);
        }
        let g = self.wall_diagram(self.wall_plate(id).ok_or("壁版がありません")?)?;
        Ok(g.normal.map(|v| v * g.offset_mm))
    }
    pub fn check_wall_layout_analysis(&self) -> Result<(), String> {
        let mut ids = std::collections::HashSet::new();
        let mut symbols = std::collections::HashMap::new();
        for row in &self.wall_layouts {
            let p = self
                .wall_plate(row.id)
                .ok_or("壁詳細の参照先がありません")?;
            if !ids.insert(row.id)
                || (!row.openings.is_empty() && row.openings.len() != p.openings.len())
            {
                return Err(format!("壁版 #{} の開口と詳細の対応が不正です", row.id.0));
            }
            for (o, a) in p.openings.iter().zip(&row.openings) {
                if !a.mark.is_empty()
                    && symbols
                        .insert(&a.mark, [o.width, o.height])
                        .is_some_and(|v| v != [o.width, o.height])
                {
                    return Err(format!(
                        "開口符号 {} の寸法が異なります。別符号または個別寸法を指定してください",
                        a.mark
                    ));
                }
            }
            self.wall_diagram(p)
                .map_err(|e| format!("壁版 #{}　{e}", p.id.0))?;
        }
        Ok(())
    }

    /// 矩形の壁版を下端始点から見た寸法と接続部分。寸法・面位置は mm。
    pub fn wall_diagram(&self, plate: &WallPlate) -> Result<WallDiagram, String> {
        let [i, j] = plate
            .column_face_nodes(self)
            .ok_or("四隅に節点がある壁版を選んでください")?;
        let a = self.node(i).ok_or("始端が未設定です")?.coord;
        let b = self.node(j).ok_or("終端が未設定です")?.coord;
        let pts = plate.boundary_coords(self).ok_or("壁の境界が未設定です")?;
        let width_mm = (b[0] - a[0]).hypot(b[1] - a[1]);
        let height_mm = pts.iter().map(|p| p[2] - a[2]).fold(0., f64::max);
        if !(width_mm > 0. && height_mm > 0. && (a[2] - b[2]).abs() < 1e-6) {
            return Err("水平な下辺を持つ矩形の壁版が必要です".into());
        }
        let normal = [(a[1] - b[1]) / width_mm, (b[0] - a[0]) / width_mm, 0.];
        let mut corners = [
            a,
            b,
            [b[0], b[1], b[2] + height_mm],
            [a[0], a[1], a[2] + height_mm],
        ];
        let mut boundary_indices = [0; 4];
        for (side, [u, v]) in [[0, 3], [1, 2], [0, 1], [3, 2]].into_iter().enumerate() {
            let near = |q: Point, k: usize| crate::geom::vec3::dist(q, corners[k]) < 1e-6;
            boundary_indices[side] = (0..4)
                .find(|&k| {
                    let (s, t) = (pts[k], pts[(k + 1) % 4]);
                    near(s, u) && near(t, v) || near(s, v) && near(t, u)
                })
                .ok_or("矩形の壁版を指定してください")?;
        }
        let empty = WallLayout::new(plate.id);
        let row = self.wall_layout(plate.id).unwrap_or(&empty);
        let offset_mm = match row.alignment {
            WallAlignment::Center => 0.,
            WallAlignment::Offset(v) => v,
            WallAlignment::Face { positive } => {
                let sign = if positive { 1. } else { -1. };
                let support = self
                    .wall_plate_assignment_region(plate.id)
                    .ok_or("壁の割当先がありません")?
                    .boundary[boundary_indices[0]]
                    .support;
                let face = crate::face_distance::wall_support_face(
                    self,
                    support,
                    normal.map(|v| sign * v),
                )?;
                sign * (face - self.wall_plate_thickness(plate).ok_or("壁厚が未設定です")? / 2.)
            }
        };
        if !offset_mm.is_finite() {
            return Err("壁偏心が不正です".into());
        }
        for p in &mut corners {
            for k in 0..2 {
                p[k] += offset_mm * normal[k];
            }
        }
        let mut g = WallDiagram {
            corners,
            width_mm,
            height_mm,
            normal,
            offset_mm,
            boundary_indices,
            parts: vec![],
            slits: vec![],
        };
        let [l, r] = plate.slit.column_face;
        let [d, u] = plate.slit.beam_face;
        let outer = [l, r, d, u];
        for (k, [i, j]) in [[0, 3], [1, 2], [0, 1], [3, 2]].into_iter().enumerate() {
            if outer[k] {
                g.slits.push([corners[i], corners[j]]);
            }
        }
        let direct = !row.rectangles_mm.is_empty();
        if direct
            && !self
                .wall_plate_section(plate)
                .is_some_and(|section| section.name.starts_with('W'))
        {
            return Err("直接配置には W 符号を指定してください".into());
        }
        if direct && (!plate.openings.is_empty() || plate.opening_weight != 0.) {
            return Err("直接配置と開口・開口重量は併用できません".into());
        }
        let rects = if direct {
            row.rectangles_mm.clone()
        } else {
            plate
                .openings
                .iter()
                .map(|o| o.rect().ok_or("開口位置と寸法を確認してください"))
                .collect::<Result<Vec<_>, _>>()?
        };
        for (k, &[x, z, r, t]) in rects.iter().enumerate() {
            if !(0. <= x && x < r && r <= width_mm && 0. <= z && z < t && t <= height_mm) {
                return Err(format!("矩形 {} が壁の外に出ているか寸法が不正です", k + 1));
            }
            if let Some(j) = rects[..k]
                .iter()
                .position(|&[a, b, c, d]| x < c && r > a && z < d && t > b)
            {
                return Err(format!("矩形 {} と {} が重複します", j + 1, k + 1));
            }
        }
        if direct {
            g.parts = rects
                .iter()
                .map(|r| g.panel(std::slice::from_ref(r), outer))
                .collect();
        } else {
            g.split(&rects, &row.openings, outer)?;
        }
        if row.divided() && g.parts.iter().any(|part| !part.connected.contains(&true)) {
            return Err("接続先のない壁が生じます。スリットと配置を確認してください".into());
        }
        Ok(g)
    }
}

impl WallDiagram {
    fn split(
        &mut self,
        holes: &[Rect],
        attrs: &[OpeningLayout],
        outer: [bool; 4],
    ) -> Result<(), String> {
        let (w, h) = (self.width_mm, self.height_mm);
        let mut cuts = vec![];
        for (index, (attr, &[x, z, r, t])) in attrs.iter().zip(holes).enumerate() {
            for (k, &enabled) in attr.cuts.iter().enumerate() {
                if !enabled {
                    continue;
                }
                let vertical = k < 4;
                let high = matches!(k, 0 | 1 | 6 | 7);
                let (p, q, max, across) = if vertical {
                    (
                        if k % 2 == 0 { x } else { r },
                        if high { t } else { z },
                        h,
                        w,
                    )
                } else {
                    (
                        if k % 2 == 0 { z } else { t },
                        if high { r } else { x },
                        w,
                        h,
                    )
                };
                let mut end = if high { max } else { 0. };
                for &[a, b, c, d] in holes {
                    let [left, right, lo, hi] = if vertical { [a, c, b, d] } else { [b, d, a, c] };
                    if left <= p && p <= right {
                        if high && hi > q {
                            end = end.min(lo.max(q));
                        }
                        if !high && lo < q {
                            end = end.max(hi.min(q));
                        }
                    }
                }
                if p <= 0. || p >= across || q == end {
                    return Err(format!(
                        "開口 {} のスリットが外周か他の開口に重なります",
                        index + 1
                    ));
                }
                let key = (vertical, p, q.min(end), q.max(end));
                if cuts.contains(&key) {
                    return Err("複数の開口から同じスリットが指定されています".into());
                }
                cuts.push(key);
                let at = |v| {
                    if vertical {
                        self.point(p, v)
                    } else {
                        self.point(v, p)
                    }
                };
                self.slits.push([at(q), at(end)]);
            }
        }
        let axis = |lo: usize, max: f64| {
            let mut a = vec![0., max];
            for rect in holes {
                a.extend([rect[lo], rect[lo + 2]]);
            }
            a.sort_by(f64::total_cmp);
            a.dedup();
            a
        };
        let xs = axis(0, w);
        let zs = axis(1, h);
        let (nx, nz) = (xs.len() - 1, zs.len() - 1);
        let mut free = vec![true; nx * nz];
        for &[a, b, c, d] in holes {
            let i = xs.partition_point(|x| *x < a);
            let j = xs.partition_point(|x| *x < c);
            for z in zs.partition_point(|z| *z < b)..zs.partition_point(|z| *z < d) {
                free[z * nx + i..z * nx + j].fill(false);
            }
        }
        for start in 0..free.len() {
            if !free[start] {
                continue;
            }
            free[start] = false;
            let mut stack = vec![start];
            let mut cells = vec![];
            while let Some(n) = stack.pop() {
                let (x, z) = (n % nx, n / nx);
                let [a, b, c, d] = [xs[x], zs[z], xs[x + 1], zs[z + 1]];
                cells.push([a, b, c, d]);
                for (m, vert, p, lo, hi) in [
                    (n.wrapping_sub(1), true, a, b, d),
                    (n + 1, true, c, b, d),
                    (n.wrapping_sub(nx), false, b, a, c),
                    (n + nx, false, d, a, c),
                ] {
                    if p == 0. || p == if vert { w } else { h } || !free[m] {
                        continue;
                    }
                    if !cuts
                        .iter()
                        .any(|&(dir, v, s, t)| dir == vert && v == p && s <= lo && hi <= t)
                    {
                        free[m] = false;
                        stack.push(m);
                    }
                }
            }
            self.parts.push(self.panel(&cells, outer));
        }
        if self.parts.is_empty() {
            return Err("壁版全体が開口です".into());
        }
        Ok(())
    }
}
