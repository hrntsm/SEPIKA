use super::*;
use crate::geom::{
    polygon,
    vec3::{dist, lerp},
};
use serde::{Deserialize, Serialize};

type Point = [f64; 3];

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum EdgeContinuity {
    Auto,
    Confirmed,
    Disconnected,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum EdgeTip {
    LineNPerMm(f64),
    Upstand { width_mm: f64, height_mm: f64 },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum EdgePlan {
    /// 各点は i 端からの距離と出 \[mm\]。自由辺の段差は同じ距離に2点を置く。
    Strip {
        left: bool,
        balcony: bool,
        profile_mm: Vec<[f64; 2]>,
    },
    /// 支持大梁の共有節点から各支持辺の終点までの長さ \[mm\]。
    Corner { other: ElemId, sides_mm: [f64; 2] },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EdgeSlab {
    /// 同時に編集する張出し床板群。荷重伝達は個々の支持区間で解決する。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<u32>,
    pub beam: ElemId,
    pub section: SectionId,
    pub plan: EdgePlan,
    pub finish_n_mm2: f64,
    pub frame_n_mm2: f64,
    pub seismic_n_mm2: f64,
    pub tip: EdgeTip,
    pub continuity: EdgeContinuity,
    pub replace_perimeter: bool,
}

impl EdgeSlab {
    pub fn supports(&self) -> impl Iterator<Item = ElemId> {
        std::iter::once(self.beam).chain(match self.plan {
            EdgePlan::Corner { other, .. } => Some(other),
            _ => None,
        })
    }
    pub fn name(&self) -> &'static str {
        match self.plan {
            EdgePlan::Strip { balcony: true, .. } => "バルコニー",
            EdgePlan::Strip { .. } => "片持ちスラブ",
            EdgePlan::Corner { .. } => "出隅",
        }
    }
}

#[derive(Debug, Clone)]
pub struct EdgeSupport {
    pub beam: ElemId,
    /// 支持辺の始終点 \[mm\]。出隅は共有節点が始点。
    pub range_mm: [f64; 2],
    pub left: bool,
    pub gaps_mm: Vec<[f64; 2]>,
    pub replaced_mm: Vec<[f64; 2]>,
}

impl EdgeSupport {
    pub fn warnings(&self) -> impl Iterator<Item = String> + '_ {
        self.gaps_mm.iter().map(|[a,b]|format!("大梁 #{}　i端から {a:.1}～{b:.1} mm は内側床板の連続を確認できません。梁のねじりに注意してください",self.beam.0))
    }
}

#[derive(Debug, Clone)]
pub struct EdgeShape {
    pub outline: Vec<Point>,
    pub free_tip: Vec<Point>,
    pub supports: Vec<EdgeSupport>,
}

fn xy(points: &[Point]) -> Vec<[f64; 2]> {
    points.iter().map(|p| [p[0], p[1]]).collect()
}

impl Model {
    fn edge_continuity(&self, slab: &EdgeSlab, edge: &mut EdgeSupport) -> Result<(), String> {
        let ([a, _], len) = self.edge_axis(edge.beam)?;
        let [u, v] = edge.range_mm;
        let (lo, hi) = (u.min(v), u.max(v));
        let mut covered = Vec::new();
        for r in &self.floor_assignment_regions.regions {
            let PlateAssignment::Plate(id) = r.assignment else {
                continue;
            };
            let inner = self.slab(id).ok_or("内側の床板が見つかりません")?;
            for segment in r
                .boundary
                .iter()
                .filter(|b| b.support == SupportMemberId::Primary(edge.beam))
            {
                let [s, t] = segment.span;
                let (start, end) = (lo.max(len * s.min(t)), hi.min(len * s.max(t)));
                if end <= start {
                    continue;
                }
                let points = self
                    .assignment_region_boundary_coords(&r.boundary)
                    .ok_or("内側の床板境界を確認できません")?;
                let sign = polygon::signed_area(&xy(&points)) * (t - s);
                if (sign < 0.) != edge.left {
                    continue;
                }
                let same = inner
                    .reference_story
                    .and_then(|story| self.stories.get(story.index()))
                    .and_then(Story::sl_mm)
                    .is_some_and(|z| (z - a[2]).abs() < 1e-6)
                    && inner
                        .reference_story
                        .and_then(|story| self.stories.get(story.index()))
                        .and_then(Story::fl_mm)
                        .zip(self.slab_top_z_mm(id).ok())
                        .is_some_and(|(fl, z)| (fl - z).abs() < 1e-6)
                    && self.slab_section(inner).and_then(|s| s.material)
                        == self.section(slab.section).and_then(|s| s.material);
                if slab.continuity == EdgeContinuity::Confirmed
                    || (same && slab.continuity == EdgeContinuity::Auto)
                {
                    covered.push((start, end));
                }
            }
        }
        covered.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut cursor = lo;
        for (a, b) in covered {
            if a > cursor {
                edge.gaps_mm.push([cursor, a]);
            }
            cursor = cursor.max(b);
        }
        if cursor < hi {
            edge.gaps_mm.push([cursor, hi]);
        }
        Ok(())
    }

    fn edge_axis(&self, id: ElemId) -> Result<([Point; 2], f64), String> {
        let e = self.element(id).ok_or("支持梁が見つかりません")?;
        if !self.is_girder(id) || e.nodes.len() != 2 || e.end_offsets_mm != [[0.; 3]; 2] {
            return Err(format!(
                "支持部材 #{} は材端偏心のない大梁を指定してください",
                id.0
            ));
        }
        let [a, b] = self.member_axis_coords(e)?;
        let l = dist(a, b);
        if !l.is_finite() || l <= 0. || (a[2] - b[2]).abs() > 1e-6 {
            return Err(format!("支持梁 #{} は水平で正の長さが必要です", id.0));
        }
        Ok(([a, b], l))
    }

    fn edge_shape(&self, slab: &EdgeSlab) -> Result<EdgeShape, String> {
        let ([a, b], l) = self.edge_axis(slab.beam)?;
        let support = |beam, range_mm, left| EdgeSupport {
            beam,
            range_mm,
            left,
            gaps_mm: vec![],
            replaced_mm: vec![],
        };
        match &slab.plan {
            EdgePlan::Strip {
                left, profile_mm, ..
            } => {
                let p = profile_mm;
                if p.len() < 2
                    || p.iter()
                        .any(|&[x, d]| !(0.0..=l).contains(&x) || !d.is_finite() || d < 0.)
                    || p.windows(2).enumerate().any(|(i, pair)| {
                        let [[s, d], [t, e]] = [pair[0], pair[1]];
                        s > t
                            || d + e <= 0.
                            || s == t && (d == e || i == 0 || i + 2 == p.len() || p[i - 1][0] == s)
                    })
                    || p[1..p.len() - 1].iter().any(|pt| pt[1] == 0.)
                {
                    return Err(format!("支持区間を0～{l:.1} mm の昇順、出を正の値で入力してください（両端は0も可）"));
                }
                let k = if *left { 1. / l } else { -1. / l };
                let free_tip: Vec<_> = p
                    .iter()
                    .map(|&[x, d]| {
                        let mut v = lerp(a, b, x / l);
                        v[0] -= (b[1] - a[1]) * k * d;
                        v[1] += (b[0] - a[0]) * k * d;
                        v
                    })
                    .collect();
                let range = [p[0][0], p.last().unwrap()[0]];
                let mut outline = range.map(|x| lerp(a, b, x / l)).to_vec();
                outline.extend(free_tip.iter().rev());
                outline.dedup();
                if outline.last() == outline.first() {
                    outline.pop();
                }
                Ok(EdgeShape {
                    outline,
                    free_tip,
                    supports: vec![support(slab.beam, range, *left)],
                })
            }
            EdgePlan::Corner {
                other,
                sides_mm: [x, y],
            } => {
                let ([c, d], m) = self.edge_axis(*other)?;
                let first = &self.elements[slab.beam.index()].nodes;
                let second = &self.elements[other.index()].nodes;
                let r = first
                    .iter()
                    .position(|n| second.contains(n))
                    .ok_or("出隅は同じ端節点で直交する大梁を2本選択してください")?;
                let t = usize::from(first[r] != second[0]);
                let origin = [a, b][r];
                let end = [b, a][r];
                let side = [d, c][t];
                let u = [(end[0] - origin[0]) / l, (end[1] - origin[1]) / l];
                let v = [(side[0] - origin[0]) / m, (side[1] - origin[1]) / m];
                if !(*x > 0. && *x <= l && *y > 0. && *y <= m)
                    || (u[0] * v[0] + u[1] * v[1]).abs() > 1e-9
                {
                    return Err("出隅は直交する大梁2本の実長内で支持長を指定してください".into());
                }
                let p = lerp(origin, end, x / l);
                let q = lerp(origin, side, y / m);
                let far = [p[0] + q[0] - origin[0], p[1] + q[1] - origin[1], origin[2]];
                let left = u[0] * v[1] - u[1] * v[0] > 0.;
                let range =
                    |i: usize, len: f64, s: f64| if i == 0 { [0., s] } else { [len, len - s] };
                Ok(EdgeShape {
                    outline: vec![origin, p, far, q],
                    free_tip: vec![p, far, q],
                    supports: vec![
                        support(slab.beam, range(r, l, *x), left ^ (r == 1)),
                        support(*other, range(t, m, *y), !left ^ (t == 1)),
                    ],
                })
            }
        }
    }

    /// 保存順の支持区間と自由辺。重複や解決できない支持条件があれば全件を拒否する。
    pub fn resolve_edge_slabs(&self) -> Result<Vec<EdgeShape>, String> {
        self.resolve_edge_slab_rows(&self.edge_slabs)
    }

    /// 張出し床板の候補一式から形状と支持条件を入力順に解決する。
    pub fn resolve_edge_slab_rows(&self, rows: &[EdgeSlab]) -> Result<Vec<EdgeShape>, String> {
        let mut shapes: Vec<EdgeShape> = vec![];
        if rows.is_empty() {
            return Ok(shapes);
        }
        let perimeter = perimeter_slab::perimeter_slabs_matching(self, |q| {
            q.dead != 0. || q.frame != 0. || q.seismic != 0.
        })
        .map_err(|e| e.to_string())?;
        for slab in rows {
            let sec = self
                .section(slab.section)
                .filter(|s| s.slab_section_selectable())
                .ok_or("張出し床板の断面・板厚を確認してください")?;
            if sec
                .material
                .and_then(|id| self.materials.get(id.index()))
                .is_none_or(|m| !m.density.is_finite() || m.density < 0.)
                || [slab.finish_n_mm2, slab.frame_n_mm2, slab.seismic_n_mm2]
                    .iter()
                    .any(|v| !v.is_finite() || *v < 0.)
                || match slab.tip {
                    EdgeTip::LineNPerMm(w) => !w.is_finite() || w < 0.,
                    EdgeTip::Upstand {
                        width_mm: w,
                        height_mm: h,
                    } => !(w > 0. && h > 0. && (w * h).is_finite()),
                }
            {
                return Err(
                    "張出し床板の材料・面荷重・先端荷重または立上り寸法を確認してください".into(),
                );
            }
            let mut shape = self.edge_shape(slab)?;
            let z = shape.outline[0][2];
            let outline = xy(&shape.outline);
            if outline.iter().flatten().any(|v| !v.is_finite())
                || !polygon::area(&outline).is_finite()
                || polygon::area(&outline) <= 0.
            {
                return Err("張出し床板の面積が不正です".into());
            }
            let overlaps = |pts: &[Point]| {
                (pts[0][2] - z).abs() <= 1e-6 && polygon::interiors_overlap(&outline, &xy(pts))
            };
            if shapes.iter().any(|s| overlaps(&s.outline)) {
                return Err("張出し床板同士が重なっています".into());
            }
            for inner in &self.slabs {
                let pts = inner
                    .boundary_coords(self)
                    .ok_or("既存床板の境界が未解決です")?;
                if !pts.is_empty() && overlaps(&pts) {
                    return Err(format!("床板 #{} と張出し床板が重なっています", inner.id.0));
                }
            }
            for edge in &mut shape.supports {
                self.edge_continuity(slab, edge)?;
            }
            for auto in perimeter.iter().filter(|a| overlaps(&a.boundary)) {
                let Some(edge) = shape.supports.iter_mut().find(|s| s.beam == auto.beam) else {
                    return Err(format!(
                        "別の大梁 #{} の外周スラブと重複しています",
                        auto.beam.0
                    ));
                };
                let (_, len) = self.edge_axis(edge.beam)?;
                let [a, b] = edge.range_mm;
                let start = a.min(b).max(auto.span[0] * len);
                let end = a.max(b).min(auto.span[1] * len);
                if !slab.replace_perimeter || end <= start {
                    return Err(format!("大梁 #{} の外周スラブと {start:.1}～{end:.1} mm で重複。置換範囲を確認してください",edge.beam.0));
                }
                let cover = match &slab.plan {
                    EdgePlan::Strip { profile_mm: p, .. } => p.windows(2).all(|w| {
                        let [[s, d], [t, e]] = [w[0], w[1]];
                        let depth = |x: f64| d + (e - d) * (x - s) / (t - s);
                        t == s
                            || t <= start
                            || s >= end
                            || depth(start.max(s)).min(depth(end.min(t))) >= auto.extent_mm
                    }),
                    EdgePlan::Corner { sides_mm, .. } => {
                        sides_mm[usize::from(edge.beam == slab.beam)] >= auto.extent_mm
                    }
                };
                if !cover {
                    return Err("出が外周スラブの出より小さい区間は置換できません".into());
                }
                edge.replaced_mm.push([start, end]);
            }
            shapes.push(shape);
        }
        Ok(shapes)
    }
}
