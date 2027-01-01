//! 物理壁版の自重総量と、支持先に依存しない実領域の積分。

use super::*;
use crate::geom::polygon::{area, signed_area};
use i_overlay::core::{fill_rule::FillRule, overlay_rule::OverlayRule};
use i_overlay::float::single::SingleFloatOverlay;

/// 囲まれた壁版のDL支持方式。階重量の集計帯には影響しない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum WallDlSupport {
    LowerBeam,
    UpperBeam,
    HeightMidpoint,
}

/// 階重量生成で明示した壁自重の算入契約。未設定とケースのみを区別する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum WallWeightGenerationMode {
    Geometry,
    GravityCasesOnly,
}

/// 重量用途ごとの総量 `[N]`。配分未算定でも総量は保持する。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallWeightTotals {
    pub design_n: f64,
    pub physical_n: f64,
    pub matrix_n: f64,
}

/// 同一壁版IDの総量と実領域。位置不足は`partition_issue`に保持する。
#[derive(Clone, Debug, PartialEq)]
pub struct WallWeight {
    pub plate: crate::ids::WallPlateId,
    pub totals: WallWeightTotals,
    pub net_area_mm2: f64,
    pub design_body_n: f64,
    pub physical_body_n: f64,
    pub finish_n: f64,
    pub opening_n: f64,
    pub partition_issue: Option<String>,
    pub z_range_mm: [f64; 2],
    region: Vec<Vec<Vec<[f64; 2]>>>,
    intensity: WallWeightTotals,
    origin_xy: [f64; 2],
    axis_xy: [f64; 2],
}

type WallRegionShapes = Vec<Vec<Vec<[f64; 2]>>>;
fn clip_cells(
    region: &WallRegionShapes,
    cells: &[[f64; 4]],
    base_mm: f64,
) -> Vec<Vec<Vec<[f64; 2]>>> {
    let clips = cells
        .iter()
        .map(|&[x, z, r, t]| {
            vec![
                [x, base_mm + z],
                [r, base_mm + z],
                [r, base_mm + t],
                [x, base_mm + t],
            ]
        })
        .collect::<Vec<_>>();
    region.overlay(&clips, OverlayRule::Intersect, FillRule::NonZero)
}

impl WallWeight {
    /// 壁全体の内法領域から取り出した各部分の自重。開口部重量は位置が定まらないため分割できない。
    pub fn divided_weights(&self, g: &WallDiagram) -> Result<Vec<Self>, String> {
        if let Some(reason) = &self.partition_issue {
            return Err(format!("壁版 {}: 分割不可（{reason}）", self.plate.0));
        }
        let mut sum_mm2 = 0.;
        let mut result = Vec::new();
        for part in &g.parts {
            let region = clip_cells(&self.region, &part.cells_mm, g.corners[0][2]);
            let net_area_mm2 = shapes_area(&region);
            scalar(net_area_mm2, true, "分割後の壁実面積")?;
            sum_mm2 += net_area_mm2;
            let ratio = net_area_mm2 / self.net_area_mm2;
            result.push(Self {
                region,
                net_area_mm2,
                totals: WallWeightTotals {
                    design_n: self.totals.design_n * ratio,
                    physical_n: self.totals.physical_n * ratio,
                    matrix_n: self.totals.matrix_n * ratio,
                },
                design_body_n: self.design_body_n * ratio,
                physical_body_n: self.physical_body_n * ratio,
                finish_n: self.finish_n * ratio,
                ..self.clone()
            });
        }
        if (sum_mm2 - self.net_area_mm2).abs() > 1e-6 * self.net_area_mm2 {
            return Err("分割前後の壁実面積が一致しません".into());
        }
        Ok(result)
    }
}

fn shapes_area(shapes: &[Vec<Vec<[f64; 2]>>]) -> f64 {
    shapes
        .iter()
        .map(|s| {
            s.iter()
                .enumerate()
                .map(|(i, p)| if i == 0 { area(p) } else { -area(p) })
                .sum::<f64>()
        })
        .sum()
}

fn scalar(v: f64, positive: bool, name: &str) -> Result<(), String> {
    if !v.is_finite() || v < 0.0 || (positive && v == 0.0) {
        Err(format!("{name}が不正です"))
    } else {
        Ok(())
    }
}

fn clip_half_plane(poly: &[[f64; 2]], a: [f64; 2], b: [f64; 2]) -> Vec<[f64; 2]> {
    let dx = b[0] - a[0];
    let dz = b[1] - a[1];
    let len = dx.hypot(dz);
    let d = |p: [f64; 2]| (dx * (p[1] - a[1]) - dz * (p[0] - a[0])) / len;
    let mut out = Vec::new();
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        let dp = d(p);
        let dq = d(q);
        if dp >= 0.0 {
            out.push(p);
        }
        if (dp >= 0.0) != (dq >= 0.0) {
            let t = dp / (dp - dq);
            out.push([p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]);
        }
    }
    out
}

fn validate_polygon(poly: &[[f64; 2]]) -> Result<(), String> {
    if poly.len() < 3
        || poly.iter().flatten().any(|x| !x.is_finite())
        || !area(poly).is_finite()
        || area(poly) <= 1e-6
    {
        return Err("壁領域が縮退または不正です".into());
    }
    let cross = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        if (b[0] - a[0]).hypot(b[1] - a[1]) <= 1e-8 {
            return Err("壁領域に長さゼロの辺があります".into());
        }
        for j in i + 1..poly.len() {
            if j == i + 1 || (i == 0 && j == poly.len() - 1) {
                continue;
            }
            let c = poly[j];
            let d = poly[(j + 1) % poly.len()];
            if cross(a, b, c) * cross(a, b, d) <= 0.0
                && cross(c, d, a) * cross(c, d, b) <= 0.0
                && a[0].min(b[0]) <= c[0].max(d[0])
                && c[0].min(d[0]) <= a[0].max(b[0])
                && a[1].min(b[1]) <= c[1].max(d[1])
                && c[1].min(d[1]) <= a[1].max(b[1])
            {
                return Err("壁領域が自己交差しています".into());
            }
        }
    }
    Ok(())
}

#[derive(Debug, thiserror::Error)]
pub enum WallWeightError {
    #[error("壁版 {}: 周辺支持材の{reference}が未設定または参照不明です ({support:?})", plate.0)]
    MissingSupportReference {
        plate: crate::ids::WallPlateId,
        support: SupportMemberId,
        reference: &'static str,
    },
    #[error("{0}")]
    Invalid(String),
}

impl From<String> for WallWeightError {
    fn from(reason: String) -> Self {
        Self::Invalid(reason)
    }
}

impl From<&str> for WallWeightError {
    fn from(reason: &str) -> Self {
        Self::Invalid(reason.into())
    }
}

impl Model {
    /// 物理壁版IDごとの設計・物理・matrix総量を算定する。入力不正はID付きエラー。
    pub fn wall_weight(&self, plate: &WallPlate) -> Result<WallWeight, String> {
        self.wall_weight_checked(plate).map_err(|e| e.to_string())
    }

    /// 壁版の重量 `[N]`。内法を決める支持材の断面・材料の欠落と他の重量入力不良を区別する。
    pub fn wall_weight_checked(&self, plate: &WallPlate) -> Result<WallWeight, WallWeightError> {
        self.wall_weight_inner(plate).map_err(|e| match e {
            WallWeightError::Invalid(reason) => {
                WallWeightError::Invalid(format!("壁版 {}: {reason}", plate.id.0))
            }
            support => support,
        })
    }

    /// 壁版の設計自重に参照される鋼材を検査する。物理重量の算定は制限しない。
    pub fn validate_wall_design_self_weight(&self, plate: &WallPlate) -> Result<(), String> {
        if let Some(material) = self.wall_plate_material(plate) {
            material.validate_design_self_weight(
                &format!("壁版 {}", plate.id.0),
                "壁版のDL・地震用重量",
            )?;
        }
        Ok(())
    }

    fn wall_weight_inner(&self, plate: &WallPlate) -> Result<WallWeight, WallWeightError> {
        let arm_mm = self.wall_arm_mm(plate.id)?;
        scalar(plate.opening_weight, false, "開口部重量")?;
        for l in &plate.loads {
            scalar(l.value, false, "仕上げ・増打ち面荷重")?;
        }
        let pts = plate
            .boundary_coords(self)
            .ok_or("壁版割当領域の境界を解決できません")?;
        if pts.iter().flatten().any(|x| !x.is_finite()) {
            return Err("壁座標が不正です".into());
        }
        let origin = pts[0];
        let axis = pts
            .iter()
            .skip(1)
            .find_map(|p| {
                let dx = p[0] - origin[0];
                let dy = p[1] - origin[1];
                let l = dx.hypot(dy);
                (l > 1e-8).then_some([dx / l, dy / l])
            })
            .ok_or("壁版割当領域の境界から壁面方向を解決できません")?;
        if pts
            .iter()
            .any(|p| ((p[0] - origin[0]) * axis[1] - (p[1] - origin[1]) * axis[0]).abs() > 1e-5)
        {
            return Err("壁が同一鉛直構面にありません".into());
        }
        let (origin, axis) = if self.wall_divided(plate.id) {
            let g = self.wall_diagram(plate)?;
            (
                crate::geom::vec3::sub(g.corners[0], arm_mm),
                [g.normal[1], -g.normal[0]],
            )
        } else {
            (origin, axis)
        };
        let mut poly: Vec<_> = pts
            .iter()
            .map(|p| {
                [
                    (p[0] - origin[0]) * axis[0] + (p[1] - origin[1]) * axis[1],
                    p[2],
                ]
            })
            .collect();
        let z_range = [
            pts.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min),
            pts.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max),
        ];
        poly.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) <= 1e-8);
        if poly.len() > 1
            && (poly[0][0] - poly[poly.len() - 1][0]).hypot(poly[0][1] - poly[poly.len() - 1][1])
                <= 1e-8
        {
            poly.pop();
        }
        validate_polygon(&poly)?;
        let mut clear = poly.clone();
        let r = self
            .wall_plate_assignment_region(plate.id)
            .ok_or("壁版割当領域が未設定です")?;
        if r.boundary.len() != poly.len() {
            return Err("壁境界の支持対応が不正です".into());
        }
        let sign = signed_area(&poly).signum();
        for (i, e) in r.boundary.iter().enumerate() {
            let section = match e.support {
                SupportMemberId::Primary(id) => {
                    self.element(id).and_then(|e| self.element_section(e))
                }
                SupportMemberId::Secondary(id) => self
                    .secondary_member(id)
                    .and_then(|e| self.section(e.section?)),
            };
            let missing = |reference| WallWeightError::MissingSupportReference {
                plate: plate.id,
                support: e.support,
                reference,
            };
            let s = section.ok_or_else(|| missing("断面"))?;
            let material = s
                .material
                .and_then(|id| self.materials.get(id.index()).filter(|m| m.id == id))
                .ok_or_else(|| missing("材料"))?;
            let concrete = material.category == MaterialCategory::Concrete;
            if !concrete {
                continue;
            }
            scalar(s.width, false, "支持材幅")?;
            scalar(s.depth, false, "支持材せい")?;
            let a = poly[i];
            let b = poly[(i + 1) % poly.len()];
            let dx = b[0] - a[0];
            let dz = b[1] - a[1];
            let length = dx.hypot(dz);
            let inside = [-dz * sign / length, dx * sign / length];
            let direction = [axis[0] * inside[0], axis[1] * inside[0], inside[1]];
            let [i_mm, j_mm] = crate::face_distance::wall_support_faces_mm(
                self, e.support, direction,
            )
            .map_err(|reason| match e.support {
                SupportMemberId::Primary(id) => format!("壁支持部材 ID {}: {reason}", id.0),
                SupportMemberId::Secondary(id) => format!("壁支持二次部材 ID {}: {reason}", id.0),
            })?;
            let [start_mm, end_mm] = e.span.map(|t| i_mm + t * (j_mm - i_mm));
            if !start_mm.is_finite() || !end_mm.is_finite() {
                return Err("周辺支持材フェース距離が不正です".into());
            }
            if start_mm > 0.0 || end_mm > 0.0 {
                if (0..poly.len()).any(|j| {
                    let a = poly[j];
                    let b = poly[(j + 1) % poly.len()];
                    let c = poly[(j + 2) % poly.len()];
                    ((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) * sign < -1e-6
                }) {
                    return Err("凹壁領域の周辺材内法が未解決です".into());
                }
                let face =
                    |p: [f64; 2], d_mm: f64| [p[0] + inside[0] * d_mm, p[1] + inside[1] * d_mm];
                let a = face(a, start_mm);
                let b = face(b, end_mm);
                clear = if sign > 0.0 {
                    clip_half_plane(&clear, a, b)
                } else {
                    clip_half_plane(&clear, b, a)
                };
            }
        }
        validate_polygon(&clear)?;
        if signed_area(&clear) < 0.0 {
            clear.reverse();
        }
        let mut region = vec![vec![clear]];
        // 開口控除後の領域で内包検査すると、重複する正当な開口まで領域外になる。
        let clear_region = region.clone();
        let gross = shapes_area(&region);
        let clear_z_range = region
            .iter()
            .flatten()
            .flatten()
            .map(|p| p[1])
            .fold([f64::INFINITY, f64::NEG_INFINITY], |r, z| {
                [r[0].min(z), r[1].max(z)]
            });
        scalar(gross, true, "躯体実面積")?;
        for o in &plate.openings {
            o.validate()?;
            let [x, z] = o.offset.ok_or("開口の左下位置を入力してください")?;
            let z = z + z_range[0];
            let r = vec![
                [x, z],
                [x + o.width, z],
                [x + o.width, z + o.height],
                [x, z + o.height],
            ];
            validate_polygon(&r)?;
            let covered =
                shapes_area(&clear_region.overlay(&r, OverlayRule::Intersect, FillRule::NonZero));
            if (covered - o.width * o.height).abs() > 1e-6 * (o.width * o.height).max(1.0) {
                return Err("開口が躯体実領域の外側にあります".into());
            }
            region = region.overlay(&r, OverlayRule::Difference, FillRule::NonZero);
        }
        if let Some(row) = self
            .wall_layout(plate.id)
            .filter(|r| !r.rectangles_mm.is_empty())
        {
            region = clip_cells(&region, &row.rectangles_mm, z_range[0]);
        }
        let net = shapes_area(&region);
        if self.wall_divided(plate.id) {
            scalar(net, true, "分割壁実面積")?;
        }
        let (design, physical) = match (
            self.wall_plate_section(plate),
            self.wall_plate_material(plate),
        ) {
            (Some(s), Some(m)) => {
                let t = s.thickness.ok_or("板厚が未設定です")?;
                scalar(t, true, "板厚")?;
                scalar(m.density, true, "物理密度")?;
                let gamma = m.design_unit_weight_n_per_mm3();
                scalar(gamma, true, "設計単位重量")?;
                let physical = if matches!(
                    s.shape,
                    Some(crate::section_shape::SectionShape::RcWall { .. })
                ) {
                    crate::units::to_internal::mass_to_weight_n(
                        SectionMassProperties::try_from_section(s, Some(m), None, None)?
                            .mass_per_length
                            / 1000.0,
                    )
                } else {
                    crate::units::to_internal::mass_to_weight_n(t * m.density)
                };
                (t * gamma, physical)
            }
            (Some(_), None) => return Err("割当済み壁断面の主材料が未設定です".into()),
            (None, _) if plate.section.is_some() => return Err("壁断面の参照が不正です".into()),
            _ => (0.0, 0.0),
        };
        let finish = plate.finish_intensity();
        let intensity = WallWeightTotals {
            design_n: design + finish,
            physical_n: physical + finish,
            matrix_n: if self.wall_plate_becomes_element(plate) {
                physical
            } else {
                0.0
            },
        };
        for v in [
            design,
            physical,
            finish,
            intensity.design_n,
            intensity.physical_n,
            intensity.matrix_n,
        ] {
            scalar(v, false, "壁重量強度")?;
        }
        let totals = WallWeightTotals {
            design_n: intensity.design_n * net + plate.opening_weight,
            physical_n: intensity.physical_n * net + plate.opening_weight,
            matrix_n: intensity.matrix_n * net
                + if self.wall_plate_becomes_element(plate) {
                    plate.opening_weight
                } else {
                    0.0
                },
        };
        for v in [
            totals.design_n,
            totals.physical_n,
            totals.matrix_n,
            design * net,
            physical * net,
            finish * net,
        ] {
            scalar(v, false, "壁重量総量")?;
        }
        Ok(WallWeight {
            plate: plate.id,
            totals,
            net_area_mm2: net,
            design_body_n: design * net,
            physical_body_n: physical * net,
            finish_n: finish * net,
            opening_n: plate.opening_weight,
            partition_issue: (plate.opening_weight > 0.0)
                .then(|| "開口部重量の位置・分布が未設定".to_string()),
            z_range_mm: clear_z_range,
            region,
            intensity,
            origin_xy: [origin[0] + arm_mm[0], origin[1] + arm_mm[1]],
            axis_xy: axis,
        })
    }
}

struct WallBand {
    weight: WallWeightTotals,
    region: Vec<Vec<Vec<[f64; 2]>>>,
}

/// 支持材の i 端から j 端への全長比と、両端の壁の正味高さ \[mm\]。
pub struct WallLoadStrip {
    pub span: [f64; 2],
    pub heights_mm: [f64; 2],
}

impl WallWeight {
    /// 水平材には鉛直、鉛直材には水平に実領域を投影する。支持区間外に出ると失敗する。
    pub fn projected_strips(
        &self,
        band_mm: [f64; 2],
        axis: [[f64; 3]; 2],
        span: [f64; 2],
    ) -> Result<Vec<WallLoadStrip>, String> {
        let mut band = self.band_region(band_mm[0], band_mm[1])?;
        let vertical = (axis[1][2] - axis[0][2]).abs() > 1e-6;
        if vertical {
            if (axis[1][0] - axis[0][0]).hypot(axis[1][1] - axis[0][1]) > 1e-6 {
                return Err("斜材への壁自重の投影には対応していません".into());
            }
            for p in band.region.iter_mut().flatten().flatten() {
                p.swap(0, 1)
            }
        }
        let [start, end] = axis.map(|p| {
            if vertical {
                return p[2];
            }
            (p[0] - self.origin_xy[0]) * self.axis_xy[0]
                + (p[1] - self.origin_xy[1]) * self.axis_xy[1]
        });
        let length = end - start;
        let error = || format!("壁版 {}: 支持梁の区間に鉛直投影できません", self.plate.0);
        if !length.is_finite() || length.abs() < 1e-8 {
            return Err(error());
        }
        let mut cuts: Vec<_> = band
            .region
            .iter()
            .flatten()
            .flatten()
            .map(|p| p[0])
            .collect();
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let mut strips = Vec::new();
        for pair in cuts.windows(2) {
            let [x0, x1] = [pair[0], pair[1]];
            let mut crossings = Vec::new();
            for ring in band.region.iter().flatten() {
                for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                    if a[0].min(b[0]) >= x1 || a[0].max(b[0]) <= x0 {
                        continue;
                    }
                    crossings
                        .push([x0, x1].map(|x| a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])));
                }
            }
            // 隣接する頂点の間では交点の上下順が変わらず、開口を除いた高さは線形になる。
            crossings.sort_by(|a, b| (a[0] + a[1]).total_cmp(&(b[0] + b[1])));
            if crossings.len() % 2 != 0 {
                return Err(error());
            }
            let mut heights_mm = [0, 1].map(|j| {
                crossings
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|p| p[1][j] - p[0][j])
                    .sum::<f64>()
                    .max(0.)
            });
            if heights_mm == [0.; 2] {
                continue;
            }
            let mut positions = [x0, x1].map(|x| (x - start) / length);
            if length < 0. {
                positions.reverse();
                heights_mm.reverse();
            }
            let (lo, hi) = (span[0].min(span[1]), span[0].max(span[1]));
            if positions[0] < lo - 1e-7 || positions[1] > hi + 1e-7 {
                return Err(error());
            }
            strips.push(WallLoadStrip {
                span: positions.map(|t| t.clamp(lo, hi)),
                heights_mm,
            });
        }
        Ok(strips)
    }

    /// FL 間中央で分割する。上下端は最外の FL と SL の双方を含める。
    pub fn floor_bands(&self, stories: &[Story]) -> Result<Vec<WallStoryWeight>, String> {
        let levels = stories
            .iter()
            .map(|s| {
                s.fl_mm()
                    .ok_or_else(|| format!("階 {} の FL が未設定です", s.name))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let low = stories
            .first()
            .and_then(Story::sl_mm)
            .ok_or("最下階 SL が未設定です")?;
        let high = stories
            .last()
            .and_then(Story::sl_mm)
            .ok_or("最上階 SL が未設定です")?;
        self.bands_between(
            &levels,
            low.min(levels[0]),
            high.max(levels[levels.len() - 1]),
        )
    }

    /// 昇順の階高さ \[mm\] から各階の重量を下階順に返す。実領域を覆わない場合はエラー。
    pub fn story_bands(&self, levels: &[f64]) -> Result<Vec<WallStoryWeight>, String> {
        self.bands_between(
            levels,
            levels.first().copied().unwrap_or_default(),
            levels.last().copied().unwrap_or_default(),
        )
    }

    fn bands_between(
        &self,
        levels: &[f64],
        lower_mm: f64,
        upper_mm: f64,
    ) -> Result<Vec<WallStoryWeight>, String> {
        const EDGE_TOL_MM: f64 = 1e-6;
        if levels.len() < 2
            || levels.iter().any(|z| !z.is_finite())
            || levels.windows(2).any(|p| p[0] >= p[1])
        {
            return Err(format!("壁版 {}: 階帯境界が不正です", self.plate.0));
        }
        if self.z_range_mm[0] < lower_mm - EDGE_TOL_MM
            || self.z_range_mm[1] > upper_mm + EDGE_TOL_MM
        {
            return Err(format!(
                "壁版 {}: 実領域を覆う上下端の階帯が未定義です",
                self.plate.0
            ));
        }
        let mut lo = lower_mm;
        let mut bands = Vec::with_capacity(levels.len());
        for (i, &z) in levels.iter().enumerate() {
            let hi = levels.get(i + 1).map_or(upper_mm, |next| (z + next) / 2.0);
            bands.push(self.story_band(lo, hi)?);
            lo = hi;
        }
        let sum: f64 = bands.iter().map(|b| b.band.design_n).sum();
        if !sum.is_finite()
            || (sum - self.totals.design_n).abs() > 1e-6 * self.totals.design_n.max(1.0)
        {
            return Err(format!(
                "壁版 {}: 階帯が実領域の全量を覆いません",
                self.plate.0
            ));
        }
        Ok(bands)
    }

    /// 水平帯`[lower,upper]` `[mm]`との交差重量 `[N]`。位置不足はID付きエラー。
    pub fn band(&self, lower: f64, upper: f64) -> Result<WallWeightTotals, String> {
        Ok(self.band_region(lower, upper)?.weight)
    }

    fn band_region(&self, lower: f64, upper: f64) -> Result<WallBand, String> {
        if let Some(reason) = &self.partition_issue {
            return Err(format!("壁版 {}: 階配分未算定（{reason}）", self.plate.0));
        }
        if !lower.is_finite() || !upper.is_finite() || lower >= upper {
            return Err(format!("壁版 {}: 階帯境界が未設定・不正です", self.plate.0));
        }
        let bounds = self
            .region
            .iter()
            .flatten()
            .flatten()
            .map(|p| p[0])
            .fold([f64::INFINITY, f64::NEG_INFINITY], |r, x| {
                [r[0].min(x), r[1].max(x)]
            });
        let clip = vec![
            [bounds[0] - 1.0, lower],
            [bounds[1] + 1.0, lower],
            [bounds[1] + 1.0, upper],
            [bounds[0] - 1.0, upper],
        ];
        let region = self
            .region
            .overlay(&clip, OverlayRule::Intersect, FillRule::NonZero);
        let a = shapes_area(&region);
        for v in [
            a,
            self.intensity.design_n * a,
            self.intensity.physical_n * a,
            self.intensity.matrix_n * a,
        ] {
            scalar(v, false, "階帯交差重量")?;
        }
        Ok(WallBand {
            weight: WallWeightTotals {
                design_n: self.intensity.design_n * a,
                physical_n: self.intensity.physical_n * a,
                matrix_n: self.intensity.matrix_n * a,
            },
            region,
        })
    }
}

/// 階帯へ積分した同一物理壁版の内訳 [N, mm, t·mm²]。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallStoryWeight {
    pub plate: crate::ids::WallPlateId,
    pub total: WallWeightTotals,
    pub band: WallWeightTotals,
    pub center_xy_mm: [f64; 2],
    pub inertia_t_mm2: f64,
    /// 重心まわりの [Jx, Jy, Σm dx dy] [t·mm²]。
    pub horizontal_inertia_t_mm2: [f64; 3],
}

impl WallWeight {
    /// 有限階帯との交差総量・面積重心・物理質量の回転慣性を返す。
    pub fn story_band(&self, lower: f64, upper: f64) -> Result<WallStoryWeight, String> {
        let WallBand {
            weight: band,
            region,
        } = self.band_region(lower, upper)?;
        let mut m = [0.0; 3];
        for shape in &region {
            for (j, p) in shape.iter().enumerate() {
                let sign = if j == 0 { 1.0 } else { -1.0 };
                let orient = signed_area(p).signum() * sign;
                for i in 0..p.len() {
                    let a = p[i];
                    let b = p[(i + 1) % p.len()];
                    let cross = (a[0] * b[1] - b[0] * a[1]) * orient;
                    m[0] += cross / 2.0;
                    m[1] += (a[0] + b[0]) * cross / 6.0;
                    m[2] += (a[0] * a[0] + a[0] * b[0] + b[0] * b[0]) * cross / 12.0;
                }
            }
        }
        if m.iter().any(|v| !v.is_finite()) {
            return Err(format!(
                "壁版 {}: 階帯の面積モーメントが非有限です",
                self.plate.0
            ));
        }
        let mean = if m[0] > 0.0 { m[1] / m[0] } else { 0.0 };
        let inertia = crate::units::to_internal::weight_n_to_mass(self.intensity.physical_n)
            * (m[2] - m[0] * mean * mean).max(0.0);
        let result = WallStoryWeight {
            plate: self.plate,
            total: self.totals,
            band,
            center_xy_mm: [
                self.origin_xy[0] + self.axis_xy[0] * mean,
                self.origin_xy[1] + self.axis_xy[1] * mean,
            ],
            inertia_t_mm2: inertia,
            horizontal_inertia_t_mm2: [
                inertia * self.axis_xy[1].powi(2),
                inertia * self.axis_xy[0].powi(2),
                inertia * self.axis_xy[0] * self.axis_xy[1],
            ],
        };
        if result.center_xy_mm.iter().any(|v| !v.is_finite()) || !result.inertia_t_mm2.is_finite() {
            return Err(format!(
                "壁版 {}: 階帯の重心・慣性が非有限です",
                self.plate.0
            ));
        }
        Ok(result)
    }
}

impl Model {
    /// 保存した階帯内訳が現在の壁実領域と一致するか。DL方式は比較対象外。
    pub fn validate_wall_weight_generation(&self) -> Result<(), String> {
        self.check_wall_layout_analysis()?;
        if let Some(wall) = self.elements.iter().find(|e| {
            e.kind == super::ElementKind::Wall && !self.generated_wall_origins.contains_key(&e.id)
        }) {
            return Err(format!(
                "解析壁要素 {}: 物理壁版IDが未定義です。壁版入力へ変換して重量を再生成してください",
                wall.id.0
            ));
        }
        if self.wall_weight_generation == Some(WallWeightGenerationMode::GravityCasesOnly) {
            if let Some(w) = self.stories.iter().flat_map(|s| &s.wall_weights).next() {
                return Err(format!(
                    "壁版 {}: ケースのみ指定と幾何階内訳が混在しています。階を再生成してください",
                    w.plate.0
                ));
            }
            return Ok(());
        }
        let saved: Vec<_> = self.stories.iter().flat_map(|s| &s.wall_weights).collect();
        if self.wall_plates.is_empty() && saved.is_empty() {
            return Ok(());
        }
        let id = self
            .wall_plates
            .first()
            .map(|p| p.id)
            .or_else(|| saved.first().map(|w| w.plate))
            .unwrap();
        if self.wall_weight_generation.is_none() || self.stories.is_empty() {
            return Err(format!(
                "壁版 {}: 階重量の生成方式が未設定です。階を再生成してください",
                id.0
            ));
        }
        let errors = self.story_level_diagnostics();
        if !errors.is_empty() {
            return Err(errors.join("; "));
        }
        for p in &self.wall_plates {
            let weight = self.wall_weight(p)?;
            for (story, expected) in self.stories.iter().zip(weight.floor_bands(&self.stories)?) {
                let rows: Vec<_> = story
                    .wall_weights
                    .iter()
                    .filter(|w| w.plate == p.id)
                    .collect();
                if rows.len() != 1 || !wall_story_weights_close(rows[0], &expected) {
                    return Err(format!("壁版 {}: 階 {} の重量・物理質量内訳が現在形状と不一致です。階を再生成してください",p.id.0,story.name));
                }
            }
        }
        if saved
            .iter()
            .any(|w| !self.wall_plates.iter().any(|p| p.id == w.plate))
        {
            return Err(format!(
                "壁版 {}: 削除された壁の階内訳が残っています。階を再生成してください",
                id.0
            ));
        }
        Ok(())
    }
}
fn wall_story_weights_close(a: &WallStoryWeight, b: &WallStoryWeight) -> bool {
    let close = |x: f64, y: f64| {
        x.is_finite() && y.is_finite() && (x - y).abs() <= 1e-7 * x.abs().max(y.abs()).max(1.0)
    };
    let values = |w: &WallStoryWeight| {
        [
            w.total.design_n,
            w.total.physical_n,
            w.total.matrix_n,
            w.band.design_n,
            w.band.physical_n,
            w.band.matrix_n,
            w.center_xy_mm[0],
            w.center_xy_mm[1],
            w.inertia_t_mm2,
            w.horizontal_inertia_t_mm2[0],
            w.horizontal_inertia_t_mm2[1],
            w.horizontal_inertia_t_mm2[2],
        ]
    };
    values(a)
        .into_iter()
        .zip(values(b))
        .all(|(x, y)| close(x, y))
}
