use crate::transform::LocalFrame;
use sepika_core::geom::vec3::dot;
use sepika_core::model::{
    wall_element_geometry, wall_steel_input_issue, ElementData, Model, WallShearAreaMethod,
    WallSideColumnIndex,
};
use sepika_core::section_shape::face_geometry::{Primitive, SectionGeometry};
use sepika_core::section_shape::{
    material_strip_section_properties, MaterialSectionStrip, MaterialStripSectionProperties,
    SectionShape,
};

#[derive(Clone, Copy, PartialEq)]
struct Elasticity {
    young: f64,
    shear: f64,
}

pub(super) struct ColumnSection {
    geometry: SectionGeometry,
    direction: [f64; 2],
    center: f64,
    materials: Vec<Elasticity>,
    pub extent: [f64; 2],
    pub element_index: usize,
}

pub(super) struct WallSection {
    pub columns: [Option<ColumnSection>; 2],
    length: f64,
    thickness: f64,
    material: Elasticity,
}

impl WallSection {
    fn plate_area_mm2(&self) -> f64 {
        self.thickness * self.length / sepika_core::section_shape::KAPPA_RC
    }

    fn shear_rigidity_n(&self, method: WallShearAreaMethod) -> Result<f64, String> {
        match method {
            WallShearAreaMethod::StrainEnergy => Ok(self.properties()?.shear_rigidity_n),
            WallShearAreaMethod::RectangularPlate => {
                let rigidity_n = self.material.shear * self.plate_area_mm2();
                if !rigidity_n.is_finite() || rigidity_n <= 0.0 {
                    return Err("壁板の面内せん断剛性は正の有限値が必要です".into());
                }
                Ok(rigidity_n)
            }
        }
    }

    /// モデルへ登録された壁の断面を返す。壁 ID・節点・断面の所有が一致しなければ失敗する。
    pub fn new(data: &ElementData, model: &Model) -> Result<Self, String> {
        if let Some(issue) = wall_steel_input_issue(data, model) {
            return Err(issue);
        }
        let owner = model
            .elements
            .iter()
            .find(|e| e.id == data.id && e.kind == sepika_core::model::ElementKind::Wall)
            .ok_or_else(|| format!("壁 ID {} がモデルに登録されていません", data.id.0))?;
        if owner.nodes != data.nodes || owner.section != data.section {
            return Err(format!(
                "壁 ID {} の節点または断面がモデル内の所有と一致しません",
                data.id.0
            ));
        }
        let geometry = wall_element_geometry(data, model).ok_or("壁の幾何が不正です")?;
        let section = model.element_section(data).ok_or("壁の断面が未指定です")?;
        let material = model.element_material(data).ok_or("壁の材料が未指定です")?;
        let thickness = match section.shape {
            Some(SectionShape::RcWall { thickness, .. }) => thickness,
            _ => section.thickness.unwrap_or(section.width),
        };
        let wall_young = material.young;
        let shear = material.shear_modulus();
        if !shear.is_finite() || shear <= 0.0 {
            return Err("壁のせん断弾性係数は正の有限値が必要です".into());
        }
        let mut result = Self {
            columns: [None, None],
            length: geometry.lw,
            thickness,
            material: Elasticity {
                young: wall_young,
                shear,
            },
        };
        let index = WallSideColumnIndex::build(model);
        let bindings = index.wall_replacement_bindings(data.id).map_err(|issues| {
            issues
                .iter()
                .map(|issue| crate::factory::wall_side_column_issue_message(issue, None))
                .collect::<Vec<_>>()
                .join("\n")
        })?;
        for binding in bindings {
            let element_index = model
                .elements
                .iter()
                .position(|e| e.id == binding.column)
                .ok_or("側柱の要素が存在しません")?;
            let e = &model.elements[element_index];
            let side = binding.side;
            let sec = model.element_section(e).ok_or("側柱の断面が未指定です")?;
            let shape = sec.shape.as_ref().ok_or("側柱の断面形状が未定義です")?;
            let mat = model.element_material(e).ok_or("側柱の材料が未指定です")?;
            let shear = mat.shear_modulus();
            if !shear.is_finite() || shear <= 0.0 {
                return Err("側柱のせん断弾性係数は正の有限値が必要です".into());
            }
            let materials = vec![Elasticity {
                young: mat.young,
                shear,
            }];
            let p0 = model.nodes[e.nodes[0].index()].coord;
            let p1 = model.nodes[e.nodes[1].index()].coord;
            let frame = LocalFrame::from_nodes(p0, p1, e.local_axis.ref_vector)
                .map_err(|reason| format!("側柱 ID {} の局所座標: {reason}", e.id.0))?;
            let direction = [
                dot(frame.rot[1], geometry.ex_bottom),
                dot(frame.rot[2], geometry.ex_bottom),
            ];
            if (direction[0].hypot(direction[1]) - 1.0).abs() > 1e-10 {
                return Err("側柱の材軸と壁下辺が直交していません".into());
            }
            let geometry = SectionGeometry::of(shape)?;
            let extrema: Vec<_> = geometry
                .parts
                .iter()
                .flat_map(|(p, _)| p.breaks(direction))
                .collect();
            let extent = [
                extrema.iter().copied().fold(f64::INFINITY, f64::min),
                extrema.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            ];
            result.columns[side] = Some(ColumnSection {
                geometry,
                direction,
                center: side as f64 * result.length,
                materials,
                extent,
                element_index,
            });
        }
        if ![result.length, result.thickness]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
            || std::iter::once(&result.material)
                .chain(result.columns.iter().flatten().flat_map(|c| &c.materials))
                .any(|m| ![m.young, m.shear].iter().all(|v| v.is_finite() && *v > 0.0))
        {
            return Err("壁・側柱の寸法または材料定数が不正です".into());
        }
        Ok(result)
    }

    fn strip(&self, x: f64, length_mm: f64) -> Result<MaterialSectionStrip, String> {
        let intervals: Vec<Vec<_>> = self
            .columns
            .iter()
            .flatten()
            .map(|c| {
                c.geometry
                    .parts
                    .iter()
                    .filter_map(|(p, material)| {
                        p.interval(x - c.center, c.direction)
                            .map(|span| (span, material.map(|i| c.materials[i])))
                    })
                    .collect()
            })
            .collect();
        let wall = if x >= 0.0 && x <= self.length {
            Some([-self.thickness / 2.0, self.thickness / 2.0])
        } else {
            None
        };
        let mut edges: Vec<_> = intervals
            .iter()
            .flatten()
            .flat_map(|(span, _)| *span)
            .chain(wall.into_iter().flatten())
            .collect();
        edges.sort_by(f64::total_cmp);
        edges.dedup();
        let (mut width, mut eb, mut gb) = (0.0, 0.0, 0.0);
        for pair in edges.windows(2) {
            let mid = (pair[0] + pair[1]) / 2.0;
            let mut owner: Option<Elasticity> = None;
            let mut void = false;
            for column in &intervals {
                let region = column
                    .iter()
                    .rev()
                    .find(|(span, _)| span[0] <= mid && mid <= span[1]);
                void |= region.is_some_and(|(_, mat)| mat.is_none());
                let material = region.and_then(|(_, mat)| *mat);
                if let Some(mat) = material {
                    if owner.is_some_and(|other| other != mat) {
                        return Err("異なる材料定数の側柱断面が重なっています".into());
                    }
                    owner = Some(mat);
                }
            }
            if owner.is_none() && !void && wall.is_some_and(|span| span[0] <= mid && mid <= span[1])
            {
                owner = Some(self.material);
            }
            if let Some(mat) = owner {
                let b = pair[1] - pair[0];
                width += b;
                eb += b * mat.young;
                gb += b * mat.shear;
            }
        }
        if width <= 0.0 {
            return Err("壁のせん断断面が壁長方向に分離しています".into());
        }
        Ok(MaterialSectionStrip {
            length_mm,
            width_mm: width,
            young_mpa: eb / width,
            shear_mpa: gb / width,
        })
    }

    pub fn properties(&self) -> Result<MaterialStripSectionProperties, String> {
        let mut boundaries = vec![0.0, self.length];
        for c in self.columns.iter().flatten() {
            for (p, _) in &c.geometry.parts {
                boundaries.extend(p.breaks(c.direction).iter().map(|x| x + c.center));
                boundaries.extend(
                    wall_intersections(*p, c.direction, self.thickness)
                        .iter()
                        .map(|x| x + c.center),
                );
            }
        }
        boundaries.sort_by(f64::total_cmp);
        boundaries.dedup_by(|a, b| (*a - *b).abs() <= 1e-10);
        let mut previous: Option<MaterialStripSectionProperties> = None;
        let mut stable = 0;
        for power in 0..=13 {
            let n = 1 << power;
            let mut strips = Vec::with_capacity((boundaries.len() - 1) * n);
            for pair in boundaries.windows(2) {
                let step = (pair[1] - pair[0]) / n as f64;
                for i in 0..n {
                    strips.push(self.strip(pair[0] + (i as f64 + 0.5) * step, step)?);
                }
            }
            let mut p = material_strip_section_properties(&strips)
                .ok_or("壁のせん断剛性を算定できません")?;
            p.elastic_centroid_mm += boundaries[0];
            if let Some(old) = previous {
                let values = |p: &MaterialStripSectionProperties| {
                    [p.area_mm2, p.flexural_rigidity_n_mm2, p.shear_rigidity_n]
                };
                let close = values(&p)
                    .into_iter()
                    .zip(values(&old))
                    .all(|(a, b)| (a - b).abs() <= 1e-6 * a.abs())
                    && (p.elastic_centroid_mm - old.elastic_centroid_mm).abs()
                        <= 1e-6 * (boundaries.last().unwrap() - boundaries[0]);
                stable = if close { stable + 1 } else { 0 };
                if stable >= 2 {
                    return Ok(p);
                }
            }
            previous = Some(p);
        }
        Err("壁のせん断断面積分が収束しません（相対許容差1e-6）".into())
    }
}

fn wall_intersections(p: Primitive, [a, b]: [f64; 2], thickness: f64) -> Vec<f64> {
    let mut result = Vec::new();
    for z_wall in [-thickness / 2.0, thickness / 2.0] {
        match p {
            Primitive::Circle {
                center: [y, z],
                radius,
            } => {
                let square = radius * radius - (z_wall - (-b * y + a * z)).powi(2);
                if square > 0.0 {
                    result.extend([a * y + b * z - square.sqrt(), a * y + b * z + square.sqrt()]);
                }
            }
            Primitive::Rectangle { y, z } => {
                let vertices = [[y[0], z[0]], [y[1], z[0]], [y[1], z[1]], [y[0], z[1]]];
                for i in 0..4 {
                    let [y0, z0] = vertices[i];
                    let [y1, z1] = vertices[(i + 1) % 4];
                    let v0 = -b * y0 + a * z0;
                    let v1 = -b * y1 + a * z1;
                    if v0 != v1 {
                        let t = (z_wall - v0) / (v1 - v0);
                        if (0.0..=1.0).contains(&t) {
                            result.push(a * (y0 + t * (y1 - y0)) + b * (z0 + t * (z1 - z0)));
                        }
                    }
                }
            }
        }
    }
    result
}

/// 選択した方式による開口低減前の面内せん断剛性 `[N]`。雑壁の微小剛性には既定方式を使う。
pub fn wall_shear_rigidity(data: &ElementData, model: &Model) -> Result<f64, String> {
    let seismic = sepika_core::model::wall_is_seismic(data, model);
    WallSection::new(data, model)?.shear_rigidity_n(area_method(model, seismic))
}

fn area_method(model: &Model, seismic: bool) -> WallShearAreaMethod {
    if seismic {
        model.stress_cfg.wall_shear_area_method
    } else {
        WallShearAreaMethod::StrainEnergy
    }
}

/// 仮想壁柱の開口低減後の有効せん断断面積 [mm²] を面内、面外の順で返す。
/// `seismic` は当該壁の耐震壁成立判定。
pub fn wall_shear_areas_mm2(
    data: &ElementData,
    model: &Model,
    seismic: bool,
) -> Result<[f64; 2], String> {
    let section = WallSection::new(data, model)?;
    let rigidity_n = section.shear_rigidity_n(area_method(model, seismic))?;
    let r = crate::factory::wall_opening_reduction(data, model).max(1e-6);
    Ok([
        r * rigidity_n / section.material.shear,
        r * section.plate_area_mm2(),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::section_shape::{RcCircleColumnRebar, RcRectColumnRebar};

    fn column_rebar() -> RcRectColumnRebar {
        use sepika_core::section_shape::RectColumnHoop;
        RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![6],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        }
    }

    fn circle_rebar() -> RcCircleColumnRebar {
        use sepika_core::section_shape::CircleColumnHoop;
        RcCircleColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            count: 8,
            cover: 40.0,
            hoop: CircleColumnHoop {
                kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
            },
        }
    }
    fn section(shape: &SectionShape, angle: f64) -> WallSection {
        let direction = [angle.cos(), angle.sin()];
        let geometry = SectionGeometry::of(shape).unwrap();
        let breaks: Vec<_> = geometry
            .parts
            .iter()
            .flat_map(|(p, _)| p.breaks(direction))
            .collect();
        let extent = [
            breaks.iter().copied().fold(f64::INFINITY, f64::min),
            breaks.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        ];
        let material = Elasticity {
            young: 30000.0,
            shear: 12500.0,
        };
        WallSection {
            columns: [
                Some(ColumnSection {
                    geometry,
                    direction,
                    center: 0.0,
                    materials: vec![
                        material,
                        Elasticity {
                            young: 205000.0,
                            shear: 80000.0,
                        },
                    ],
                    extent,
                    element_index: 0,
                }),
                None,
            ],
            length: 4000.0,
            thickness: 150.0,
            material,
        }
    }

    #[test]
    fn rotated_rectangle_union_matches_geometric_area() {
        let shape = SectionShape::RcColumnRect {
            b: 500.0,
            d: 800.0,
            rebar: column_rebar(),
        };
        for angle in [0.0, 0.3, 0.7, std::f64::consts::FRAC_PI_2] {
            let wall = section(&shape, angle);
            let p = wall.properties().unwrap();
            let mirrored = section(&shape, -angle).properties().unwrap();
            assert!((p.area_mm2 / mirrored.area_mm2 - 1.0).abs() < 2e-6);
            assert!((p.shear_rigidity_n / mirrored.shear_rigidity_n - 1.0).abs() < 2e-6);
            if angle == 0.0 {
                assert!((p.area_mm2 - 940000.0).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn circular_column_area_uses_exact_curved_overlap() {
        let shape = SectionShape::RcColumnCircle {
            d: 600.0,
            rebar: circle_rebar(),
        };
        let p = section(&shape, 0.0).properties().unwrap();
        let r = 300.0_f64;
        let h = 75.0_f64;
        let overlap = h * (r * r - h * h).sqrt() + r * r * (h / r).asin();
        let expected = 600000.0 + std::f64::consts::PI * r * r - overlap;
        assert!((p.area_mm2 / expected - 1.0).abs() < 2e-6);
    }

    #[test]
    fn closed_tube_void_is_not_filled_with_wall_material() {
        let shape = SectionShape::SteelBox {
            height: 600.0,
            width: 400.0,
            thick: 20.0,
            horizontal_thick: 20.0,
            corner_r: Some(0.0),
        };
        let wall = section(&shape, 0.0);
        let strip = wall.strip(100.0, 1.0).unwrap();
        assert_eq!(strip.width_mm, 40.0);
        let p = wall.properties().unwrap();
        let expected = 600000.0 - 300.0 * 150.0 + shape.calc_area();
        assert!((p.area_mm2 - expected).abs() < 1e-6);
    }

    #[test]
    fn steel_shapes_have_positive_converged_union_properties() {
        for shape in [
            SectionShape::SteelH {
                root_r: Some(0.0),
                height: 600.0,
                width: 300.0,
                web_thick: 12.0,
                flange_thick: 20.0,
            },
            SectionShape::SteelBox {
                height: 600.0,
                width: 300.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(24.0),
            },
            SectionShape::SteelAngle {
                leg_a: 200.0,
                leg_b: 150.0,
                thick: 12.0,
            },
            SectionShape::SteelChannel {
                height: 300.0,
                width: 100.0,
                web_thick: 10.0,
                flange_thick: 15.0,
            },
            SectionShape::SteelTee {
                height: 300.0,
                width: 200.0,
                web_thick: 10.0,
                flange_thick: 15.0,
            },
            SectionShape::SteelPipe {
                outer_dia: 400.0,
                thick: 12.0,
            },
            SectionShape::SteelFlatBar {
                width: 300.0,
                thick: 15.0,
            },
            SectionShape::SteelRoundBar { dia: 100.0 },
        ] {
            assert!(
                section(&shape, 0.37).properties().unwrap().shear_rigidity_n > 0.0,
                "{shape:?}"
            );
        }
    }
}
