//! モデルデータからの [`BeamElement`] 構築。

use super::element::BeamElement;
use super::stiffness_factors::breakdown_with;
use super::WallGirderMomentAxis;
use crate::frame::section_lookup::{get_material, get_section, sec_material};
use sepika_core::ids::NodeId;
use sepika_core::model::{
    ElementKind, FrameSectionUse, MiscWallBending, Model, PropertyBasis, RcFrameShearArea,
};
use sepika_core::section_shape::{strip_section_properties, SectionShape, KAPPA_RC};

struct WallStrip {
    length_mm: f64,
    width_mm: f64,
    arm_mm: f64,
}

impl WallStrip {
    fn area_mm2(&self) -> f64 {
        self.width_mm * self.length_mm
    }
}

fn composite_inertia_mm4(i_mm4: f64, area_mm2: f64, centroid_mm: f64, walls: &[WallStrip]) -> f64 {
    let total_mm2 = area_mm2 + walls.iter().map(WallStrip::area_mm2).sum::<f64>();
    let center_mm = (area_mm2 * centroid_mm
        + walls.iter().map(|w| w.area_mm2() * w.arm_mm).sum::<f64>())
        / total_mm2;
    i_mm4
        + area_mm2 * (centroid_mm - center_mm).powi(2)
        + walls
            .iter()
            .map(|w| {
                sepika_core::section_shape::rectangle_inertia_mm4(w.width_mm, w.length_mm)
                    + w.area_mm2() * (w.arm_mm - center_mm).powi(2)
            })
            .sum::<f64>()
}

fn composite_shear_area_mm2(depth_mm: f64, width_mm: f64, walls: &[WallStrip]) -> Option<f64> {
    let mut strips = Vec::new();
    for positive in [false, true] {
        let side = || walls.iter().filter(|w| (w.arm_mm > 0.) == positive);
        let mut ends: Vec<_> = side().map(|w| w.length_mm).collect();
        ends.sort_by(f64::total_cmp);
        ends.dedup();
        let mut from_mm = 0.;
        for end_mm in ends {
            let thickness_mm = side()
                .filter(|w| w.length_mm >= end_mm)
                .map(|w| w.width_mm)
                .sum();
            strips.push([end_mm - from_mm, thickness_mm]);
            from_mm = end_mm;
        }
        if !positive {
            strips.reverse();
            strips.push([depth_mm, width_mm]);
        }
    }
    Some(strip_section_properties(&strips)?.shear_area)
}

pub(crate) enum BeamPropertyError {
    WallSupport(String),
    Other(String),
}

impl From<String> for BeamPropertyError {
    fn from(reason: String) -> Self {
        Self::Other(reason)
    }
}

impl From<BeamPropertyError> for String {
    fn from(error: BeamPropertyError) -> Self {
        match error {
            BeamPropertyError::WallSupport(reason) | BeamPropertyError::Other(reason) => reason,
        }
    }
}

/// 材軸長 [mm] から実材端・材端フェース・材中央の断面位置 ξ を昇順で返す。
/// 材軸上で位置を確認できないフェースは含まず、同じ位置は一つにまとめる。
pub fn eval_sections_of(data: &sepika_core::model::ElementData, length: f64) -> Vec<f64> {
    let mut xs = vec![0.0, 0.5, 1.0];
    xs.extend(
        data.rigid_zone
            .face_stations(length)
            .into_iter()
            .flatten()
            .map(|(xi, _)| xi),
    );
    xs.sort_by(f64::total_cmp);
    xs.dedup();
    xs
}

pub(crate) fn member_eval_sections(
    data: &sepika_core::model::ElementData,
    model: &Model,
    length_mm: f64,
) -> Vec<f64> {
    let mut positions = eval_sections_of(data, length_mm);
    if model.has_member_end_sections(data) {
        let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
        if let Some(stations_mm) = sepika_core::face_distance::rc_member_check_positions_mm(
            model, data, &adjacency, length_mm,
        ) {
            positions.extend(stations_mm.map(|x_mm| x_mm / length_mm));
            positions.sort_by(f64::total_cmp);
            positions.dedup();
        }
    }
    positions
}

impl BeamElement {
    pub fn new(data: &sepika_core::model::ElementData, model: &Model) -> Self {
        Self::try_new(data, model).unwrap_or_else(|error| panic!("弾性梁を構築できません: {error}"))
    }

    /// 採用 G [N/mm²]・可撓部剛性の不正や、床板の協力・合成剛性の未確定は部材ID付きエラー。
    pub fn try_new(data: &sepika_core::model::ElementData, model: &Model) -> Result<Self, String> {
        let beam = Self::resolve_properties(data, model).map_err(String::from)?;
        if matches!(data.kind, sepika_core::model::ElementKind::Beam) {
            beam.checked_stiffness_flex_raw()?;
        }
        Ok(beam)
    }

    pub(crate) fn resolve_properties(
        data: &sepika_core::model::ElementData,
        model: &Model,
    ) -> Result<Self, BeamPropertyError> {
        if model.primary_frame_axis_ends(data)?.is_some() && model.element_material(data).is_none()
        {
            return Err(format!(
                "部材 ID {} i/j端の材料: 未指定または参照先がありません",
                data.id.0
            )
            .into());
        }
        let geom = crate::transform::EndGeometry::try_of_element(data, model)?;
        let [n0, n1] = geom.nodes;
        let [p0, p1] = geom.coords;
        let len = geom.length;

        let axis = geom
            .local_frame(data.local_axis.ref_vector)
            .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", data.id.0))?;
        let sec = get_section(model, data.section);
        let section_error =
            |error| format!("部材 ID {} の断面「{}」: {error}", data.id.0, sec.name);
        sec.ensure_properties_resolved().map_err(section_error)?;
        let mat = get_material(model, sec_material(model, data));

        let eval_sections = member_eval_sections(data, model, len);

        let as_y = if sec.as_y != 0.0 {
            sec.as_y
        } else {
            sepika_core::model::rect_shear_area(sec.area)
        };
        let as_z = if sec.as_z != 0.0 {
            sec.as_z
        } else {
            sepika_core::model::rect_shear_area(sec.area)
        };

        if let Some(shape) = sec.shape.as_ref() {
            super::stiffness_factors::validate_rc_concrete_material(shape, &mat)
                .map_err(section_error)?;
        }
        let (e, g) = (mat.young, mat.shear_modulus());
        if !g.is_finite() || g <= 0.0 {
            return Err(format!(
                "部材 ID {} の弾性梁のせん断弾性係数 G は正の有限値が必要です",
                data.id.0
            )
            .into());
        }
        let a_stiff = sec.area;
        let j = sec.resolved_j().map_err(section_error)?;
        let (iy, iz, as_y, as_z) = (sec.iz, sec.iy, as_z, as_y);

        let is_horizontal = sepika_core::geom::is_horizontal_member([p0, p1]);
        let factors = breakdown_with(model, data, &sec, geom)?;
        let iz = iz * factors.slab;

        let wall_girder_factor = factors.wall_girder;
        let mut a_stiff = a_stiff * wall_girder_factor;
        let mut iy = iy * wall_girder_factor;
        let mut iz = iz * wall_girder_factor;
        let j = j * wall_girder_factor;
        let mut as_y = as_y * wall_girder_factor;
        let mut as_z = as_z * wall_girder_factor;
        if let Some(bending) = factors.wall_composite {
            match bending.axis {
                WallGirderMomentAxis::SectionY => iz = bending.inertia_mm4,
                WallGirderMomentAxis::SectionZ => iy = bending.inertia_mm4,
            }
        }

        let is_concrete_member = mat.fc.is_some();
        let rect = matches!(
            sec.shape,
            Some(SectionShape::RcBeamRect { .. } | SectionShape::RcColumnRect { .. })
        ) && data.kind == ElementKind::Beam;
        let settings = model.stress_cfg.rc_frame_stiffness;
        let shear_from_shape = [sec.property_basis.as_z, sec.property_basis.as_y]
            .map(|basis| rect && basis == PropertyBasis::Shape);
        if settings.shear == RcFrameShearArea::BareRectangle {
            let bare_mm2 = sec.area / 1.5 * wall_girder_factor;
            if shear_from_shape[0] {
                as_y = bare_mm2;
            }
            if shear_from_shape[1] {
                as_z = bare_mm2;
            }
        }
        let misc_walls = if is_concrete_member {
            crate::wall::misc_wall::collect_misc_walls(model)
        } else {
            Vec::new()
        };
        if !misc_walls.is_empty() {
            let is_vertical_member = sepika_core::geom::is_vertical_axis(p0, p1);
            let require_wall_support = |wall, part, expected| {
                if data.kind != ElementKind::Beam {
                    return Ok(());
                }
                sec.require_use(expected).map_err(|reason| {
                    BeamPropertyError::WallSupport(format!(
                        "壁版 {wall} の{part}合成・部材 ID {}: {reason}",
                        data.id.0
                    ))
                })
            };

            let same_pair = |a: [NodeId; 2], b: (NodeId, NodeId)| -> bool {
                (a[0] == b.0 && a[1] == b.1) || (a[0] == b.1 && a[1] == b.0)
            };
            let mut slit = [super::slit::SlitPlane::default(); 2];
            let mut by_plane: [Vec<WallStrip>; 2] = Default::default();
            let [i_mm, j_mm] = data.end_offsets_mm;
            let offset_mm = std::array::from_fn(|k| (i_mm[k] + j_mm[k]) * 0.5);
            let dimensions = [[sec.depth, sec.width], [sec.width, sec.depth]];
            if is_vertical_member {
                for wall in &misc_walls {
                    let (Some(bottom), Some(top)) = (wall.bottom_pair, wall.top_pair) else {
                        continue;
                    };
                    for s in 0..2 {
                        let pair = (bottom[s], top[s]);
                        if !same_pair([n0, n1], pair) {
                            continue;
                        }
                        let raw_mm = wall.wing_length(s);
                        if raw_mm <= 0. {
                            continue;
                        }
                        let direction = wall.bottom_dir.map(|x| if s == 0 { x } else { -x });
                        let projection =
                            [1, 2].map(|k| sepika_core::geom::vec3::dot(axis.rot[k], direction));
                        let plane = usize::from(projection[1].abs() > projection[0].abs());
                        let depth_mm = dimensions[plane][0];
                        let face_mm =
                            depth_mm / 2. + sepika_core::geom::vec3::dot(offset_mm, direction);
                        let length_mm = (raw_mm - face_mm).clamp(0., wall.lw);
                        if length_mm <= 0. {
                            continue;
                        }
                        require_wall_support(wall.plate.0, "袖壁", FrameSectionUse::Column)?;
                        if wall.slit.both_beam_faces() {
                            slit[plane].manual = true;
                            continue;
                        }
                        by_plane[plane].push(WallStrip {
                            length_mm,
                            width_mm: wall.t,
                            arm_mm: projection[plane] * (depth_mm + length_mm) / 2.,
                        });
                    }
                }
            } else if is_horizontal {
                let d_beam = sec.depth;
                for wall in &misc_walls {
                    let on = |pair: Option<[NodeId; 2]>| -> bool {
                        pair.is_some_and(|p| same_pair([n0, n1], (p[0], p[1])))
                    };
                    let (matched, hw_raw, sign) = if on(wall.bottom_pair) {
                        (true, wall.strip_height(false), 1.0)
                    } else if on(wall.top_pair) {
                        (true, wall.strip_height(true), -1.0)
                    } else {
                        (false, 0.0, 0.0)
                    };
                    if !matched || hw_raw <= 0. {
                        continue;
                    }
                    let hw = (hw_raw - sign * offset_mm[2] - d_beam / 2.0).clamp(0.0, wall.h);
                    if hw <= 0.0 {
                        continue;
                    }
                    require_wall_support(wall.plate.0, "腰壁・垂れ壁", FrameSectionUse::Girder)?;
                    if wall.slit.column_face == [true; 2] {
                        slit[0].add_strip(
                            wall,
                            sign,
                            hw,
                            wall.bottom_pair.is_some_and(|b| b[1] == n0)
                                || wall.top_pair.is_some_and(|t| t[1] == n0),
                            model
                                .wall_plate(wall.plate)
                                .map_or(usize::MAX, |p| p.openings.len()),
                        );
                        continue;
                    }
                    by_plane[0].push(WallStrip {
                        length_mm: hw,
                        width_mm: wall.t,
                        arm_mm: sign * (d_beam + hw) / 2.,
                    });
                }
            }
            for (plane, (inertia, shear_area)) in [(&mut iz, &mut as_y), (&mut iy, &mut as_z)]
                .into_iter()
                .enumerate()
            {
                let strips = &by_plane[plane];
                if !strips.is_empty() {
                    let [depth_mm, width_mm] = dimensions[plane];
                    let added_mm2 = strips.iter().map(WallStrip::area_mm2).sum::<f64>();
                    let bending = factors.wall_composite.filter(|b| {
                        matches!(
                            (plane, b.axis),
                            (0, WallGirderMomentAxis::SectionY)
                                | (1, WallGirderMomentAxis::SectionZ)
                        )
                    });
                    if rect && settings.bending == MiscWallBending::OriginalDepth {
                        *inertia += added_mm2 * depth_mm.powi(2) / 12.;
                    } else {
                        let (area_mm2, centroid_mm) = bending
                            .map_or((sec.area * wall_girder_factor, 0.), |b| {
                                (b.area_mm2, b.centroid_mm)
                            });
                        *inertia = composite_inertia_mm4(*inertia, area_mm2, centroid_mm, strips);
                    }
                    if shear_from_shape[plane] {
                        if settings.shear == RcFrameShearArea::StrainEnergy {
                            let composite_mm2 = composite_shear_area_mm2(
                                depth_mm, width_mm, strips,
                            )
                            .ok_or_else(|| {
                                format!(
                                    "部材 ID {} の雑壁付き断面のせん断有効断面積を算定できません",
                                    data.id.0
                                )
                            })?;
                            *shear_area = composite_mm2
                                + (wall_girder_factor - 1.) * depth_mm * width_mm / KAPPA_RC;
                        }
                    } else {
                        *shear_area += added_mm2 / KAPPA_RC;
                    }
                    if !is_vertical_member || !settings.exclude_wings_from_column_area {
                        a_stiff += added_mm2;
                    }
                }
                if let Some([ei, ga]) = slit[plane]
                    .factors(
                        model,
                        data,
                        plane,
                        sec.depth,
                        rect && strips.is_empty()
                            && factors.wall_composite.is_none()
                            && wall_girder_factor == 1.,
                    )
                    .map_err(BeamPropertyError::WallSupport)?
                {
                    *inertia *= ei;
                    *shear_area *= ga;
                }
            }
        }

        let (mass_properties, mass_properties_error) = match model.element_mass_properties(data) {
            Ok(properties) => (properties, None),
            Err(error) => (Default::default(), Some(error)),
        };

        let beam = Self {
            id: data.id,
            e,
            g,
            a: a_stiff,
            iy,
            iz,
            j,
            as_y,
            as_z,
            length: len,
            mass_properties,
            mass_properties_error,
            nodes: [n0, n1],
            axis,
            rigid: model.analysis_rigid_zone(data),
            full_span_girder_loads: model.stress_cfg.full_span_girder_loads
                && model.is_girder(data.id),
            end_cond: data.end_cond,
            torsion_release: [super::torsion::i_end_torsion_release(data, model), false],
            eval_sections,
            section: data.section,
            material: sec_material(model, data),
            committed_disp: [0.0; 12],
            trial_disp: [0.0; 12],
            committed_member_loads: Vec::new(),
            trial_member_loads: Vec::new(),
            local_stiffness_cache: std::sync::OnceLock::new(),
        };
        Ok(beam)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 片側と両側の雑壁でせん断有効断面積の増減が逆転する() {
        let strip = |length_mm: f64, sign: f64| WallStrip {
            length_mm,
            width_mm: 150.,
            arm_mm: sign * (750. + length_mm) / 2.,
        };
        let shear = |walls: &[WallStrip]| composite_shear_area_mm2(750., 350., walls).unwrap();
        assert!((shear(&[]) - 218_750.).abs() < 1e-6);
        assert!((shear(&[strip(1250., -1.)]) - 314_200.683_668).abs() < 1e-6);
        for sign in [-1., 1.] {
            let both = [strip(450., -sign), strip(500., sign)];
            assert!((shear(&both) - 368_258.242_712).abs() < 1e-6);
        }
        assert!(composite_shear_area_mm2(0., 350., &[]).is_none());
    }
}
