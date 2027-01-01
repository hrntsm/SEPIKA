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

/// 柱・梁の面から測った雑壁の張出し。plane は局所 y, z の順。
#[derive(Clone, Copy, Debug)]
pub struct AttachedStrip {
    pub plate: sepika_core::ids::WallPlateId,
    pub plane: usize,
    pub projection: f64,
    pub length_mm: f64,
    pub detached: bool,
    pub cut_at_end: [bool; 2],
}

fn attached_strip(
    data: &sepika_core::model::ElementData,
    geom: &crate::transform::EndGeometry,
    rot: [[f64; 3]; 3],
    wall: &crate::wall::misc_wall::InFrameMiscWallGeometry,
    depths_mm: [f64; 2],
) -> Option<AttachedStrip> {
    let [i, j] = data.end_offsets_mm;
    let offset = std::array::from_fn(|k| (i[k] + j[k]) / 2.);
    let [p0, p1] = geom.coords;
    let same = |pair: [NodeId; 2]| geom.nodes == pair || geom.nodes == [pair[1], pair[0]];
    let (plane, projection, raw_mm, max_mm, eccentricity_mm, cut_at_end) =
        if sepika_core::geom::is_vertical_axis(p0, p1) {
            let (bottom, top) = (wall.bottom_pair?, wall.top_pair?);
            let side = (0..2).find(|&s| same([bottom[s], top[s]]))?;
            if wall.slit.column_face[side] {
                return None;
            }
            let direction = wall.bottom_dir.map(|x| if side == 0 { x } else { -x });
            let projections = [1, 2].map(|k| sepika_core::geom::vec3::dot(rot[k], direction));
            let plane = usize::from(projections[1].abs() > projections[0].abs());
            (
                plane,
                projections[plane],
                wall.wing_length(side),
                wall.lw,
                sepika_core::geom::vec3::dot(offset, direction),
                geom.nodes
                    .map(|node| wall.slit.beam_face[usize::from(node == top[side])]),
            )
        } else if sepika_core::geom::is_horizontal_member(geom.coords) {
            let (top, right) = if let Some([_, right]) = wall.bottom_pair.filter(|&pair| same(pair))
            {
                (false, right)
            } else if let Some([_, right]) = wall.top_pair.filter(|&pair| same(pair)) {
                (true, right)
            } else {
                return None;
            };
            if wall.slit.beam_face[usize::from(top)] {
                return None;
            }
            let sign = if top { -1. } else { 1. };
            (
                0,
                sign,
                wall.strip_height(top),
                wall.h,
                sign * offset[2],
                geom.nodes
                    .map(|node| wall.slit.column_face[usize::from(node == right)]),
            )
        } else {
            return None;
        };
    let length_mm = if raw_mm <= 0. {
        0.
    } else {
        (raw_mm - (depths_mm[plane] / 2. + eccentricity_mm)).clamp(0., max_mm)
    };
    Some(AttachedStrip {
        plate: wall.plate,
        plane,
        projection,
        length_mm,
        detached: cut_at_end == [true; 2],
        cut_at_end,
    })
}

/// 断面せい・幅 \[mm\] に対する雑壁の取付き。開口が部材面に達する場合は張出し0。材軸不正時はエラー。
pub fn attached_strips(
    model: &Model,
    data: &sepika_core::model::ElementData,
    depths_mm: [f64; 2],
) -> Result<Vec<AttachedStrip>, String> {
    let geom = crate::transform::EndGeometry::try_of_element(data, model)?;
    let rot = geom.local_frame(data.local_axis.ref_vector)?.rot;
    Ok(crate::wall::misc_wall::collect_misc_walls(model)
        .iter()
        .filter_map(|wall| attached_strip(data, &geom, rot, wall, depths_mm))
        .collect())
}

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

/// 材軸長 \[mm\] から実材端・材端フェース・材中央の断面位置 ξ を昇順で返す。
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

/// 元材の弾性断面性能。配列は局所 Iz, Iy \[mm⁴\]、Asy, Asz, A \[mm²\]、J \[mm⁴\] の順。
#[derive(Clone, Copy, Debug)]
pub struct BeamStiffnessBasis {
    pub section: [f64; 6],
    pub slab_iz_mm4: f64,
    pub wall_girder: [f64; 6],
    pub factors: super::StiffnessBreakdown,
    pub misc_bending: [Option<MiscWallBending>; 2],
    pub misc_shear_energy: [bool; 2],
    pub exclude_wings: bool,
    pub bare_shear: [bool; 2],
    /// 元材の完全スリットで採用した EI, GA 倍率。局所 y, z 変位順。
    pub slit: [Option<[f64; 2]>; 2],
}

impl BeamElement {
    pub fn new(data: &sepika_core::model::ElementData, model: &Model) -> Self {
        Self::try_new(data, model).unwrap_or_else(|error| panic!("弾性梁を構築できません: {error}"))
    }

    /// 採用 G [N/mm²]・可撓部剛性の不正や、床板の協力・合成剛性の未確定は部材ID付きエラー。
    pub fn try_new(data: &sepika_core::model::ElementData, model: &Model) -> Result<Self, String> {
        Self::try_new_with_basis(data, model).map(|(beam, _)| beam)
    }

    /// 弾性梁と断面性能の算定過程を同時に返す。分割壁と部材別の剛性倍率を適用する前の値。
    pub fn try_new_with_basis(
        data: &sepika_core::model::ElementData,
        model: &Model,
    ) -> Result<(Self, BeamStiffnessBasis), String> {
        let (beam, basis) = Self::resolve_properties(data, model).map_err(String::from)?;
        if matches!(data.kind, sepika_core::model::ElementKind::Beam) {
            beam.checked_stiffness_flex_raw()?;
        }
        Ok((beam, basis))
    }

    pub(crate) fn resolve_properties(
        data: &sepika_core::model::ElementData,
        model: &Model,
    ) -> Result<(Self, BeamStiffnessBasis), BeamPropertyError> {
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

        let factors = breakdown_with(model, data, &sec, geom)?;
        let section = [iz, iy, as_y, as_z, a_stiff, j];
        let iz = iz * factors.slab;
        let slab_iz_mm4 = iz;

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

        let mut basis = BeamStiffnessBasis {
            section,
            slab_iz_mm4,
            wall_girder: [iz, iy, as_y, as_z, a_stiff, j],
            factors,
            misc_bending: [None; 2],
            misc_shear_energy: [false; 2],
            exclude_wings: false,
            bare_shear: [false; 2],
            slit: [None; 2],
        };
        let is_concrete_member = mat.fc.is_some();
        let rect = matches!(
            sec.shape,
            Some(SectionShape::RcBeamRect { .. } | SectionShape::RcColumnRect { .. })
        ) && data.kind == ElementKind::Beam;
        let settings = model.stress_cfg.rc_frame_stiffness;
        let shear_from_shape = [sec.property_basis.as_z, sec.property_basis.as_y]
            .map(|basis| rect && basis == PropertyBasis::Shape);
        if settings.shear == RcFrameShearArea::BareRectangle {
            basis.bare_shear = shear_from_shape;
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

            let mut slit = [super::slit::SlitPlane::default(); 2];
            let mut by_plane: [Vec<WallStrip>; 2] = Default::default();
            let dimensions = [[sec.depth, sec.width], [sec.width, sec.depth]];
            for wall in &misc_walls {
                let Some(strip) =
                    attached_strip(data, &geom, axis.rot, wall, [sec.depth, sec.width])
                else {
                    continue;
                };
                if strip.length_mm <= 0. {
                    continue;
                }
                let plane = strip.plane;
                if is_vertical_member {
                    require_wall_support(wall.plate.0, "袖壁", FrameSectionUse::Column)?;
                } else {
                    require_wall_support(wall.plate.0, "腰壁・垂れ壁", FrameSectionUse::Girder)?;
                }
                if strip.detached {
                    if is_vertical_member {
                        slit[plane].manual = true;
                    } else {
                        slit[0].add_strip(
                            wall,
                            strip.projection,
                            strip.length_mm,
                            wall.bottom_pair.is_some_and(|b| b[1] == n0)
                                || wall.top_pair.is_some_and(|t| t[1] == n0),
                            model
                                .wall_plate(wall.plate)
                                .map_or(usize::MAX, |p| p.openings.len()),
                        );
                    }
                    continue;
                }
                by_plane[plane].push(WallStrip {
                    length_mm: strip.length_mm,
                    width_mm: wall.t,
                    arm_mm: strip.projection * (dimensions[plane][0] + strip.length_mm) / 2.,
                });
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
                        basis.misc_bending[plane] = Some(MiscWallBending::OriginalDepth);
                        *inertia += added_mm2 * depth_mm.powi(2) / 12.;
                    } else {
                        basis.misc_bending[plane] = Some(MiscWallBending::Composite);
                        let (area_mm2, centroid_mm) = bending
                            .map_or((sec.area * wall_girder_factor, 0.), |b| {
                                (b.area_mm2, b.centroid_mm)
                            });
                        *inertia = composite_inertia_mm4(*inertia, area_mm2, centroid_mm, strips);
                    }
                    if shear_from_shape[plane] {
                        if settings.shear == RcFrameShearArea::StrainEnergy {
                            basis.misc_shear_energy[plane] = true;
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
                    } else {
                        basis.exclude_wings = true;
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
                    basis.slit[plane] = Some([ei, ga]);
                    *inertia *= ei;
                    *shear_area *= ga;
                }
            }
        }

        let (mass_properties, mass_properties_error) =
            match model.analysis_element_mass_properties(data) {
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
            rotations: model.elastic_member(data.id).rotations,
            column_base: model.column_base_springs(data),
            post_restraints: model.post_restraints(data.id),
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
        Ok((beam, basis))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 腰壁と垂れ壁のある梁の初期剛性は可撓長ごとに実験論文の計算値を再現する() {
        // 田尻（2018）図1・表2・式(1)・表6のNo.1、No.2。載荷実験の実測値とは区別する。
        for (width_mm, expected_kn_mm) in [(100., [366., 175.]), (60., [249., 118.])] {
            let strips = [
                WallStrip {
                    length_mm: 500.,
                    width_mm,
                    arm_mm: 425.,
                },
                WallStrip {
                    length_mm: 150.,
                    width_mm,
                    arm_mm: -250.,
                },
            ];
            let i_mm4 = composite_inertia_mm4(
                sepika_core::section_shape::rectangle_inertia_mm4(250., 350.),
                87500.,
                0.,
                &strips,
            );
            let as_mm2 = composite_shear_area_mm2(350., 250., &strips).unwrap();
            let ei_nmm2 = 27500. * i_mm4;
            let gas_n = 27500. / 2.4 * as_mm2;
            for (l_mm, expected) in [1150_f64, 1550.].into_iter().zip(expected_kn_mm) {
                let k_kn_mm = 0.001 / (l_mm.powi(3) / (3. * ei_nmm2) + l_mm / gas_n);
                assert!(
                    (k_kn_mm - expected).abs() < 0.5,
                    "{width_mm} {l_mm} {k_kn_mm}"
                );
            }
        }
    }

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
