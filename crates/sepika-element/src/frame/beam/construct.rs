//! モデルデータからの [`BeamElement`] 構築。

use super::element::BeamElement;
use super::stiffness_factors::breakdown_with;
use super::WallGirderMomentAxis;
use crate::frame::section_lookup::{get_material, get_section, sec_material};
use sepika_core::ids::NodeId;
use sepika_core::model::{ElementKind, FrameSectionUse, Model};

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
            let compose =
                |i0: f64, ac: f64, centroid_mm: f64, contrib: &[(f64, f64, f64)]| -> f64 {
                    let sum_aw: f64 = contrib.iter().map(|c| c.0).sum();
                    if sum_aw <= 0.0 {
                        return i0;
                    }
                    let sum_aw_e: f64 = contrib.iter().map(|c| c.0 * c.1).sum();
                    let g = (ac * centroid_mm + sum_aw_e) / (ac + sum_aw);
                    let mut i_new = i0 + ac * (centroid_mm - g).powi(2);
                    for &(aw, e, self_i) in contrib {
                        i_new += self_i + aw * (e - g).powi(2);
                    }
                    i_new
                };

            if is_vertical_member {
                let d_col = sec.depth.max(sec.width);
                let ac = a_stiff;
                let mut contrib_y: Vec<(f64, f64, f64)> = Vec::new();
                let mut contrib_z: Vec<(f64, f64, f64)> = Vec::new();
                let mut a_add = 0.0;

                for wall in &misc_walls {
                    let (Some(bottom), Some(top)) = (wall.bottom_pair, wall.top_pair) else {
                        continue;
                    };
                    for s in 0..2 {
                        let pair = (bottom[s], top[s]);
                        if !same_pair([n0, n1], pair) {
                            continue;
                        }
                        let lww = (wall.wing_length(s) - d_col / 2.0).clamp(0.0, wall.lw);
                        if lww <= 0.0 {
                            continue;
                        }
                        require_wall_support(wall.plate.0, "袖壁", FrameSectionUse::Column)?;
                        let e_wall = wall.bottom_dir;
                        let dot_ey_signed = axis.rot[1][0] * e_wall[0]
                            + axis.rot[1][1] * e_wall[1]
                            + axis.rot[1][2] * e_wall[2];
                        let dot_ez_signed = axis.rot[2][0] * e_wall[0]
                            + axis.rot[2][1] * e_wall[1]
                            + axis.rot[2][2] * e_wall[2];
                        let dot_ey = dot_ey_signed.abs();
                        let dot_ez = dot_ez_signed.abs();

                        let aw = wall.t * lww;
                        let sign_s = if s == 0 { 1.0 } else { -1.0 };
                        let arm = d_col / 2.0 + lww / 2.0;
                        let self_i = sepika_core::section_shape::rectangle_inertia_mm4(wall.t, lww);
                        a_add += aw;
                        if dot_ey >= dot_ez {
                            contrib_y.push((aw, sign_s * arm * dot_ey_signed, self_i));
                        } else {
                            contrib_z.push((aw, sign_s * arm * dot_ez_signed, self_i));
                        }
                    }
                }

                if !contrib_y.is_empty() {
                    iz = compose(iz, ac, 0.0, &contrib_y);
                    as_y += contrib_y.iter().map(|c| c.0).sum::<f64>() / 1.2;
                }
                if !contrib_z.is_empty() {
                    iy = compose(iy, ac, 0.0, &contrib_z);
                    as_z += contrib_z.iter().map(|c| c.0).sum::<f64>() / 1.2;
                }
                a_stiff += a_add;
            } else if is_horizontal {
                let d_beam = sec.depth;
                let mut contrib: Vec<(f64, f64, f64)> = Vec::new();
                let mut a_add = 0.0;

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
                    if !matched {
                        continue;
                    }
                    let hw = (hw_raw - d_beam / 2.0).clamp(0.0, wall.h);
                    if hw <= 0.0 {
                        continue;
                    }
                    require_wall_support(wall.plate.0, "腰壁・垂れ壁", FrameSectionUse::Girder)?;
                    let aw = wall.t * hw;
                    let e_i = sign * (d_beam / 2.0 + hw / 2.0);
                    let self_i = sepika_core::section_shape::rectangle_inertia_mm4(wall.t, hw);
                    a_add += aw;
                    contrib.push((aw, e_i, self_i));
                }

                if !contrib.is_empty() {
                    let (area_mm2, centroid_mm) = factors
                        .wall_composite
                        .filter(|bending| bending.axis == WallGirderMomentAxis::SectionY)
                        .map_or((a_stiff, 0.0), |bending| {
                            (bending.area_mm2, bending.centroid_mm)
                        });
                    iz = compose(iz, area_mm2, centroid_mm, &contrib);
                    as_y += contrib.iter().map(|c| c.0).sum::<f64>() / 1.2;
                }
                a_stiff += a_add;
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
