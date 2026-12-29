//! 保有水平耐力計算の部材種別と部材群。

use super::holding_capacity::MemberRank;
use sepika_core::ids::ElemId;
use sepika_solver::nonlinear::pushover::story_response::ForceGroup;

#[derive(Debug)]
pub struct RcWallDsGeometry {
    pub plate: sepika_core::ids::WallPlateId,
    pub clear_length_mm: f64,
    pub clear_height_mm: f64,
    /// 各側柱の要素 ID、面積 [mm²]、最小断面寸法 [mm]。
    pub columns: [(ElemId, f64, f64); 2],
}

pub fn rc_wall_ds_geometry(
    wall: &sepika_core::model::ElementData,
    model: &sepika_core::model::Model,
    plate_id: Option<sepika_core::ids::WallPlateId>,
) -> Result<RcWallDsGeometry, String> {
    use sepika_core::model::{MaterialCategory, SupportMemberId};
    use sepika_core::section_shape::SectionShape;
    let plate_id = plate_id.ok_or("壁版の対応が不明です")?;
    let plate = model.wall_plate(plate_id).ok_or("壁版が未解決です")?;
    if !plate.openings.is_empty() {
        return Err(format!(
            "壁版 ID {}: 開口付きのDs判定は未対応です",
            plate_id.0
        ));
    }
    let parent = model
        .wall_regions
        .iter()
        .find(|r| r.wall_plate_ids.contains(&plate_id))
        .ok_or("壁領域が未解決です")?;
    if parent.wall_plate_ids.as_slice() != [plate_id] || !model.wall_plate_covers_region(plate) {
        return Err(format!(
            "壁版 ID {}: 単独壁と壁単体Qの負担範囲を確認できません",
            plate_id.0
        ));
    }
    let assignment = model
        .wall_plate_assignment_region(plate_id)
        .ok_or("壁版割当領域が未解決です")?;
    let g = sepika_core::model::wall_element_geometry(wall, model).ok_or("壁幾何が不正です")?;
    let points =
        [g.bottom[0], g.bottom[1], g.top[1], g.top[0]].map(|id| model.nodes[id.index()].coord);
    if points.iter().flatten().any(|v| !v.is_finite()) {
        return Err("壁の座標が非有限です".into());
    }
    if points[0][2] != points[1][2]
        || points[2][2] != points[3][2]
        || !(0..2)
            .all(|axis| points[0][axis] == points[3][axis] && points[1][axis] == points[2][axis])
    {
        return Err("矩形・同一鉛直面以外の壁は未対応です".into());
    }
    let nodes = [g.bottom[0], g.bottom[1], g.top[1], g.top[0]];
    let mut supports = Vec::new();
    for i in 0..4 {
        let candidates: Vec<_> = assignment
            .boundary
            .iter()
            .filter_map(|edge| {
                let SupportMemberId::Primary(id) = edge.support else {
                    return None;
                };
                let e = model.element(id)?;
                (e.nodes.len() == 2
                    && e.nodes.contains(&nodes[i])
                    && e.nodes.contains(&nodes[(i + 1) % 4]))
                .then_some(e)
            })
            .collect();
        if candidates.len() != 1 {
            return Err("周辺の主架構支持材を一意に解決できません".into());
        }
        supports.push(candidates[0]);
    }
    let mut columns = [(ElemId(0), 0.0, 0.0); 2];
    for (side, edge_index) in [3, 1].into_iter().enumerate() {
        let column = supports[edge_index];
        if crate::MemberKind::of_element(column, model) != crate::MemberKind::Column {
            return Err(format!("側柱 ID {}: 柱用途を確認できません", column.id.0));
        }
        for other in model
            .wall_assignment_regions
            .regions
            .iter()
            .filter(|r| r.id != assignment.id)
        {
            let Some(other_plate) = other.assignment.plate() else {
                continue;
            };
            if parent.wall_plate_ids.contains(&other_plate) {
                continue;
            }
            if other
                .boundary
                .iter()
                .any(|e| e.support == SupportMemberId::Primary(column.id))
            {
                return Err(format!(
                    "壁版 ID {}・側柱 ID {}: 壁版 ID {}と共有する側柱は未対応です",
                    plate_id.0, column.id.0, other_plate.0
                ));
            }
        }
        let section = model
            .element_section(column)
            .ok_or("側柱の断面が未設定です")?;
        for side in 0..2 {
            let end =
                model.member_at_position(column, sepika_core::model::MemberPosition::end(side));
            if end.section == column.section {
                continue;
            }
            let local = model
                .element_section(&end)
                .ok_or("側柱の端部断面が未設定です")?;
            let same_dimensions = match (&section.shape, &local.shape) {
                (
                    Some(SectionShape::RcColumnRect { b, d, .. }),
                    Some(SectionShape::RcColumnRect { b: be, d: de, .. }),
                ) => (b, d) == (be, de),
                (
                    Some(SectionShape::RcColumnCircle { d, .. }),
                    Some(SectionShape::RcColumnCircle { d: de, .. }),
                ) => d == de,
                _ => false,
            };
            if !same_dimensions {
                return Err(format!(
                    "側柱 ID {}: 端部と中央で側柱寸法が変わる壁は別途照査してください",
                    column.id.0
                ));
            }
            if !model.element_material(&end).is_some_and(|m| {
                m.category == MaterialCategory::Concrete
                    && m.fc.is_some_and(|v| v.is_finite() && v > 0.)
            }) {
                return Err(format!(
                    "側柱 ID {}: 端部のRC材料またはFcが不正です",
                    column.id.0
                ));
            }
        }
        let material = model
            .element_material(column)
            .ok_or("側柱の材料が未設定です")?;
        if material.category != MaterialCategory::Concrete
            || material.fc.filter(|v| v.is_finite() && *v > 0.0).is_none()
        {
            return Err(format!("側柱 ID {}: RC材料またはFcが不正です", column.id.0));
        }
        let (area, diameter) = match section.shape.as_ref() {
            Some(SectionShape::RcColumnRect { b, d, .. })
                if [*b, *d].iter().all(|v| v.is_finite() && *v > 0.0) =>
            {
                (b * d, b.min(*d))
            }
            Some(SectionShape::RcColumnCircle { d, .. }) if d.is_finite() && *d > 0.0 => {
                (std::f64::consts::PI * d * d / 4.0, *d)
            }
            _ => {
                return Err(format!(
                    "側柱 ID {}: RC柱の実断面寸法が不明または未対応です",
                    column.id.0
                ))
            }
        };
        columns[side] = (column.id, area, diameter);
    }
    let mut faces = [0.0; 4];
    for i in 0..4 {
        let section = model
            .element_section(supports[i])
            .ok_or("周辺材断面が未設定です")?;
        if ![section.width, section.depth]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err(format!(
                "周辺材 ID {}: 実断面寸法が不正です",
                supports[i].id.0
            ));
        }
        let material = model
            .element_material(supports[i])
            .ok_or("周辺材材料が未設定です")?;
        if material.category != MaterialCategory::Concrete
            || material.fc.filter(|v| v.is_finite() && *v > 0.0).is_none()
        {
            return Err(format!(
                "周辺材 ID {}: RC材料またはFcが不正です",
                supports[i].id.0
            ));
        }
        let direction = match i {
            0 => [0.0, 0.0, 1.0],
            1 => g.ex_bottom.map(|v| -v),
            2 => [0.0, 0.0, -1.0],
            _ => g.ex_bottom,
        };
        faces[i] = sepika_core::face_distance::wall_support_face(
            model,
            SupportMemberId::Primary(supports[i].id),
            direction,
        )?;
        if !faces[i].is_finite() || faces[i] <= 0.0 {
            return Err(format!(
                "周辺材 ID {}: 実フェース距離が不正です",
                supports[i].id.0
            ));
        }
    }
    let clear_length_mm = g.lw - faces[1] - faces[3];
    let clear_height_mm = points[3][2] - points[0][2] - faces[0] - faces[2];
    if ![clear_length_mm, clear_height_mm]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
    {
        return Err("壁板の内法寸法が非正または非有限です".into());
    }
    Ok(RcWallDsGeometry {
        plate: plate_id,
        clear_length_mm,
        clear_height_mm,
        columns,
    })
}

pub fn is_rc_wall_girder(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
) -> bool {
    use crate::MemberKind;
    use sepika_core::structure_kind::{member_structure_kind, StructureKind};

    matches!(
        MemberKind::try_of_element(elem, model),
        Ok(MemberKind::Girder)
    ) && member_structure_kind(model, elem) == StructureKind::Rc
        && sepika_element::frame::beam::is_elastic_wall_girder(model, elem)
}

/// 地上層の判定対象部材と所属層の添字をモデル順に返す。
pub fn holding_rank_members<'a>(
    model: &'a sepika_core::model::Model,
    layers: &'a [sepika_core::model::Layer],
) -> impl Iterator<Item = (&'a sepika_core::model::ElementData, usize)> {
    use sepika_core::model::ElementKind;
    model.elements.iter().filter_map(move |elem| {
        if !matches!(
            elem.kind,
            ElementKind::Wall | ElementKind::Beam | ElementKind::Brace
        ) || is_rc_wall_girder(model, elem)
        {
            return None;
        }
        let story = elem
            .nodes
            .iter()
            .filter_map(|id| model.node(*id)?.story)
            .max()?;
        let layer = layers
            .iter()
            .find(|layer| layer.top == story && super::story_metrics::is_above_ground(layer))?;
        Some((elem, layer.index))
    })
}

pub fn holding_group_for_member(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
    cut_group: Option<ForceGroup>,
) -> Option<ForceGroup> {
    use sepika_core::{model::ElementKind, section_shape::SectionShape};
    if cut_group == Some(ForceGroup::Frame)
        && matches!(elem.kind, ElementKind::Wall)
        && model
            .element_section(elem)
            .is_some_and(|section| matches!(section.shape, Some(SectionShape::RcWall { .. })))
    {
        return None;
    }
    Some(cut_group.unwrap_or(ForceGroup::Frame))
}

/// 部材の内法長さ [mm] を返す。判定不能時は部材と断面を示す。
pub fn rc_rank_clear_span(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
    section: &sepika_core::model::Section,
) -> Result<f64, String> {
    crate::rc::rc_member_clear_span(elem, model)
        .map_err(|reason| rc_rank_hold(elem, section, reason))
}

pub(super) fn rc_rank_hold(
    elem: &sepika_core::model::ElementData,
    section: &sepika_core::model::Section,
    reason: impl std::fmt::Display,
) -> String {
    format!(
        "部材 ID {}・断面 {}（ID {}）: 自動部材種別・Ds・必要保有水平耐力・合否を保留します。{reason}",
        elem.id.0, section.name, section.id.0,
    )
}

#[derive(Debug, Clone, Copy)]
struct BeamRankSide {
    tau_over_fc: f64,
    mu_nmm: f64,
    qsu_n: f64,
}

impl BeamRankSide {
    fn rank(self, qmu_n: f64) -> MemberRank {
        super::ds_group::rc_beam_type(self.tau_over_fc, self.qsu_n < qmu_n)
    }
}

fn rank_beam_sections([i, center, j]: [[BeamRankSide; 2]; 3], clear_span_mm: f64) -> MemberRank {
    let rank = |i_side: usize| {
        let (left, right) = (i[i_side], j[1 - i_side]);
        let qmu_n = (left.mu_nmm + right.mu_nmm) / clear_span_mm;
        let ranks = [left, center[0], center[1], right].map(|side| side.rank(qmu_n));
        super::member_rank::worst_rank(&ranks).expect("両端と中央を評価済み")
    };
    worst_rc_beam_rank(rank(0), rank(1))
}

/// 矩形 RC 大梁の内法長さ [mm] と確定応答から、両載荷方向の厳しい種別を返す。
pub fn rank_new_rc_beam(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
    response: &sepika_solver::nonlinear::pushover::PushoverMemberResponse,
    clear_span_mm: f64,
) -> Result<MemberRank, String> {
    use sepika_core::model::MemberPosition;
    let section = |position, axial_n, shear_n| {
        let local = model.member_at_position(elem, position);
        let error = || {
            format!(
                "部材 ID {}: RC梁の断面形状または材料が未設定です",
                elem.id.0
            )
        };
        let sec = model.element_section(&local).ok_or_else(error)?;
        let Some(sepika_core::section_shape::SectionShape::RcBeamRect { b, d, rebar }) = &sec.shape
        else {
            return Err(error());
        };
        beam_rank_sides(
            elem.id,
            sec.id,
            *b,
            *d,
            rebar,
            model.element_material(&local).ok_or_else(error)?,
            model.element_rebar_material(&local),
            model.element_shear_rebar_material(&local),
            axial_n,
            shear_n,
            clear_span_mm,
        )
    };
    if !model.has_member_end_sections(elem) {
        let [top, bottom] = section(
            MemberPosition::Center,
            response.axial,
            response.shear_strong.abs(),
        )?;
        let rank = |side: BeamRankSide| side.rank(2.0 * side.mu_nmm / clear_span_mm);
        return Ok(worst_rc_beam_rank(rank(top), rank(bottom)));
    }
    let missing = || {
        format!(
            "部材 ID {}: RC梁のi端・中央・j端の断面力を確認できません",
            elem.id.0
        )
    };
    let forces = response.member_section_forces.ok_or_else(missing)?;
    let at = |position, index: usize| {
        let [n, vy, ..] = forces[index];
        if !n.is_finite() || !vy.is_finite() {
            return Err(missing());
        }
        section(position, (-n).max(0.0), vy.abs())
    };
    Ok(rank_beam_sections(
        [
            at(MemberPosition::I, 0)?,
            at(MemberPosition::Center, 1)?,
            at(MemberPosition::J, 2)?,
        ],
        clear_span_mm,
    ))
}

#[allow(clippy::too_many_arguments)]
fn beam_rank_sides(
    elem_id: ElemId,
    section_id: sepika_core::ids::SectionId,
    b: f64,
    d: f64,
    rebar: &sepika_core::section_shape::RcBeamRebar,
    mat: &sepika_core::model::Material,
    rebar_mat: Option<&sepika_core::model::Material>,
    shear_mat: Option<&sepika_core::model::Material>,
    axial_n: f64,
    shear_n: f64,
    clear_span: f64,
) -> Result<[BeamRankSide; 2], String> {
    let error = |message: &str| format!("部材 {:?}・断面 {:?}: {}", elem_id, section_id, message);
    rebar
        .validate(b, d)
        .map_err(|_| error("配筋形状が不正です"))?;
    let fc = mat
        .fc
        .filter(|fc| *fc > 0.0)
        .ok_or_else(|| error("Fc が未設定または 0 以下です"))?;
    if !clear_span.is_finite() || clear_span <= 0.0 {
        return Err(error("内法スパンが 0 以下です"));
    }
    let sigma_y = sepika_core::material_grade::rebar_yield_strength(rebar_mat)
        .or(mat.fy)
        .ok_or_else(|| error("主筋の降伏強度を解決できません"))?;
    let sigma_wy = sepika_core::material_grade::shear_rebar_yield_strength(shear_mat)
        .ok_or_else(|| error("せん断補強筋の降伏強度を解決できません"))?;
    if rebar.is_unset() {
        return Err(error("配筋が未設定です"));
    }
    let pw = rebar.pw(b);
    let rank = |top| {
        rank_new_rc_beam_side(
            b, d, rebar, top, sigma_y, fc, pw, sigma_wy, clear_span, axial_n, shear_n,
        )
    };
    Ok([rank(true), rank(false)])
}

fn worst_rc_beam_rank(top: MemberRank, bottom: MemberRank) -> MemberRank {
    crate::secondary::member_rank::worst_rank(&[top, bottom])
        .expect("上下側のランクは空ではありません")
}

#[allow(clippy::too_many_arguments)]
fn rank_new_rc_beam_side(
    b: f64,
    d: f64,
    rebar: &sepika_core::section_shape::RcBeamRebar,
    tension_is_top: bool,
    sigma_y: f64,
    fc: f64,
    pw: f64,
    sigma_wy: f64,
    clear_span: f64,
    axial: f64,
    shear: f64,
) -> BeamRankSide {
    use sepika_section::rc_capacity::{rc_mu_simple, rc_qsu_simple, RcCapacityInput};

    let bending = rebar.bending_steel(d, tension_is_top);
    let input = RcCapacityInput {
        b,
        d,
        at: bending.tension.area_mm2,
        d_eff: bending.tension.effective_depth_mm,
        sigma_y,
        fc,
        pw,
        sigma_wy,
        clear_span,
        sigma_0: axial / (b * d),
    };
    BeamRankSide {
        mu_nmm: rc_mu_simple(&input),
        qsu_n: rc_qsu_simple(&input),
        tau_over_fc: (shear / (b * d)) / fc,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::model::Material;
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar};

    fn rebar() -> RcBeamRebar {
        RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![4, 2],
            bottom: vec![3, 2],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        }
    }

    fn side(top: bool, shear: f64) -> (MemberRank, f64, f64, f64, f64) {
        let rebar = rebar();
        let bending = rebar.bending_steel(600.0, top);
        let side = rank_new_rc_beam_side(
            300.0,
            600.0,
            &rebar,
            top,
            345.0,
            24.0,
            rebar.pw(300.0),
            295.0,
            3000.0,
            0.0,
            shear,
        );
        let qmu_n = 2. * side.mu_nmm / 3000.;
        (
            side.rank(qmu_n),
            qmu_n,
            side.qsu_n,
            bending.tension.area_mm2,
            bending.tension.effective_depth_mm,
        )
    }

    #[test]
    fn 新型_rc梁の上下引張側を個別評価する() {
        use sepika_section::rc_capacity::{rc_qmu_simple, RcCapacityInput};

        let rebar = rebar();
        let expected = |top| {
            let bending = rebar.bending_steel(600.0, top);
            rc_qmu_simple(&RcCapacityInput {
                b: 300.0,
                d: 600.0,
                at: bending.tension.area_mm2,
                d_eff: bending.tension.effective_depth_mm,
                sigma_y: 345.0,
                fc: 24.0,
                pw: rebar.pw(300.0),
                sigma_wy: 295.0,
                clear_span: 3000.0,
                sigma_0: 0.0,
            })
        };
        let top = side(true, 0.0);
        let bottom = side(false, 0.0);
        assert_eq!(top.1, expected(true));
        assert_eq!(bottom.1, expected(false));
        assert_ne!((top.3, top.4, top.1), (bottom.3, bottom.4, bottom.1));

        assert_eq!(
            worst_rc_beam_rank(MemberRank::FA, MemberRank::FD),
            MemberRank::FD
        );
        assert_eq!(
            worst_rc_beam_rank(MemberRank::FC, MemberRank::FB),
            MemberRank::FC
        );
    }

    fn rank_input() -> (Material, Material, Material) {
        let steel = |id, name: &str, fy| Material {
            id: sepika_core::ids::MaterialId(id),
            name: name.into(),
            category: sepika_core::model::MaterialCategory::Steel,
            young: 200_000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(fy),
            concrete_class: Default::default(),
            approved_rebar: Default::default(),
            strength_factor: None,
        };
        (
            Material {
                id: sepika_core::ids::MaterialId(1),
                name: "concrete".into(),
                category: sepika_core::model::MaterialCategory::Concrete,
                young: 25_000.0,
                poisson: 0.2,
                density: 0.0,
                shear: None,
                fc: Some(24.0),
                fy: None,
                concrete_class: Default::default(),
                approved_rebar: Default::default(),
                strength_factor: None,
            },
            steel(2, "SD345", 345.0),
            steel(3, "SD295", 295.0),
        )
    }

    #[test]
    fn 端部指定梁は逆符号の材端曲げ降伏と中央の上下引張を照合する() {
        let side = |mu_nmm, qsu_n| BeamRankSide {
            tau_over_fc: 0.0,
            mu_nmm,
            qsu_n,
        };
        // 内法 4 m、i 上 + j 下で 150 kN、i 下 + j 上で 100 kN。
        let i = [side(400e6, 150e3), side(100e6, 100e3)];
        let j = [side(300e6, 100e3), side(200e6, 150e3)];
        let mut center = [side(100e6, 150e3); 2];
        assert_eq!(rank_beam_sections([i, center, j], 4000.), MemberRank::FA);
        center[1].qsu_n -= 1.0;
        assert_eq!(rank_beam_sections([i, center, j], 4000.), MemberRank::FD);
        center.reverse();
        assert_eq!(rank_beam_sections([j, center, i], 4000.), MemberRank::FD);
    }

    #[test]
    fn 新型_rc梁の不正入力は識別情報付きで失敗する() {
        let rebar = rebar();
        let (mat, main_steel, shear_steel) = rank_input();
        let elem = ElemId(3);
        let section = sepika_core::ids::SectionId(4);
        let unset = RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(0.0),
            top: vec![],
            bottom: vec![],
            cover: 0.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(0.0),
                pitch: 0.0,
                legs: 0,
            },
        };
        let rank = |rebar: &RcBeamRebar, mat: &Material, rebar_mat, shear_mat, span| {
            beam_rank_sides(
                elem, section, 300.0, 600.0, rebar, mat, rebar_mat, shear_mat, 0., 0., span,
            )
        };
        let valid = rank(&rebar, &mat, Some(&main_steel), Some(&shear_steel), 3000.0);
        assert!(valid.is_ok(), "正常入力で失敗: {valid:?}");
        let assert_error = |result: Result<[BeamRankSide; 2], String>, reason: &str| {
            let error = result.unwrap_err();
            assert!(error.contains("部材 ElemId(3)"), "{error}");
            assert!(error.contains("断面 SectionId(4)"), "{error}");
            assert!(error.contains(reason), "{error}");
        };
        let mut invalid = rebar.clone();
        invalid.top[0] = 0;
        assert_error(
            rank(
                &invalid,
                &mat,
                Some(&main_steel),
                Some(&shear_steel),
                3000.0,
            ),
            "配筋形状が不正",
        );
        assert_error(
            rank(&unset, &mat, Some(&main_steel), Some(&shear_steel), 3000.0),
            "配筋が未設定",
        );
        let mut no_fc = mat.clone();
        no_fc.fc = None;
        assert_error(
            rank(
                &rebar,
                &no_fc,
                Some(&main_steel),
                Some(&shear_steel),
                3000.0,
            ),
            "Fc が未設定",
        );
        let mut zero_fc = mat.clone();
        zero_fc.fc = Some(0.0);
        assert_error(
            rank(
                &rebar,
                &zero_fc,
                Some(&main_steel),
                Some(&shear_steel),
                3000.0,
            ),
            "Fc が未設定",
        );
        assert_error(
            rank(&rebar, &mat, Some(&main_steel), Some(&shear_steel), 0.0),
            "内法スパン",
        );
        let mut no_fy = mat.clone();
        no_fy.fy = None;
        assert_error(
            rank(&rebar, &no_fy, None, Some(&shear_steel), 3000.0),
            "主筋の降伏強度",
        );
        assert_error(
            rank(&rebar, &mat, Some(&main_steel), None, 3000.0),
            "せん断補強筋の降伏強度",
        );
    }
}
