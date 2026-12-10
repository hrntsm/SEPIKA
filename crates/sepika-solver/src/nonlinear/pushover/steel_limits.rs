use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::girder_column_faces;
use sepika_core::geom::vec3::dist;
use sepika_core::ids::ElemId;
use sepika_core::material_grade::resolve_incremental_steel_strength;
use sepika_core::model::{ElementData, EndCondition, FrameSectionUse, Model, RigidZone};
use sepika_core::section_shape::SectionShape;
use sepika_core::steel_beam_bracing::{bracing_positions, pushover_bracing_boundaries_mm};
use sepika_element::behavior::LoadedFrameResponse;
use sepika_element::frame::member_load::{FrameForceProfile, LoadedFrameSection};
use sepika_element::frame::steel_yield::SteelYieldSurface;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

mod beam;
mod column;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SteelLimitKind {
    BeamWidthThickness,
    BeamLateralBuckling,
    BeamPlasticBracing,
    ColumnWidthThickness,
    ColumnStrength,
    ColumnPlasticRotation,
    ShearGuidelineRatio,
    ShearWithBending,
    MemberUse,
}

impl SteelLimitKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::BeamWidthThickness | Self::ColumnWidthThickness => "幅厚比",
            Self::BeamLateralBuckling => "梁の横座屈耐力",
            Self::BeamPlasticBracing => "梁の塑性回転と補剛間隔",
            Self::ColumnStrength => "柱の部材耐力（一次応力、P–Δは別途照査）",
            Self::ColumnPlasticRotation => "柱の塑性回転（一次応力、P–Δは別途照査）",
            Self::ShearGuidelineRatio => "せん断による曲げ耐力低下の省略条件",
            Self::ShearWithBending => "せん断と曲げの相互作用",
            Self::MemberUse => "鋼部材の断面用途",
        }
    }
}

/// 鋼梁・鋼柱の同一載荷状態の照査。区間は実材軸i端起点 [mm]。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SteelLimitCheck {
    pub member: ElemId,
    pub interval_mm: Option<[f64; 2]>,
    pub kind: SteelLimitKind,
    /// 1.0 が限度。算定条件が確認できなければ None。
    pub ratio: Option<f64>,
    pub detail: String,
    /// 部材耐力が全塑性耐力より先行するため限度への到達で打ち切る。
    pub stop_at_capacity: bool,
    /// 塑性回転の条件が成立しないi/j可撓端。
    pub ends: [bool; 2],
}

impl SteelLimitCheck {
    /// 鋼部材の耐力の照査結果を保有水平耐力の採用根拠にできない場合はtrue。
    pub fn prevents_design_adoption(&self) -> bool {
        use SteelLimitKind::*;
        match self.kind {
            BeamWidthThickness | ColumnWidthThickness => self.ratio.is_none_or(|r| r > 1.0),
            BeamLateralBuckling | ColumnStrength => self.ratio.is_none_or(|r| r > 1.0 + 1e-9),
            ShearWithBending | MemberUse => true,
            BeamPlasticBracing | ColumnPlasticRotation | ShearGuidelineRatio => false,
        }
    }
}

pub(super) struct SteelLimits(Vec<Member>);

struct Member {
    index: usize,
    id: ElemId,
    geometry: Result<(Section, MemberGeometry), String>,
    role: Option<FrameSectionUse>,
}

enum MemberGeometry {
    Beam(beam::BeamGeometry),
    Column(column::ColumnGeometry),
}

struct Section {
    shape: SectionShape,
    yield_surface: SteelYieldSurface,
    fy_mpa: f64,
    e_mpa: f64,
    g_mpa: f64,
    iy_mm4: f64,
    iz_mm4: f64,
    j_mm4: f64,
}

#[derive(Clone, Copy)]
struct HSection {
    height_mm: f64,
    width_mm: f64,
    web_mm: f64,
    flange_mm: f64,
}

impl HSection {
    fn from_shape(shape: &SectionShape) -> Option<Self> {
        let SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            ..
        } = *shape
        else {
            return None;
        };
        Some(Self {
            height_mm: height,
            width_mm: width,
            web_mm: web_thick,
            flange_mm: flange_thick,
        })
    }

    fn clear_web_mm(self) -> f64 {
        self.height_mm - 2.0 * self.flange_mm
    }

    fn web_area_mm2(self) -> f64 {
        self.clear_web_mm() * self.web_mm
    }

    fn flange_area_mm2(self) -> f64 {
        self.width_mm * self.flange_mm
    }

    fn web_modulus_mm3(self) -> f64 {
        self.web_mm * self.clear_web_mm().powi(2) / 4.0
    }

    fn warping_mm6(self, iz_mm4: f64) -> f64 {
        iz_mm4 * (self.height_mm - self.flange_mm).powi(2) / 4.0
    }

    fn individual_width_thickness(
        self,
        section: &Section,
        axial_ratio: f64,
    ) -> (f64, &'static str) {
        let [ny_n, _, _] = section.yield_surface.capacities();
        let web_fraction = self.web_area_mm2() * section.fy_mpa / ny_n;
        let e_over_fy = (section.e_mpa / section.fy_mpa).sqrt();
        let flange_ratio = self.width_mm / (2.0 * self.flange_mm * 0.33 * e_over_fy);
        let (web_limit, formula) = if axial_ratio <= web_fraction {
            (2.4 - 0.9 * axial_ratio / web_fraction, "式(4.2.1)・(4.2.2)")
        } else {
            (1.5, "式(4.2.1)・(4.2.3)")
        };
        let web_ratio = self.clear_web_mm() / (self.web_mm * web_limit * e_over_fy);
        (web_ratio.max(flange_ratio), formula)
    }
}

impl SteelLimits {
    pub(super) fn new(model: &Model) -> Self {
        let adjacent = NodeAdjacency::primary_frame(model);
        let braces = bracing_positions(model);
        let members = model
            .elements
            .iter()
            .enumerate()
            .filter_map(|(index, elem)| {
                if !model.uses_steel_nm_end_springs(elem) {
                    return None;
                }
                let section = model.element_section(elem)?;
                let material = model.element_material(elem)?;
                let shape = section.shape.as_ref()?;
                let Some(role) = section.frame_use else {
                    return Some(Member {
                        index,
                        id: elem.id,
                        geometry: Err("N–M連成ばねを用いる鋼部材の断面用途が未設定です".into()),
                        role: None,
                    });
                };
                if !matches!(
                    (role, shape),
                    (
                        FrameSectionUse::Girder | FrameSectionUse::Beam,
                        SectionShape::SteelH { .. }
                    ) | (
                        FrameSectionUse::Column,
                        SectionShape::SteelH { .. }
                            | SectionShape::SteelBox { .. }
                            | SectionShape::SteelPipe { .. }
                    )
                ) {
                    return None;
                }
                let geometry = (|| {
                    let ends = model
                        .primary_frame_axis_end_positions(elem)?
                        .or_else(|| {
                            let [i, j] = elem.nodes.as_slice() else {
                                return None;
                            };
                            Some([model.node(*i)?.coord, model.node(*j)?.coord])
                        })
                        .ok_or("実材軸の両端を確認できません")?;
                    let length_mm = dist(ends[0], ends[1]);
                    let fy_mpa = resolve_incremental_steel_strength(section, material)?;
                    let props = Section {
                        shape: shape.clone(),
                        yield_surface: SteelYieldSurface::new(shape, fy_mpa)?,
                        fy_mpa,
                        e_mpa: material.young,
                        g_mpa: material.shear_modulus(),
                        iy_mm4: section.iy,
                        iz_mm4: section.iz,
                        j_mm4: section.resolved_j()?,
                    };
                    if ![
                        length_mm,
                        props.e_mpa,
                        props.g_mpa,
                        props.iy_mm4,
                        props.iz_mm4,
                        props.j_mm4,
                    ]
                    .into_iter()
                    .all(|v| v.is_finite() && v > 0.0)
                    {
                        return Err("座屈照査に必要な材長または断面剛性を確認できません".into());
                    }
                    let data = match role {
                        FrameSectionUse::Column => MemberGeometry::Column(
                            column::ColumnGeometry::new(model, elem, length_mm),
                        ),
                        _ => {
                            let faces = girder_column_faces(model, elem, &adjacent).map(
                                |[i, j]| -> Result<[f64; 2], String> {
                                    Ok([i?.position_mm, j?.position_mm])
                                },
                            );
                            MemberGeometry::Beam(beam::BeamGeometry {
                                length_mm,
                                flex_ends_mm: flex_ends(length_mm, model.analysis_rigid_zone(elem)),
                                boundaries_mm: pushover_bracing_boundaries_mm(
                                    model,
                                    &adjacent,
                                    elem,
                                    braces.get(&elem.id).map_or(&[], Vec::as_slice),
                                    length_mm,
                                ),
                                column_faces_mm: faces,
                            })
                        }
                    };
                    Ok((props, data))
                })();
                Some(Member {
                    index,
                    id: elem.id,
                    geometry,
                    role: Some(role),
                })
            })
            .collect();
        Self(members)
    }

    pub(super) fn evaluate(
        &self,
        responses: &[Option<LoadedFrameResponse>],
    ) -> Vec<SteelLimitCheck> {
        let mut checks = Vec::new();
        for member in &self.0 {
            let response = responses.get(member.index).and_then(Option::as_ref);
            match (&member.geometry, response) {
                (Ok((section, MemberGeometry::Beam(geometry))), Some(response)) => {
                    geometry.check(member, section, &response.section, &mut checks);
                }
                (Ok((section, MemberGeometry::Column(geometry))), Some(response)) => {
                    geometry.check(member, section, &response.section, &mut checks);
                }
                (Err(reason), _) => member.unavailable(reason, &mut checks),
                (_, None) => member.unavailable(
                    "同じ載荷状態の鋼線材の部材荷重込み断面力を確認できません",
                    &mut checks,
                ),
            }
        }
        checks
    }
}

impl Member {
    fn entry(
        &self,
        kind: SteelLimitKind,
        interval_mm: Option<[f64; 2]>,
        ratio: Option<f64>,
        detail: impl Into<String>,
    ) -> SteelLimitCheck {
        SteelLimitCheck {
            member: self.id,
            interval_mm,
            kind,
            ratio,
            detail: detail.into(),
            stop_at_capacity: false,
            ends: [false; 2],
        }
    }

    fn unavailable(&self, reason: &str, checks: &mut Vec<SteelLimitCheck>) {
        use SteelLimitKind::*;
        let kinds = match self.role {
            Some(FrameSectionUse::Column) => {
                [ColumnWidthThickness, ColumnStrength, ColumnPlasticRotation]
            }
            Some(_) => [BeamWidthThickness, BeamLateralBuckling, BeamPlasticBracing],
            None => {
                checks.push(self.entry(MemberUse, None, None, reason));
                return;
            }
        };
        for (i, kind) in kinds.into_iter().enumerate() {
            let mut check = self.entry(kind, None, None, reason);
            check.ends = [i == 2; 2];
            checks.push(check);
        }
    }
}

fn flex_ends(length_mm: f64, rigid: RigidZone) -> [f64; 2] {
    [rigid.rigid_length_i(), length_mm - rigid.rigid_length_j()]
}

fn end_forces(
    response: &LoadedFrameSection,
    [i_mm, j_mm]: [f64; 2],
    length_mm: f64,
) -> Result<[[f64; 6]; 2], String> {
    let response_j_mm = if j_mm == length_mm {
        response.length_mm()
    } else {
        j_mm
    };
    Ok([
        response.at_girder_check_end_mm(i_mm, length_mm, true)?,
        response.at_girder_check_end_mm(response_j_mm, length_mm, false)?,
    ])
}

fn is_constant(profile: &FrameForceProfile, axis: usize) -> bool {
    let value = profile.intervals[0].coefficients_n[axis][0];
    profile.intervals.iter().all(|interval| {
        let [start, linear, quadratic] = interval.coefficients_n[axis];
        start == value && linear == 0.0 && quadratic == 0.0
    })
}

fn end_moment_ratio(moments_nmm: [f64; 2]) -> f64 {
    let [i, j] = moments_nmm;
    let (major, minor) = if i.abs() >= j.abs() { (i, j) } else { (j, i) };
    if major == 0.0 {
        0.0
    } else {
        -minor / major
    }
}

fn max_abs(range: [f64; 2]) -> f64 {
    range[0].abs().max(range[1].abs())
}

fn ratio(demand: f64, capacity: f64) -> f64 {
    if demand == 0.0 {
        0.0
    } else {
        (demand / capacity.max(0.0)).min(f64::MAX)
    }
}

fn elastic_limit() -> f64 {
    1.0 / 0.6_f64.sqrt()
}

fn moment_coefficient(kappa: f64) -> f64 {
    (1.75 + 1.05 * kappa + 0.3 * kappa.powi(2)).min(2.3)
}

fn plastic_lateral_limit(kappa: f64) -> f64 {
    0.6 + 0.3 * kappa
}

fn elastic_lateral_moment_nmm(section: &Section, h: HSection, length_mm: f64, kappa: f64) -> f64 {
    let weak_euler_n = euler_n(section.e_mpa, section.iz_mm4, length_mm);
    let torsion_nmm2 = section.g_mpa * section.j_mm4
        + euler_n(section.e_mpa, h.warping_mm6(section.iz_mm4), length_mm);
    moment_coefficient(kappa) * weak_euler_n.sqrt() * torsion_nmm2.sqrt()
}

fn lateral_capacity_nmm(mp_nmm: f64, lambda: f64, plastic_limit: f64) -> f64 {
    if lambda <= plastic_limit {
        mp_nmm
    } else if lambda <= elastic_limit() {
        mp_nmm * (1.0 - 0.4 * (lambda - plastic_limit) / (elastic_limit() - plastic_limit))
    } else {
        mp_nmm / lambda.powi(2)
    }
}

fn euler_n(e_mpa: f64, inertia_mm4: f64, length_mm: f64) -> f64 {
    PI.powi(2) * e_mpa * inertia_mm4 / length_mm.powi(2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::{Dof, Dof6Mask};
    use sepika_core::ids::{MaterialId, NodeId, SectionId};
    use sepika_core::model::{ForceRegime, LocalAxis};
    use sepika_element::behavior::LocalVec;
    use sepika_element::frame::beam::MemberForces;
    use sepika_element::frame::member_load::verified_frame_strong_section_response;
    use sepika_element::transform::LocalFrame;

    #[test]
    fn undefined_steel_member_use_keeps_analysis_but_prevents_design_adoption() {
        let mut model = super::super::tests::single_column_model(235.0, 80_000.0);
        let mut section = SectionShape::SteelPipe {
            outer_dia: 200.0,
            thick: 10.0,
        }
        .to_section(SectionId(0), "200×10".into());
        section.material = Some(MaterialId(0));
        model.sections[0] = section;
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        let checks = SteelLimits::new(&model).evaluate(&[]);
        assert_eq!(checks.len(), 1);
        assert_eq!(checks[0].kind, SteelLimitKind::MemberUse);
        assert!(checks[0].prevents_design_adoption());
        assert!(!checks[0].stop_at_capacity);
        assert_eq!(checks[0].ends, [false; 2]);

        model.elements[0].force_regime = ForceRegime::Fiber;
        assert!(SteelLimits::new(&model).evaluate(&[]).is_empty());
    }

    #[test]
    fn only_restrained_connections_supply_pushover_lateral_buckling_support() {
        let length_mm = 6000.0;
        let mut model = super::super::tests::single_column_model(235.0, 80_000.0);
        model.nodes[1].coord = [length_mm, 0.0, 0.0];
        model.nodes[0].restraint = Dof6Mask::FREE;
        model.nodes[1].restraint = Dof6Mask::FREE;
        for i in 0..2 {
            let mut support = model.nodes[i].clone();
            support.id = NodeId((i + 2) as u32);
            support.coord[2] = -3000.0;
            support.restraint = Dof6Mask::FIXED;
            model.nodes.push(support);
        }
        let mut section = SectionShape::SteelH {
            height: 500.0,
            width: 200.0,
            web_thick: 10.0,
            flange_thick: 16.0,
            root_r: Some(0.0),
        }
        .to_section(SectionId(1), "H-500×200×10×16".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        section.material = Some(MaterialId(0));
        model.sections.push(section);
        let column = model.elements[0].clone();
        let axis = LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        };
        model.elements[0].section = Some(SectionId(1));
        model.elements[0].local_axis = axis;
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        for i in 0..2_u32 {
            model.elements.push(ElementData {
                id: ElemId(i + 1),
                nodes: smallvec::smallvec![NodeId(i + 2), NodeId(i)],
                end_cond: [EndCondition::Fixed, EndCondition::Pinned],
                ..column.clone()
            });
        }
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], axis.ref_vector).unwrap();
        let forces = MemberForces {
            at: vec![(0.0, [0.0; 6]), (1.0, [0.0; 6])],
        };
        let response = [Some(LoadedFrameResponse {
            nodal_residual: LocalVec {
                data: smallvec::smallvec![0.0; 12],
            },
            physical_frame_end_force_global: [0.0; 12],
            flex_face_force_local: [0.0; 12],
            section: verified_frame_strong_section_response(&frame, length_mm, &[], &forces)
                .unwrap(),
        })];
        let lateral = |model: &Model| {
            SteelLimits::new(model)
                .evaluate(&response)
                .into_iter()
                .find(|check| check.kind == SteelLimitKind::BeamLateralBuckling)
                .unwrap()
        };
        let unsupported = lateral(&model);
        assert!(unsupported.detail.contains("回転を伝達できる"));
        assert!(unsupported.prevents_design_adoption());
        let adjacent = NodeAdjacency::primary_frame(&model);
        assert!(sepika_core::steel_beam_bracing::bracing_boundaries_mm(
            &model,
            &adjacent,
            &model.elements[0],
            &[],
            length_mm,
        )
        .is_ok());

        model.nodes[0].restraint = Dof6Mask::FIXED;
        model.nodes[1].restraint = Dof6Mask::FIXED;
        assert_eq!(lateral(&model).ratio, Some(0.0));

        model.nodes[1].restraint = Dof6Mask::FREE;
        model.nodes[3].coord = [length_mm + 3000.0, 0.0, 0.0];
        model.nodes[3].restraint = Dof6Mask::FREE;
        model.elements[2].local_axis = axis;
        model.elements[2].end_cond[1] = EndCondition::Fixed;
        let unsupported = lateral(&model);
        assert!(unsupported.detail.contains("j端"));
        assert!(unsupported.prevents_design_adoption());
        assert!(sepika_core::steel_beam_bracing::bracing_boundaries_mm(
            &model,
            &adjacent,
            &model.elements[0],
            &[],
            length_mm,
        )
        .is_ok());

        model.nodes[3].restraint.set_fixed(Dof::Ux);
        assert!(lateral(&model).prevents_design_adoption());
        model.nodes[3].restraint = Dof6Mask::FREE;
        model.nodes[3].restraint.set_fixed(Dof::Uy);
        model.nodes[3].restraint.set_fixed(Dof::Rx);
        assert!(lateral(&model).prevents_design_adoption());
        model.nodes[3].restraint.set_fixed(Dof::Rz);
        assert_eq!(lateral(&model).ratio, Some(0.0));
        model.nodes[3].restraint = Dof6Mask::PINNED;
        assert!(lateral(&model).prevents_design_adoption());
        model.nodes[3].restraint = Dof6Mask::FIXED;
        model.elements[2].end_cond[0] = EndCondition::Pinned;
        assert!(lateral(&model).prevents_design_adoption());
        model.elements[2].end_cond[0] = EndCondition::Fixed;
        assert_eq!(lateral(&model).ratio, Some(0.0));

        model.nodes[3].restraint = Dof6Mask::FREE;
        let mut continuation = model.nodes[3].clone();
        continuation.id = NodeId(4);
        continuation.coord[0] += 3000.0;
        continuation.restraint = Dof6Mask::FIXED;
        model.nodes.push(continuation);
        model.elements.push(ElementData {
            id: ElemId(3),
            nodes: smallvec::smallvec![NodeId(3), NodeId(4)],
            local_axis: axis,
            end_cond: [EndCondition::Pinned, EndCondition::Fixed],
            ..column.clone()
        });
        assert!(lateral(&model).prevents_design_adoption());
        model.elements[3].end_cond[0] = EndCondition::Fixed;
        model.elements[2].end_cond[0] = EndCondition::Pinned;
        assert!(lateral(&model).prevents_design_adoption());
        model.elements[2].end_cond[0] = EndCondition::Fixed;
        assert_eq!(lateral(&model).ratio, Some(0.0));
        model.nodes[4].restraint = Dof6Mask::FREE;
        assert!(lateral(&model).prevents_design_adoption());

        model.nodes[4].restraint = Dof6Mask::PINNED;
        let mut second_support = model.nodes[4].clone();
        second_support.id = NodeId(5);
        second_support.coord = [length_mm + 6000.0, 3000.0, 0.0];
        model.nodes.push(second_support);
        model.elements.push(ElementData {
            id: ElemId(4),
            nodes: smallvec::smallvec![NodeId(3), NodeId(5)],
            local_axis: axis,
            ..column
        });
        assert_eq!(lateral(&model).ratio, Some(0.0));
        model.elements[3].end_offsets_mm[1] = [0.0, 0.0, 25.0];
        model.elements[4].end_offsets_mm[1] = [0.0, 0.0, 25.0];
        assert_eq!(lateral(&model).ratio, Some(0.0));
        model.nodes[5].coord = [length_mm + 9000.0, 0.0, 0.0];
        assert!(lateral(&model).prevents_design_adoption());

        model.elements[0].end_cond[0] = EndCondition::Pinned;
        assert!(lateral(&model).detail.contains("回転を解放した接合"));
    }
}
