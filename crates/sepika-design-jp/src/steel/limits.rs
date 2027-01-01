use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::girder_column_faces;
use sepika_core::geom::vec3::dist;
use sepika_core::ids::ElemId;
use sepika_core::material_grade::resolve_incremental_steel_strength;
#[cfg(test)]
use sepika_core::model::EndCondition;
use sepika_core::model::{ElementData, FrameSectionUse, MemberPosition, Model, RigidZone};
use sepika_core::section_shape::SectionShape;
use sepika_core::steel_beam_bracing::{bracing_positions, pushover_bracing_boundaries_mm};
use sepika_element::behavior::ElementBehavior;
use sepika_element::behavior::LoadedFrameResponse;
use sepika_element::frame::member_load::{FrameForceProfile, LoadedFrameSection};
use sepika_element::frame::steel_yield::SteelYieldSurface;
use sepika_section::steel_buckling::{
    self, elastic_limit, moment_coefficient, plastic_lateral_limit,
};
use sepika_solver::nonlinear::pushover::{SteelEvaluation, SteelLimitCheck, SteelLimitKind};
use std::f64::consts::PI;

mod beam;
mod brace;
mod column;
pub use brace::brace_diagnostic;

pub fn steel_diagnostic(check: &SteelLimitCheck) -> Option<sepika_core::diagnostic::Diagnostic> {
    use sepika_core::diagnostic::Diagnostic;
    use SteelLimitKind::*;
    let warning = check.width_thickness_warning();
    let code = match (check.kind, warning.is_some()) {
        (BeamWidthThickness, true) => "D07004",
        (ColumnWidthThickness, true) => "D07005",
        (ShortShearSpanWarning, _) => "D07006",
        (BeamUniformBracing, _) if !check.prevents_design_adoption() => "D07043",
        _ if !check.prevents_design_adoption() => return None,
        (BeamWidthThickness, false) => "D07007",
        (ColumnWidthThickness, false) => "D07008",
        (BeamUniformBracing, _) => "D07009",
        (BeamLateralBuckling, _) => "D07010",
        (BeamPlasticBracing, _) => "D07011",
        (ColumnStrength, _) => "D07012",
        (MemberUse, _) => "D07013",
        (ShearWithBending, _) => "D07014",
        _ => return None,
    };
    let reason = warning.unwrap_or_else(|| check.kind.label());
    let ratio = check
        .ratio
        .map(|r| format!(" 判定比 {r:.4}"))
        .unwrap_or_default();
    let mut d =
        Diagnostic::warning(code, format!("{reason}{ratio} {}", check.detail)).member(check.member);
    d.position = check
        .at_i
        .map(|i| {
            if i {
                "i端".to_owned()
            } else {
                "j端".to_owned()
            }
        })
        .or_else(|| check.interval_mm.map(|[a, b]| format!("{a}～{b} mm")));
    Some(d)
}

pub trait SteelLimitCriteria {
    fn width_thickness_warning(&self) -> Option<&'static str>;
    fn prevents_design_adoption(&self) -> bool;
}
impl SteelLimitCriteria for SteelLimitCheck {
    /// 幅厚比超過時に設計者が確認する事項。判定比が未算定なら警告対象に含めない。
    fn width_thickness_warning(&self) -> Option<&'static str> {
        if !self.ratio.is_some_and(|r| r.is_finite() && r > 1.0) {
            return None;
        }
        match self.kind {
            SteelLimitKind::BeamWidthThickness => Some("幅厚比超過。第5章の梁の前提外です。局部座屈による急激な耐力低下のおそれを別途確認してください。"),
            SteelLimitKind::ColumnWidthThickness => Some("幅厚比超過。第6章の圧縮柱の耐力式は適用できません。局部座屈による急激な耐力低下のおそれを別途確認してください。"),
            _ => None,
        }
    }

    /// 鋼部材の耐力の照査結果を保有水平耐力の採用根拠にできない場合はtrue。
    fn prevents_design_adoption(&self) -> bool {
        use SteelLimitKind::*;
        match self.kind {
            BeamUniformBracing => self.ratio.is_none_or(|r| r > 1.0),
            BeamWidthThickness | ColumnWidthThickness => self.ratio.is_none_or(|r| !r.is_finite()),
            BeamLateralBuckling | ColumnStrength => self.ratio.is_none_or(|r| r > 1.0 + 1e-9),
            ShearWithBending | MemberUse => true,
            BeamPlasticBracing => self.ends.iter().any(|restricted| *restricted),
            ColumnPlasticRotation
            | ShearGuidelineRatio
            | BeamBracedByLayout
            | ShortShearSpanWarning => false,
        }
    }
}

impl SteelEvaluation for SteelLimits {
    fn new(model: &Model) -> Self {
        Self::new(model)
    }
    fn needs_responses(&self) -> bool {
        !self.members.is_empty()
    }
    fn initial_checks(&self) -> &[SteelLimitCheck] {
        &self.uniform
    }
    fn material_issue(&self, model: &Model) -> Option<String> {
        super::scope::steel_holding_material_issue(model)
    }
    fn evaluate_step(
        &self,
        model: &Model,
        responses: &[Option<LoadedFrameResponse>],
        behaviors: &[Box<dyn ElementBehavior>],
    ) -> Vec<SteelLimitCheck> {
        let mut checks = self.evaluate(responses);
        for (element, behavior) in model.elements.iter().zip(behaviors) {
            let Some(ends) = behavior.steel_end_shear_bending() else {
                continue;
            };
            let directions = if matches!(
                model
                    .element_section(element)
                    .and_then(|section| section.shape.as_ref()),
                Some(sepika_core::section_shape::SectionShape::SteelPipe { .. })
            ) {
                ["せん断合力", ""]
            } else {
                ["z曲げ面", "y曲げ面"]
            };
            for (end, status) in ends.into_iter().enumerate() {
                let end_name = ["i端", "j端"][end];
                for ((axis, ratio), factor) in directions
                    .into_iter()
                    .zip(status.guideline_ratio)
                    .zip(status.reduction)
                {
                    if ratio.is_some() || factor < 1.0 {
                        let mut detail = format!("{end_name} {axis}");
                        if factor < 1.0 {
                            detail.push_str(&format!(" 曲げ耐力の低減係数 {factor:.3}"));
                        }
                        checks.push(SteelLimitCheck {
                            at_i: Some(end == 0),
                            member: element.id,
                            interval_mm: None,
                            kind: SteelLimitKind::ShearGuidelineRatio,
                            ratio,
                            detail,
                            stop_at_capacity: false,
                            ends: [false; 2],
                        });
                    }
                }
                if status.short_span_warning {
                    checks.push(SteelLimitCheck {
                        at_i: Some(end == 0),
                        member: element.id,
                        interval_mm: None,
                        kind: SteelLimitKind::ShortShearSpanWarning,
                        ratio: None,
                        detail: format!("{end_name} 強軸曲げ"),
                        stop_at_capacity: false,
                        ends: [false; 2],
                    });
                }
                if let Some(reason) = status.issue {
                    checks.push(SteelLimitCheck {
                        at_i: Some(end == 0),
                        member: element.id,
                        interval_mm: None,
                        kind: SteelLimitKind::ShearWithBending,
                        ratio: None,
                        detail: format!("{end_name} {reason}"),
                        stop_at_capacity: false,
                        ends: [false; 2],
                    });
                }
            }
        }

        checks
    }
    fn stop_reason(
        &self,
        behaviors: &[Box<dyn ElementBehavior>],
        checks: &[SteelLimitCheck],
    ) -> Option<String> {
        checks.iter().find_map(|check| {
            if matches!(check.kind, SteelLimitKind::BeamPlasticBracing) {
                return None;
            }
            let plastic_before_limit = behaviors
                .get(check.member.index())
                .and_then(|behavior| behavior.steel_end_plasticity())
                .is_some_and(|ends| {
                    ends.iter()
                        .zip(check.ends)
                        .any(|(end, restricted)| restricted && end.has_plastic_rotation_increment())
                });
            let capacity_reached = check.stop_at_capacity && check.ratio.is_some_and(|r| r >= 1.0);
            (capacity_reached || plastic_before_limit).then(|| {
                let label = check.member.0;
                let reason = match check.kind {
                    SteelLimitKind::ColumnStrength => "柱の部材耐力への到達",
                    SteelLimitKind::ColumnPlasticRotation => "柱の塑性回転条件を満たさない",
                    _ => check.kind.label(),
                };
                let interval = check.interval_mm.map_or(String::new(), |[start, end]| {
                    format!("（実材軸上 {start:.1}–{end:.1} mm）")
                });
                format!("部材ID {label}{interval} {reason}。{}", check.detail)
            })
        })
    }
}
pub struct SteelLimits {
    members: Vec<Member>,
    uniform: Vec<SteelLimitCheck>,
}

struct Member {
    index: usize,
    end_springs: bool,
    id: ElemId,
    geometry: Result<(Sections, MemberGeometry), String>,
    role: Option<FrameSectionUse>,
}

enum MemberGeometry {
    Beam(beam::BeamGeometry),
    Column(column::ColumnGeometry),
}

struct Sections {
    center: Section,
    ends: Option<Box<[Section; 2]>>,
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

impl Section {
    fn from_member(model: &Model, elem: &ElementData) -> Result<Self, String> {
        let section = model.element_section(elem).ok_or("鋼断面が未割当です")?;
        let material = model.element_material(elem).ok_or("鋼材が未割当です")?;
        let shape = section.shape.as_ref().ok_or("鋼断面形状が未指定です")?;
        let fy_mpa = resolve_incremental_steel_strength(section, material)?;
        Ok(Self {
            shape: shape.clone(),
            yield_surface: SteelYieldSurface::new(shape, fy_mpa)?,
            fy_mpa,
            e_mpa: material.young,
            g_mpa: material.shear_modulus(),
            iy_mm4: section.iy,
            iz_mm4: section.iz,
            j_mm4: section.resolved_j()?,
        })
    }

    #[cfg(test)]
    fn for_test(shape: SectionShape, fy_mpa: f64) -> Self {
        let props = shape.to_section(sepika_core::ids::SectionId(0), "検証断面".into());
        Self {
            yield_surface: SteelYieldSurface::new(&shape, fy_mpa).unwrap(),
            shape,
            fy_mpa,
            e_mpa: 205_000.0,
            g_mpa: 205_000.0 / 2.6,
            iy_mm4: props.iy,
            iz_mm4: props.iz,
            j_mm4: props.j,
        }
    }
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
        steel_buckling::warping_mm6(iz_mm4, self.height_mm - self.flange_mm)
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

fn plate_width_thickness(section: &Section, h: Option<HSection>, n: f64) -> (f64, &'static str) {
    if let Some(h) = h {
        return h.individual_width_thickness(section, n);
    }
    let fy_over_e = section.fy_mpa / section.e_mpa;
    match section.shape {
        SectionShape::SteelBox {
            height,
            width,
            thick,
            horizontal_thick,
            ..
        } => (
            (height / thick).max(width / horizontal_thick) * fy_over_e.sqrt(),
            "式(4.2.7)、矩形中空断面の各板要素",
        ),
        SectionShape::SteelPipe { outer_dia, thick } => (
            outer_dia / thick * fy_over_e / 0.057,
            "式(4.2.8)、円形中空断面",
        ),
        _ => unreachable!("鋼材の対象断面を確認済み"),
    }
}

fn uniform_check(
    model: &Model,
    elem: &ElementData,
    geometry: &Result<(Sections, MemberGeometry), String>,
) -> SteelLimitCheck {
    let layout = match geometry {
        Ok((sections, MemberGeometry::Beam(beam))) if sections.ends.is_none() => beam
            .boundaries_mm
            .as_ref()
            .map_err(Clone::clone)
            .and_then(|bounds| super::lateral_bracing::check_uniform_bracing(model, elem, bounds)),
        Err(reason) => Err(reason.clone()),
        _ => Err("変断面梁の均等配置は別途確認してください".into()),
    };
    let (ratio, detail) = match layout {
        Ok(r) => {
            let ratio = if r.required == 0 {
                Some(0.)
            } else if r.provided > 0 && r.evenly_spaced {
                Some(r.required as f64 / r.provided as f64)
            } else {
                None
            };
            let status = if r.satisfied() {
                "配置条件を満たす"
            } else if r.provided < r.required as usize {
                "本数不足"
            } else {
                "不均等配置"
            };
            (ratio,format!("λy={:.3}、必要{}箇所、配置{}箇所、{status}。補剛材の強度・剛性と圧縮フランジ拘束は別途確認",r.lambda_y,r.required,r.provided))
        }
        Err(reason) => (None, reason),
    };
    SteelLimitCheck {
        at_i: None,
        member: elem.id,
        interval_mm: None,
        kind: SteelLimitKind::BeamUniformBracing,
        ratio,
        detail: format!("十分な横補剛を仮定して解析。{detail}"),
        ends: [false; 2],
        stop_at_capacity: false,
    }
}

impl SteelLimits {
    fn new(model: &Model) -> Self {
        let adjacent = NodeAdjacency::primary_frame(model);
        let braces = bracing_positions(model);
        let mut uniform = Vec::new();
        let members = model
            .elements
            .iter()
            .enumerate()
            .filter_map(|(index, elem)| {
                let section = model.element_section(elem)?;
                let shape = section.shape.as_ref()?;
                if elem.kind != sepika_core::model::ElementKind::Beam
                    || !shape.is_steel()
                    || !model
                        .element_material(elem)
                        .is_some_and(|m| m.category == sepika_core::model::MaterialCategory::Steel)
                {
                    return None;
                }
                let spring = model.uses_steel_nm_end_springs(elem);
                let Some(role) = section.frame_use else {
                    return Some(Member {
                        index,
                        end_springs: spring,
                        id: elem.id,
                        geometry: Err("鋼部材の幅厚比を照査する断面用途が未設定です".into()),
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
                let mut geometry: Result<_, String> = (|| {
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
                    let props = Section::from_member(model, elem)?;
                    let end_sections = if model.has_member_end_sections(elem) {
                        let at = |position| {
                            let local = model.member_at_position(elem, position);
                            let end = Section::from_member(model, &local)?;
                            if role != FrameSectionUse::Column
                                && HSection::from_shape(&end.shape).is_none()
                            {
                                return Err("鋼梁の座屈照査は両端ともH形断面が必要です".to_owned());
                            }
                            if !end.e_mpa.is_finite() || end.e_mpa <= 0.0 {
                                return Err("材端断面のヤング係数を確認できません".into());
                            }
                            Ok(end)
                        };
                        let ends = [
                            at(MemberPosition::I).map_err(|e| format!("i端、{e}"))?,
                            at(MemberPosition::J).map_err(|e| format!("j端、{e}"))?,
                        ];
                        ends.iter()
                            .any(|s| {
                                s.shape != props.shape
                                    || s.fy_mpa != props.fy_mpa
                                    || s.e_mpa != props.e_mpa
                            })
                            .then(|| Box::new(ends))
                    } else {
                        None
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
                                uniform_bracing_verified: false,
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
                    Ok((
                        Sections {
                            center: props,
                            ends: end_sections,
                        },
                        data,
                    ))
                })();
                if role != FrameSectionUse::Column {
                    let check = uniform_check(model, elem, &geometry);
                    if let Ok((_, MemberGeometry::Beam(beam))) = &mut geometry {
                        beam.uniform_bracing_verified = !check.prevents_design_adoption();
                    }
                    uniform.push(check);
                }
                Some(Member {
                    index,
                    end_springs: spring,
                    id: elem.id,
                    geometry,
                    role: Some(role),
                })
            })
            .collect();
        Self { members, uniform }
    }

    fn evaluate(&self, responses: &[Option<LoadedFrameResponse>]) -> Vec<SteelLimitCheck> {
        let mut checks = Vec::new();
        for member in &self.members {
            let response = responses.get(member.index).and_then(Option::as_ref);
            match (&member.geometry, response) {
                (Ok((sections, geometry)), Some(response)) => {
                    let first = checks.len();
                    match geometry {
                        MemberGeometry::Beam(beam) => {
                            beam.check(member, &sections.center, &response.section, &mut checks)
                        }
                        MemberGeometry::Column(column) => {
                            column.check(member, &sections.center, &response.section, &mut checks)
                        }
                    }
                    if sections.ends.is_some() {
                        for check in &mut checks[first..] {
                            if !matches!(
                                check.kind,
                                SteelLimitKind::BeamWidthThickness
                                    | SteelLimitKind::ColumnWidthThickness
                            ) {
                                check.detail.push_str("。座屈は中央断面が全長に続くと仮定");
                            }
                        }
                    }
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
    fn end_sections(&self) -> Option<&[Section; 2]> {
        self.geometry.as_ref().ok()?.0.ends.as_deref()
    }

    fn variable_width(
        &self,
        response: &LoadedFrameSection,
        bounds: [f64; 2],
        length_mm: f64,
        checks: &mut Vec<SteelLimitCheck>,
    ) -> Option<bool> {
        let sections = &self.geometry.as_ref().ok()?.0;
        let [i, j] = sections.ends.as_deref()?;
        let column = self.role == Some(FrameSectionUse::Column);
        let kind = if column {
            SteelLimitKind::ColumnWidthThickness
        } else {
            SteelLimitKind::BeamWidthThickness
        };
        let mut passed = true;
        for (name, section, position_mm) in [
            ("i端", i, bounds[0]),
            ("中央", &sections.center, 0.5 * (bounds[0] + bounds[1])),
            ("j端", j, bounds[1]),
        ] {
            let side = |right| {
                let [n, ..] = response.at_section_face_mm(position_mm, length_mm, right)?;
                n
            };
            let axial_n = if position_mm == bounds[0] {
                side(true)
            } else if position_mm == bounds[1] {
                side(false)
            } else {
                side(true).and_then(|r| side(false).map(|l| l.min(r)))
            };
            let (ratio, detail) = match axial_n {
                Ok(n) => {
                    let compression_ratio = (-n / section.yield_surface.capacities()[0]).max(0.0);
                    let (ratio, formula) = plate_width_thickness(
                        section,
                        HSection::from_shape(&section.shape),
                        compression_ratio,
                    );
                    (
                        Some(ratio),
                        format!("{name}、断面が異なるため板要素を個別照査、{formula}"),
                    )
                }
                Err(reason) => (None, format!("{name}、{reason}")),
            };
            passed &= ratio.is_some_and(|r| r <= 1.0);
            checks.push(self.entry(kind, Some([position_mm; 2]), ratio, detail));
        }
        Some(passed)
    }

    fn entry(
        &self,
        kind: SteelLimitKind,
        interval_mm: Option<[f64; 2]>,
        ratio: Option<f64>,
        detail: impl Into<String>,
    ) -> SteelLimitCheck {
        SteelLimitCheck {
            at_i: None,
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
        if !self.end_springs {
            checks.push(self.entry(kinds[0], None, None, reason));
            return;
        }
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
    steel_buckling::end_moment_ratio(moments_nmm).unwrap_or(0.0)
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

fn elastic_lateral_moment_nmm(section: &Section, h: HSection, length_mm: f64, kappa: f64) -> f64 {
    steel_buckling::elastic_lateral_moment_nmm(
        length_mm,
        section.e_mpa * section.iz_mm4,
        section.g_mpa * section.j_mm4,
        section.e_mpa * h.warping_mm6(section.iz_mm4),
        moment_coefficient(kappa),
    )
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

fn buckling_strength_n(ny_n: f64, euler_n: f64) -> f64 {
    let lambda = (ny_n / euler_n).sqrt();
    if lambda <= 0.15 {
        ny_n
    } else if lambda <= elastic_limit() {
        (1.0 - 0.5 * (lambda - 0.15) / (elastic_limit() - 0.15)) * ny_n
    } else {
        euler_n / 1.2
    }
}

fn euler_n(e_mpa: f64, inertia_mm4: f64, length_mm: f64) -> f64 {
    PI.powi(2) * e_mpa * inertia_mm4 / length_mm.powi(2)
}

#[cfg(test)]
mod tests {
    use super::model_fixture::single_column_model;
    use super::*;
    use sepika_core::dof::DofMap;
    use sepika_core::dof::{Dof, Dof6Mask};
    use sepika_core::ids::{MaterialId, NodeId, SectionId};
    use sepika_core::model::{ForceRegime, LocalAxis};
    use sepika_element::behavior::LocalVec;
    use sepika_element::frame::beam::MemberForces;
    use sepika_element::frame::member_load::verified_frame_strong_section_response;
    use sepika_element::transform::LocalFrame;
    use sepika_solver::{
        common::constraint::Reducer, nonlinear::pushover::pushover_analysis,
        statics::analysis::SeismicDir,
    };

    #[test]
    fn 柱脚の局所回転ばねを強軸と弱軸に対応させ座屈長さの直接指定を優先する() {
        use crate::steel::buckling_length::column_buckling_lengths_mm;
        use sepika_core::model::{
            BaseSpringSource, BaseSprings, ColumnBaseKind, ColumnBaseSpec, SectionBase,
        };
        let mut model = single_column_model(235., 80000.);
        model.sections[0].shape = Some(sepika_core::section_shape::SectionShape::SteelPipe {
            outer_dia: 220.,
            thick: 5.,
        });
        model.sections[0].iy = 1.5e7;
        model.sections[0].iz = 1.5e7;
        model.materials[0].young = 200000.;
        model.column_bases.push(ColumnBaseSpec {
            mark: "CB".into(),
            kind: ColumnBaseKind::Exposed,
            product: None,
            plate_mm: None,
            anchors: None,
            detail_mm: None,
            springs: Some(BaseSprings {
                source: BaseSpringSource::Direct,
                bending_nmm_rad: [std::f64::consts::FRAC_PI_4 * 1e9, 6e9],
            }),
        });
        model.section_bases.push(SectionBase {
            section: SectionId(0),
            mark: "CB".into(),
        });
        let lengths = |values| column_buckling_lengths_mm(&model, &model.elements[0], values);
        let [strong, weak] = lengths([None; 2]);
        // 柱頭自由、柱脚の無次元回転拘束 6 と π/4。後者の座屈モードの位相は π/4。
        assert!((strong.unwrap() - 6983.63027748).abs() < 1e-5);
        assert!((weak.unwrap() - 12000.).abs() < 1e-5);
        assert_eq!(lengths([Some(7000.), None]), [Some(7000.), weak]);
    }

    #[test]
    fn ordinary_steel_pushover_does_not_use_elastic_areas_as_shear_yield_strengths() {
        let mut model = single_column_model(235.0, 80_000.0);
        model.sections[0].as_y = 50.0;
        model.sections[0].as_z = 50.0;
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let result = pushover_analysis::<SteelLimits>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            20,
            0.0,
            &model.combinations[0].terms,
        )
        .expect("pushover should run end-to-end");
        assert!(result.qu > 50.0 * 235.0 / 3.0_f64.sqrt());
        assert!(result.shear_yields.is_empty());
        assert!(result.steel_design_issue.unwrap().contains("対応リスト"));
    }

    #[test]
    fn coupled_steel_cantilever_returns_confirmed_points_below_perfect_plastic_capacity() {
        let outer_dia = 200.0;
        let thick = 10.0;
        let fy = 235.0;
        let length_mm = 3000.0;
        let mut model = single_column_model(fy, 1_000_000.0);
        let mut section =
            SectionShape::SteelPipe { outer_dia, thick }.to_section(SectionId(0), "200×10".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        section.material = Some(MaterialId(0));
        model.sections[0] = section;
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        let map = DofMap::build(&model);
        let reducer = Reducer::build(&model, &map);

        let result = pushover_analysis::<SteelLimits>(
            &model,
            &map,
            &reducer,
            SeismicDir::X,
            20,
            0.0,
            &model.combinations[0].terms,
        )
        .expect("耐力に達する前の釣合い点が得られる");
        let capacity_n =
            fy * (outer_dia.powi(3) - (outer_dia - 2.0 * thick).powi(3)) / (6.0 * length_mm);
        assert!(
            result.termination.is_premature(),
            "{:?}",
            result.termination
        );
        assert!(
            result.qu <= capacity_n * 1.001,
            "{} > {capacity_n}",
            result.qu
        );
        assert!(
            result.qu >= capacity_n * 0.97,
            "{} < {capacity_n}",
            result.qu
        );
        let checks = result.steel_limit_checks.last().unwrap();
        let confirmed = result.confirmed_history.as_ref().unwrap().last().unwrap();
        assert_eq!(checks.step, confirmed.step);
        assert_eq!(result.steps.len(), result.capacity_curve.len());
        assert_eq!(
            crate::secondary::holding_capacity::design_unavailable_at(&result, checks.step)
                .is_some(),
            checks.check.prevents_design_adoption()
        );
    }

    #[test]
    fn 円形鋼管梁だけの架構でも幅厚比の対象に依存せず材端せん断を照査する() {
        let mut model = single_column_model(235.0, 80_000.0);
        let mut section = SectionShape::SteelPipe {
            outer_dia: 200.0,
            thick: 10.0,
        }
        .to_section(SectionId(0), "200×10".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        section.material = Some(MaterialId(0));
        model.sections[0] = section;
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        let map = DofMap::build(&model);
        let result = pushover_analysis::<SteelLimits>(
            &model,
            &map,
            &Reducer::build(&model, &map),
            SeismicDir::X,
            3,
            0.0,
            &model.combinations[0].terms,
        )
        .unwrap();
        assert!(result
            .steel_limit_checks
            .iter()
            .any(|r| r.check.kind == SteelLimitKind::ShearGuidelineRatio
                && r.check.ratio.is_some_and(|q| q > 0.0)));
        assert!(!result.steel_limit_checks.iter().any(|r| matches!(
            r.check.kind,
            SteelLimitKind::ColumnWidthThickness | SteelLimitKind::BeamWidthThickness
        )));
    }

    #[test]
    fn 横補剛の判定比が上限以内でも別途確認事項を残し採用を妨げない() {
        for (ratio, code, blocks) in [
            (Some(1.0), "D07043", false),
            (Some(1.0001), "D07009", true),
            (None, "D07009", true),
        ] {
            let check = SteelLimitCheck {
                at_i: None,
                member: ElemId(7),
                kind: SteelLimitKind::BeamUniformBracing,
                interval_mm: None,
                ratio,
                detail: String::new(),
                stop_at_capacity: false,
                ends: [false; 2],
            };
            assert_eq!(check.prevents_design_adoption(), blocks);
            assert_eq!(steel_diagnostic(&check).unwrap().code, code);
        }
    }

    #[test]
    fn 幅厚比は上限超過だけを警告し未算定は設計に採用しない() {
        use SteelLimitKind::*;
        for (kind, excess, missing) in [
            (BeamWidthThickness, "D07004", "D07007"),
            (ColumnWidthThickness, "D07005", "D07008"),
        ] {
            for (ratio, warns, blocks, code) in [
                (Some(1.0), false, false, None),
                (Some(1.0001), true, false, Some(excess)),
                (None, false, true, Some(missing)),
                (Some(f64::NAN), false, true, Some(missing)),
            ] {
                let check = SteelLimitCheck {
                    at_i: None,
                    member: ElemId(0),
                    kind,
                    interval_mm: None,
                    ratio,
                    detail: String::new(),
                    stop_at_capacity: false,
                    ends: [false; 2],
                };
                assert_eq!(check.width_thickness_warning().is_some(), warns);
                assert_eq!(check.prevents_design_adoption(), blocks);
                assert_eq!(
                    steel_diagnostic(&check).as_ref().map(|d| d.code.as_str()),
                    code
                );
            }
        }
    }

    #[test]
    fn undefined_steel_member_use_keeps_analysis_but_prevents_design_adoption() {
        let mut model = super::model_fixture::single_column_model(235.0, 80_000.0);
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
        assert_eq!(SteelLimits::new(&model).evaluate(&[]), checks);
    }

    #[test]
    fn 鋼管柱の幅厚比は三断面で照査し曲げ座屈は中央断面で照査する() {
        let mut model = super::model_fixture::single_column_model(235.0, 80_000.);
        let pipe = |id, thick| {
            let mut section = SectionShape::SteelPipe {
                outer_dia: 200.,
                thick,
            }
            .to_section(SectionId(id), format!("鋼管{thick}"));
            section.frame_use = Some(FrameSectionUse::Column);
            section.material = Some(MaterialId(0));
            section
        };
        model.sections = vec![pipe(0, 8.), pipe(1, 6.), pipe(2, 10.)];
        model.materials[0].young = 205_000.;
        model.materials[0].fy = Some(235.);
        model.materials[0].name = "試験鋼".into();
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        model.nodes[0].restraint = Dof6Mask::FIXED;
        model.nodes[1].restraint = Dof6Mask::FIXED;
        let length_mm = 4000.;
        model.nodes[1].coord = [0., 0., length_mm];
        use sepika_element::behavior::Ctx;
        use sepika_element::factory::{build_nonlinear_behavior, AnalysisKind, StrengthBasis};
        let mut beam = build_nonlinear_behavior(
            &model.elements[0],
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            None,
        );
        let mut displacement = LocalVec {
            data: smallvec::smallvec![0.;12],
        };
        displacement.data[8] = -0.4;
        beam.update_state(&displacement, true, &Ctx { model: &model })
            .unwrap();
        let response = [beam.state_frame_load_response().unwrap()];
        let strength = |checks: &[SteelLimitCheck]| {
            checks
                .iter()
                .find(|c| c.kind == SteelLimitKind::ColumnStrength)
                .unwrap()
                .clone()
        };
        let uniform = strength(&SteelLimits::new(&model).evaluate(&response));
        assert!(uniform.ratio.unwrap() > 0.);
        model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
        let checks = SteelLimits::new(&model).evaluate(&response);
        let buckling = strength(&checks);
        assert_eq!(buckling.ratio, uniform.ratio);
        assert!(buckling.detail.contains("中央断面が全長に続く"));
        let widths: Vec<_> = checks
            .iter()
            .filter(|c| c.kind == SteelLimitKind::ColumnWidthThickness)
            .collect();
        assert_eq!(widths.len(), 3);
        for (index, ratio) in [0.670_375_125, 0.502_781_344, 0.402_225_075]
            .into_iter()
            .enumerate()
        {
            assert!((widths[index].ratio.unwrap() - ratio).abs() < 1e-8);
            assert_eq!(widths[index].interval_mm, Some([2000. * index as f64; 2]));
        }
        model.elements[0].force_regime = ForceRegime::Fiber;
        let fiber = SteelLimits::new(&model).evaluate(&response);
        assert_eq!(fiber.iter().collect::<Vec<_>>(), widths);
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        model.sections[2] = pipe(2, 3.);
        let failed = SteelLimits::new(&model).evaluate(&response);
        assert!(failed
            .iter()
            .any(|c| c.detail.contains("j端") && c.width_thickness_warning().is_some()));
        assert!(failed
            .iter()
            .all(|c| c.kind == SteelLimitKind::ColumnWidthThickness
                && !c.prevents_design_adoption()
                && !c.stop_at_capacity));
        model.elements[0].force_regime = ForceRegime::Fiber;
        assert_eq!(SteelLimits::new(&model).evaluate(&response), failed);
    }

    #[test]
    fn only_restrained_connections_supply_pushover_lateral_buckling_support() {
        let length_mm = 6000.0;
        let mut model = super::model_fixture::single_column_model(235.0, 80_000.0);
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
        model.sections[0].frame_use = Some(FrameSectionUse::Column);
        model.materials[0].name = "SS400".into();
        for regime in [ForceRegime::Fiber, ForceRegime::ConcentratedSpring] {
            model.elements[0].force_regime = regime;
            let layout = |model: &Model| SteelLimits::new(model).uniform.remove(0);
            let short = layout(&model);
            assert_eq!(short.ratio, Some(0.), "{short:?}");
            assert!(!short.prevents_design_adoption());
            model.nodes[1].coord[0] = 9000.;
            model.nodes[3].coord[0] = 9000.;
            let long = layout(&model);
            assert!(long.prevents_design_adoption() && !long.stop_at_capacity);
            assert!(long.detail.contains("本数不足"), "{long:?}");
            model.nodes[1].coord[0] = length_mm;
            model.nodes[3].coord[0] = length_mm;
        }
        let uniform = lateral(&model);
        assert_eq!(uniform.ratio, Some(0.0));
        let mut end = SectionShape::SteelH {
            height: 300.,
            width: 200.,
            web_thick: 10.,
            flange_thick: 8.,
            root_r: Some(0.),
        }
        .to_section(SectionId(2), "H-300×200×10×8".into());
        end.frame_use = Some(FrameSectionUse::Girder);
        end.material = Some(MaterialId(0));
        model.sections.push(end);
        model.set_member_end_sections(ElemId(0), [None, Some(SectionId(2))]);
        let variable = lateral(&model);
        assert!(variable.detail.starts_with(&uniform.detail));
        assert!(variable.detail.contains("中央断面が全長に続く"));
        assert!(SteelLimits::new(&model)
            .evaluate(&response)
            .iter()
            .any(|check| check.kind == SteelLimitKind::BeamWidthThickness
                && check.detail.contains("j端")
                && check.width_thickness_warning().is_some()
                && !check.prevents_design_adoption()));
        model.set_member_end_sections(ElemId(0), [None; 2]);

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
            ..column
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

#[cfg(test)]
#[allow(dead_code, reason = "鋼柱の入力だけを共有する")]
#[path = "../../../sepika-solver/tests/support/pushover_column_model.rs"]
mod model_fixture;
