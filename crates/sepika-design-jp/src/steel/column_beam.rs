//! 冷間成形角形鋼管柱の柱梁耐力比と床位置ごとの耐力比較。

use crate::design_load::{index_member_rows, LoadAction, MemberDesignLoad};
use crate::steel_route_two::{amplified_member_forces, route_two_cases};
use crate::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, StoryId};
use sepika_core::material_grade::{
    resolve_steel_f, resolve_steel_section_f, steel_grade_base, steel_product_thicknesses,
};
use sepika_core::model::{ElementData, EndCondition, Model, Section};
use sepika_core::panel_zone::{
    member_orientation, member_unit_axis, panel_column_moment_axes, panel_joint_planes,
    steel_panel_column_sections, uniform_vertical_panel_strength_mpa, MemberOrientation,
    PanelGeometry, PanelPlane, PanelShapeKind, PanelStrengthBasis, PANEL_DIRECTION_TOL,
};
use sepika_core::section_shape::SectionShape;
use sepika_core::units::to_display::{force_kn, moment_kn_m};
use sepika_element::frame::{beam::MemberForces, steel_yield::SteelYieldSurface};
use std::collections::BTreeMap;
use std::fmt::Write;

const BEAM_FACTOR: f64 = 1.5;
const PANEL_FACTOR: f64 = 1.3;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum ColumnBeamRoute {
    #[default]
    Unspecified,
    Route2,
    Route3,
}

impl ColumnBeamRoute {
    pub fn label(self) -> &'static str {
        match self {
            Self::Unspecified => "未指定",
            Self::Route2 => "ルート2",
            Self::Route3 => "ルート3",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ColumnBeamSettings {
    /// X・Y方向の順。未指定の方向は検定保留。
    pub routes: [ColumnBeamRoute; 2],
    /// 符号付き地震時軸力に乗じる正の有限値。
    pub seismic_factor: f64,
}

impl Default for ColumnBeamSettings {
    fn default() -> Self {
        Self {
            routes: [ColumnBeamRoute::Unspecified; 2],
            seismic_factor: 1.5,
        }
    }
}

impl ColumnBeamSettings {
    pub fn description(self) -> String {
        format!(
            "柱梁耐力比　X {}　Y {}　地震時軸力倍率 {}",
            self.routes[0].label(),
            self.routes[1].label(),
            self.seismic_factor
        )
    }
}

pub(crate) fn has_target(model: &Model) -> bool {
    model.elements.iter().any(|member| {
        member_orientation(model, member) == Some(MemberOrientation::Column)
            && member
                .nodes
                .iter()
                .take(2)
                .any(|&node| tube(model, member, node).is_some())
    })
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Tube {
    BcpBcr,
    Stkr,
}

fn tube(model: &Model, column: &ElementData, node: NodeId) -> Option<Tube> {
    let section = model.member_section_at_node(column, node)?;
    let material = model.materials.get(section.material?.index())?;
    if matches!(section.shape, Some(SectionShape::SteelBox { thick, horizontal_thick, .. })
        if thick > 0.0 && thick < 6.0 && thick == horizontal_thick)
    {
        return None;
    }
    match steel_grade_base(&material.name)? {
        "BCP235" | "BCP325" | "BCR295" => Some(Tube::BcpBcr),
        "STKR400" | "STKR490" => Some(Tube::Stkr),
        _ => None,
    }
}

fn end_section<'a>(
    model: &'a Model,
    member: &ElementData,
    node: NodeId,
) -> Result<(&'a Section, f64), String> {
    let section = model
        .member_section_at_node(member, node)
        .ok_or("材端断面がありません")?;
    let material = section
        .material
        .and_then(|id| model.materials.get(id.index()));
    let f_mpa = resolve_steel_section_f(section, material)?;
    // 梁全体に最小のFを使うと、比の分母を過小評価し得る。
    for t_mm in steel_product_thicknesses(section).into_iter().flatten() {
        if resolve_steel_f(material, Some(t_mm))? != f_mpa {
            return Err(format!(
                "断面「{}」の各板の基準強度Fが一致しません",
                section.name
            ));
        }
    }
    Ok((section, f_mpa))
}

fn beam_sum(
    model: &Model,
    node: NodeId,
    plane: &PanelPlane,
    detail: &mut String,
) -> Result<f64, String> {
    let mut sum_nmm = 0.0;
    for beam in &plane.beams {
        let member = model.element(beam.element).ok_or("梁がありません")?;
        let end = usize::from(member.nodes[0] != node);
        match member.end_cond[end] {
            EndCondition::Pinned => {
                write!(detail, "梁{} ピン Mpb=0　", member.id.0).unwrap();
                continue;
            }
            EndCondition::SemiRigid { .. } => {
                return Err(format!("梁{}の半剛接合の伝達耐力が未確定です", member.id.0))
            }
            EndCondition::Fixed => {}
        }
        beam.flanges.as_ref().map_err(Clone::clone)?;
        let (section, f_mpa) = end_section(model, member, node)?;
        let shape = section.shape.as_ref().ok_or("梁断面形状がありません")?;
        let zp_mm3 = shape
            .try_plastic_modulus_strong()?
            .ok_or("梁の塑性断面係数がありません")?;
        let mpb_nmm = f_mpa * zp_mm3;
        if !mpb_nmm.is_finite() || mpb_nmm <= 0.0 {
            return Err("梁の全塑性曲げモーメントが不正です".into());
        }
        write!(
            detail,
            "梁{} F={f_mpa} Mpb={:.3}　",
            member.id.0,
            moment_kn_m(mpb_nmm)
        )
        .unwrap();
        sum_nmm += mpb_nmm;
    }
    if !sum_nmm.is_finite() {
        return Err("梁耐力の和が非有限です".into());
    }
    Ok(sum_nmm)
}

fn column_axis(
    model: &Model,
    column: &ElementData,
    node: NodeId,
    axis: usize,
) -> Result<usize, String> {
    let end = usize::from(column.nodes[0] != node);
    if column.end_cond[end] != EndCondition::Fixed || column.end_offsets_mm != [[0.0; 3]; 2] {
        return Err("偏心のない剛接合の柱が必要です".into());
    }
    let unit = member_unit_axis(model, column).ok_or("柱材軸が不明です")?;
    if unit[0].hypot(unit[1]) > PANEL_DIRECTION_TOL {
        return Err("傾斜柱の柱梁耐力比は未対応です".into());
    }
    let rotations = panel_column_moment_axes(model, column).ok_or("柱主軸が不明です")?;
    rotations
        .iter()
        .position(|v| v[axis].abs() <= PANEL_DIRECTION_TOL)
        .ok_or_else(|| "加力方向と柱主軸が対応しません".into())
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ColumnBeamRatio {
    pub floor: String,
    pub story: Option<StoryId>,
    pub outcome: Option<CheckOutcome>,
    pub route: ColumnBeamRoute,
    pub node: Option<NodeId>,
    pub direction: String,
    pub scope: String,
    pub result: Result<Resistance, String>,
    pub detail: String,
}

impl ColumnBeamRatio {
    fn assess(&mut self) {
        let reason = match (&self.result, self.route) {
            (_, ColumnBeamRoute::Unspecified) => "柱梁耐力比の検定ルートが未指定です",
            (_, ColumnBeamRoute::Route2) => return,
            (_, ColumnBeamRoute::Route3) if self.node.is_some() => return,
            (Err(reason), _) => reason.as_str(),
            (Ok(value), _) if !value.meets_limit() => {
                "階の下限未満。柱耐力低減による再検討が必要です"
            }
            (Ok(value), _) => {
                self.outcome = Some(CheckOutcome::Checked(CheckResult {
                    basis: format!("柱梁耐力比　{}　{}　ルート3", self.floor, self.direction),
                    detail: self.detail.clone(),
                    components: vec![CheckComponent {
                        section: None,
                        kind: CheckKind::Provision,
                        ratio: value.denominator_nmm / value.columns_nmm,
                        detail: format!(
                            "柱梁耐力比　{}　{}　必要耐力 {:.3} kN·m ／ 柱耐力 {:.3} kN·m",
                            self.floor,
                            self.direction,
                            moment_kn_m(value.denominator_nmm),
                            moment_kn_m(value.columns_nmm)
                        ),
                    }],
                }));
                return;
            }
        };
        self.outcome = Some(CheckOutcome::Skipped {
            reason: reason.into(),
        });
    }

    pub fn status(&self) -> &'static str {
        match (&self.result, &self.outcome) {
            (Err(_), None) => "参考・未算定",
            (Err(_), _) => "未算定",
            (Ok(_), Some(CheckOutcome::Checked(_))) => "OK",
            (Ok(_), Some(CheckOutcome::Skipped { .. }))
                if self.route == ColumnBeamRoute::Route3 =>
            {
                "要再検討"
            }
            (Ok(value), _) if self.node.is_some() && !value.meets_limit() => "参考NG",
            (Ok(value), None) if !value.meets_limit() => "参考・下限未満",
            (Ok(_), Some(_)) => "未検定",
            (Ok(_), None) => "参考",
        }
    }
}

/// 接合部では柱・梁それぞれの和、床位置では柱の総和と接合部別の比較値の総和。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Resistance {
    pub columns_nmm: f64,
    pub denominator_nmm: f64,
    pub lower_limit: f64,
}

impl Resistance {
    fn new(columns_nmm: f64, denominator_nmm: f64, lower_limit: f64) -> Result<Self, String> {
        if denominator_nmm == 0.0 {
            return Err("比較する耐力の和がゼロのため比を算定できません".into());
        }
        if !(columns_nmm >= 0.0
            && denominator_nmm > 0.0
            && (denominator_nmm * lower_limit).is_finite()
            && (columns_nmm / denominator_nmm).is_finite())
        {
            return Err("比較する耐力または比が不正です".into());
        }
        Ok(Self {
            columns_nmm,
            denominator_nmm,
            lower_limit,
        })
    }

    pub fn ratio(self) -> f64 {
        self.columns_nmm / self.denominator_nmm
    }

    fn meets_limit(self) -> bool {
        self.columns_nmm >= self.lower_limit * self.denominator_nmm
    }

    pub fn comparison(self) -> &'static str {
        if self.meets_limit() {
            "下限以上"
        } else {
            "下限未満"
        }
    }
}

#[derive(Default)]
struct FloorSum {
    has_bcp_bcr: bool,
    columns_nmm: f64,
    required_nmm: f64,
    missing: Vec<String>,
}

impl FloorSum {
    fn add(
        &mut self,
        node: NodeId,
        contribution: Result<(f64, f64, f64), String>,
        detail: &mut String,
    ) {
        match contribution {
            Ok((columns_nmm, beams_nmm, panel_nmm))
                if beams_nmm > 0.0
                    && panel_nmm > 0.0
                    && (PANEL_FACTOR * panel_nmm).is_finite()
                    && (BEAM_FACTOR * beams_nmm).is_finite() =>
            {
                let required_nmm = (BEAM_FACTOR * beams_nmm).min(PANEL_FACTOR * panel_nmm);
                write!(
                    detail,
                    "Mpp={:.3} 階計への比較値={:.3}",
                    moment_kn_m(panel_nmm),
                    moment_kn_m(required_nmm)
                )
                .unwrap();
                self.columns_nmm += columns_nmm;
                self.required_nmm += required_nmm;
            }
            Ok(_) => self.missing.push(format!(
                "節点 {} の梁または接合部の比較値が不正またはゼロです",
                node.0
            )),
            Err(reason) => self.missing.push(format!("節点 {}　{reason}", node.0)),
        }
    }

    fn finish(self) -> Result<Resistance, String> {
        if !self.missing.is_empty() {
            return Err(self.missing.join("、"));
        }
        Resistance::new(self.columns_nmm, self.required_nmm, 1.0)
    }
}

fn column_reduction(axial_ratio: f64) -> Result<f64, String> {
    let n = axial_ratio.abs();
    if !(0.0..=1.0).contains(&n) {
        return Err("柱端軸力が非有限または降伏軸力を超えています".into());
    }
    Ok(if n <= 0.5 {
        1.0 - 4.0 * n * n / 3.0
    } else {
        4.0 * (1.0 - n) / 3.0
    })
}

struct ColumnEnd {
    axial_n: f64,
    reference_nmm: f64,
    pure_nmm: f64,
    axial_ratio: f64,
}

fn column_end(
    model: &Model,
    column: &ElementData,
    node: NodeId,
    axis: usize,
    forces: &MemberForces,
    detail: &mut String,
) -> Result<ColumnEnd, String> {
    let principal = column_axis(model, column, node, axis)?;
    let (section, f_mpa) = end_section(model, column, node)?;
    let Some(
        shape @ SectionShape::SteelBox {
            thick,
            horizontal_thick,
            ..
        },
    ) = section.shape.as_ref()
    else {
        return Err("角形鋼管柱が必要です".into());
    };
    if *thick < 6.0 || *horizontal_thick < 6.0 || tube(model, column, node).is_none() {
        return Err("板厚6 mm以上のBCP・BCR・STKR柱が必要です".into());
    }
    let surface = SteelYieldSurface::new(shape, f_mpa)?;
    let xi = if column.nodes[0] == node { 0.0 } else { 1.0 };
    let mut ends = forces.at.iter().filter(|(position, _)| *position == xi);
    let (_, force) = ends.next().ok_or("接合部側の柱端軸力がありません")?;
    let axial_n = force[0];
    if ends.next().is_some() {
        return Err("柱端軸力が重複しています".into());
    }
    let capacities = surface.capacities();
    let axial_ratio = axial_n / capacities[0];
    if !axial_ratio.is_finite() || axial_ratio.abs() > 1.0 {
        return Err("柱端軸力が非有限または降伏軸力を超えています".into());
    }
    let mpc_nmm = surface.moment_limits(axial_n)[principal];
    if !mpc_nmm.is_finite() || mpc_nmm < 0.0 {
        return Err("柱の全塑性曲げモーメントが不正です".into());
    }
    write!(
        detail,
        "柱{} N={:.3} F={f_mpa} n={axial_ratio:.5} 節点参考Mpc={:.3}　",
        column.id.0,
        force_kn(axial_n),
        moment_kn_m(mpc_nmm)
    )
    .unwrap();
    Ok(ColumnEnd {
        axial_n,
        reference_nmm: mpc_nmm,
        pure_nmm: capacities[1 + principal],
        axial_ratio,
    })
}

fn panel_moment(
    model: &Model,
    node: NodeId,
    columns: &[&ElementData],
    plane: &PanelPlane,
    mean_axial_n: f64,
) -> Result<f64, String> {
    plane.standard_applicability(node)?;
    let flanges = *plane.beams[0].flanges.as_ref().map_err(Clone::clone)?;
    let cuts = steel_panel_column_sections(model, node, flanges, columns.iter().copied())?;
    let f_mpa =
        uniform_vertical_panel_strength_mpa(model, node, &cuts, PanelStrengthBasis::Design)?;
    let lower = &model.elements[cuts[0].element_position];
    let section = model
        .member_section_at_node(lower, node)
        .ok_or("下柱断面がありません")?;
    let geometry = PanelGeometry::from_column(section)
        .filter(|g| g.kind == PanelShapeKind::SquareBox)
        .ok_or("正方形等厚の標準形式の接合部パネルが必要です")?;
    let area_mm2 = section.resolved_area()?;
    if section.property_basis.area == sepika_core::model::PropertyBasis::Supplied
        && section
            .shape
            .as_ref()
            .ok_or("柱断面形状がありません")?
            .try_calc_area()?
            != area_mm2
    {
        return Err("接合部の入力断面積と柱の形状から求めた断面積が一致しません".into());
    }
    let axial_ratio = mean_axial_n.abs() / (area_mm2 * f_mpa);
    geometry
        .steel_plastic_moment(flanges.db(), f_mpa, area_mm2, axial_ratio, geometry.tp)
        .map(|(moment, _)| moment)
        .ok_or_else(|| "接合部パネルの全塑性耐力式の適用範囲外です".into())
}

type Responses<'a> = &'a [(ElemId, MemberForces)];

/// 標準地震組合せの方向・符号で指定ルートを検定する。応答の順序は組合せ、重力、単独地震。
pub fn evaluate<'a>(
    load: &MemberDesignLoad<'_>,
    settings: ColumnBeamSettings,
    total: Responses<'_>,
    gravity: Option<Responses<'_>>,
    earthquake: impl FnOnce(LoadCaseId) -> Option<Responses<'a>>,
) -> Vec<ColumnBeamRatio> {
    let model = load.model();
    if !load
        .state()
        .is_ok_and(|s| s.combination && s.action == LoadAction::Seismic)
        || !has_target(model)
    {
        return Vec::new();
    }
    let cases = route_two_cases(load).and_then(|cases| {
        if cases
            .earthquake
            .nodal
            .iter()
            .any(|n| n.values[cases.axis] > 0.0)
        {
            Ok(cases)
        } else {
            Err("標準地震力がありません".into())
        }
    });
    let cases = match cases {
        Ok(cases) => cases,
        Err(reason) => {
            return vec![ColumnBeamRatio {
                floor: "全階".into(),
                story: None,
                route: ColumnBeamRoute::Unspecified,
                outcome: Some(CheckOutcome::Skipped {
                    reason: reason.clone(),
                }),
                node: None,
                direction: "不明".into(),
                scope: "ルート2・3".into(),
                result: Err(reason),
                detail: String::new(),
            }]
        }
    };
    let total = index_member_rows(total);
    let gravity = index_member_rows(gravity.unwrap_or_default());
    let seismic = index_member_rows(earthquake(cases.earthquake.id).unwrap_or_default());
    let amplified = |id: ElemId| {
        if !settings.seismic_factor.is_finite() || settings.seismic_factor <= 0.0 {
            return Err("地震時軸力倍率は正の有限値が必要です".into());
        }
        let [Some(Some((_, all))), Some(Some((_, g))), Some(Some((_, e)))] =
            [total.get(&id), gravity.get(&id), seismic.get(&id)]
        else {
            return Err("組合せ・長期・地震の断面力に欠落または重複があります".into());
        };
        amplified_member_forces(all, g, e, settings.seismic_factor, cases.sign)
    };
    let direction = format!(
        "{}{}",
        ["X", "Y"][cases.axis],
        if cases.sign > 0.0 { "＋" } else { "－" }
    );
    collect(model, cases.axis, &direction, settings, amplified)
}

fn collect(
    model: &Model,
    axis: usize,
    direction: &str,
    settings: ColumnBeamSettings,
    amplified: impl Fn(ElemId) -> Result<MemberForces, String>,
) -> Vec<ColumnBeamRatio> {
    let route = settings.routes[axis];
    let braced = model
        .elements
        .iter()
        .any(|m| m.kind == sepika_core::model::ElementKind::Brace);
    let adjacency = NodeAdjacency::primary_frame(model);
    let mut rows = Vec::new();
    let mut floors = BTreeMap::<StoryId, FloorSum>::new();
    let mut unassigned = Vec::new();
    let mut unassigned_tube = false;
    let valid_levels = model.story_level_diagnostics().is_empty();
    for node in &model.nodes {
        let id = node.id;
        let attached = || adjacency.elements_at(model, id);
        let columns: Vec<_> = attached()
            .filter(|e| member_orientation(model, e) == Some(MemberOrientation::Column))
            .collect();
        if columns.is_empty() {
            continue;
        }
        let bcp = columns
            .iter()
            .any(|c| tube(model, c, id) == Some(Tube::BcpBcr));
        let stkr = columns
            .iter()
            .any(|c| tube(model, c, id) == Some(Tube::Stkr));
        let mut levels = model
            .stories
            .iter()
            .filter(|s| model.on_diaphragm_level(s.id, node.coord[2]));
        let level = levels
            .next()
            .filter(|_| valid_levels && levels.next().is_none());
        let other_z = |c: &&ElementData| {
            model
                .node(c.nodes[usize::from(c.nodes[0] == id)])
                .map(|n| n.coord[2])
        };
        let lower = columns
            .iter()
            .filter_map(other_z)
            .filter(|&z| z < node.coord[2])
            .count();
        let upper = columns
            .iter()
            .filter_map(other_z)
            .filter(|&z| z > node.coord[2])
            .count();
        if level.is_some_and(|s| {
            (upper == 0 && model.stories.last().is_some_and(|t| t.id == s.id))
                || (lower == 0 && model.stories.first().is_some_and(|t| t.id == s.id))
        }) {
            continue;
        }
        let planes = panel_joint_planes(model, id, attached());
        let mut participating = planes
            .iter()
            .filter(|p| p.axis[axis].abs() > PANEL_DIRECTION_TOL || p.axis == [0.0; 3]);
        let Some(plane) = participating.next() else {
            continue;
        };
        if !bcp {
            if let Some(story) = level {
                floors.entry(story.id).or_default().missing.push(format!(
                    "節点 {}　BCP・BCR以外の柱を含む床の集計は未対応です",
                    id.0
                ));
            } else {
                unassigned.push(format!("節点 {} の床位置を特定できません", id.0));
            }
            if !stkr {
                continue;
            }
        }
        let floor = level.map_or_else(|| "階不明".to_string(), |s| s.name.clone());
        let mut detail = format!(
            "N=長期＋{}×地震（引張正、kN）、F（割増しなし、N/mm²）、M（kN·m）　",
            settings.seismic_factor
        );
        let moments = (|| {
            if participating.next().is_some()
                || plane.axis[1 - axis].abs() > PANEL_DIRECTION_TOL
                || plane.axis[axis].abs() <= PANEL_DIRECTION_TOL
            {
                return Err("斜交する梁構面の集計は未対応です".into());
            }
            if lower != 1 || upper != 1 || columns.len() != 2 {
                return Err("上下に柱が各1本ある接合部に限ります".into());
            }
            let beams_nmm = beam_sum(model, id, plane, &mut detail)?;
            let end = |column: &ElementData, detail: &mut String| {
                amplified(column.id)
                    .and_then(|forces| column_end(model, column, id, axis, &forces, detail))
                    .map_err(|reason| format!("柱{}　{reason}", column.id.0))
            };
            let ends = [end(columns[0], &mut detail)?, end(columns[1], &mut detail)?];
            Ok((ends, beams_nmm))
        })();
        if bcp {
            let contribution = moments
                .as_ref()
                .map_err(Clone::clone)
                .and_then(|(ends, b)| {
                    if stkr {
                        return Err("上下柱でSTKRとBCP・BCRが混在しています".into());
                    }
                    if braced {
                        return Err("筋かいを含む架構では梁軸力の影響を別途検討してください".into());
                    }
                    let mean_axial_n = (ends[0].axial_n + ends[1].axial_n) / 2.;
                    let panel_nmm = panel_moment(model, id, &columns, plane, mean_axial_n)?;
                    let mut columns_nmm = 0.;
                    for (column, end) in columns.iter().zip(ends) {
                        let reduction = column_reduction(end.axial_ratio)?;
                        let mpc_nmm = reduction * end.pure_nmm;
                        columns_nmm += mpc_nmm;
                        write!(
                            detail,
                            "柱{} 階計用低減係数={reduction:.5} Mpc={:.3}　",
                            column.id.0,
                            moment_kn_m(mpc_nmm)
                        )
                        .unwrap();
                    }
                    Ok((columns_nmm, *b, panel_nmm))
                });
            if let Some(story) = level {
                let sum = floors.entry(story.id).or_default();
                sum.has_bcp_bcr = true;
                sum.add(id, contribution, &mut detail);
            } else {
                unassigned_tube = true;
                unassigned.push(format!("節点 {} の床位置を特定できません", id.0));
            }
        }
        if upper == 0 || lower == 0 {
            continue;
        }
        let mut row = ColumnBeamRatio {
            floor,
            story: level.map(|s| s.id),
            outcome: None,
            route,
            node: Some(id),
            direction: direction.into(),
            scope: if stkr { "ルート2・3" } else { "ルート2" }.into(),
            result: moments.and_then(|([a, c], b)| {
                Resistance::new(a.reference_nmm + c.reference_nmm, b, BEAM_FACTOR)
            }),
            detail,
        };
        row.assess();
        rows.push(row);
    }
    floors.retain(|_, sum| sum.has_bcp_bcr);
    if floors.is_empty() && unassigned_tube {
        let mut row = ColumnBeamRatio {
            floor: "階不明".into(),
            story: None,
            route,
            outcome: None,
            node: None,
            direction: direction.into(),
            scope: "ルート3".into(),
            result: Err(unassigned.join("、")),
            detail: String::new(),
        };
        row.assess();
        rows.push(row);
    }
    for (id, mut sum) in floors {
        sum.missing.extend_from_slice(&unassigned);
        let mut row = ColumnBeamRatio {
            floor: model.stories[id.index()].name.clone(),
            story: Some(id),
            route,
            outcome: None,
            node: None,
            direction: direction.into(),
            scope: "ルート3".into(),
            result: sum.finish(),
            detail: format!(
                "地震時軸力倍率 {}　大阪府式(2a)(2b)による柱計。分母は節点別の min(1.5×梁計, 1.3×Mpp) の和",
                settings.seismic_factor
            ),
        };
        row.assess();
        rows.push(row);
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 柱の軸力低減は引張圧縮の両側で半降伏と全降伏を含む() {
        for (n, expected) in [(0., 1.), (0.3, 0.88), (0.5, 2. / 3.), (0.7, 0.4), (1., 0.)] {
            for signed in [n, -n] {
                assert!((column_reduction(signed).unwrap() - expected).abs() < 1e-14);
            }
        }
        for invalid in [-1.0001, 1.0001, f64::INFINITY, f64::NAN] {
            assert!(column_reduction(invalid).is_err());
        }
    }

    #[test]
    fn 床位置では接合部ごとに小さい方を選んでから合計する() {
        let mut sum = FloorSum::default();
        sum.add(NodeId(1), Ok((200., 100., 300.)), &mut String::new());
        sum.add(NodeId(2), Ok((80., 400., 100.)), &mut String::new());
        let result = sum.finish().unwrap();
        assert_eq!(result.denominator_nmm, 280.);
        assert_eq!(result.ratio(), 1.);
        assert_eq!(result.comparison(), "下限以上");
    }

    #[test]
    fn 未算定の節点を除いた床の比較はしない() {
        let mut sum = FloorSum::default();
        sum.add(NodeId(1), Ok((200., 100., 300.)), &mut String::new());
        sum.add(NodeId(7), Err("材種不明".into()), &mut String::new());
        assert_eq!(sum.finish().unwrap_err(), "節点 7　材種不明");
    }

    #[test]
    fn 接合部の下限は丸めずに比較し分母ゼロは未算定() {
        assert_eq!(
            Resistance::new(150., 100., 1.5).unwrap().comparison(),
            "下限以上"
        );
        assert_eq!(
            Resistance::new(149.9999, 100., 1.5).unwrap().comparison(),
            "下限未満"
        );
        assert!(Resistance::new(100., 0., 1.5).is_err());
    }
}
