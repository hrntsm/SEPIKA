//! 冷間成形角形鋼管柱の柱梁耐力比と床位置ごとの耐力比較。

use crate::design_load::{index_member_rows, LoadAction, MemberDesignLoad};
use crate::steel_route_two::{amplified_member_forces, route_two_cases};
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
const SEISMIC_AXIAL_FACTOR: f64 = 1.5;
const UNITS: &str = "N=長期＋1.5×地震（引張正、kN）、F（割増しなし、N/mm²）、M（kN·m）　";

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
    pub node: Option<NodeId>,
    pub direction: String,
    pub scope: String,
    pub result: Result<Resistance, String>,
    pub detail: String,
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

    pub fn comparison(self) -> &'static str {
        if self.columns_nmm >= self.lower_limit * self.denominator_nmm {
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
                    "Mpp={:.3}（指針準用） 階計への比較値={:.3}",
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

fn column_end(
    model: &Model,
    column: &ElementData,
    node: NodeId,
    axis: usize,
    forces: &MemberForces,
    detail: &mut String,
) -> Result<(f64, f64), String> {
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
    if ends.next().is_some() || !axial_n.is_finite() || axial_n.abs() > surface.capacities()[0] {
        return Err("柱端軸力が一意に定まらないか、降伏軸力を超えています".into());
    }
    let mpc_nmm = surface.moment_limits(axial_n)[principal];
    if !mpc_nmm.is_finite() || mpc_nmm < 0.0 {
        return Err("柱の全塑性曲げモーメントが不正です".into());
    }
    write!(
        detail,
        "柱{} N={:.3} F={f_mpa} Mpc={:.3}　",
        column.id.0,
        force_kn(axial_n),
        moment_kn_m(mpc_nmm)
    )
    .unwrap();
    Ok((axial_n, mpc_nmm))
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
    let axial_ratio = mean_axial_n.abs() / (area_mm2 * f_mpa);
    geometry
        .steel_plastic_moment(flanges.db(), f_mpa, area_mm2, axial_ratio, geometry.tp)
        .map(|(moment, _)| moment)
        .ok_or_else(|| "接合部パネルの全塑性耐力式の適用範囲外です".into())
}

type Responses<'a> = &'a [(ElemId, MemberForces)];

/// 標準地震組合せの方向・符号で両ルートを参考比較する。応答の順序は組合せ、重力、単独地震。
pub fn evaluate<'a>(
    load: &MemberDesignLoad<'_>,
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
        let [Some(Some((_, all))), Some(Some((_, g))), Some(Some((_, e)))] =
            [total.get(&id), gravity.get(&id), seismic.get(&id)]
        else {
            return Err("組合せ・長期・地震の断面力に欠落または重複があります".into());
        };
        amplified_member_forces(all, g, e, SEISMIC_AXIAL_FACTOR, cases.sign)
    };
    let direction = format!(
        "{}{}",
        ["X", "Y"][cases.axis],
        if cases.sign > 0.0 { "＋" } else { "－" }
    );
    collect(model, cases.axis, &direction, amplified)
}

fn collect(
    model: &Model,
    axis: usize,
    direction: &str,
    amplified: impl Fn(ElemId) -> Result<MemberForces, String>,
) -> Vec<ColumnBeamRatio> {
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
        let mut detail = UNITS.to_string();
        let mut axial_n = 0.0;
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
            let mut columns_nmm = 0.0;
            for column in &columns {
                let (n, m) = amplified(column.id)
                    .and_then(|forces| column_end(model, column, id, axis, &forces, &mut detail))
                    .map_err(|reason| format!("柱{}　{reason}", column.id.0))?;
                columns_nmm += m;
                axial_n += n;
            }
            Ok((columns_nmm, beams_nmm))
        })();
        if bcp {
            let contribution = moments.clone().and_then(|(c, b)| {
                if stkr {
                    return Err("上下柱でSTKRとBCP・BCRが混在しています".into());
                }
                let panel_nmm = panel_moment(model, id, &columns, plane, axial_n / 2.)?;
                Ok((c, b, panel_nmm))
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
        rows.push(ColumnBeamRatio {
            floor,
            node: Some(id),
            direction: direction.into(),
            scope: if stkr { "ルート2・3" } else { "ルート2" }.into(),
            result: moments.and_then(|(c, b)| Resistance::new(c, b, BEAM_FACTOR)),
            detail,
        });
    }
    floors.retain(|_, sum| sum.has_bcp_bcr);
    if floors.is_empty() && unassigned_tube {
        rows.push(ColumnBeamRatio {
            floor: "階不明".into(),
            node: None,
            direction: direction.into(),
            scope: "ルート3".into(),
            result: Err(unassigned.join("、")),
            detail: String::new(),
        });
    }
    for (id, mut sum) in floors {
        sum.missing.extend_from_slice(&unassigned);
        rows.push(ColumnBeamRatio {
            floor: model.stories[id.index()].name.clone(),
            node: None,
            direction: direction.into(),
            scope: "ルート3".into(),
            result: sum.finish(),
            detail: "分母は節点別の min(1.5×梁計, 1.3×Mpp) の和。Mppは指針準用".into(),
        });
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;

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
