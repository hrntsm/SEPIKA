use super::rc_props::{rc_bar_props, RcDirection};
use super::*;
use crate::rc::bond::{beam_cast_down, casting_depth_mm};
use crate::rc::rc_member_clear_span;
use sepika_core::ids::ElemId;
use sepika_core::material_grade::rc_standard_deformed_rebar_fy;
use sepika_core::model::MaterialCategory;
use sepika_core::rc_rebar_geom::RectEdge;
use sepika_core::section_shape::SectionShape;
use sepika_solver::statics::analysis::ConfirmedStaticResult;
use serde::{Deserialize, Serialize};

/// 断面の一段で確認した区分。左から1始まりで打切り筋を指定し、残りは通し筋とする。
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum RcBeamBondLayout {
    #[default]
    Unconfirmed,
    Through,
    Mixed {
        cutoff: Vec<u32>,
        toward_j: bool,
        unnecessary_mm: f64,
        development_mm: f64,
        common_plane: bool,
        lengths_confirmed: bool,
    },
}

/// 非降伏・割増と配筋詳細の確認入力。配列はi端フェース・材中央・j端フェースの順、各点は上端・下端の順。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RcBeamBondConditions {
    pub yield_mpa: f64,
    pub lateral_factor: f64,
    pub distribution: RcUltimateBondMomentDistribution,
    pub representative: bool,
    pub layouts: [[RcBeamBondLayout; 2]; 3],
    pub planes: [[Option<RcUltimateBondConfinement>; 2]; 3],
}

/// 同一方向の全対象組の最小余裕度と必要延長の判定。
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct RcBeamBondSummary {
    pub(super) id: ElemId,
    pub(super) stress: Option<RcUltimateBondStress>,
    pub(super) cutoff_absent: bool,
    pub(super) length_ok: Option<bool>,
    incomplete: bool,
    pub(super) has_cutoff: bool,
}

impl RcBeamBondSummary {
    pub(super) fn issue(self) -> Option<&'static str> {
        self.incomplete
            .then_some("非降伏梁の3点の主筋別付着照査または代表性が未確認です")
    }

    pub fn bond_adoption(self) -> RcBondAdoption {
        RcBondAdoption::from_checks(
            self.stress.map(RcUltimateBondStress::margin),
            self.issue(),
            self.cutoff_absent,
            self.length_ok,
        )
    }

    pub fn controlling_stress(self) -> Option<RcUltimateBondStress> {
        self.stress
    }

    /// 必要延長の適否。対象なしと未確認は None。不足があれば他の組の算定可否を問わず false。
    pub fn development_length_ok(self) -> Option<bool> {
        self.length_ok
    }
}

/// 一方向の採用判定用集約結果と断面・配筋組ごとの照査内訳。
#[derive(Debug)]
pub struct RcBeamBondReport {
    pub summary: RcBeamBondSummary,
    pub details: Vec<String>,
}

/// 確認済みの非降伏梁の同じ一方向について、正の加算値を持つ全組を照査する。
pub fn check_rc_beam_bond_groups(
    long_term: &ConfirmedStaticResult<'_>,
    lateral: &ConfirmedStaticResult<'_>,
    id: ElemId,
    conditions: &RcBeamBondConditions,
) -> Result<RcBeamBondReport, String> {
    let stations = rc_beam_bond_stresses(long_term, lateral, id, conditions.lateral_factor)?;
    let model = long_term.model();
    let elem = model.element(id).ok_or("対象梁がありません")?;
    let shape = model
        .element_section(elem)
        .and_then(|s| s.shape.as_ref())
        .ok_or("断面がありません")?;
    let SectionShape::RcBeamRect { b, d, rebar } = shape else {
        return Err("矩形梁が対象です".into());
    };
    let mat = model
        .element_material(elem)
        .filter(|m| m.category == MaterialCategory::Concrete)
        .ok_or("梁のコンクリート区分を確認できません")?;
    let nominal = model
        .element_rebar_material(elem)
        .filter(|m| crate::material_strength::main_rebar_category_issue(Some(m)).is_none())
        .and_then(|m| rc_standard_deformed_rebar_fy(m, rebar.main_dia));
    let fy = nominal
        .filter(|&fy| conditions.yield_mpa.is_finite() && conditions.yield_mpa >= fy)
        .map(|_| conditions.yield_mpa);
    let span = rc_member_clear_span(elem, model).map_err(|e| e.to_string())?;
    let length = model.member_length(elem);
    let faces = elem.rigid_zone.face_stations(length);
    let (i, face_i) = faces[0].ok_or("i端フェース未確認")?;
    let (j, _) = faces[1].ok_or("j端フェース未確認")?;
    let down = beam_cast_down(model, elem);
    let points = rebar
        .bar_positions(*b, *d)
        .map_err(|_| "主筋位置を確認できません")?;
    let mut summary = RcBeamBondSummary {
        id,
        stress: None,
        cutoff_absent: true,
        length_ok: None,
        incomplete: !conditions.representative,
        has_cutoff: conditions
            .layouts
            .iter()
            .flatten()
            .any(|l| matches!(l, RcBeamBondLayout::Mixed { .. })),
    };
    let mut details = Vec::new();
    let mut length_unknown = false;
    for (k, (pos, x, label)) in [
        (i, 0., "i端"),
        (0.5, length / 2. - face_i, "材中央"),
        (j, span, "j端"),
    ]
    .into_iter()
    .enumerate()
    {
        let station = stations
            .iter()
            .find(|s| s.position == pos)
            .ok_or("検定位置を確認できません")?;
        for (side, top) in [true, false].into_iter().enumerate() {
            let name = format!("{label} {}端筋", if top { "上" } else { "下" });
            let props =
                rc_bar_props(shape, RcDirection::Strong, top).ok_or("主筋配置を確認できません")?;
            let mut row: Vec<_> = points
                .iter()
                .copied()
                .filter(|p| (p.y > 0.) == top)
                .collect();
            row.sort_by(|a, b| a.x.total_cmp(&b.x));
            if row.len() != props.n_tension as usize || row.is_empty() {
                return Err("対象列の主筋本数を確認できません".into());
            }
            let placement = match down {
                Ok(down) => {
                    let upper =
                        |p| casting_depth_mm(p, down, [b / 2., d / 2.], [[0.; 2]; 2]) >= 300.;
                    if row.iter().all(|&p| upper(p)) {
                        RcUltimateBondPlacement::TopCast
                    } else if row.iter().all(|&p| !upper(p)) {
                        RcUltimateBondPlacement::Other
                    } else {
                        RcUltimateBondPlacement::Unverified
                    }
                }
                Err(_) => RcUltimateBondPlacement::Unverified,
            };
            let stresses = station
                .bars
                .as_ref()
                .map_err(String::as_str)
                .and_then(|bars| {
                    row.iter()
                        .map(|p| {
                            bars.iter()
                                .find(|s| s.position_mm == *p)
                                .ok_or("同じ主筋を確認できません")
                        })
                        .collect::<Result<Vec<_>, _>>()
                });
            let stresses = match stresses {
                Ok(bars) => {
                    if let Some(reason) = bars
                        .iter()
                        .find_map(|s| s.design_tension_mpa(fy.unwrap_or(f64::NAN)).err())
                    {
                        summary.incomplete = true;
                        details.push(format!("{name}　{reason}"));
                    }
                    if bars.iter().all(|s| s.combined_mpa <= 0.) {
                        details.push(format!("{name}　{}引張なし", bars[0].detail()));
                        continue;
                    }
                    Some(bars)
                }
                Err(reason) => {
                    summary.incomplete = true;
                    details.push(format!("{name}　{reason}"));
                    None
                }
            };
            let layout = &conditions.layouts[k][side];
            let (cutoff, toward_j, unnecessary, development, common) = match layout {
                RcBeamBondLayout::Unconfirmed
                | RcBeamBondLayout::Mixed {
                    lengths_confirmed: false,
                    ..
                } => {
                    summary.incomplete = true;
                    length_unknown = true;
                    let values = stresses
                        .as_ref()
                        .map(|bars| bars[0].detail())
                        .unwrap_or_default();
                    details.push(format!("{name}　{values}配筋区分未確認"));
                    continue;
                }
                RcBeamBondLayout::Through => (Vec::new(), true, None, None, true),
                RcBeamBondLayout::Mixed {
                    cutoff,
                    toward_j,
                    unnecessary_mm,
                    development_mm,
                    common_plane,
                    lengths_confirmed: true,
                } => (
                    cutoff.clone(),
                    *toward_j,
                    Some(*unnecessary_mm),
                    Some(*development_mm),
                    *common_plane,
                ),
            };
            let through: Vec<_> = (1..=props.n_tension)
                .filter(|n| !cutoff.contains(n))
                .collect();
            let detail = RcUltimateBondRow::from_detail(
                if top { RectEdge::Top } else { RectEdge::Bottom },
                x,
                toward_j,
                &through,
                &cutoff,
                common,
            );
            if development.is_some() {
                summary.cutoff_absent = false;
                if let Err(reason) = detail.check_groups(props.n_tension) {
                    summary.incomplete = true;
                    length_unknown = true;
                    details.push(format!("{name}　{reason}"));
                    continue;
                }
            }
            let plane = detail.check_plane(conditions.planes[k][side], props);
            for (is_cut, numbers) in [(false, &through), (true, &cutoff)] {
                if numbers.is_empty() {
                    continue;
                }
                let bar = stresses.as_ref().and_then(|bars| {
                    numbers
                        .iter()
                        .map(|n| bars[*n as usize - 1])
                        .max_by(|a, b| a.combined_mpa.total_cmp(&b.combined_mpa))
                });
                if bar.is_some_and(|s| s.combined_mpa <= 0.) {
                    continue;
                }
                let sigma = bar.ok_or("荷重別応力度未確認").and_then(|s| {
                    s.design_tension_mpa(fy.unwrap_or(f64::NAN))?
                        .ok_or("引張なし")
                });
                let elastic = bar.map(|s| RcUltimateBondElasticStress {
                    long_term_tensile_stress_mpa: s.long_term_mpa,
                    lateral_tensile_stress_mpa: s.lateral_mpa,
                    lateral_factor: conditions.lateral_factor,
                });
                let input = RcUltimateBondInput {
                    bar: if is_cut {
                        RcUltimateBondBar::Cutoff {
                            clear_span_mm: span,
                            development_length_mm: development.unwrap(),
                            unnecessary_distance_mm: unnecessary.unwrap(),
                            stress: elastic.map_or(
                                RcUltimateCutoffBarStress::Unverified,
                                RcUltimateCutoffBarStress::WithoutFlexuralYield,
                            ),
                        }
                    } else {
                        RcUltimateBondBar::Through {
                            clear_span_mm: span,
                            cutoff_unnecessary_distance_mm: unnecessary,
                            yielding: elastic.map_or(
                                RcUltimateThroughBarYield::Unverified,
                                |stress| RcUltimateThroughBarYield::WithoutFlexuralYield {
                                    moment_distribution: conditions.distribution,
                                    stress,
                                },
                            ),
                        }
                    },
                    axis: RcUltimateBondAxis::Strong,
                    bar_designation_mm: rebar.main_dia.designation_or_diameter_mm(),
                    effective_depth_mm: props.d_eff,
                    design_yield_stress_mpa: fy,
                    placement,
                    confinement: plane.ok(),
                };
                let result = detail.check_location(input, None, span).and_then(|()| {
                    input.check_with_tension(
                        mat.fc.unwrap_or(f64::NAN),
                        mat.concrete_class,
                        props.d_eff,
                        true,
                        Some(sigma),
                    )
                });
                let result = result.map(|mut check| {
                    check.stress = plane.and(check.stress);
                    check
                });
                details.push(summary.record_group(
                    &name,
                    numbers,
                    bar,
                    input,
                    result,
                    &mut length_unknown,
                ));
            }
        }
    }
    if length_unknown {
        summary.cutoff_absent = false;
        if summary.length_ok != Some(false) {
            summary.length_ok = None;
        }
    }
    if !conditions.representative {
        details.push("指定3点の代表性が未確認です".into());
    }
    Ok(RcBeamBondReport { summary, details })
}

impl RcBeamBondBarStress {
    fn detail(self) -> String {
        format!(
            "σL={:.3}、σE={:.3}、σL＋nσE={:.3} N/mm²　",
            self.long_term_mpa, self.lateral_mpa, self.combined_mpa
        )
    }
}

impl RcBeamBondSummary {
    fn record_group(
        &mut self,
        name: &str,
        numbers: &[u32],
        bar: Option<&RcBeamBondBarStress>,
        input: RcUltimateBondInput,
        result: Result<rc_bond::RcUltimateBondCheck, &'static str>,
        length_unknown: &mut bool,
    ) -> String {
        let mut line = format!(
            "{name} {} {:?}　",
            if matches!(input.bar, RcUltimateBondBar::Cutoff { .. }) {
                "カットオフ筋"
            } else {
                "通し筋"
            },
            numbers
        );
        if let Some(s) = bar {
            line.push_str(&s.detail());
        }
        if let Some(value) = result.as_ref().ok().and_then(|c| c.sigma_d_mpa) {
            line.push_str(&format!("σd={value:.3} N/mm²　"));
        }
        if let RcUltimateBondBar::Cutoff {
            development_length_mm,
            unnecessary_distance_mm,
            ..
        } = input.bar
        {
            let ok = result.as_ref().ok().and_then(|c| c.development_length_ok);
            if let Some(ok) = ok {
                self.length_ok = Some(ok && self.length_ok != Some(false));
            } else {
                *length_unknown = true;
            }
            line.push_str(&format!(
                "実長 {} mm、必要延長 {} mm {}　",
                development_length_mm,
                unnecessary_distance_mm + input.effective_depth_mm,
                match ok {
                    Some(true) => "適合",
                    Some(false) => "不足",
                    None => "未確認",
                }
            ));
        }
        match result.and_then(|c| c.stress) {
            Ok(stress) => {
                if self.stress.is_none_or(|s| stress.margin() < s.margin()) {
                    self.stress = Some(stress)
                }
                line.push_str(&stress.detail());
            }
            Err(reason) => {
                self.incomplete = true;
                line.push_str(reason);
            }
        }
        line
    }
}
