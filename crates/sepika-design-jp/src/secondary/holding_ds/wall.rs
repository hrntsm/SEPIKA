//! RC耐力壁の部材種別に用いる破壊防止と保有水平耐力時の保証設計。
use super::{
    DsInput, ElemId, ElementData, EvaluationPoint, MemberReview, Model, PushoverResult, ReviewKind,
    SectionShape,
};
use crate::secondary::{holding_members::RcWallDsGeometry, rc_column_evaluation::biaxial};
use sepika_core::material_grade::{main_rebar_material_strength_issue, rebar_yield_strength};
use sepika_element::{
    factory::StrengthBasis,
    wall::{static_face::StaticWallFace, wall_element::WallElement},
};
use sepika_section::{rc_column_ultimate::UltimateColumn, rc_wall_capacity::wall_shear_guarantee};
use sepika_solver::nonlinear::pushover::{story_response::ConfirmedStepResponse, RcWallShearCheck};

/// せん断破壊を想定しない壁の評価点別の照査値。せん断力と耐力は N。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct WallShearReview {
    pub wall: ElemId,
    pub purpose: String,
    pub step: u32,
    pub factor: f64,
    pub required_n: f64,
    pub capacity_n: f64,
}

impl WallShearReview {
    pub fn passes(&self) -> bool {
        self.required_n <= self.capacity_n
    }
}

#[derive(Default)]
pub(super) struct WallChecks {
    pub shear: std::collections::BTreeMap<usize, Vec<WallShearReview>>,
    pub details: Vec<String>,
    pub holds: Vec<String>,
    pub reviews: Vec<MemberReview>,
}

impl WallChecks {
    pub fn check(
        &mut self,
        input: &DsInput<'_>,
        wall: &ElementData,
        geometry: &RcWallDsGeometry,
        ds_shear: Option<&RcWallShearCheck>,
    ) -> bool {
        let id = wall.id;
        let same = input
            .capacity
            .is_some_and(|(_, p)| p.run_id == input.point.run_id && p.step == input.point.step);
        let mut crushed = false;
        let points = std::iter::once((input.run, input.point, if same { "Ds・Qu" } else { "Ds" }))
            .chain(
                input
                    .capacity
                    .filter(|_| !same)
                    .map(|(run, p)| (run, p, "Qu")),
            );
        for (run, point, label) in points {
            let prefix = format!("RC壁 ID {} {label} step {}", id.0, point.step);
            let Some(identity) = run.wall_run.as_ref() else {
                self.holds
                    .push(format!("{prefix} 解析実行の識別情報がありません"));
                continue;
            };
            let sign = identity.sign;
            let failed = run
                .rc_wall_shear_break()
                .is_some_and(|event| event.step == point.step && event.walls.contains(&id));
            if !failed {
                let response = if point.purpose == input.point.purpose {
                    Ok(ds_shear)
                } else {
                    run.validated_rc_wall_shear_at(input.model, id, point.step)
                };
                match response
                    .and_then(|check| shear(input, wall, geometry, run, check, label, point.step))
                {
                    Ok(None) => self.details.push(format!("{prefix} せん断力なし")),
                    Ok(Some((layer, review))) => {
                        let line = format!(
                            "{prefix} 設計用せん断力 {:.3} kN、せん断耐力 {:.3} kN",
                            review.required_n / 1000.,
                            review.capacity_n / 1000.
                        );
                        if !review.passes() {
                            self.holds.push(format!("{line}。せん断耐力超過"));
                        }
                        self.shear.entry(layer).or_default().push(review);
                        self.details.push(line);
                    }
                    Err(reason) => self
                        .holds
                        .push(format!("{prefix} せん断破壊防止を算定できません。{reason}")),
                }
            }
            let mut missing = Vec::new();
            for member in [id, geometry.columns[0].0, geometry.columns[1].0] {
                let part = if member == id {
                    "壁板".into()
                } else {
                    format!("側柱 ID {}", member.0)
                };
                match compression(input.model, run, point, member) {
                    Some((ratio, source)) => {
                        let line = format!("{prefix} {part} {source} {ratio:.5}");
                        if ratio >= 1. {
                            crushed = true;
                            self.holds.push(format!(
                                "{line}。圧縮限界に到達したため抵抗を確認できません"
                            ));
                        }
                        self.details.push(line);
                    }
                    None => missing.push(part),
                }
            }
            if !missing.is_empty() {
                self.reviews.push(MemberReview::required(
                    point,
                    sign,
                    id,
                    ReviewKind::WallFailurePrevention,
                    format!(
                        "{prefix} {}の曲げ圧縮破壊防止を確認してください",
                        missing.join("・")
                    ),
                ));
            }
        }
        crushed
    }
}

fn shear(
    input: &DsInput<'_>,
    wall: &ElementData,
    geometry: &RcWallDsGeometry,
    run: &PushoverResult,
    check: Option<&RcWallShearCheck>,
    label: &str,
    step: u32,
) -> Result<Option<(usize, WallShearReview)>, String> {
    let model = input.model;
    let gravity_n = if run
        .wall_run
        .as_ref()
        .ok_or("解析条件がありません")?
        .gravity_applied
    {
        if run.steps.first().is_none_or(|s| s.load_factor != 0.) {
            return Err("長期載荷直後の応力がありません".into());
        }
        run.validated_rc_wall_shear_at(model, wall.id, 0)?
            .map_or(0., |c| c.shear_n)
    } else {
        0.
    };
    let Some(check) = check else {
        return if gravity_n == 0. {
            Ok(None)
        } else {
            Err("壁脚せん断力がゼロでせん断スパンを決定できません".into())
        };
    };
    let face = StaticWallFace::new(wall, model).map_err(|e| e.to_string())?;
    let parameters = WallElement::rc_wall_shear_parameters(
        wall,
        model,
        StrengthBasis::MaterialStrength,
        face.height_above_lower_beam_center_mm(),
    )?;
    let mut section = parameters.capacity[usize::from(check.shear_n < 0.)];
    section.sigma_0 = check.compression_n / face.physical_area_mm2;
    // 壁脚から上向きに輸送する局所断面せん断力は、壁ばねの上辺伝達力と逆符号。
    let top_nmm = check.moment_nmm - check.shear_n * geometry.clear_height_mm;
    section.shear_span_ratio =
        top_nmm.abs().max(check.moment_nmm.abs()) / (check.shear_n.abs() * section.d_wall);
    let factor = if super::omit_shear_amplification(input.point, check.layer) {
        sepika_core::material_grade::arakawa_shear_rebar_strength_mpa(
            model
                .element_shear_rebar_material(wall)
                .ok_or("壁横筋の材料がありません")?,
        )?;
        if section.fc > 60. {
            return Err("Fcが60 N/mm²を超える壁の割増し省略は自動判定できません".into());
        }
        1.
    } else {
        1.25
    };
    Ok(Some((
        check.layer,
        WallShearReview {
            wall: wall.id,
            purpose: label.into(),
            step,
            factor,
            required_n: factor * (check.shear_n - gravity_n).abs(),
            capacity_n: wall_shear_guarantee(&section)?,
        },
    )))
}

fn compression(
    model: &Model,
    run: &PushoverResult,
    point: &EvaluationPoint,
    id: ElemId,
) -> Option<(f64, &'static str)> {
    let history = run
        .confirmed_history
        .as_ref()?
        .get(..=point.step as usize)?;
    let last = history.last()?;
    let fiber =
        model.member_force_regime(model.element(id)?) == sepika_core::model::ForceRegime::Fiber;
    let column = if fiber {
        None
    } else {
        Some(side_column(model, id)?)
    };
    let mut peak = 0_f64;
    let mut complete = true;
    for (index, record) in history.iter().enumerate() {
        if record.step as usize != index
            || record.run_id != point.run_id
            || record.direction != point.direction
            || record.sign != last.sign
            || record.input_sha256 != last.input_sha256
        {
            return None;
        }
        let value = match &column {
            None => record
                .rc_wall_faces
                .as_ref()
                .and_then(|faces| faces.compression_ratio(id)),
            Some(column) => side_ratio(record, id, column),
        };
        match value {
            Some(ratio) => peak = peak.max(ratio),
            None => complete = false,
        }
    }
    (complete || peak >= 1.).then_some((
        peak,
        if fiber {
            "最大圧縮ひずみ比"
        } else {
            "軸力・曲げの最大検定比"
        },
    ))
}

fn side_column(model: &Model, id: ElemId) -> Option<UltimateColumn> {
    let elem = model.element(id)?;
    let shape = model.element_section(elem)?.shape.as_ref()?;
    let SectionShape::RcColumnRect { .. } = shape else {
        return None;
    };
    for side in 0..2 {
        let end = model.member_at_position(elem, sepika_core::model::MemberPosition::end(side));
        if end.section != elem.section {
            return None;
        }
    }
    let steel = model.element_rebar_material(elem)?;
    if main_rebar_material_strength_issue(steel).is_some() {
        return None;
    }
    let fy = rebar_yield_strength(Some(steel))?;
    UltimateColumn::new(shape, model.element_material(elem)?.fc?, fy)
}

fn side_ratio(record: &ConfirmedStepResponse, id: ElemId, column: &UltimateColumn) -> Option<f64> {
    let mut profiles = record
        .rc_column_force_profiles
        .iter()
        .filter(|(member, _)| *member == id);
    let (_, profile) = profiles.next()?;
    if profiles.next().is_some() {
        return None;
    }
    let limit_n = column.compression_limit_n();
    let mut peak = 0.0_f64;
    for interval in &profile.intervals {
        let axial_n = -interval.coefficients_n[0][0];
        if !axial_n.is_finite() || !limit_n.is_finite() || limit_n <= 0. {
            return None;
        }
        peak = peak.max(axial_n / limit_n);
    }
    // 圧縮軸耐力を超えると曲げの釣合解がなくなる。既知の超過を未算定に戻さない。
    if peak >= 1. {
        return Some(peak);
    }
    Some(peak.max(biaxial::bending(profile, column)?))
}
