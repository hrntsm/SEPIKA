use sepika_core::ids::ElemId;
use sepika_core::model::{Material, MemberLoadKind, Model};
use sepika_core::section_shape::SectionShape;

use crate::{CheckComponent, CheckKind, CheckOutcome, CheckResult, DesignCtx, MemberForcesAt};

pub(super) fn include_member_provisions(
    diagnostics: &mut Vec<sepika_core::diagnostic::Diagnostic>,
    rows: &mut Vec<(ElemId, f64, CheckOutcome)>,
    first: usize,
    elem: ElemId,
    shape: &SectionShape,
    station: f64,
) {
    let Some(provisions) = crate::rc::beam_provisions(shape, true) else {
        return;
    };
    diagnostics.extend(
        provisions
            .determined
            .warnings
            .iter()
            .cloned()
            .map(|d| d.member(elem).at(format!("ξ={station}"))),
    );
    let checked_center = rows[first..]
        .iter()
        .any(|(_, pos, outcome)| *pos == station && matches!(outcome, CheckOutcome::Checked(_)));
    if !checked_center {
        let detail = provisions.determined.warning_suffix();
        if let Some(component) = provisions.determined.provision_component() {
            rows.push((
                elem,
                station,
                CheckOutcome::Checked(CheckResult {
                    basis: "RC梁の構造規定".into(),
                    detail,
                    components: vec![component],
                }),
            ));
        } else if !detail.is_empty() {
            if let Some((_, _, outcome)) = rows[first..].first_mut() {
                match outcome {
                    CheckOutcome::Checked(result) => result.detail.push_str(&detail),
                    CheckOutcome::Skipped { reason } => reason.push_str(&detail),
                }
            }
        }
    }
    if let Some(reason) = provisions.unverified_detail() {
        rows.push((elem, station, CheckOutcome::Skipped { reason }));
    }
}

pub(super) fn minimum_tension_stations(
    expected: &[f64],
    stations: &[MemberForcesAt],
) -> Result<Vec<MemberForcesAt>, &'static str> {
    if expected.is_empty()
        || expected
            .iter()
            .any(|pos| !stations.iter().any(|force| force.pos == *pos))
        || stations
            .iter()
            .any(|force| force.mz.is_none_or(|moment| !moment.is_finite()))
    {
        return Err("指定断面の曲げモーメントがそろわず、最大曲げ位置は未確定です");
    }

    let mut moment_extrema = [0.0_f64; 2];
    for moment in stations.iter().filter_map(|force| force.mz) {
        moment_extrema[0] = moment_extrema[0].min(moment);
        moment_extrema[1] = moment_extrema[1].max(moment);
    }
    let mut governing = Vec::new();
    for force in stations {
        if force
            .mz
            .is_some_and(|m| m != 0.0 && moment_extrema.contains(&m))
            && !governing.iter().any(|previous: &MemberForcesAt| {
                previous.pos == force.pos && previous.mz == force.mz
            })
        {
            governing.push(force.clone());
        }
    }
    Ok(governing)
}

pub(super) fn may_need_point_cut(
    model: &Model,
    elem: ElemId,
    length_mm: f64,
    stations: &[f64],
) -> bool {
    let tolerance_mm = 32.0 * f64::EPSILON * length_mm.max(1.0);
    model
        .load_cases
        .iter()
        .flat_map(|case| &case.member)
        .any(|load| {
            load.elem == elem
                && matches!(load.kind, MemberLoadKind::Point { a, p } if p != 0.0
                && stations.iter().any(|pos| {
                    *pos < 1.0
                        && (!a.is_finite() || (a - pos * length_mm).abs() <= tolerance_mm)
                }))
        })
}

pub(super) fn include_minimum_tension(
    rows: &mut Vec<(ElemId, f64, CheckOutcome)>,
    first: usize,
    elem: ElemId,
    check_positions: &crate::design_position::CheckPositions<'_>,
    mat: &Material,
    ctx: &DesignCtx,
    stations: Result<Vec<MemberForcesAt>, &str>,
) {
    let stations = match stations {
        Ok(stations) => stations,
        Err(reason) => {
            skip_minimum_tension(rows, elem, 0.5, reason);
            return;
        }
    };
    for force in stations {
        let pos = force.pos;
        let Some(shape) = check_positions
            .section_at(elem, pos)
            .and_then(|sec| sec.shape.as_ref())
        else {
            skip_minimum_tension(rows, elem, pos, "検定位置の配筋を確認できません");
            continue;
        };
        let (actual_mm2, required_mm2, geometry_only) =
            match crate::rc::beam_minimum_tension_area(shape, mat, ctx, &force) {
                Ok(areas) => areas,
                Err(reason) => {
                    skip_minimum_tension(rows, elem, pos, reason);
                    continue;
                }
            };
        let direction = if force.mz.is_some_and(|moment| moment < 0.0) {
            "負曲げ"
        } else {
            "正曲げ"
        };
        let comparison = if geometry_only {
            "幾何の照査値 0.004bd ="
        } else {
            "下限"
        };
        let detail = format!(
            "長期の最小引張鉄筋量（{direction}、位置 {pos:.3}）実配筋 {actual_mm2:.1} mm²、{comparison} {required_mm2:.1} mm²"
        );
        let tolerance_mm2 = 128.0 * f64::EPSILON * actual_mm2.max(required_mm2);
        let passes = actual_mm2 + tolerance_mm2 >= required_mm2;
        let ratio = if passes {
            (required_mm2 / actual_mm2).min(1.0)
        } else {
            (required_mm2 / actual_mm2).min(f64::MAX)
        };
        let component = CheckComponent {
            section: None,
            kind: CheckKind::Provision,
            ratio,
            detail,
        };
        if let Some((_, _, CheckOutcome::Checked(result))) = rows[first..]
            .iter_mut()
            .find(|(_, xi, outcome)| *xi == pos && matches!(outcome, CheckOutcome::Checked(_)))
        {
            if passes {
                result.detail.push_str(&format!("。{}", component.detail));
            } else {
                result.components.push(component);
            }
        } else {
            rows.push((
                elem,
                pos,
                CheckOutcome::Checked(CheckResult {
                    basis: "RC梁の構造規定".into(),
                    detail: String::new(),
                    components: vec![component],
                }),
            ));
        }
    }
}

pub(super) fn skip_minimum_tension(
    rows: &mut Vec<(ElemId, f64, CheckOutcome)>,
    elem: ElemId,
    pos: f64,
    reason: &str,
) {
    rows.push((
        elem,
        pos,
        CheckOutcome::Skipped {
            reason: format!("RC梁の長期の最小引張鉄筋量が未判定です。{reason}"),
        },
    ));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 最小鉄筋量は正負それぞれの指定断面の最大を選ぶ() {
        let moment =
            |pos, mz| MemberForcesAt::from_local(pos, [0.0, 0.0, 0.0, 0.0, 0.0, mz]).unwrap();
        let samples = [moment(0.1, -20.0), moment(0.5, 10.0), moment(0.9, -9.0)];
        let selected = minimum_tension_stations(&[0.1, 0.5, 0.9], &samples).unwrap();
        assert_eq!(
            selected.iter().map(|force| force.pos).collect::<Vec<_>>(),
            vec![0.1, 0.5]
        );
        assert!(minimum_tension_stations(&[0.1, 0.5, 0.9], &samples[..2]).is_err());
    }
}
