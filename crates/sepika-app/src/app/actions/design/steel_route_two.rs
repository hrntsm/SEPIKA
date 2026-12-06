use std::collections::HashMap;

use sepika_core::model::{ElementKind, Model};
use sepika_design_jp::{CheckOutcome, MemberDesignCheckOptions, MemberDesignCheckReport};
use sepika_job::steel_route_two::SteelRouteTwoDemand;

const SCOPE: &str =
    "S造ルート2の応力割増し。部材の許容応力度を照査。計算ルートの適用資格と接合部等は別途照査";
const ORDINARY_NOTE: &str =
    "通常の地震時応力による検定。S造ルート2の応力割増しと周辺部材・下階への伝達は未確認";

pub(super) fn document_ordinary_seismic_scope(report: &mut MemberDesignCheckReport, model: &Model) {
    if !model.elements.iter().any(|elem| {
        matches!(elem.kind, ElementKind::Brace { .. })
            && model.element_material(elem).is_some_and(|material| {
                material.category == sepika_core::model::MaterialCategory::Steel
            })
    }) {
        return;
    }
    for (_, _, outcome) in &mut report.member_checks {
        label_scope(outcome, ORDINARY_NOTE);
    }
}

pub(super) fn apply_steel_route_two(
    report: &mut MemberDesignCheckReport,
    model: &Model,
    options: &MemberDesignCheckOptions<'_>,
    response: Result<SteelRouteTwoDemand, String>,
) {
    let mut ordinary = std::mem::take(&mut report.member_checks);
    let excluded = "S造ルート2の割増し応力による接合部・柱脚、壁の照査は別途確認してください";
    for (_, _, result) in &mut report.joint_checks {
        label_scope(result, excluded);
    }
    let mut independent = MemberDesignCheckReport {
        member_checks: ordinary.clone(),
        ..Default::default()
    };
    independent.skip_for_load_state("S造ルート2の応力未算定");
    independent
        .member_checks
        .retain(|(_, _, outcome)| matches!(outcome, CheckOutcome::Checked(_)));
    let demand = match response {
        Ok(response) => response,
        Err(reason) => {
            for (_, _, outcome) in &mut ordinary {
                *outcome = CheckOutcome::Skipped {
                    reason: format!("S造ルート2 未算定（{reason}）"),
                };
            }
            ordinary.extend(independent.member_checks);
            report.member_checks = ordinary;
            return;
        }
    };
    if let Some(direction_issue) = &demand.direction_issue {
        for (elem, _, outcome) in &mut ordinary {
            let reason = demand.unconfirmed.get(elem).unwrap_or(direction_issue);
            *outcome = CheckOutcome::Skipped {
                reason: format!("S造ルート2 未算定（{reason}）"),
            };
        }
        ordinary.extend(independent.member_checks);
        report.member_checks = ordinary;
        return;
    }

    let checked = (|| {
        let beam_errors = HashMap::new();
        let route_options = MemberDesignCheckOptions {
            steel_beam_span_load_terms: options.load_terms,
            saved_steel_beam_load_terms: options.load_terms,
            steel_beam_span_source_error: Some(Ok(&beam_errors)),
            // 補強・接合部の別目的で回収した未割増し断面力を混用しない。
            steel_panel_column_face_forces: &[],
            rc_column_face_forces: &[],
            rc_beam_qd1_face_forces: &[],
            ..options.clone()
        };
        let evaluate = |response| {
            sepika_design_jp::run_member_design_checks_from_saved_response(
                model,
                response,
                &[],
                &route_options,
            )
            .map(|report| report.member_checks)
        };
        let mut base = evaluate(&demand.member_forces)?;
        let mut transferred = demand.member_forces.clone();
        for (id, forces) in &demand.column_transfer {
            if let Some((_, row)) = transferred.iter_mut().find(|(elem, _)| *elem == *id) {
                row.clone_from(forces);
            }
        }
        let mut transferred = evaluate(&transferred)?;
        transferred.retain(|(id, _, _)| {
            demand
                .column_transfer
                .iter()
                .any(|(column, _)| column == id)
        });
        let mut accepted = Vec::new();
        for (rows, branch) in [(&mut base, "階の倍率"), (&mut transferred, "軸力伝達")] {
            for (id, pos, mut outcome) in rows.drain(..) {
                let Some(factor) = demand.factor_by_member.get(&id) else {
                    continue;
                };
                if demand.unconfirmed.contains_key(&id)
                    && !matches!(&outcome, CheckOutcome::Checked(result) if !result.ok())
                {
                    continue;
                }
                label_scope(
                    &mut outcome,
                    &format!("{SCOPE}。{branch}、地震成分の倍率 {factor:.4}"),
                );
                accepted.push((id, pos, outcome));
            }
        }
        Ok::<_, String>(accepted)
    })();
    report.member_checks = match checked {
        Ok(mut accepted) => {
            for (id, pos, _) in ordinary {
                let reason = demand.unconfirmed.get(&id).map(String::as_str).or_else(|| {
                    (!accepted
                        .iter()
                        .any(|(elem, xi, _)| *elem == id && *xi == pos))
                    .then_some("適用範囲内の部材と断面力を確認できません")
                });
                if let Some(reason) = reason {
                    accepted.push((
                        id,
                        pos,
                        CheckOutcome::Skipped {
                            reason: format!("S造ルート2 未算定（{reason}）"),
                        },
                    ));
                }
            }
            accepted
        }
        Err(reason) => ordinary
            .into_iter()
            .map(|(id, pos, _)| {
                (
                    id,
                    pos,
                    CheckOutcome::Skipped {
                        reason: format!("S造ルート2 未算定（{reason}）"),
                    },
                )
            })
            .collect(),
    };
    for (id, pos, outcome) in independent.member_checks {
        if !report.member_checks.iter().any(|(elem, xi, candidate)| {
            *elem == id
                && *xi == pos
                && matches!(candidate, CheckOutcome::Checked(result) if !result.ok())
        }) {
            report.member_checks.push((id, pos, outcome));
        }
    }
}

pub(crate) fn member_scope(outcome: &CheckOutcome) -> Option<&str> {
    let detail = match outcome {
        CheckOutcome::Checked(result) => &result.detail,
        CheckOutcome::Skipped { reason } => reason,
    };
    let first = detail.lines().next()?;
    (first.starts_with(SCOPE) || first.starts_with(ORDINARY_NOTE)).then_some(first)
}

fn label_scope(outcome: &mut CheckOutcome, label: &str) {
    match outcome {
        CheckOutcome::Checked(result) => {
            result.detail = format!("{label}\n{}", result.detail);
        }
        CheckOutcome::Skipped { reason } => {
            *reason = format!("{label}\n{reason}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::App;
    use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{
        EndCondition, FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination,
    };
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::{CheckComponent, CheckKind, CheckResult};

    #[test]
    fn steel_route_two_scope_is_visible_in_seismic_design_and_csv() {
        let mut model = crate::sample::portal_frame();
        let mut section = SectionShape::SteelFlatBar {
            width: 75.0,
            thick: 10.0,
        }
        .to_section(SectionId(2), "筋かい".into());
        section.frame_use = Some(FrameSectionUse::Brace);
        section.material = Some(MaterialId(0));
        model.sections.push(section);
        let mut brace = model.elements[2].clone();
        brace.id = ElemId(3);
        brace.section = Some(SectionId(2));
        brace.kind = ElementKind::Brace {
            tension_only: false,
        };
        brace.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
        brace.end_cond = [EndCondition::Pinned; 2];
        model.elements.push(brace);
        model.load_cases.push(LoadCase {
            origin: Default::default(),
            id: LoadCaseId(2),
            name: "P".into(),
            kind: LoadCaseKind::Live,
            member: Vec::new(),
            nodal: Vec::new(),
        });
        model.combinations.push(LoadCombination {
            name: "G+P+地震X".into(),
            terms: vec![
                (LoadCaseId(0), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(1), 1.0),
            ],
        });
        let mut app = App::default();
        assert!(app.load_model(model));
        app.run_combination(0);
        let results = app.current_design_results().unwrap();
        let brace = results
            .member_checks
            .iter()
            .find(|check| check.elem == ElemId(3))
            .unwrap();
        assert!(brace.positions.iter().any(|row| {
            matches!(&row.outcome, CheckOutcome::Checked(result) if result.ratio() > 0.0)
                && member_scope(&row.outcome) == Some(ORDINARY_NOTE)
        }));
        assert!(crate::summary::build_report_csv(&app).contains(ORDINARY_NOTE));

        app.run_linear_static(LoadCaseId(0));
        assert!(app.current_design_results().is_some());
        assert!(!crate::summary::build_report_csv(&app).contains(ORDINARY_NOTE));
    }

    #[test]
    fn held_direction_reports_incomplete_and_keeps_an_independent_geometry_failure() {
        let model = crate::sample::portal_frame();
        let check = |basis: &str, kind, ratio| {
            CheckOutcome::Checked(CheckResult {
                basis: basis.into(),
                detail: String::new(),
                components: vec![CheckComponent {
                    kind,
                    ratio,
                    detail: String::new(),
                }],
            })
        };
        let mut report = MemberDesignCheckReport {
            member_checks: vec![
                (
                    ElemId(0),
                    0.5,
                    check("軸力曲げ", CheckKind::AxialBending, 0.8),
                ),
                (
                    ElemId(1),
                    0.5,
                    check(
                        "円形鋼管の部材共通の径厚比（鋼構造許容応力度設計規準2019年 式(9.6)）",
                        CheckKind::Provision,
                        1.2,
                    ),
                ),
            ],
            ..Default::default()
        };
        apply_steel_route_two(
            &mut report,
            &model,
            &MemberDesignCheckOptions::default(),
            Ok(SteelRouteTwoDemand {
                member_forces: Vec::new(),
                column_transfer: Vec::new(),
                stories: Vec::new(),
                factor_by_member: HashMap::new(),
                unconfirmed: HashMap::new(),
                direction_issue: Some("筋かいの圧縮".into()),
            }),
        );
        let mut app = App::default();
        assert!(app.load_model(model));
        app.core.scoped.results = Some(crate::app::ResultsBundle {
            member_checks: crate::app::group_member_checks(report.member_checks),
            ..Default::default()
        });
        app.certify_design_fixture();
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("S造ルート2 未算定（筋かいの圧縮）"));
        assert!(csv.contains("1.2000,NG"));
        assert!(!csv.contains("0.8000,OK"));
    }
}
