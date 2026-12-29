use super::*;
use crate::{project::Member, scene::results::ratio_value};
use sepika_app::{
    check_view::{BeamSummary, RatioView, web_shear},
    design::{BeamCheckTarget, CheckOutcome},
    model::SupportMemberId,
    units::to_display::{force_kn, moment_kn_m, moment_kn_m_per_m},
};

pub(super) fn is_floor_selection(s: &State) -> bool {
    s.selected
        .and_then(|i| s.project.members.get(i))
        .is_some_and(|m| {
            m.slab.is_some() || matches!(m.support, Some(SupportMemberId::Secondary(_)))
        })
}

fn verdict(r: Option<RatioView>) -> Div {
    let state = r.and_then(RatioView::verdict);
    let label = match state {
        Some(true) => "許容値以下",
        Some(false) => "許容値超過",
        None => "未検定",
    };
    let text = r.map_or_else(
        || label.to_owned(),
        |v| format!("比 {}　{label}", ratio_value(v.value())),
    );
    bold(text).when(state != Some(true), |d| d.text_color(rgb(HOT)))
}

pub(super) fn records(project: &Project, m: &Member, c: Colors) -> Div {
    let mut area = div()
        .text_size(px(12.))
        .child(bold("検定記録　現在の入力と照合").text_color(rgb(c.accent)));
    let data = match project
        .floor_checks
        .get_or_init(|| project.session.recorded_floor_checks())
    {
        Ok(data) => data,
        Err(reason) => {
            return area
                .child(div().child("未評価　利用できる検定記録がありません"))
                .child(reason.clone());
        }
    };
    if let Some(id) = m.slab {
        let Some(r) = data.slab(id) else {
            return area.child("床板　未評価（記録なし）");
        };
        let steel = if r.basis.as_ref().is_some_and(|b| b.reinforcement_available) {
            format!("{:.1} mm²/m", r.as_req_per_m)
        } else {
            "未算定".into()
        };
        area = area.child(bold("床配筋　周辺固定・長期曲げの略算"));
        match &r.flexure {
            Err(reason) => area = area.child(div().child(format!("未検定　{reason}"))),
            Ok(f) => {
                let [x, y] = f.spans_mm;
                area = area.child(div().child(format!(
                    "{} X {x:.1} / Y {y:.1} mm　短手 {}",
                    f.span_basis.label(),
                    f.short_axis_label()
                )));
                for (name, v) in sepika_app::model::FixedSlabReinforcement::POSITIONS
                    .into_iter()
                    .zip(&f.checks)
                {
                    let status = if v.ok {
                        "許容値以下"
                    } else {
                        "許容値超過"
                    };
                    area = area
                        .child(
                            bold(format!("{name}　比 {}　{status}", ratio_value(v.ratio)))
                                .when(!v.ok, |d| d.text_color(rgb(HOT))),
                        )
                        .child(div().child(format!(
                            "M {:.3} kN·m/m　d {:.1} mm",
                            moment_kn_m_per_m(v.moment_nmm_per_mm),
                            v.depth_mm
                        )))
                        .child(div().child(format!(
                            "{}　必要 {:.1} / 指定 {:.1} mm²/m",
                            v.bars, v.required_mm2_per_m, v.provided_mm2_per_m
                        )));
                }
            }
        }
        return area
            .child(div().child("参考　長期略算・一方向版"))
            .child(div().child(format!(
                "スパン {:.1} mm　厚さ {:.1} mm",
                r.span, r.thickness
            )))
            .child(div().child(format!(
                "設計曲げ {:.3} kN·m/m",
                moment_kn_m_per_m(r.moment)
            )))
            .child(div().child(format!("必要鉄筋量 {steel}")))
            .child("一方向版は必要量のみ。短期は対象外");
    }
    let Some(SupportMemberId::Secondary(member)) = m.support else {
        return area.child("二次部材検定の対象外");
    };
    let target = if m.kind == "間柱" {
        BeamCheckTarget::SecondaryPost { member }
    } else {
        BeamCheckTarget::SecondaryBeam { member }
    };
    let Some(r) = data.member(target) else {
        return area.child("未評価　選択材の検定記録なし");
    };
    let issue = |msg: &String| div().text_color(rgb(HOT)).child(msg.clone());
    if let BeamCheckTarget::SecondaryPost { .. } = target {
        let Some(post) = &r.post else {
            return area
                .child("間柱　未検定")
                .children(r.unchecked_reason.iter().map(issue));
        };
        area = area
            .child(div().child("間柱　独立検定・評価済み最大"))
            .child(verdict(RatioView::post(post)))
            .children(post.reasons.iter().map(issue));
        if !post.check_bolts {
            area = area.child(div().child("端部ボルト　指定なし・対象外"));
        }
        for case in &post.combinations {
            let period = if case.short_term { "短期" } else { "長期" };
            area = area
                .child(
                    div()
                        .mt(px(6.))
                        .bg(rgb(c.mint))
                        .child(format!("{period}　{}", case.name)),
                )
                .children(case.reasons.iter().map(issue));
            if case.positions.is_empty() {
                area = area.child("断面検定　未評価");
            }
            for (i, p) in case.positions.iter().enumerate() {
                let side = if case
                    .positions
                    .get(i + 1)
                    .is_some_and(|v| v.position == p.position)
                {
                    " 始端側"
                } else if i > 0 && case.positions[i - 1].position == p.position {
                    " 終端側"
                } else {
                    ""
                };
                area = area.child(bold(format!("始端から {:.2} mm{side}", p.position)));
                match &p.check {
                    CheckOutcome::Skipped { reason } => area = area.child(issue(reason)),
                    CheckOutcome::Checked(check) => {
                        for component in &check.components {
                            area = area
                                .child(div().child(component.kind.label().to_owned()))
                                .child(verdict(Some(RatioView::component(component))));
                        }
                    }
                }
            }
            if case.deflection_limit_exceeded_without_ratio {
                area = area.child(bold("たわみ限界超過　比は未算定").text_color(rgb(HOT)));
            } else {
                area = area.child(div().child(case.deflection_ratio.map_or_else(
                    || "たわみ　未検定".to_string(),
                    |v| format!("たわみ検定比 {}", ratio_value(v)),
                )));
            }
            if post.check_bolts && case.bolts.is_none() {
                area = area.child(issue(&"端部ボルト　未検定".to_owned()));
            }
            if let Some(bolts) = &case.bolts {
                for (i, end) in ["始端", "終端"].into_iter().enumerate() {
                    area = area.child(div().child(format!("{end}ボルト")));
                    area = if bolts.supported[i] {
                        area.child(verdict(RatioView::bolt_end(bolts, i)))
                    } else {
                        area.child("対象外")
                    };
                }
                area = area.children(bolts.reasons.iter().map(issue));
            }
        }
        return area;
    }
    let summary = BeamSummary::from(r);
    area = area
        .child(div().child("小梁　長期略算・短期は対象外"))
        .children(r.unchecked_reason.iter().map(issue));
    if r.deflection_limit_denom.is_none() || !summary.forces_available {
        return area.child("断面力・検定比　未算定");
    }
    area = area
        .child(verdict(summary.overall))
        .child(div().child(format!("スパン {:.1} mm", r.span)))
        .child(div().child(format!(
            "M {:.3} kN·m　Q {:.3} kN",
            moment_kn_m(r.m_max),
            force_kn(r.q_max)
        )))
        .child(div().child(format!("曲げ検定比 {}", ratio_value(r.bending_ratio))))
        .child(div().child("ウェブせん断"))
        .child(verdict(web_shear(r).map(|(_, ratio)| ratio)))
        .children(r.web_shear_issue.iter().map(issue))
        .child(div().child(format!(
            "たわみ {:.3} mm　検定比 {}",
            r.deflection,
            ratio_value(r.deflection_ratio)
        )));
    if let Some(bolts) = &r.bolts {
        for (i, end) in ["始端", "終端"].into_iter().enumerate() {
            area = area.child(div().child(format!("{end}ボルト")));
            area = if bolts.supported[i] {
                area.child(verdict(RatioView::bolt_end(bolts, i)))
            } else {
                area.child("対象外")
            };
        }
        area = area.children(bolts.reasons.iter().map(issue));
    }
    area
}
