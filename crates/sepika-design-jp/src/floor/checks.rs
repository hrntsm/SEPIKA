//! 床板・小梁・間柱の設計と支持条件の確認。

use sepika_core::model::Model;
use std::collections::HashSet;

/// 小梁設計結果の対象（二次部材の安定 ID）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum BeamCheckTarget {
    /// 二次部材小梁。安定 ID で識別する（リビルドで走査順が変わっても安定）。
    SecondaryBeam {
        member: sepika_core::ids::SecondaryMemberId,
    },
    /// 二次部材間柱。
    SecondaryPost {
        member: sepika_core::ids::SecondaryMemberId,
    },
}

/// 床の中での小梁設計結果1件（`(代表床板 id, 対象, 設計結果)`）。
///
/// 所属領域も分配代表も無いときは `None`。
pub type BeamCheck = (
    Option<sepika_core::ids::SlabId>,
    BeamCheckTarget,
    super::BeamDesignResult,
);
/// スラブ（床板）設計結果1件（`(床板 id, 設計結果)`）。
pub type SlabCheck = (sepika_core::ids::SlabId, super::SlabDesignResult);

pub fn secondary_diagnostics(checks: &[BeamCheck]) -> Vec<sepika_core::diagnostic::Diagnostic> {
    use sepika_core::diagnostic::Diagnostic;
    let mut rows = Vec::new();
    for (_, target, result) in checks {
        let label = match target {
            BeamCheckTarget::SecondaryBeam { member } => format!("小梁 ID {}", member.0),
            BeamCheckTarget::SecondaryPost { member } => format!("間柱 ID {}", member.0),
        };
        if result.unchecked {
            rows.push(
                Diagnostic::warning(
                    "D07031",
                    result
                        .web_shear_issue
                        .as_deref()
                        .unwrap_or("未検定の項目があります。部材力と接合条件を確認してください。"),
                )
                .at(&label),
            );
        }
        if crate::ratio_verdict(result.ratio) == Some(false) {
            rows.push(
                Diagnostic::warning(
                    "D07032",
                    format!("検定比 {:.4} が上限を超えています。", result.ratio),
                )
                .at(label),
            );
        }
    }
    rows
}

/// 梁芯間寸法で曲げを照合した床板の計算条件を、検定結果の順に返す。
pub fn slab_diagnostics(
    checks: &[SlabCheck],
) -> impl Iterator<Item = sepika_core::diagnostic::Diagnostic> + '_ {
    use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
    use sepika_core::model::SlabSpanBasis;

    checks.iter().filter_map(|(id, result)| {
        let flexure = result.flexure.as_ref().ok()?;
        (flexure.span_basis == SlabSpanBasis::BeamCenter).then(|| {
            Diagnostic::new(
                "D07049",
                DiagSeverity::Info,
                "床配筋の検定スパンには、内法寸法に代えて梁芯間寸法を使用しました。",
            )
            .at(format!("床板 #{}", id.0))
        })
    })
}

pub type FloorDesignChecks = (Vec<BeamCheck>, Vec<SlabCheck>, Vec<String>);

/// 支持条件の確認後、同じモデルで床板・小梁・間柱を検定する。
pub struct FloorSupports<'a> {
    model: &'a Model,
    blocked_slabs: HashSet<sepika_core::ids::SlabId>,
    support_errors: Vec<String>,
}

impl FloorSupports<'_> {
    /// 支持が未確定の床板を検定結果から除き、理由を荷重伝達の診断と合わせて返す。
    pub fn design(self) -> Result<FloorDesignChecks, String> {
        let (beams, mut slabs, transfer_errors) = floor_design_checks(self.model)?;
        slabs.retain(|(id, _)| !self.blocked_slabs.contains(id));
        let mut errors = self.support_errors;
        errors.extend(transfer_errors);
        errors.sort();
        errors.dedup();
        Ok((beams, slabs, errors))
    }
}

/// 支持の未確定は検定時に個別に報告する。その他の分配エラーでは中止する。
pub fn check_floor_supports(model: &Model) -> Result<FloorSupports<'_>, String> {
    sepika_load::floor::validate_one_way_directions(model).map_err(|error| error.to_string())?;
    let mut blocked_slabs = HashSet::new();
    let mut support_errors = Vec::new();
    for slab in &model.slabs {
        let distribution = sepika_load::floor::distribute_slab(model, slab).and_then(|loads| {
            let w = model.slab_intensity(slab, sepika_core::model::LoadPurpose::Floor);
            if w == model.slab_dead_intensity(slab) {
                Ok(loads)
            } else {
                sepika_load::floor::distribute_slab_w(model, slab, w)
            }
        });
        match distribution {
            Ok(_) => {}
            Err(sepika_load::floor::FloorDistributionError::Support(reason)) => {
                blocked_slabs.insert(slab.id);
                support_errors.push(reason);
            }
            Err(error) => {
                return Err(format!("床板・小梁検定: {error}"));
            }
        }
    }
    Ok(FloorSupports {
        model,
        blocked_slabs,
        support_errors,
    })
}

/// 小梁・間柱、床板、荷重伝達の診断の順に返す。支持条件を反映する場合は [FloorSupports::design] を使う。
pub fn floor_design_checks(model: &Model) -> Result<FloorDesignChecks, String> {
    use sepika_core::model::LoadPurpose;

    crate::floor_bolt::validate_beam_bolt_inputs(model)?;
    for beam in model.beams() {
        if beam.section.is_none() || model.secondary_primary_overlap(beam).is_some() {
            continue;
        }
        if let Some((sec, _, _)) = super::secondary_beam_steel_e_and_ft(model, beam)? {
            for (name, value) in [
                ("断面せい [mm]", sec.depth),
                ("断面二次モーメント [mm⁴]", sec.iy),
            ] {
                if !value.is_finite() || value <= 0.0 {
                    return Err(format!("小梁 {}: {name}は正の有限値が必要です", beam.id.0));
                }
            }
        }
    }
    let mut beam_checks = Vec::new();
    let mut slab_checks = Vec::new();

    for slab in &model.slabs {
        let Some(thickness) = model.slab_plate_thickness(slab) else {
            continue;
        };
        let w = model.slab_intensity(slab, LoadPurpose::Floor);
        if let Some((lx, ly)) = sepika_load::floor::slab_dimensions(model, slab) {
            use sepika_core::model::OneWayDir;
            let span = match slab.one_way() {
                Some(OneWayDir::X) => lx,
                Some(OneWayDir::Y) => ly,
                Some(OneWayDir::Short) if (lx - ly).abs() >= 1e-6 => lx.min(ly),
                Some(OneWayDir::Short) => continue,
                None => lx.min(ly),
            };
            if span > 1e-9 {
                let mut r = super::design_slab_oneway(
                    span,
                    w,
                    8.0,
                    thickness,
                    super::SLAB_DEFAULT_COVER,
                    super::REBAR_FT_LONG_SD295,
                    super::SLAB_J_RATIO,
                );
                if let Some(layout) = slab.plate.fixed_reinforcement {
                    r.flexure = if slab.one_way().is_some()
                        || slab.method() == sepika_core::model::DistributionMethod::OneWay
                    {
                        Err("一方向伝達の床は周辺固定の照合対象外です".into())
                    } else {
                        model
                            .slab_plate_material(slab)
                            .filter(|m| {
                                m.category == sepika_core::model::MaterialCategory::Concrete
                                    && m.density.is_finite()
                                    && m.density >= 0.
                            })
                            .ok_or_else(|| {
                                "床板のコンクリート材料と密度を確認してください".to_owned()
                            })
                            .and_then(|_| {
                                sepika_load::floor::slab_design_spans_mm(
                                    model,
                                    slab,
                                    layout.span_basis,
                                )
                            })
                            .and_then(|spans| {
                                super::FixedSlabCheck::calculate(spans, thickness, w, layout)
                            })
                            .map(Box::new)
                    };
                }
                slab_checks.push((slab.id, r));
            }
        }
    }

    let mut support_errors = Vec::new();
    design_secondary_beam_checks(model, &mut beam_checks, &mut support_errors)?;

    Ok((beam_checks, slab_checks, support_errors))
}

/// 二次部材の独立検定。小梁は長期略算、間柱は保存した検定専用の条件を使う。
fn design_secondary_beam_checks(
    model: &Model,
    beam_checks: &mut Vec<BeamCheck>,
    support_errors: &mut Vec<String>,
) -> Result<(), String> {
    use sepika_core::model::BeamSupport;
    use sepika_core::model::{LoadPurpose, SecondaryMemberKind};

    use sepika_load::floor::joist_extremes;

    let w_of = |s: &sepika_core::model::Slab| model.slab_intensity(s, LoadPurpose::Beam);
    let transfer = match sepika_load::cascade::solve_for_design(model, w_of, true) {
        Ok(transfer) => transfer,
        Err(sepika_load::floor::FloorDistributionError::SelfWeight(reason)) => {
            return Err(format!("床板・小梁検定: {reason}"));
        }
        Err(reason) => return Err(format!("床板・小梁検定: {reason}")),
    };
    support_errors.extend_from_slice(transfer.support_errors());

    for sm in model.posts() {
        let Some((_, _, span)) = model.secondary_member_axis(sm) else {
            continue;
        };
        let post = crate::post::design_post(model, sm);
        let mut row = super::beam_unchecked(span);
        row.ratio = post.ratio();
        row.unchecked = !post.complete();
        row.ok = !row.unchecked && row.ratio <= 1.0;
        for c in &post.combinations {
            if let Some(delta_mm) = c.displacement.as_ref().and_then(|d| d.resultant_mm) {
                row.deflection = row.deflection.max(delta_mm);
            }
            for p in &c.positions {
                row.m_max = row.m_max.max(p.forces.mz.abs().max(p.forces.my.abs()));
                row.q_max = row.q_max.max(p.forces.qy.abs().max(p.forces.qz.abs()));
            }
        }
        let span_ratio = super::deflection_span_ratio(row.deflection, span);
        if span_ratio.is_finite() {
            row.deflection_span_ratio = span_ratio;
        }
        row.post = Some(post);
        beam_checks.push((None, BeamCheckTarget::SecondaryPost { member: sm.id }, row));
    }

    for sm in model.beams() {
        if sm.kind != SecondaryMemberKind::Beam {
            continue;
        }
        let Some((_, _, span)) = model.secondary_member_axis(sm) else {
            continue;
        };

        let target = BeamCheckTarget::SecondaryBeam { member: sm.id };
        let unchecked = |reason: String| {
            let mut result = super::beam_unchecked(span);
            result.unchecked_reason = Some(reason);
            result
        };
        let entry = transfer.members.get(&sm.id);
        let region = model.floor_region_of_beam(sm.id);
        let region_slab = region.and_then(|r| r.slab_ids.first().copied());
        let slab_id = region_slab.or_else(|| entry.and_then(|e| e.rep_slab_id));
        if let Some(reason) = sm
            .section
            .and_then(|id| model.section(id))
            .zip(model.secondary_material(sm))
            .and_then(|(sec, mat)| crate::steel::scope::steel_design_scope_issue(sec, mat))
        {
            support_errors.push(format!("小梁 {} の検定未算定: {reason}", sm.id.0));
            beam_checks.push((slab_id, target, unchecked(reason.to_string())));
            continue;
        }

        let on_single_diaphragm = match region {
            Some(r) => model.floor_region_on_single_diaphragm(r),
            None => sm.is_cantilever(),
        };
        if !on_single_diaphragm || sm.section.is_none() {
            beam_checks.push((
                slab_id,
                target,
                unchecked(
                    if sm.section.is_none() {
                        "断面未設定"
                    } else {
                        "同一剛床内の支持を確認できません"
                    }
                    .into(),
                ),
            ));
            continue;
        }
        if let Some(reason) = transfer.member_support_error(sm.id) {
            support_errors.push(format!("小梁 {} の荷重伝達が未確定: {reason}", sm.id.0));
            beam_checks.push((slab_id, target, unchecked(reason.to_string())));
            continue;
        }

        let Some(entry) = entry.filter(|e| e.distribution_ready) else {
            beam_checks.push((slab_id, target, unchecked("荷重分配未確定".into())));
            continue;
        };

        let Some((sec, e, _)) = super::secondary_beam_steel_e_and_ft(model, sm)? else {
            beam_checks.push((
                slab_id,
                target,
                unchecked("鋼材・断面性能の記録不足".into()),
            ));
            continue;
        };
        let cantilever = sm.is_cantilever();
        let support = if cantilever {
            BeamSupport::FixedStart
        } else {
            BeamSupport::Pinned
        };
        let ex = joist_extremes(&entry.member_loads, span, e, sec.iy, support)
            .map_err(|reason| format!("小梁 {}: {reason}", sm.id.0))?;
        if ex.w_equiv.abs() <= 1e-9
            && ex.m_max <= 1e-9
            && ex.deflection <= 1e-9
            && ex.q_max <= 1e-9
            && entry.reactions.iter().all(|r| r.abs() <= 1e-9)
        {
            beam_checks.push((slab_id, target, unchecked("対象荷重・応答なし".into())));
            continue;
        }

        let mat = model
            .secondary_material(sm)
            .ok_or_else(|| format!("小梁 {}: 鋼材が未割当です", sm.id.0))?;
        let mut r = super::design_beam_from_forces(
            sec,
            mat,
            model.secondary_beam_bolts.get(&sec.name),
            support,
            span,
            &ex,
            entry.reactions,
        )
        .map_err(|reason| format!("小梁 {}: {reason}", sm.id.0))?;
        r.transfer = Some(Box::new(super::BeamTransfer {
            primary: transfer.primary_receivers(sm.id),
            member_loads: entry.member_loads.clone(),
            support,
            supports: entry.supports,
            reactions_n: entry.reactions,
            endpoints_mm: entry.end_points,
            section: sec.id,
        }));
        beam_checks.push((slab_id, target, r));
    }
    Ok(())
}
