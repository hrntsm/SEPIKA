//! 範囲選択を主架構の閉領域に展開し、支持先が欠けた領域は一括して戻す。
use super::*;

struct Group {
    name: String,
    scope: StoryScope,
}

fn groups(before: &Model, selection: &StoryScope) -> Result<(Vec<Group>, Vec<Group>), String> {
    let mut m = before.clone();
    sepika_core::region_rebuild::rebuild_floor_regions(&mut m);
    sepika_core::wall_region_rebuild::rebuild_wall_regions(&mut m);
    let mut groups = Vec::new();
    let mut remaining = selection.clone();
    let slab_regions: HashMap<_, _> = m
        .floor_assignment_regions
        .regions
        .iter()
        .filter_map(|r| Some((r.assignment.plate()?, r.id)))
        .collect();
    let unplated: Vec<_> = m
        .floor_assignment_regions
        .regions
        .iter()
        .filter(|r| {
            r.assignment.plate().is_none()
                && (r.assignment.is_no_plate() || selection.floors.contains(&r.id))
        })
        .collect();
    for region in &m.floor_regions {
        let secondary: HashSet<_> = region.secondary_beams.iter().map(|sm| sm.id).collect();
        let mut floors: HashSet<_> = region
            .slab_ids
            .iter()
            .filter_map(|id| slab_regions.get(id).copied())
            .collect();
        let mut selected =
            !floors.is_disjoint(&selection.floors) || !secondary.is_disjoint(&selection.secondary);
        for r in &unplated {
            if (selected || selection.floors.contains(&r.id))
                && m.floor_assignment_region_coords(r.id)
                    .is_some_and(|points| {
                        !points.is_empty()
                            && points.iter().all(|&p| {
                                m.floor_region_contains_point_including_boundary(region.id, p)
                            })
                    })
            {
                selected = true;
                floors.insert(r.id);
            }
        }
        if !selected {
            continue;
        }
        remaining.secondary.retain(|id| !secondary.contains(id));
        remaining.floors.retain(|id| !floors.contains(id));
        groups.push(Group {
            name: format!(
                "床領域 #{}（小梁{}本・区画{}）",
                region.id.0,
                secondary.len(),
                floors.len()
            ),
            scope: StoryScope {
                floors,
                secondary,
                ..Default::default()
            },
        });
    }
    let floors = groups;
    let mut groups = Vec::new();
    for region in &m.wall_regions {
        let secondary: HashSet<_> = region.posts.iter().map(|sm| sm.id).collect();
        let walls: HashSet<_> = region.wall_plate_ids.iter().copied().collect();
        if walls.is_disjoint(&selection.walls) && secondary.is_disjoint(&selection.secondary) {
            continue;
        }
        remaining.secondary.retain(|id| !secondary.contains(id));
        remaining.walls.retain(|id| !walls.contains(id));
        groups.push(Group {
            name: format!(
                "壁領域 #{}（間柱{}本・壁版{}枚）",
                region.id.0,
                secondary.len(),
                walls.len()
            ),
            scope: StoryScope {
                walls,
                secondary,
                ..Default::default()
            },
        });
    }
    if !remaining.floors.is_empty()
        || !remaining.walls.is_empty()
        || !remaining.secondary.is_empty()
    {
        return Err(
            "外周の柱・大梁で囲まれた領域を特定できません。選択範囲と支持部材を確認してください"
                .into(),
        );
    }
    Ok((floors, groups))
}

pub(super) fn transfer(
    before: &Model,
    m: &mut Model,
    cmd: &StoryTransfer,
) -> Result<CopyStoryReport, String> {
    let Some(selection) = &cmd.scope else {
        return Ok(copy_into(before, m, cmd, CopyStoryReport::default()));
    };
    if selection.floors.is_empty() && selection.walls.is_empty() && selection.secondary.is_empty() {
        return Ok(copy_into(before, m, cmd, CopyStoryReport::default()));
    }
    let (floors, walls) = groups(before, selection)?;
    let mut report = CopyStoryReport::default();
    if !selection.primary.is_empty() {
        let mut frame = cmd.clone().only_members(selection.primary.iter().copied());
        frame.modes.slabs = CopyMode::Off;
        frame.modes.secondary = CopyMode::Off;
        report = copy_into(before, m, &frame, report);
        if report.rejection.is_some() {
            return Ok(report);
        }
    }
    for (groups, place) in [
        (
            floors,
            cmd.placement || cmd.modes.secondary.once() || cmd.modes.slabs.once(),
        ),
        (walls, cmd.placement || cmd.modes.secondary.once()),
    ] {
        if groups.is_empty() {
            continue;
        }
        let mut op = cmd.clone();
        if place {
            if !op.modes.secondary.once() {
                op.modes.secondary = CopyMode::Empty;
            }
            if !op.modes.slabs.once() {
                op.modes.slabs = CopyMode::Empty;
            }
            op.placement = true;
        }
        for &to in &cmd.to {
            op.to = vec![to];
            apply_groups(m, &mut op, &groups, &mut report);
        }
    }
    Ok(report)
}

// 通常は同じ階の全領域で一度だけ照合する。支持先不足があるときだけ保留する範囲を絞る。
fn apply_groups(
    m: &mut Model,
    op: &mut StoryTransfer,
    groups: &[Group],
    report: &mut CopyStoryReport,
) {
    let to = op.to[0];
    let mut scope = StoryScope::default();
    for g in groups {
        scope.secondary.extend(&g.scope.secondary);
        scope.walls.extend(&g.scope.walls);
        scope.floors.extend(&g.scope.floors);
    }
    op.scope = Some(scope);
    let mut candidate = m.clone();
    let next = copy_into(m, &mut candidate, op, report.clone());
    let reason = next.rejection.as_deref().or_else(|| {
        (next.skipped > report.skipped || next.sections_rejected > report.sections_rejected).then(
            || {
                next.details[report.details.len()..]
                    .iter()
                    .find(|d| d.notice == CopyNotice::Held)
                    .map_or(
                        "支持関係・配置・断面を確認してください",
                        |d| d.reason.as_str(),
                    )
            },
        )
    });
    if let Some(reason) = reason {
        if let [group] = groups {
            report.skipped += 1;
            report
                .detail(
                    to,
                    None,
                    &group.name,
                    "領域全体".into(),
                    "保留".into(),
                    reason,
                )
                .notice = CopyNotice::Held;
        } else if !groups.is_empty() {
            drop(candidate);
            drop(next);
            let (a, b) = groups.split_at(groups.len() / 2);
            apply_groups(m, op, a, report);
            apply_groups(m, op, b, report);
        }
    } else {
        *m = candidate;
        *report = next;
        for g in groups {
            report.detail(
                to,
                None,
                &g.name,
                "選択範囲".into(),
                "領域全体".into(),
                "外周の柱・大梁は別指定",
            );
        }
    }
}

pub(super) fn check_slab(
    m: &mut Model,
    source: &Slab,
    id: SlabId,
    new: bool,
) -> Result<(), String> {
    use sepika_core::model::SlabDatum;
    if matches!(m.slabs[id.index()].plate.datum, SlabDatum::Beam(_)) {
        m.slab_top_z_mm(id)
            .map_err(|e| format!("床板 #{} の基準梁上端を確認してください。{e}", source.id.0))?;
    }
    let plate = &source.plate;
    if plate.fixed_reinforcement.is_none() && plate.top_reinforcement.is_none() {
        return Ok(());
    }
    let error = || {
        format!(
            "床板 #{} の配筋の始端・方向または支持条件が一致しません",
            source.id.0
        )
    };
    let a = m.slab_assignment_region(source.id).ok_or_else(error)?;
    let b = m.slab_assignment_region(id).ok_or_else(error)?;
    let same_plan = |p: [f64; 3], q: [f64; 3]| (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-6;
    if a.boundary.len() != b.boundary.len() {
        return Err(error());
    }
    for (x, y) in a.boundary.iter().zip(&b.boundary) {
        let (i, j) = m.support_member_axis(x.support).ok_or_else(error)?;
        let (u, v) = m.support_member_axis(y.support).ok_or_else(error)?;
        let span = if same_plan(i, u) && same_plan(j, v) {
            y.span
        } else if same_plan(i, v) && same_plan(j, u) {
            y.span.map(|s| 1. - s)
        } else {
            return Err(error());
        };
        if std::mem::discriminant(&x.support) != std::mem::discriminant(&y.support)
            || x.span.iter().zip(span).any(|(s, t)| (s - t).abs() > 1e-9)
        {
            return Err(error());
        }
    }
    if !new {
        return Ok(());
    }
    let mut top = plate.top_reinforcement.clone();
    if let Some(rebar) = &mut top {
        let dz = m.slab_top_z_mm(id)? - m.slab_top_z_mm(source.id)?;
        for p in rebar.straight_bars.iter_mut().flat_map(|b| &mut b.ends_mm) {
            p[2] += dz;
        }
    }
    let dest = &mut m.slabs[id.index()].plate;
    dest.fixed_reinforcement = plate.fixed_reinforcement;
    dest.top_reinforcement = top;
    Ok(())
}

pub(super) fn reinforcement(
    m: &mut Model,
    source: SlabId,
    dest: SlabId,
    mode: CopyMode,
    to: StoryId,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    let original = m.slabs[dest.index()].plate.clone();
    let mut src = m.slabs[source.index()].clone();
    let keep_fixed = mode == CopyMode::Empty && original.fixed_reinforcement.is_some();
    let keep_top = mode == CopyMode::Empty && original.top_reinforcement.is_some();
    if keep_fixed {
        src.plate.fixed_reinforcement = None;
    }
    if keep_top {
        src.plate.top_reinforcement = None;
    }
    check_slab(m, &src, dest, true)?;
    let plate = &mut m.slabs[dest.index()].plate;
    if src.plate.fixed_reinforcement.is_none() {
        plate.fixed_reinforcement = if mode == CopyMode::Mirror {
            None
        } else {
            original.fixed_reinforcement
        };
    }
    if src.plate.top_reinforcement.is_none() {
        plate.top_reinforcement = if mode == CopyMode::Mirror {
            None
        } else {
            original.top_reinforcement.clone()
        };
    }
    if *plate != original {
        let label = |p: &SlabPlate| {
            format!(
                "床配筋{}・上端実配筋{}本",
                if p.fixed_reinforcement.is_some() {
                    "あり"
                } else {
                    "なし"
                },
                p.top_reinforcement
                    .as_ref()
                    .map_or(0, |v| v.straight_bars.len())
            )
        };
        r.attributes_changed += 1;
        r.detail(
            to,
            None,
            &format!("床板 #{} 配筋", dest.0),
            label(&original),
            label(plate),
            "支持辺と配筋の向きを照合",
        );
    }
    Ok(())
}
