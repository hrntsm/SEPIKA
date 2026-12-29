//! 配置を決める関係を、複製先の入力 ID に付け替える。
use super::*;
use sepika_core::model::{BeamDirection, GirderRun, LayoutRule, SupportMemberId};

pub(super) fn missing_directions(
    m: &Model,
    dst: &PlanIndex<PlanKey, ElemId>,
    ctx: &Ctx,
    cmd: &StoryTransfer,
) -> HashSet<ElemId> {
    let mut missing = HashSet::new();
    for rule in &m.layout_rules {
        let LayoutRule::Direction {
            reference, target, ..
        } = rule
        else {
            continue;
        };
        if !m
            .element(*target)
            .is_some_and(|e| m.input_member_story(e, &ctx.stories) == Some(cmd.from))
        {
            continue;
        }
        let present = |id: ElemId| {
            m.element(id).is_some_and(|e| {
                m.input_member_story(e, &ctx.stories) == Some(cmd.from)
                    && (cmd.includes(id)
                        || ctx
                            .key(m, cmd.from, &e.nodes)
                            .is_some_and(|k| dst.get(&k).is_some()))
            })
        };
        if !present(*reference) || !present(*target) {
            missing.insert(*target);
            if let Ok(nodes) = rule.targets(m) {
                for e in &m.elements {
                    if e.nodes.iter().any(|n| nodes.contains(n)) {
                        missing.insert(e.id);
                    }
                }
            }
        }
    }
    missing
}

pub(super) fn copy(
    before: &Model,
    m: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    if cmd.legacy {
        return Ok(());
    }
    if cmd.modes.secondary.once() && !before.beam_layouts.is_empty() {
        layouts(before, m, ctx, cmd, to, r)?;
    }
    if !cmd.placement || cmd.scope.as_ref().is_some_and(|s| s.primary.is_empty()) {
        return Ok(());
    }
    let src = members_by_plan(m, ctx, cmd.from);
    let dst = members_by_plan(m, ctx, to);
    let mut nodes = HashMap::new();
    let mut members = HashMap::new();
    let mut created = HashSet::new();
    for (key, id) in src.map {
        let Some(&other) = dst.get(&key) else {
            continue;
        };
        let a = &m.elements[id.index()];
        let b = &m.elements[other.index()];
        if a.kind != b.kind {
            continue;
        }
        let reversed = ctx.point_key(m, cmd.from, a.nodes[0]) != ctx.point_key(m, to, b.nodes[0]);
        members.insert(id, (other, reversed));
        for (i, &old) in a.nodes.iter().enumerate() {
            let new = b.nodes[if reversed { b.nodes.len() - 1 - i } else { i }];
            nodes.insert(old, new);
            if cmd.includes(id) && new.index() >= before.nodes.len() {
                created.insert(old);
            }
        }
    }
    for run in &before.girder_runs {
        if !run
            .members
            .iter()
            .any(|id| cmd.includes(*id) && members.contains_key(id))
        {
            continue;
        }
        let ids = run
            .members
            .iter()
            .map(|id| members.get(id).map(|p| p.0))
            .collect::<Option<Vec<_>>>()
            .ok_or("一本材の構成材に対応する大梁がありません")?;
        let target = GirderRun {
            members: m.order_girders(&ids)?,
            buckling_mm: run.buckling_mm,
        };
        if m.girder_runs.contains(&target) {
            continue;
        }
        if ids.iter().any(|id| m.girder_run(*id).is_some()) {
            return Err("複製先の一本材指定と競合します".into());
        }
        let [y, z] = target
            .buckling_mm
            .map(|v| v.map_or_else(|| "全長".to_string(), |mm| format!("直接 {mm} mm")));
        r.detail(
            to,
            Some(ids[0]),
            "一本材",
            "指定なし".into(),
            format!("強軸 {y}・弱軸 {z}"),
            "軸圧縮座屈長さ。全長は複製先で決定",
        )
        .notice = if target.buckling_mm.iter().any(Option::is_some) {
            CopyNotice::DirectBuckling
        } else {
            CopyNotice::Normal
        };
        m.girder_runs.push(target);
        r.relations_changed += 1;
    }
    m.validate_girder_runs()?;
    let mapped = |id: &NodeId| {
        nodes
            .get(id)
            .copied()
            .ok_or("作図拘束の基準節点を対応付けられません")
    };
    for rule in &before.layout_rules {
        let targets = rule.targets(before)?;
        if !targets.iter().any(|id| created.contains(id)) {
            continue;
        }
        if !targets.iter().all(|id| created.contains(id)) {
            return Err("等間隔の拘束が既存の節点または選択範囲をまたぎます".into());
        }
        let new = match rule {
            LayoutRule::Absolute { node, .. } => {
                let node = mapped(node)?;
                LayoutRule::Absolute {
                    node,
                    point_mm: m.nodes[node.index()].coord,
                }
            }
            LayoutRule::Axes { node, offsets_mm } => LayoutRule::Axes {
                node: mapped(node)?,
                offsets_mm: offsets_mm.clone(),
            },
            LayoutRule::Relative {
                node,
                base,
                offset_mm,
            } => LayoutRule::Relative {
                node: mapped(node)?,
                base: mapped(base)?,
                offset_mm: *offset_mm,
            },
            LayoutRule::Span {
                node,
                ends,
                position,
            } => LayoutRule::Span {
                node: mapped(node)?,
                ends: [mapped(&ends[0])?, mapped(&ends[1])?],
                position: position.clone(),
            },
            LayoutRule::Equal { nodes } => LayoutRule::Equal {
                nodes: nodes.iter().map(mapped).collect::<Result<_, _>>()?,
            },
            LayoutRule::Direction {
                reference,
                target,
                move_i,
                normal,
                signed_length_mm,
            } => {
                let &(reference, rev) = members
                    .get(reference)
                    .ok_or("平行・直交の基準材がありません")?;
                let &(target, flip) = members
                    .get(target)
                    .ok_or("平行・直交の対象材がありません")?;
                LayoutRule::Direction {
                    reference,
                    target,
                    move_i: *move_i ^ flip,
                    normal: *normal,
                    signed_length_mm: if rev {
                        -signed_length_mm
                    } else {
                        *signed_length_mm
                    },
                }
            }
        };
        m.layout_rules.push(new);
        r.relations_changed += 1;
        r.detail(
            to,
            None,
            "作図拘束",
            "なし".into(),
            "継承".into(),
            "複製先の節点・部材を参照",
        );
    }
    Ok(())
}

fn layouts(
    before: &Model,
    m: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    let source = secondary_by_plan(m, ctx, cmd.from);
    let target = secondary_by_plan(m, ctx, to);
    let primary = placement::Supports::build(m, ctx, cmd.from, to);
    let mut pairs = HashMap::new();
    for (key, slot) in source.map {
        let Some(&other) = target.get(&key) else {
            continue;
        };
        let (Some(a), Some(b)) = (secondary_at(m, slot), secondary_at(m, other)) else {
            continue;
        };
        let start = |sm: &SecondaryMember, story| {
            ctx.geometry_key(story, &[m.secondary_member_end_points(sm)?.0])
        };
        pairs.insert(a.id, (b.id, start(a, cmd.from) != start(b, to)));
    }
    let support = |id| {
        match id {
            SupportMemberId::Primary(id) => primary
                .pairs
                .get(&id)
                .map(|&(dst, rev)| (SupportMemberId::Primary(dst), rev)),
            SupportMemberId::Secondary(id) => pairs
                .get(&id)
                .map(|&(dst, rev)| (SupportMemberId::Secondary(dst), rev)),
        }
        .ok_or("等分配置の外周または基準材を対応付けられません")
    };
    for old in &before.beam_layouts {
        if !old.slots.iter().flatten().any(|&id| {
            cmd.includes_secondary(id)
                && m.secondary_member(id)
                    .is_some_and(|sm| secondary_story(m, ctx, sm) == Some(cmd.from))
        }) {
            continue;
        }
        let mut new = old.clone();
        for id in new.slots.iter_mut().flatten() {
            if !cmd.includes_secondary(*id) {
                return Err("等分配置が選択範囲をまたぎます".into());
            }
            *id = pairs
                .get(id)
                .ok_or("等分配置の小梁に対応する支持先がありません")?
                .0;
        }
        for edge in &mut new.boundary {
            let (dst, reverse) = support(edge.support)?;
            edge.support = dst;
            if reverse {
                edge.span = edge.span.map(|v| 1. - v);
            }
        }
        match &mut new.direction {
            BeamDirection::Parallel(id) | BeamDirection::Perpendicular(id) => *id = support(*id)?.0,
            _ => {}
        }
        if m.beam_layouts.contains(&new) {
            continue;
        }
        if new
            .slots
            .iter()
            .flatten()
            .any(|id| before.secondary_member(*id).is_some())
        {
            return Err("複製先に独立した小梁または異なる等分配置があります".into());
        }
        m.beam_layouts.push(new);
        r.relations_changed += 1;
        r.detail(
            to,
            None,
            "小梁の等分配置",
            "なし".into(),
            format!("{}等分", old.slots.len() + 1),
            "個別解除位置を維持",
        );
    }
    Ok(())
}
