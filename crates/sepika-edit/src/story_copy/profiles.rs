use super::*;
use sepika_core::model::GirderEnd;
use std::collections::BTreeMap;

pub(super) fn copy_new(
    before: &Model,
    model: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    report: &mut CopyStoryReport,
) -> Result<(), String> {
    if cmd.legacy
        || before.girder_profiles.is_empty()
        || !(cmd.modes.sections.once() || cmd.modes.sections == CopyMode::Link)
    {
        return Ok(());
    }
    let floor = &model.stories[to.index()].name;
    let mut existing: HashSet<_> = before
        .sections
        .iter()
        .filter(|s| s.floor.as_ref() == Some(floor))
        .map(|s| s.name.as_str())
        .collect();
    existing.extend(
        before
            .girder_profiles
            .iter()
            .filter(|p| p.story == to)
            .map(|p| p.symbol.as_str()),
    );
    // 全階共通断面も、複製前から使われていれば選択外の大梁まで変わり得る。
    for e in &before.elements {
        if before.input_member_story(e, &ctx.stories) == Some(to) && before.is_girder(e.id) {
            if let Some(s) = e.section.and_then(|id| before.section(id)) {
                existing.insert(&s.name);
            }
        }
    }
    let mut rules = BTreeMap::new();
    for p in &before.girder_profiles {
        if p.story == cmd.from && !existing.contains(p.symbol.as_str()) {
            rules
                .entry(p.symbol.as_str())
                .or_insert_with(Vec::new)
                .push(p);
        }
    }
    if rules.is_empty() {
        return Ok(());
    }
    let sources = members_by_plan(model, ctx, cmd.from);
    let targets = members_by_plan(model, ctx, to);
    let mut directions = BTreeMap::new();
    for e in &before.elements {
        if !cmd.includes(e.id)
            || !before.is_girder(e.id)
            || before.input_member_story(e, &ctx.stories) != Some(cmd.from)
        {
            continue;
        }
        let Some(symbol) = e
            .section
            .and_then(|id| before.section(id))
            .map(|s| s.name.as_str())
        else {
            continue;
        };
        let Some(group) = rules.get(symbol) else {
            continue;
        };
        let Some(key) = ctx.key(model, cmd.from, &e.nodes) else {
            continue;
        };
        let Some(&id) = targets
            .get(&key)
            .filter(|_| sources.get(&key) == Some(&e.id))
        else {
            continue;
        };
        let dst = &model.elements[id.index()];
        if !model.is_girder(id)
            || dst
                .section
                .and_then(|id| model.section(id))
                .is_none_or(|s| s.name != symbol)
        {
            continue;
        }
        let reversed =
            ctx.point_key(model, cmd.from, e.nodes[0]) != ctx.point_key(model, to, dst.nodes[0]);
        if directions
            .insert(symbol, reversed)
            .is_some_and(|old| old != reversed)
            && group.iter().any(|p| !matches!(p.end, GirderEnd::Axis(_)))
        {
            return Err(format!(
                "{floor} {symbol} の端順が混在し、同じ符号で端部条件を対応付けられません"
            ));
        }
    }
    if directions.is_empty() {
        return Ok(());
    }
    for (symbol, reversed) in directions {
        for &source in &rules[symbol] {
            let mut rule = source.clone();
            rule.story = to;
            if reversed {
                rule.end = match rule.end {
                    GirderEnd::I => GirderEnd::J,
                    GirderEnd::J => GirderEnd::I,
                    axis => axis,
                };
            }
            report.detail(
                to,
                None,
                "大梁端部・ハンチ",
                "未設定".into(),
                symbol.into(),
                "階別の端部条件を新設",
            );
            model.girder_profiles.push(rule);
        }
    }
    model.resolve_girder_profiles()?;
    Ok(())
}
