use super::{column_range, finish, prepare, ForcesAt, Panel, Span, WallCheckContext};
use crate::wall_check::{WallResult, WallSkipKind};
use sepika_core::geom::vec3::dot;
use sepika_core::ids::ElemId;
use sepika_core::model::{wall_element_geometry, WallSideColumnIndex};
use std::collections::BTreeSet;

pub(super) fn check(
    context: &WallCheckContext<'_>,
    wall: ElemId,
    batch: &[(ElemId, ForcesAt<'_>)],
) -> WallResult {
    if let Some(outcome) = context.continuous.borrow().get(&wall) {
        return outcome.clone();
    }
    let index = context.side_columns.get().expect("解決済みの側柱接続");
    let mut ids = BTreeSet::new();
    let mut pending = vec![wall];
    while let Some(id) = pending.pop() {
        if !ids.insert(id) {
            continue;
        }
        for side in index.wall_bindings(id) {
            match index.replacement_bindings(side.column) {
                Ok(sides) => pending.extend(sides.iter().map(|b| b.wall)),
                Err(_) => {
                    return Err(WallSkipKind::InvalidInput.issue(format!(
                        "連続耐震壁の側柱 ID {} の接続を確認できません",
                        side.column.0
                    )));
                }
            }
        }
    }
    let result = evaluate(context, index, &ids, batch)
        .map_err(|issue| issue.prefixed("連続耐震壁の一体検定: "));
    context
        .continuous
        .borrow_mut()
        .extend(ids.into_iter().map(|id| (id, result.clone())));
    result
}

fn evaluate(
    context: &WallCheckContext<'_>,
    index: &WallSideColumnIndex,
    ids: &BTreeSet<ElemId>,
    batch: &[(ElemId, ForcesAt<'_>)],
) -> WallResult {
    let model = context.model;
    let mut panels: Vec<Panel> = Vec::with_capacity(ids.len());
    let mut columns = BTreeSet::new();
    let mut sides = BTreeSet::new();
    let mut depth = 0.0;
    let mut side_columns = Vec::new();
    for &id in ids {
        let wall = model
            .element(id)
            .ok_or_else(|| WallSkipKind::MissingInput.issue("壁要素が不足しています"))?;
        let g = wall_element_geometry(wall, model)
            .ok_or_else(|| WallSkipKind::MissingInput.issue("壁の検定用幾何が不足しています"))?;
        let bindings = index.wall_replacement_bindings(id).map_err(|_| {
            WallSkipKind::InvalidInput.issue(format!("壁 ID {} の側柱接続を確認できません", id.0))
        })?;
        if bindings.len() != 2 || bindings[0].side == bindings[1].side {
            return Err(WallSkipKind::MissingInput
                .issue(format!("壁 ID {} の両側の柱が不足しています", id.0)));
        }
        if let Some(other) = super::openings::excluded_neighbor(model, index, &bindings) {
            return Err(WallSkipKind::InvalidInput
                .issue(format!("壁 ID {} が開口の成立条件を満たしません", other.0)));
        }
        let forces = batch
            .iter()
            .find(|(key, _)| *key == id)
            .map(|(_, f)| *f)
            .ok_or_else(|| {
                WallSkipKind::MissingResponse.issue(format!("壁 ID {} の応答不足", id.0))
            })?;
        if forces.iter().any(|(_, v)| v.iter().any(|x| !x.is_finite())) {
            return Err(WallSkipKind::InvalidInput
                .issue(format!("壁 ID {} の応答に非有限値があります", id.0)));
        }
        let mut span = prepare(context, wall, &g, &bindings, forces, true)
            .map_err(|reason| reason.prefixed(&format!("壁 ID {}: ", id.0)))?;
        let axis = panels.first().map_or(g.ex_bottom, |p| p.geometry.ex_bottom);
        let alignment = dot(axis, g.ex_bottom);
        if let Some(first) = panels.first() {
            let input = &first.span.input;
            if alignment.abs() < 1.0 - 1e-10
                || (g.bottom_center[2] - first.geometry.bottom_center[2]).abs() > 1e-8 * g.h
                || (g.top_center[2] - first.geometry.top_center[2]).abs() > 1e-8 * g.h
                || span.input.t != input.t
                || span.input.fc != input.fc
                || span.input.concrete_class != input.concrete_class
            {
                return Err(WallSkipKind::NotImplemented.issue(format!("壁 ID {} の面内方向・上下端高さ・壁厚・Fc・コンクリート種類が共通でない場合は未対応です", id.0)));
            }
        }
        let reversed = alignment < 0.0;
        if reversed {
            span.total = span.total.map(|q| -q);
            span.gravity_forces = span.gravity_forces.map(|ends| ends.map(|q| -q));
        }
        for (i, binding) in bindings.iter().enumerate() {
            let column = binding.column;
            if !sides.insert((column, (binding.side == 0) ^ reversed)) {
                return Err(WallSkipKind::InvalidInput.issue(format!(
                    "側柱 ID {} の同じ側に壁板が重複しています",
                    column.0
                )));
            }
            if columns.insert(column) {
                let member = model
                    .element(column)
                    .ok_or_else(|| WallSkipKind::MissingInput.issue("側柱が不足しています"))?;
                let [min, max] = column_range(model, member, axis)?;
                depth += max - min;
                if let Some(col) = span.input.side_columns.get(i) {
                    side_columns.push(col.clone());
                }
            }
        }
        panels.push(Panel {
            id,
            geometry: g,
            span,
        });
    }
    if columns.len() != panels.len() + 1 {
        return Err(WallSkipKind::InvalidInput.issue("両外端の柱を確定できません"));
    }
    let first = &panels[0];
    let mut input = first.span.input.clone();
    input.side_columns = side_columns;
    input.l_clear = panels.iter().map(|p| p.span.input.l_clear).sum();
    input.l = input.l_clear + depth;
    let total = [0, 1].map(|end| panels.iter().map(|p| p.span.total[end]).sum());
    let gravity_forces = context.safety.map(|_| {
        [0, 1].map(|end| {
            panels
                .iter()
                .map(|p| p.span.gravity_forces.expect("全壁の長期応答を確認済み")[end])
                .sum()
        })
    });
    let layout = if panels.iter().any(|p| p.span.opening_detail.is_some()) {
        Some(super::openings::Layout::resolve(
            context, &panels, &mut input,
        )?)
    } else {
        super::openings::check_solid_storey(model, &panels)?;
        None
    };
    let group = Span {
        input,
        total,
        gravity_forces,
        geometry_issue: None,
        opening_detail: layout.as_ref().map(|l| l.detail.clone()),
        ratio_confirmed: panels.iter().all(|p| p.span.ratio_confirmed),
        q2_issue: panels.iter().find_map(|p| {
            p.span
                .q2_issue
                .as_ref()
                .map(|why| why.clone().prefixed(&format!("壁 ID {}: ", p.id.0)))
        }),
    };
    finish(context, &first.geometry, group, &panels, layout)
}
