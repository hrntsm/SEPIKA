use super::*;
use crate::check_view::{web_shear, BeamSummary, RatioView};
use sepika_design_jp::floor::BeamCheckTarget;

fn style(ok: Option<bool>) -> (Ink, &'static str) {
    match ok {
        Some(true) => (Ink::Pass, "○"),
        Some(false) => (Ink::Fail, "×"),
        None => (Ink::Unknown, "？"),
    }
}

fn short_span_arrow(f: &mut Figure, pts: &[Point], center: Point, short: usize) -> Point {
    let [along, across] = if short == 0 { [1, 3] } else { [3, 1] };
    let edge = |i: usize| [pts[i][0] - pts[0][0], pts[i][1] - pts[0][1]];
    let [dx, dy] = edge(along);
    let side = edge(across);
    let mid: Point = std::array::from_fn(|i| center[i] + 0.24 * side[i]);
    let at = |u: f64, v: f64| [mid[0] + u * dx - v * dy, mid[1] + u * dy + v * dx];
    f.path(vec![at(-0.27, 0.), at(0.27, 0.)], Ink::Panel);
    for sign in [-1., 1.] {
        f.path(
            vec![
                at(0.235 * sign, 0.018),
                at(0.27 * sign, 0.),
                at(0.235 * sign, -0.018),
            ],
            Ink::Panel,
        );
    }
    // 縦の矢印では左右の端部検定比と同じ高さに注記を置かない。
    if dy.abs() > dx.abs() {
        at(0.11, 0.)
    } else {
        mid
    }
}

impl Report<'_> {
    pub(in crate::app::report) fn floor_drawings(&self, c: &mut Chapter) {
        let checks = &self.checks;
        let Some(source) = self
            .sources
            .iter()
            .find(|s| Some(&s.id) == checks.source_id.as_ref())
        else {
            return;
        };
        let model = self.model;
        let (views, _) = frames::frames(model, checks.axes);
        let mut slabs = vec![false; checks.slabs.len()];
        let mut members = vec![false; checks.secondary_members.len()];
        for (i, (story, v)) in model.stories.iter().zip(&views).enumerate() {
            let mut f = Figure::new(
                "slab-plan",
                i + 1,
                c,
                format!("床配筋の検定比と参考必要量　{}", v.name),
                &source.snapshot_id,
                "S 床板ID　端部上／中央下　○ 基準内　× 超過　未検定時は一方向版の必要量（mm²/m）",
            );
            for (j, (id, s)) in checks.slabs.iter().enumerate() {
                let Some(coords) = model
                    .slab(*id)
                    .filter(|s| s.reference_story == Some(story.id))
                    .and_then(|s| s.boundary_coords(model))
                else {
                    continue;
                };
                if coords.len() < 3 || coords.iter().flatten().any(|v| !v.is_finite()) {
                    continue;
                }
                let mut pts: Vec<_> = coords.into_iter().map(|p| [p[0], p[1]]).collect();
                let p = frames::center(&pts);
                pts.push(pts[0]);
                if let Ok(flex) = &s.flexure {
                    if pts.len() != 5 {
                        continue;
                    }
                    let target = |n: usize| Some(format!("floor-slab-{j}-bar-{n}"));
                    let (k, max) = flex.governing();
                    let (ink, mark) = style(Some(max.ok));
                    let label = format!("S{} {mark}", id.0);
                    let names = sepika_core::model::FixedSlabReinforcement::POSITIONS;
                    f.shapes
                        .push(Shape::Path(pts.clone(), Ink::Slab, Some(f.items.len())));
                    f.item(
                        Some(p),
                        ink,
                        label.clone(),
                        format!(
                            "床板 #{}　最大 {} {}",
                            id.0,
                            names[k],
                            display::ratio(max.ratio)
                        ),
                        target(k),
                    );
                    f.caption([0.; 2], vec![label]);
                    let short = flex.short_axis();
                    let anchor = short_span_arrow(&mut f, &pts, p, short);
                    let direction = format!(
                        "短手 {}　{}",
                        flex.short_axis_label(),
                        flex.span_basis.label()
                    );
                    f.item(
                        Some(anchor),
                        Ink::Panel,
                        direction.clone(),
                        format!("床板 #{}　{direction} {:.1} mm", id.0, flex.spans_mm[short]),
                        target(short * 3 + 1),
                    );
                    f.caption([0.; 2], vec![direction]);
                    for (n, check) in flex.checks.iter().enumerate() {
                        let point = if let Some(edge) =
                            [Some(3), None, Some(1), Some(0), None, Some(2)][n]
                        {
                            std::array::from_fn(|a| {
                                0.2 * p[a] + 0.4 * (pts[edge][a] + pts[edge + 1][a])
                            })
                        } else {
                            p
                        };
                        let offset = match n {
                            1 => -24.,
                            4 => 24.,
                            _ => 0.,
                        };
                        let (ink, mark) = style(Some(check.ok));
                        let text = format!("{} {mark} {}", names[n], display::ratio(check.ratio));
                        f.item(
                            Some(point),
                            ink,
                            text.clone(),
                            format!("床板 #{}　{text}　{}", id.0, check.bars),
                            target(n),
                        );
                        f.caption([0., offset], vec![text]);
                    }
                    slabs[j] = true;
                    continue;
                }
                f.shapes
                    .push(Shape::Path(pts, Ink::Slab, Some(f.items.len())));
                let value = s
                    .basis
                    .as_ref()
                    .filter(|b| b.reinforcement_available)
                    .map_or_else(|| "—".into(), |_| display::fixed(s.as_req_per_m, 1));
                let label = format!("S{}", id.0);
                let moment = sepika_core::units::to_display::moment_kn_m_per_m(s.moment);
                f.item(
                    Some(p),
                    Ink::Slab,
                    label.clone(),
                    format!(
                        "床板 #{}　必要鉄筋量 {value} mm²/m　設計曲げモーメント {moment:.2} kNm/m",
                        id.0
                    ),
                    Some(format!("floor-slab-{j}")),
                );
                f.caption(
                    [0.; 2],
                    vec![format!("{label} 未検定"), format!("参考 {value}")],
                );
                slabs[j] = true;
            }
            if !f.items.is_empty() {
                v.draw(&mut f, model, false);
                f.expanded = true;
                f.sources.push(source.id.clone());
                c.add_figure(f);
            }
            let mut f = Figure::new(
                "secondary-plan",
                i + 1,
                c,
                format!("二次部材の検定比　{}", v.name),
                &source.snapshot_id,
                "B 小梁　P 間柱（下階）　中央表示は部材全体　i・j 接合　○ 基準内　× 超過　？ 未検定あり",
            );
            v.draw(&mut f, model, false);
            for (j, (_, target, s)) in checks.secondary_members.iter().enumerate() {
                let (id, prefix, kind) = match *target {
                    BeamCheckTarget::SecondaryBeam { member } => {
                        let Some(region) = model
                            .floor_regions
                            .iter()
                            .find(|r| r.secondary_beams.iter().any(|m| m.id == member))
                        else {
                            continue;
                        };
                        if region.boundary.is_empty() {
                            continue;
                        }
                        if !region.boundary.iter().all(|n| v.nodes.contains_key(n)) {
                            if region.slab_ids.is_empty()
                                || !region.slab_ids.iter().all(|id| {
                                    model.slab(*id).and_then(|s| s.reference_story)
                                        == Some(story.id)
                                })
                            {
                                continue;
                            }
                            let Some(mut outline) = region
                                .boundary
                                .iter()
                                .map(|n| {
                                    let node = model.node(*n)?;
                                    node.story
                                        .is_none()
                                        .then_some([node.coord[0], node.coord[1]])
                                })
                                .collect::<Option<Vec<_>>>()
                            else {
                                continue;
                            };
                            f.gaps.push(format!(
                                "小梁 #{}　境界節点の所属階が未登録のため、床領域内の全床板に共通する基準階に表示。",
                                member.0
                            ));
                            outline.push(outline[0]);
                            f.path(outline, Ink::Skeleton);
                        }
                        (member, "B", "小梁")
                    }
                    BeamCheckTarget::SecondaryPost { member } => {
                        let Some(w) = model
                            .wall_regions
                            .iter()
                            .find(|w| w.posts.iter().any(|m| m.id == member))
                        else {
                            continue;
                        };
                        let lower = w
                            .boundary
                            .iter()
                            .filter_map(|n| model.node(*n))
                            .min_by(|a, b| a.coord[2].total_cmp(&b.coord[2]));
                        if lower.and_then(|n| n.story) != Some(story.id) {
                            continue;
                        }
                        (member, "P", "間柱")
                    }
                };
                let ends = s.transfer.as_ref().map(|t| t.endpoints_mm).or_else(|| {
                    let (a, b) = model.secondary_member_end_points(model.secondary_member(id)?)?;
                    Some([a, b])
                });
                let Some(points) = ends.filter(|p| p.iter().flatten().all(|x| x.is_finite()))
                else {
                    continue;
                };
                let pts = points.map(|p| [p[0], p[1]]);
                let key = format!("secondary-{j}");
                let tag = format!("{prefix}{}", id.0);
                let overall = match &s.post {
                    Some(post) => RatioView::post(post),
                    None => BeamSummary::from(s).overall,
                };
                let (ink, symbol) = style(overall.and_then(|v| v.verdict()));
                let ratio = overall.map_or_else(|| "—".into(), |v| display::ratio(v.value()));
                let mut lines = vec![format!("{tag} {symbol}{ratio}")];
                if s.post.is_none() && s.deflection_limit_denom.is_some() {
                    lines.push(format!("M {}", display::ratio(s.bending_ratio)));
                    if let Some((_, q)) = web_shear(s) {
                        lines.push(format!("Q {}", display::ratio(q.value())));
                    }
                    lines.push(format!("たわみ {}", display::ratio(s.deflection_ratio)));
                }
                f.shapes
                    .push(Shape::Path(pts.to_vec(), ink, Some(f.items.len())));
                let p = frames::center(&pts);
                if pts[0] == pts[1] {
                    f.shapes.push(Shape::Circle(p, 0., Ink::Column));
                }
                f.item(
                    Some(p),
                    ink,
                    tag.clone(),
                    format!(
                        "{kind} #{}　総合 {symbol} {ratio}　{}　{}",
                        id.0,
                        lines[1..].join("　"),
                        s.unchecked_reason.as_deref().unwrap_or("")
                    ),
                    Some(key.clone()),
                );
                f.caption(member_offset(pts, 0.5), lines);
                if let Some(bolts) = &s.bolts {
                    for (end, &p) in pts
                        .iter()
                        .enumerate()
                        .filter(|(end, _)| bolts.supported[*end])
                    {
                        let bolt = RatioView::bolt_end(bolts, end);
                        let (ink, mark) = style(bolt.and_then(|v| v.verdict()));
                        let value = bolt.map_or_else(|| "—".into(), |v| display::ratio(v.value()));
                        let pos = ["i", "j"][end];
                        f.item(
                            Some(p),
                            ink,
                            format!("{tag} {pos}"),
                            format!("{kind} #{}　{pos}端接合 {mark} {value}", id.0),
                            Some(key.clone()),
                        );
                        f.caption(
                            member_offset(pts, end as f64),
                            vec![format!("{tag} {pos}"), format!("{mark}{value}")],
                        );
                    }
                }
                members[j] = true;
            }
            if f.items.iter().any(|item| item.caption.is_some()) {
                f.expanded = true;
                f.sources.push(source.id.clone());
                c.add_figure(f);
            }
        }
        for (j, _) in slabs.iter().enumerate().filter(|(_, p)| !**p) {
            c.note(format!(
                "床板 #{}　所属階または輪郭が不明のため伏図配置外。床板表を参照。",
                checks.slabs[j].0 .0
            ));
        }
        for (j, _) in members.iter().enumerate().filter(|(_, p)| !**p) {
            c.note(format!(
                "{}　所属階または端点が不明のため伏図配置外。二次部材表を参照。",
                display::secondary(checks.secondary_members[j].1)
            ));
        }
    }
}
