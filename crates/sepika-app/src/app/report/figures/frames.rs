use super::*;
use sepika_core::{
    ids::{ElemId, NodeId},
    model::{AxisGroup, AxisGroupKind, Constraint, ElementKind, Section, WallOpening},
};
use std::collections::BTreeMap;

pub(super) struct Frame<'a> {
    axes: &'a [AxisGroup],
    pub name: String,
    pub plan: bool,
    pub horizontal: Point,
    pub nodes: BTreeMap<NodeId, Point>,
    pub members: BTreeMap<ElemId, Vec<Point>>,
    pub plates: BTreeMap<sepika_core::ids::WallPlateId, Vec<Point>>,
    ticks: [Vec<(f64, String)>; 2],
}

fn projected(ids: &[NodeId], nodes: &BTreeMap<NodeId, Point>) -> Option<Vec<Point>> {
    ids.iter().map(|id| nodes.get(id).copied()).collect()
}

pub(super) fn frames<'a>(model: &Model, axes: &'a [AxisGroup]) -> (Vec<Frame<'a>>, Vec<String>) {
    let mut views = Vec::new();
    let mut gaps = Vec::new();
    for story in &model.stories {
        let mut ticks = [vec![], vec![]];
        for group in axes {
            if let AxisGroupKind::Parallel { origin, .. } = group.kind {
                let normal = group.kind.offset_dir().unwrap();
                if let Some(dir) = group.kind.plan_dir() {
                    let i = usize::from(matches!(dir, sepika_core::model::AxisPlanDir::Y));
                    for axis in &group.axes {
                        if let Some(d) = axis.distance {
                            ticks[i].push((origin[i] + d * normal[i], axis.name.clone()));
                        }
                    }
                }
            }
        }
        let nodes: BTreeMap<_, _> = model
            .nodes
            .iter()
            .filter(|n| n.story == Some(story.id) && n.coord.iter().all(|v| v.is_finite()))
            .map(|n| (n.id, [n.coord[0], n.coord[1]]))
            .collect();
        let mut members = BTreeMap::new();
        for e in &model.elements {
            let ps: Vec<_> = e
                .nodes
                .iter()
                .filter_map(|n| nodes.get(n).copied())
                .collect();
            if ps.is_empty() {
                continue;
            }
            if ps.len() == e.nodes.len() || (e.kind == ElementKind::Wall && ps.len() == 2) {
                members.insert(e.id, ps);
            } else if let [i, j] = e.nodes.as_slice() {
                if let (Some(a), Some(b)) = (model.node(*i), model.node(*j)) {
                    if a.coord[..2] == b.coord[..2] {
                        members.insert(e.id, ps);
                    }
                }
            }
        }
        views.push(Frame {
            axes,
            name: format!("{}　略伏図　X → ／ Y ↑", story.name),
            plan: true,
            horizontal: [1., 0.],
            nodes,
            members,
            plates: BTreeMap::new(),
            ticks,
        });
    }
    if model.stories.is_empty() {
        gaps.push("階が未登録のため略伏図なし".into());
    }
    for group in axes {
        for axis in &group.axes {
            let Some([nx, ny]) = group.kind.offset_dir() else {
                gaps.push(format!("{}通り　投影方向の記録なし", axis.name));
                continue;
            };
            let [dx, dy] = if ny < 0. || (ny == 0. && nx > 0.) {
                [-ny, nx]
            } else {
                [ny, -nx]
            };
            let nodes = axis
                .nodes
                .iter()
                .filter_map(|&id| model.node(id))
                .filter(|n| n.coord.iter().all(|v| v.is_finite()))
                .map(|n| {
                    let [x, y, z] = n.coord;
                    (n.id, [dx * x + dy * y, z])
                })
                .collect();
            let members = model
                .axis_elements(axis)
                .into_iter()
                .filter_map(|id| Some((id, projected(&model.element(id)?.nodes, &nodes)?)))
                .collect();
            let floor = model
                .stories
                .iter()
                .filter_map(|s| Some((s.elevation?, format!("{} FL", s.name))))
                .collect();
            views.push(Frame {
                axes,
                name: format!("{}　{}通り　略軸組図　Z ↑", group.name, axis.name),
                plan: false,
                horizontal: [dx, dy],
                nodes,
                members,
                plates: BTreeMap::new(),
                ticks: [Vec::new(), floor],
            });
        }
    }
    // 仕口パネルの2節点目以降は接続部材の他端で、外形の頂点には使えない。
    for panel in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::PanelZone)
    {
        for view in &mut views {
            if let Some(point) = panel.nodes.first().and_then(|id| view.nodes.get(id)) {
                view.members.insert(panel.id, vec![*point]);
            }
        }
    }
    for region in &model.wall_regions {
        for v in &mut views {
            let ps: Vec<_> = region
                .boundary
                .iter()
                .filter_map(|id| v.nodes.get(id).copied())
                .collect();
            if ps.len() >= 2 && (v.plan || ps.len() == region.boundary.len()) {
                for plate in &region.wall_plate_ids {
                    v.plates.insert(*plate, ps.clone());
                }
            }
        }
    }
    for n in &model.nodes {
        if !views.iter().any(|v| v.plan && v.nodes.contains_key(&n.id)) {
            gaps.push(format!("節点 #{}　所属階または座標が不明", n.id.0));
        }
    }
    for e in &model.elements {
        if !views
            .iter()
            .any(|v| !v.plan && v.members.contains_key(&e.id))
        {
            gaps.push(format!(
                "部材 #{}　全節点が所属する投影可能な通りなし",
                e.id.0
            ));
        }
    }
    for p in &model.wall_plates {
        if !views
            .iter()
            .any(|v| !v.plan && v.plates.contains_key(&p.id))
        {
            gaps.push(format!(
                "壁版 #{}　壁領域の境界を通りに配置できません",
                p.id.0
            ));
        }
    }
    (views, gaps)
}

pub(super) fn center(points: &[Point]) -> Point {
    let n = points.len() as f64;
    [
        points.iter().map(|p| p[0]).sum::<f64>() / n,
        points.iter().map(|p| p[1]).sum::<f64>() / n,
    ]
}

fn plan_base(model: &Model, ids: &[NodeId]) -> Option<[Point; 2]> {
    let [i, j, rest @ ..] = ids else { return None };
    let [x, y, z] = model.node(*i)?.coord;
    let [u, v, w] = model.node(*j)?.coord;
    (z == w
        && rest
            .iter()
            .all(|id| model.node(*id).is_some_and(|n| n.coord[2] >= z)))
    .then_some([[x, y], [u, v]])
}

fn openings(
    f: &mut Figure,
    name: &str,
    pts: &[Point],
    holes: &[WallOpening],
    plan: bool,
    base: Option<[Point; 2]>,
) {
    for h in holes {
        let Some([u, z, end, _]) = h.rect() else {
            f.gaps.push(format!("{name}　開口位置未記録"));
            continue;
        };
        let [a, b, ..] = pts else { continue };
        if a[0] == b[0] && a[1] == b[1]
            || (!plan && (a[1] != b[1] || pts.iter().any(|p| p[1] < a[1])))
        {
            f.gaps.push(format!("{name}　開口の基準辺を特定できません"));
            continue;
        }
        if plan {
            // 壁上端では境界の巡回順が下端と逆になる。
            let Some([a, b]) = base.filter(|[i, j]| (i == a && j == b) || (i == b && j == a))
            else {
                f.gaps.push(format!("{name}　開口の基準辺を特定できません"));
                continue;
            };
            let length = (b[0] - a[0]).hypot(b[1] - a[1]);
            let at = |v: f64| {
                [
                    a[0] + (b[0] - a[0]) * v / length,
                    a[1] + (b[1] - a[1]) * v / length,
                ]
            };
            f.path(vec![at(u), at(end)], Ink::OpeningPlan);
        } else {
            let sign = (b[0] - a[0]).signum();
            f.rect(
                [a[0] + sign * u, a[1] + z],
                sign * h.width,
                h.height,
                Ink::Opening,
            );
        }
    }
}

fn section_label(section: Option<&Section>, fallback: impl FnOnce() -> String) -> String {
    section
        .map(|s| s.name.as_str())
        .filter(|s| !s.is_empty() && s.chars().count() <= 9)
        .map_or_else(fallback, str::to_owned)
}

impl Frame<'_> {
    pub(super) fn overview(model: &Model, horizontal: Point, name: &str) -> Self {
        Self::projected_view(model, horizontal, name, |[x, y, z]| {
            [horizontal[0] * x + horizontal[1] * y, z]
        })
    }

    pub(super) fn projected_view(
        model: &Model,
        horizontal: Point,
        name: &str,
        project: impl Fn([f64; 3]) -> Point,
    ) -> Self {
        let nodes: BTreeMap<_, _> = model
            .nodes
            .iter()
            .filter(|n| n.coord.iter().all(|v| v.is_finite()))
            .map(|n| (n.id, project(n.coord)))
            .collect();
        let members = model
            .elements
            .iter()
            .filter_map(|e| {
                let ids = if e.kind == ElementKind::PanelZone {
                    e.nodes.get(..1)?
                } else {
                    &e.nodes
                };
                Some((e.id, projected(ids, &nodes)?))
            })
            .collect();
        Self {
            axes: &[],
            name: name.into(),
            plan: false,
            horizontal,
            nodes,
            members,
            plates: BTreeMap::new(),
            ticks: [vec![], vec![]],
        }
    }

    fn draw_floor_beams(&self, f: &mut Figure, model: &Model) {
        for floor in &model.floor_regions {
            if floor.boundary.is_empty()
                || !floor.boundary.iter().all(|id| self.nodes.contains_key(id))
            {
                continue;
            }
            for beam in &floor.secondary_beams {
                let name = format!("小梁 #{}", beam.id.0);
                let Some((a, b)) = model.secondary_member_end_points(beam) else {
                    f.gaps.push(format!("{name}　支持位置を特定できません"));
                    continue;
                };
                let pts = [[a[0], a[1]], [b[0], b[1]]];
                let section = beam.section.and_then(|id| model.section(id));
                f.shapes
                    .push(Shape::Path(pts.to_vec(), Ink::Member, Some(f.items.len())));
                f.item(
                    Some(center(&pts)),
                    Ink::Member,
                    section_label(section, || format!("B{}", beam.id.0)),
                    format!(
                        "{name}　{}",
                        section.map_or("断面未割当", |s| s.name.as_str())
                    ),
                    section.map(|s| format!("section-current-{}", s.id.0)),
                );
            }
        }
    }

    pub(super) fn draw(&self, f: &mut Figure, model: &Model, labels: bool) {
        for (i, ticks) in self.ticks.iter().enumerate() {
            f.grid(i, ticks.clone());
        }
        if self.plan {
            for group in self.axes {
                if group.kind.plan_dir().is_some() {
                    continue;
                }
                for axis in &group.axes {
                    let mut points: Vec<_> = axis
                        .nodes
                        .iter()
                        .filter_map(|id| self.nodes.get(id).copied())
                        .collect();
                    if let Some([nx, ny]) = group.kind.offset_dir() {
                        let along = |p: Point| p[0] * ny - p[1] * nx;
                        points.sort_by(|a, b| along(*a).total_cmp(&along(*b)));
                        if let [start, .., end] = points.as_slice() {
                            if start != end {
                                f.path(vec![*start, *end], Ink::Axis);
                                f.item(
                                    Some(*start),
                                    Ink::Member,
                                    axis.name.clone(),
                                    "斜め通り".into(),
                                    None,
                                );
                            }
                        }
                    }
                }
            }
        }
        if self.nodes.is_empty() {
            f.gaps.push("所属する節点がありません".into());
        }
        for p in &model.wall_plates {
            let Some(pts) = self.plates.get(&p.id) else {
                continue;
            };
            f.shapes.push(Shape::Path(
                pts.clone(),
                Ink::Wall,
                labels.then_some(f.items.len()),
            ));
            let name = format!("壁版 #{}", p.id.0);
            if !self.plan && p.opening_height_uses_beam_tops && !p.openings.is_empty() {
                f.gaps
                    .push(format!("{name}　梁上端基準の開口高さは図示対象外"));
            } else if !p.openings.is_empty() {
                let base = model
                    .wall_regions
                    .iter()
                    .find(|r| r.wall_plate_ids.contains(&p.id))
                    .and_then(|r| plan_base(model, &r.boundary));
                openings(f, &name, pts, &p.openings, self.plan, base);
            }
            if labels {
                let section = p.section.and_then(|id| model.section(id));
                f.item(
                    Some(center(pts)),
                    Ink::Member,
                    section_label(section, || format!("W{}", p.id.0)),
                    format!(
                        "{name}　{}",
                        section.map_or("断面未割当", |s| s.name.as_str())
                    ),
                    section.map(|s| format!("section-current-{}", s.id.0)),
                );
            }
        }
        for wall in [true, false] {
            for e in &model.elements {
                if wall != (e.kind == ElementKind::Wall) {
                    continue;
                }
                let Some(pts) = self.members.get(&e.id) else {
                    continue;
                };
                let ink = match e.kind {
                    ElementKind::Wall => Ink::Wall,
                    ElementKind::Brace => Ink::Brace,
                    _ => Ink::Member,
                };
                if pts.len() == 1 {
                    let symbol = if e.kind == ElementKind::PanelZone {
                        Ink::Panel
                    } else {
                        Ink::Column
                    };
                    f.shapes.push(Shape::Circle(pts[0], 0., symbol));
                } else {
                    f.shapes.push(Shape::Path(
                        pts.clone(),
                        ink,
                        labels.then_some(f.items.len()),
                    ));
                }
                if wall {
                    if let Some(a) = model.wall_attrs.iter().find(|w| w.elem == e.id) {
                        openings(
                            f,
                            &format!("壁要素 #{}", e.id.0),
                            pts,
                            &a.openings,
                            self.plan,
                            plan_base(model, &e.nodes),
                        );
                        if a.openings.is_empty() && a.opening_area > 0. {
                            f.gaps.push(format!("壁要素 #{}　開口面積のみ記録", e.id.0));
                        }
                    }
                }
                if !labels {
                    continue;
                }
                let s = model.element_section(e);
                let kind = match e.kind {
                    ElementKind::Wall => "壁",
                    ElementKind::Brace => "ブレース",
                    ElementKind::Beam if pts.len() == 1 => "柱",
                    ElementKind::Beam => s
                        .and_then(|s| s.frame_use)
                        .map_or("柱・梁", |usage| usage.label()),
                    ElementKind::Damper => "制振ダンパー",
                    ElementKind::NodalSpring => "節点バネ",
                    ElementKind::PanelZone => "仕口パネル",
                };
                let rz = &e.rigid_zone;
                let mut detail = format!(
                    "{kind} #{}　{}",
                    e.id.0,
                    s.map_or("断面未割当", |s| s.name.as_str())
                );
                if e.kind == ElementKind::PanelZone {
                    detail = format!("仕口パネル #{}　接合節点 #{}", e.id.0, e.nodes[0].0);
                }
                if e.kind == ElementKind::Beam {
                    detail.push_str(&format!(
                        "　剛域入力 i / j　{} / {}　{:?} / {:?}",
                        rz.length_i, rz.length_j, rz.source_i, rz.source_j
                    ));
                    if let Some([i, j]) = rz.local_z_mm {
                        detail.push_str(&format!("　局所z {i} / {j}"));
                    }
                }
                if e.end_offsets_mm != [[0.; 3]; 2] {
                    detail.push_str("　材端偏心あり・図は節点間");
                }
                let symbol = section_label(s, || format!("#{}", e.id.0));
                f.item(
                    Some(center(pts)),
                    Ink::Member,
                    symbol,
                    detail,
                    Some(s.map_or_else(
                        || format!("member-current-{}", e.id.0),
                        |s| format!("section-current-{}", s.id.0),
                    )),
                );
            }
        }
        for (&id, &point) in &self.nodes {
            let n = model.node(id).unwrap();
            let fixed = n.restraint.0 != 0 || n.support_spring.is_some();
            if fixed
                && (labels
                    || n.support_spring.is_some()
                    || !model.is_automatic_seismic_master_restraint(id))
            {
                f.shapes.push(Shape::Circle(point, 0., Ink::Support));
            }
            f.shapes.push(Shape::Circle(point, 0., Ink::Node));
            if labels {
                let mut info = format!("節点 #{}　座標 {:?}", id.0, n.coord);
                if fixed {
                    info.push_str(&format!(
                        "　固定自由度 Rz Ry Rx Z Y X 順 {:06b}",
                        n.restraint.0
                    ));
                }
                if n.support_spring.is_some() {
                    info.push_str("　支持ばねあり");
                }
                f.item(None, Ink::Member, format!("N{}", id.0), info, None);
            }
        }
        if labels {
            for c in &model.constraints {
                let (kind, master, ids) = match c {
                    Constraint::RigidDiaphragm { master, slaves, .. } => {
                        ("剛床", master, slaves.clone())
                    }
                    Constraint::RigidLink { master, slaves, .. } => {
                        ("剛体リンク", master, slaves.clone())
                    }
                    Constraint::Mpc { master, terms } => {
                        ("多点拘束", master, terms.iter().map(|t| t.0).collect())
                    }
                };
                if self.nodes.contains_key(master)
                    || ids.iter().any(|id| self.nodes.contains_key(id))
                {
                    f.item(
                        None,
                        Ink::Member,
                        kind.into(),
                        format!(
                            "主節点 #{}　従節点 {:?}",
                            master.0,
                            ids.iter().map(|n| n.0).collect::<Vec<_>>()
                        ),
                        None,
                    );
                }
            }
        }
    }
}

pub(super) fn model_drawings(
    c: &mut Chapter,
    model: &Model,
    views: &[Frame<'_>],
    gaps: Vec<String>,
) {
    for group in &model.axes {
        if group.kind.offset_dir().is_none() {
            for axis in &group.axes {
                c.listing(
                    "C15",
                    None,
                    format!("{}　{}通り", group.name, axis.name),
                    "略軸組図",
                    "図面未作成",
                    "投影方向の記録なし",
                );
            }
        }
    }
    for (i, view) in views.iter().enumerate() {
        if !view.plan && view.nodes.is_empty() {
            c.listing(
                "C15",
                None,
                &view.name,
                "略軸組図",
                "図面未作成",
                "投影できる節点なし",
            );
            continue;
        }
        let mut f = Figure::new(
            if view.plan { "plans" } else { "elevations" },
            i + 1,
            c,
            view.name.clone(),
            "current",
            "● 節点　◎ 拘束・支持ばね　□ 仕口パネル　実線 柱・大梁・小梁　茶破線 ブレース　青破線 開口投影　寸法 mm",
        );
        view.draw(&mut f, model, true);
        if view.plan {
            view.draw_floor_beams(&mut f, model);
        }
        let (id, element) = if view.plan {
            ("C14", "略伏図")
        } else {
            ("C15", "略軸組図")
        };
        c.listed_figure(id, None, element, &f);
        c.add_figure(f);
    }
    if !gaps.is_empty() {
        let mut f = Figure::new(
            "plans",
            views.len() + 1,
            c,
            "図に配置できない対象".into(),
            "current",
            "所属階と通りは登録情報を使用しています。",
        );
        f.gaps = gaps;
        c.add_figure(f);
    }
}
