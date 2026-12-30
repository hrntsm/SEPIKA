use super::{
    frames::{self, Frame},
    *,
};
use crate::{app::report::analysis::Analysis, diagram_view::ForceComponent};
use sepika_core::{ids::ElemId, model::ElementKind};

fn label(value: &str) -> String {
    if value.starts_with('-') || value == "0.00" {
        value.to_owned()
    } else {
        format!("+{value}")
    }
}
fn ink(v: f64) -> Ink {
    if v < 0. {
        Ink::Negative
    } else {
        Ink::Positive
    }
}

fn segment<'a>(view: &'a Frame<'_>, id: ElemId, model: &Model) -> Option<&'a [Point]> {
    let points = view.members.get(&id)?;
    let e = model.element(id)?;
    (matches!(
        e.kind,
        ElementKind::Beam | ElementKind::Brace | ElementKind::Damper
    ) && e.nodes.len() == 2
        && points.len() == 2
        && points[0] != points[1])
        .then_some(points.as_slice())
}

impl Analysis<'_> {
    fn schematic(&self, c: &mut Chapter, model: &Model, view: &Frame<'_>, number: &mut usize) {
        let mut f = Figure::new(
            "forces-summary",
            *number + 1,
            c,
            format!("応力図　{}　{}", view.name, self.label),
            &self.snapshot_id,
            "局所軸　Mz 曲げ（kNm）　Qy せん断・N 軸力（kN）　支点反力は全体軸（kN）　i → j",
        );
        f.sources.push(self.source_id.clone());
        f.load_label.clone_from(&self.label);
        view.draw(&mut f, model, false);
        for (id, m) in self.members {
            let Some(elem) = model.element(*id) else {
                continue;
            };
            let ends = if elem.kind == ElementKind::Wall && view.members.contains_key(id) {
                sepika_core::model::wall_element_geometry(elem, model).map(|w| {
                    [w.bottom_center, w.top_center]
                        .map(|[x, y, z]| [view.horizontal[0] * x + view.horizontal[1] * y, z])
                })
            } else {
                segment(view, *id, model).map(|p| [p[0], p[1]])
            };
            let Some([a, b]) = ends else { continue };
            let axial = matches!(elem.kind, ElementKind::Brace | ElementKind::Damper);
            for (k, &(xi, values)) in m.at.iter().enumerate() {
                let mark = match xi {
                    0. => "i",
                    0.5 => "中",
                    1. => "j",
                    _ => continue,
                };
                let [n, qy, qz, mx, my, mz] = display::forces(&values);
                let p = [a[0] + (b[0] - a[0]) * xi, a[1] + (b[1] - a[1]) * xi];
                let target = self.sample_id(*id, k);
                let name = format!("#{} {mark}", id.0);
                let lines = if axial {
                    vec![name.clone(), format!("N {n}")]
                } else if xi == 0.5 {
                    vec![name.clone(), format!("Mz {mz}"), format!("N {n}")]
                } else {
                    vec![name.clone(), format!("Mz {mz}"), format!("Qy {qy}")]
                };
                f.item(
                    Some(p),
                    Ink::Member,
                    name,
                    format!(
                        "部材 #{}　ξ={xi}　N {n}　Qy {qy}　Qz {qz}　Mx {mx}　My {my}　Mz {mz}",
                        id.0
                    ),
                    Some(target),
                );
                f.caption(member_offset([a, b], xi), lines);
            }
        }
        if let Some(support) = &self.reactions {
            for (id, forces) in &support.nodes {
                let Some(&p) = view.nodes.get(id) else {
                    continue;
                };
                let [x, y, z, ..] = display::forces(forces);
                f.item(
                    Some(p),
                    Ink::Support,
                    format!("支点 #{}", id.0),
                    format!("Fx {x}　Fy {y}　Fz {z}"),
                    Some(self.reaction_id(id.index())),
                );
                f.caption(
                    [0., 32.],
                    vec![format!("Fx {x}"), format!("Fy {y}"), format!("Fz {z}")],
                );
            }
        }
        if f.items.iter().any(|item| item.caption.is_some()) {
            *number += 1;
            c.add_figure(f);
        }
    }

    fn sample_id(&self, id: ElemId, k: usize) -> String {
        let member = self.member_id(id);
        if k == 0 {
            member
        } else {
            format!("{member}-{k}")
        }
    }

    pub(in crate::app::report) fn draw(
        &self,
        c: &mut Chapter,
        model: &Model,
        number: &mut usize,
        dir: Option<sepika_solver::statics::analysis::SeismicDir>,
    ) {
        let (mut views, _) = frames::frames(model, self.axes);
        if self.reactions.as_ref().is_none_or(|r| r.nodes.is_empty()) {
            c.listing(
                "C27",
                dir,
                &self.label,
                "支点反力図",
                "図面未作成",
                "支点別の反力記録なし",
            );
        }
        if self.axes.iter().all(|g| g.axes.is_empty()) {
            c.listing(
                "C27",
                dir,
                &self.label,
                "通り別応力図",
                "図面未作成",
                "解析時の通りの記録なし",
            );
        }
        for group in self.axes {
            if group.kind.offset_dir().is_none() {
                for axis in &group.axes {
                    c.listing(
                        "C27",
                        dir,
                        format!("{}　{}　{}通り", self.label, group.name, axis.name),
                        "応力図",
                        "図面未作成",
                        "投影方向の記録なし",
                    );
                }
            }
        }
        let unplaced = self.members.iter().any(|(id, _)| {
            model.element(*id).is_some_and(|e| e.nodes.len() == 2)
                && !views.iter().any(|v| segment(v, *id, model).is_some())
        });
        if unplaced
            || model
                .nodes
                .iter()
                .any(|n| !views.iter().any(|v| v.nodes.contains_key(&n.id)))
        {
            for (dir, caption) in [
                ([1., 0.], "全体 XZ 投影（重なりあり）"),
                ([0., 1.], "全体 YZ 投影（重なりあり）"),
            ] {
                views.push(Frame::overview(model, dir, caption));
            }
        }
        for v in views.iter().filter(|v| !v.plan) {
            self.schematic(c, model, v, number);
        }
        let mut placed = std::collections::HashSet::new();
        for view in &views {
            if view.nodes.is_empty() {
                c.listing(
                    "C27",
                    dir,
                    format!("{}　{}", self.label, view.name),
                    "応力図",
                    "図面未作成",
                    "所属する節点なし",
                );
                continue;
            }
            let mut figure = |c: &Chapter, kind: &str, title: &str, legend| {
                *number += 1;
                let mut f = Figure::new(
                    kind,
                    *number,
                    c,
                    format!("{title}　{}　{}", view.name, self.label),
                    &self.snapshot_id,
                    legend,
                );
                f.sources.push(self.source_id.clone());
                f.load_label.clone_from(&self.label);
                view.draw(&mut f, model, false);
                f
            };
            if let Some(support) = &self.reactions {
                if support
                    .nodes
                    .iter()
                    .any(|(id, _)| view.nodes.contains_key(id))
                {
                    let mut f = figure(
                        c,
                        "reactions",
                        "支点反力図",
                        "全体軸　図中は Fz (kN)　青 ＋ ／ 赤 −　力 kN・モーメント kNm　合計は全支点",
                    );
                    for (id, forces) in &support.nodes {
                        let Some(&p) = view.nodes.get(id) else {
                            continue;
                        };
                        let [x, y, z, mx, my, mz] = display::forces(forces);
                        f.item(
                            Some(p),
                            ink(forces[2]),
                            label(&z),
                            format!(
                                "支点 #{}　Fx {x}　Fy {y}　Fz {z}　Mx {mx}　My {my}　Mz {mz}",
                                id.0
                            ),
                            Some(self.reaction_id(id.index())),
                        );
                    }
                    let [x, y, z] = support.total_n.map(display::force);
                    f.item(
                        None,
                        Ink::Member,
                        "全支点".into(),
                        format!("合計 (kN)　Fx {x}　Fy {y}　Fz {z}"),
                        Some(self.evidence_id.clone()),
                    );
                    c.listed_figure("C27", dir, "支点反力図", &f).evidence_id =
                        Some(self.evidence_id.clone());
                    c.add_figure(f);
                }
            }
            let mut f = figure(
                c,
                "deformations",
                "変形図",
                "実線 変形前　緑破線 節点変位100倍・節点間は直線　全体変位 mm　回転 mrad",
            );
            let shifted = |id: &sepika_core::ids::NodeId| {
                let [x, y] = view.nodes.get(id)?;
                let [u, v, w, ..] = *self.displacements.get(id.index())?;
                let [dx, dy] = view.horizontal;
                let [a, b] = if view.plan {
                    [u, v]
                } else {
                    [u * dx + v * dy, w]
                };
                Some([x + 100. * a, y + 100. * b])
            };
            for id in view.members.keys() {
                if segment(view, *id, model).is_none() {
                    continue;
                }
                if let Some(points) = model
                    .element(*id)
                    .and_then(|e| e.nodes.iter().map(shifted).collect::<Option<Vec<_>>>())
                {
                    f.path(points, Ink::Displaced);
                }
            }
            for id in view.nodes.keys() {
                let [x, y, z, rx, ry, rz] = display::displacement(&self.displacements[id.index()]);
                f.item(
                    shifted(id),
                    Ink::Displaced,
                    format!("N{}", id.0),
                    format!("X {x}　Y {y}　Z {z}　Rx {rx}　Ry {ry}　Rz {rz}"),
                    Some(self.displacement_id(id.index())),
                );
            }
            c.add_figure(f);
            let lines: Vec<_> = self
                .members
                .iter()
                .filter_map(|(id, m)| Some((*id, m, segment(view, *id, model)?)))
                .collect();
            if lines.iter().all(|(_, m, _)| m.at.is_empty()) {
                c.listing(
                    "C27",
                    dir,
                    format!("{}　{}", self.label, view.name),
                    "応力図",
                    "図面未作成",
                    "投影できる部材の評価点なし",
                )
                .evidence_id = Some(self.evidence_id.clone());
                continue;
            }
            for component in ForceComponent::ALL {
                let i = component.force_index();
                let unit = if component.is_moment() { "kNm" } else { "kN" };
                let name = component.label();
                let mut f=figure(c,"forces",&format!("応力図 {name} ({unit})"),"局所軸　青 ＋ ／ 赤 −　N 引張正　棒は記録点の値・点間補間なし　材軸比 ξ は i → j");
                for &(id, m, pts) in &lines {
                    placed.insert(id);
                    let [a, b] = [pts[0], pts[1]];
                    let [dx, dy] = [b[0] - a[0], b[1] - a[1]];
                    let length = dx.hypot(dy);
                    for (k, (xi, values)) in m.at.iter().enumerate() {
                        let v = values[i];
                        let p = [a[0] + dx * xi, a[1] + dy * xi];
                        if let Some(peak) = self.peaks.map(|r| r[i]).filter(|p| *p > 0.) {
                            let scale = v / peak;
                            f.shapes.push(Shape::Ordinate(
                                p,
                                [-dy / length * scale, dx / length * scale],
                                ink(v),
                            ));
                        }
                        let target = self.sample_id(id, k);
                        let shown = display::component(i, v);
                        f.item(
                            Some(p),
                            ink(v),
                            label(&shown),
                            format!(
                                "部材 #{}　ξ={}　{name} {shown} {unit}",
                                id.0,
                                display::position(*xi)
                            ),
                            Some(target),
                        );
                    }
                }
                let detail = c.listed_figure("C27", dir, "応力図", &f);
                detail.evidence_id = Some(self.evidence_id.clone());
                if lines.iter().any(|(_, m, _)| m.at.is_empty()) {
                    detail.status = "一部不足";
                    detail.reason.push_str("　評価点が未記録の部材あり");
                }
                c.add_figure(f);
            }
        }
        let mut missing = Vec::new();
        for (id, _) in self.members {
            if !placed.contains(id) {
                missing.push(format!(
                    "部材 #{}　材軸を特定できないため数値表を参照",
                    id.0
                ));
            }
        }
        if let Some(support) = &self.reactions {
            for (node, _) in &support.nodes {
                if !views.iter().any(|v| v.nodes.contains_key(node)) {
                    missing.push(format!(
                        "支点 #{}　図示用座標がないため支点反力表を参照",
                        node.0
                    ));
                }
            }
        }
        for gap in missing {
            c.listing(
                "C27",
                dir,
                &self.label,
                "応力図・支点反力図",
                "一部不足",
                &gap,
            );
            c.note(gap);
        }
    }
}
