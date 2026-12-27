use super::*;
use sepika_core::model::MemberLoadKind;
use sepika_solver::statics::analysis::SeismicDir;

impl Report<'_> {
    fn floor_plans(&self, c: &mut Chapter, plans: &[frames::Frame<'_>]) {
        let Some(p) = self.preparation else { return };
        let mut groups = Vec::new();
        let mut placed = vec![false; p.slab_loads.len()];
        for (i, (story, view)) in self.model.stories.iter().zip(plans).enumerate() {
            let mut f = Figure::new(
                "floor-loads",
                i + 1,
                c,
                format!("床の固定荷重と積載荷重（準備計算）　{}", view.name),
                "current",
                "単位 kN/m²　色と記号は面荷重の組合せ。床板を選ぶと明細へ移動。— は記録なし。",
            );
            let mut legend = Vec::new();
            for (j, load) in p.slab_loads.iter().enumerate() {
                let Some(slab) = self.model.slab(load.slab) else {
                    continue;
                };
                if slab.reference_story != Some(story.id) {
                    continue;
                }
                let Some(coords) = slab.boundary_coords(self.model) else {
                    continue;
                };
                if coords.len() < 3 || coords.iter().flatten().any(|v| !v.is_finite()) {
                    continue;
                }
                let key = (
                    load.self_weight_n_per_mm2,
                    load.finish_n_per_mm2,
                    load.live_n_per_mm2,
                );
                let group = groups.iter().position(|k| *k == key).unwrap_or_else(|| {
                    groups.push(key);
                    groups.len() - 1
                });
                let ink = Ink::FloorLoad(group);
                let label = format!("F{}", group + 1);
                if !legend.contains(&group) {
                    legend.push(group);
                    let value =
                        |v: Option<f64>| v.map(display::area_load).unwrap_or_else(|| "—".into());
                    let live = |k: usize| value(load.live_n_per_mm2.map(|a| a[k]));
                    f.item(None, ink, label.clone(), format!(
                        "版自重 {}　仕上げ等 {}　積載荷重　床 {} ／ 小梁 {} ／ 架構 {} ／ 地震 {}",
                        value(load.self_weight_n_per_mm2), display::area_load(load.finish_n_per_mm2),
                        live(0), live(1), live(2), live(3)
                    ), None);
                }
                let mut points: Vec<_> = coords.iter().map(|p| [p[0], p[1]]).collect();
                let center = frames::center(&points);
                points.push(points[0]);
                f.shapes.push(Shape::Path(points, ink, Some(f.items.len())));
                f.item(
                    Some(center),
                    ink,
                    label,
                    format!("床板 #{}　面荷重", load.slab.0),
                    Some(format!("slab-load-{j}")),
                );
                placed[j] = true;
            }
            if !legend.is_empty() {
                view.draw(&mut f, self.model, false);
                f.expanded = true;
                for req in ["C17", "C18"] {
                    c.listed_figure(req, None, "床荷重伏図", &f);
                }
                c.add_figure(f);
            }
        }
        for (j, load) in p.slab_loads.iter().enumerate().filter(|(j, _)| !placed[*j]) {
            let name = format!("床板 #{}", load.slab.0);
            c.note(format!(
                "{name}　基準階または支持境界を確定できないため、面荷重は明細を参照してください。"
            ));
            for req in ["C17", "C18"] {
                c.listing(
                    req,
                    None,
                    &name,
                    "床荷重伏図",
                    "図面未作成",
                    "基準階または支持境界が不明",
                )
                .evidence_id = Some(format!("slab-load-{j}"));
            }
        }
    }

    fn seismic_forces(&self, c: &mut Chapter) {
        let Some(s) = self.preparation.and_then(|p| p.seismic.as_ref()) else {
            return;
        };
        if s.rows.is_empty() {
            return;
        }
        let mut f = Figure::new(
            "seismic-loads",
            1,
            c,
            "地震力の高さ方向分布（準備計算）".into(),
            "current",
            "矢印の長さは水平外力 Pi に比例。層は等間隔。加力方向と載荷階は荷重ケース別の図を参照。",
        );
        f.expanded = true;
        f.axes(HorizontalAxis::Force("水平外力 Pi (kN)"), "層");
        for (i, row) in s.rows.iter().enumerate() {
            f.sample(
                Some([
                    sepika_core::units::to_display::force_kn(row.pi),
                    i as f64 + 1.,
                ]),
                false,
                false,
                Ink::Positive,
                (
                    row.name.clone(),
                    format!(
                        "水平外力 Pi {} kN　層せん断力 Qi {} kN　地震用重量 Wi {} kN",
                        display::force(row.pi),
                        display::force(row.qi),
                        display::force(row.weight)
                    ),
                ),
                &format!("prep-ai-{i}"),
            );
        }
        c.listed_figure("C22", None, "地震力分布図", &f);
        c.add_figure(f);
    }

    pub(super) fn load_drawings(
        &self,
        c: &mut Chapter,
        cases: &[ReportLoad<'_>],
        views: &[frames::Frame<'_>],
    ) {
        let plans = &views[..views.partition_point(|v| v.plan)];
        self.floor_plans(c, plans);
        self.seismic_forces(c);
        let mut number = 0;
        for (i, entry) in cases.iter().enumerate() {
            let l = entry.case;
            let Some(req) = entry.distribution else {
                if entry.requirement.is_none() {
                    c.note(format!(
                        "荷重 #{} {}　区分未指定。特殊荷重・土圧等への該当を要確認",
                        l.id.0, l.name
                    ));
                }
                continue;
            };
            let label = format!("荷重 #{} {}", l.id.0, l.name);
            let dir = SeismicDir::from_standard_case(l);
            let mut missing = Vec::new();
            for (j, n) in l.nodal.iter().enumerate() {
                if !plans.iter().any(|v| v.nodes.contains_key(&n.node)) {
                    missing.push(format!("節点 #{} 明細{}", n.node.0, j + 1));
                }
            }
            let mut elevation_members = std::collections::HashSet::new();
            for (j, m) in l.member.iter().enumerate() {
                if plans.iter().any(|v| v.members.contains_key(&m.elem)) {
                    continue;
                }
                if views.iter().any(|v| v.members.contains_key(&m.elem)) {
                    elevation_members.insert(m.elem);
                } else {
                    missing.push(format!("部材 #{} 明細{}", m.elem.0, j + 1));
                }
            }
            if !missing.is_empty() || l.nodal.is_empty() && l.member.is_empty() {
                let reason = if missing.is_empty() {
                    "荷重明細なし".to_owned()
                } else {
                    format!("階・投影先なし　{}", missing.join("、"))
                };
                c.listing(req, dir, &label, "荷重分布図", "図面未作成", reason)
                    .evidence_id = Some(format!("load-case-{i}"));
            }
            for v in views {
                if !v.plan && !v.members.keys().any(|id| elevation_members.contains(id)) {
                    continue;
                }
                let legend = if v.plan {
                    "N は節点、M は部材の最初の明細番号。矢印は水平力の向き（kN）。鉛直材は両階に投影。"
                } else {
                    "伏図に投影できない載荷部材を表示。M は部材の最初の明細番号。載荷範囲は明細を参照。"
                };
                let mut f = Figure::new(
                    "loads",
                    number + 1,
                    c,
                    format!("{label}　{}", v.name),
                    "current",
                    legend,
                );
                for (j, n) in l.nodal.iter().enumerate().filter(|_| v.plan) {
                    if let Some(p) = v.nodes.get(&n.node) {
                        let [x, y, ..] = n.values;
                        let label = if x != 0. && y == 0. {
                            format!(
                                "{} {}",
                                if x > 0. { "→" } else { "←" },
                                display::force(x.abs())
                            )
                        } else if y != 0. && x == 0. {
                            format!(
                                "{} {}",
                                if y > 0. { "↑" } else { "↓" },
                                display::force(y.abs())
                            )
                        } else {
                            format!("N{}", j + 1)
                        };
                        f.item(
                            Some(*p),
                            Ink::Positive,
                            label,
                            format!(
                                "節点 #{}　力 {} kN　モーメント {} kNm",
                                n.node.0,
                                display::vector(&n.values[..3], display::force),
                                display::vector(&n.values[3..], display::moment)
                            ),
                            Some(format!("load-case-{i}-node-{j}")),
                        );
                    }
                }
                let mut loaded = std::collections::HashSet::new();
                for (j, m) in l.member.iter().enumerate() {
                    if !v.plan && !elevation_members.contains(&m.elem) {
                        continue;
                    }
                    if let Some(points) = v.members.get(&m.elem) {
                        let force = match m.kind {
                            MemberLoadKind::Point { a, p } => {
                                format!("{a:.2} mm　{} kN", display::force(p))
                            }
                            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                                format!("{a:.2}～{b:.2} mm　{w1:.3}→{w2:.3} kN/m")
                            }
                        };
                        f.item(
                            loaded.insert(m.elem).then(|| frames::center(points)),
                            Ink::Negative,
                            format!("M{}", j + 1),
                            format!("部材 #{}　方向 {:?}　{force}", m.elem.0, m.dir),
                            Some(format!("load-case-{i}-member-{j}")),
                        );
                    }
                }
                if !f.items.is_empty() {
                    v.draw(&mut f, self.model, false);
                    number += 1;
                    f.expanded = number == 1 && !c.figures().any(|f| f.expanded);
                    c.listed_figure(req, dir, "荷重分布図", &f);
                    c.add_figure(f);
                }
            }
        }
    }
}
