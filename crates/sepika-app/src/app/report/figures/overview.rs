use super::*;
use crate::{app::report::analysis::Analysis, diagram_view::ForceComponent};
use sepika_core::{
    geom::vec3,
    model::{wall_element_geometry, ElementKind},
};

fn project(p: [f64; 3]) -> Point {
    let [right, down, _] = crate::diagram_view::orbit_axes(0., 0.);
    [vec3::dot(p, right), -vec3::dot(p, down)]
}

pub(super) fn perspective(model: &Model) -> frames::Frame<'static> {
    let mut view = frames::Frame::projected_view(model, [0.; 2], "全体パース", project);
    for e in &model.elements {
        if let Ok(ends) = model.member_axis_coords(e) {
            view.members.insert(e.id, ends.map(project).to_vec());
        }
    }
    for wall in &model.wall_regions {
        if let Some(points) = wall
            .boundary
            .iter()
            .map(|id| view.nodes.get(id).copied())
            .collect::<Option<Vec<_>>>()
            .filter(|p| p.len() >= 3)
        {
            for plate in &wall.wall_plate_ids {
                view.plates.insert(*plate, points.clone());
            }
        }
    }
    view
}

pub(super) fn skeleton(f: &mut Figure, view: &frames::Frame<'_>) {
    for pts in view.members.values().chain(view.plates.values()) {
        if pts.len() >= 2 {
            let mut line = pts.clone();
            if line.len() > 2 {
                line.push(line[0]);
            }
            f.path(line, Ink::Skeleton);
        }
    }
}

impl Analysis<'_> {
    pub(in crate::app::report) fn moment_view(
        &self,
        c: &mut Chapter,
        model: &Model,
        number: usize,
    ) {
        if self.members.iter().all(|(_, m)| m.at.is_empty()) {
            return;
        }
        let mut f = Figure::new(
            "moment-view",
            number,
            c,
            format!("応力図 Mz　全体パース　{}", self.label),
            &self.snapshot_id,
            "局所軸 Mz（kNm）　青 ＋ ／ 朱 −　記録点を直線で結ぶ。値は成分別の応力図を参照。",
        );
        f.expanded = true;
        f.sources.push(self.source_id.clone());
        let view = perspective(model);
        skeleton(&mut f, &view);
        if let Some(peaks) = self.peaks {
            let max_nmm = peaks[5];
            let span_mm = (0..2)
                .map(|i| {
                    let mut range = (f64::INFINITY, f64::NEG_INFINITY);
                    for p in view.nodes.values() {
                        range = (range.0.min(p[i]), range.1.max(p[i]));
                    }
                    range.1 - range.0
                })
                .fold(0., f64::max);
            f.item(
                None,
                Ink::Member,
                "記録点最大".into(),
                format!("絶対値　Mz {} kNm", display::moment(peaks[5])),
                Some(self.evidence_id.clone()),
            );
            for (id, member) in self.members {
                if member.at.is_empty() || max_nmm <= 0. {
                    continue;
                }
                let Some(elem) = model.element(*id) else {
                    continue;
                };
                let axis = if elem.kind == ElementKind::Wall {
                    wall_element_geometry(elem, model)
                        .map(|w| ([w.bottom_center, w.top_center], w.ex_bottom))
                } else {
                    model
                        .member_axis_coords(elem)
                        .ok()
                        .map(|ends| (ends, elem.local_axis.ref_vector))
                };
                let Some(([a, b], axes)) = axis
                    .and_then(|([a, b], r)| Some(([a, b], vec3::local_frame_axes(a, b, r).ok()?)))
                else {
                    f.gaps.push(format!("部材 #{}　材軸を特定できません", id.0));
                    continue;
                };
                let component = ForceComponent::Mz;
                let [start, end] = [a, b].map(project);
                let [dx, dy] = [end[0] - start[0], end[1] - start[1]];
                let length_mm = dx.hypot(dy);
                if length_mm == 0. {
                    continue;
                }
                let [u, v] = project(component.plane().axis(axes));
                let [x, y] = component.screen_normal(
                    [(dx / length_mm) as f32, (-dy / length_mm) as f32],
                    [u as f32, -v as f32],
                );
                let ink = |m: f64| {
                    if m < 0. {
                        Ink::MomentMinus
                    } else {
                        Ink::MomentPlus
                    }
                };
                let mut last: Option<(Point, f64)> = None;
                for &(xi, values) in &member.at {
                    let m = values[component.force_index()];
                    let base = [start[0] + dx * xi, start[1] + dy * xi];
                    let offset_mm = m / max_nmm * span_mm * 0.085;
                    let tip = [
                        base[0] + x as f64 * offset_mm,
                        base[1] - y as f64 * offset_mm,
                    ];
                    if let Some((prev, p)) = last {
                        if p * m < 0. {
                            let zero = std::array::from_fn(|i| {
                                prev[i] + (tip[i] - prev[i]) * (p / (p - m))
                            });
                            f.path(vec![prev, zero], ink(p));
                            f.path(vec![zero, tip], ink(m));
                        } else if p != 0. || m != 0. {
                            f.path(vec![prev, tip], ink(if m == 0. { p } else { m }));
                        }
                    }
                    if m != 0. {
                        f.path(vec![base, tip], ink(m));
                    }
                    last = Some((tip, m));
                }
            }
        } else {
            f.gaps
                .push("成分別最大値の記録がないため架構のみ表示".into());
        }
        c.add_figure(f);
    }
}
