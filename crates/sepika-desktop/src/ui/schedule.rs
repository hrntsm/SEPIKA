use super::*;
use crate::editing::profile::{Ends, Preview};
use gpui::{PathBuilder, canvas, point};
use sepika_app::model::{GirderEnd, GirderEndProfile, ProfileAlignment, SectionShape};

pub(super) fn control(entity: &Entity<Shell>, label: &str, action: Action, c: Colors) -> Div {
    let owner = entity.clone();
    div()
        .px(px(7.))
        .py(px(2.))
        .rounded(px(4.))
        .bg(rgb(c.mint))
        .cursor_pointer()
        .child(label.to_owned())
        .hover(|d| d.bg(rgb(PEACH)))
        .on_mouse_down(MouseButton::Left, move |_, _, cx| {
            owner.update(cx, |shell, cx| shell.run(action, cx))
        })
}

#[derive(Clone, Copy)]
struct Cut {
    width_mm: f64,
    depth_mm: f64,
    web_mm: f64,
    flange_mm: f64,
    h_section: bool,
}
impl Cut {
    fn new(shape: &SectionShape) -> Option<Self> {
        let (width_mm, depth_mm, web_mm, flange_mm, h_section) = match *shape {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                ..
            } => (width, height, web_thick, flange_thick, true),
            SectionShape::SteelBox {
                height,
                width,
                thick,
                horizontal_thick,
                ..
            } => (width, height, thick, horizontal_thick, false),
            SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
                (b, d, 0., 0., false)
            }
            _ => return None,
        };
        Some(Self {
            width_mm,
            depth_mm,
            web_mm,
            flange_mm,
            h_section,
        })
    }
}

fn levels(depth_mm: f64, center_mm: f64, alignment: ProfileAlignment) -> [f64; 2] {
    let top = match alignment {
        ProfileAlignment::Top => 0.,
        ProfileAlignment::Bottom => center_mm - depth_mm,
        ProfileAlignment::Center => (center_mm - depth_mm) * 0.5,
        ProfileAlignment::OffsetMm(mm) => (center_mm - depth_mm) * 0.5 - mm,
    };
    [top, top + depth_mm]
}

fn diagram(
    cuts: [Option<Cut>; 3],
    ends: Ends,
    align: [ProfileAlignment; 2],
    length_mm: f64,
    c: Colors,
    ink: u32,
) -> impl IntoElement + Styled {
    canvas(
        |_, _, _| (),
        move |bounds, _, window, _| {
            let [x, y] = xy(bounds.origin);
            let w = f32::from(bounds.size.width) as f64;
            let h = f32::from(bounds.size.height) as f64;
            let mut stroke = |a: f64, b: f64, u: f64, v: f64, thickness: f64, color: u32| {
                let mut path = PathBuilder::stroke(px(thickness.max(1.) as f32));
                path.move_to(point(px(x + a as f32), px(y + b as f32)));
                path.line_to(point(px(x + u as f32), px(y + v as f32)));
                if let Ok(path) = path.build() {
                    window.paint_path(path, rgb(color))
                }
            };
            let scale = cuts
                .iter()
                .flatten()
                .map(|s| (w * 0.26 / s.width_mm).min(h * 0.51 / s.depth_mm))
                .fold(f64::INFINITY, f64::min);
            for (i, cut) in cuts.iter().enumerate() {
                let Some(section) = cut else { continue };
                let mid = w * (i as f64 + 0.5) / 3.;
                let dx = section.width_mm * scale / 2.;
                let dy = section.depth_mm * scale / 2.;
                let t = (section.flange_mm * scale).max(1.);
                let web = (section.web_mm * scale).max(1.);
                let cy = h * 0.715;
                for sign in [-1., 1.] {
                    let y = cy + sign * (dy - t / 2.);
                    stroke(mid - dx, y, mid + dx, y, t, ink);
                    if !section.h_section {
                        let x = mid + sign * (dx - web / 2.);
                        stroke(x, cy - dy, x, cy + dy, web, ink);
                    }
                }
                if section.h_section {
                    stroke(mid, cy - dy, mid, cy + dy, web, ink)
                }
            }
            let [Some(a), Some(center), Some(b)] = cuts else {
                return;
            };
            if length_mm <= 0. {
                return;
            }
            let d = center.depth_mm;
            let edges = [a, b].map(|s| s.depth_mm);
            let heights: [_; 2] = std::array::from_fn(|i| {
                levels(if ends[i].is_some() { edges[i] } else { d }, d, align[i])
            });
            let low = heights[0][0].min(heights[1][0]).min(0.);
            let high = heights[0][1].max(heights[1][1]).max(d);
            let ordinate = |v: f64| h * (0.06 + 0.27 * (v - low) / (high - low));
            let mut inner = [0.; 2];
            for i in 0..2 {
                let pos = |v: f64| {
                    w * (if i == 0 {
                        0.05 + 0.9 * v / length_mm
                    } else {
                        0.95 - 0.9 * v / length_mm
                    })
                };
                let start = pos(0.);
                let mut knee = start;
                inner[i] = start;
                if let Some(end) = ends[i] {
                    knee = pos(end.origin_mm + end.constant_mm);
                    inner[i] = pos(end.extent_mm());
                    for mm in [
                        end.origin_mm,
                        end.origin_mm + end.constant_mm,
                        end.extent_mm(),
                    ] {
                        stroke(pos(mm), 0., pos(mm), h * 0.4, 1., c.line)
                    }
                }
                stroke(
                    start,
                    ordinate(heights[i][0]),
                    start,
                    ordinate(heights[i][1]),
                    1.5,
                    ink,
                );
                for (k, v) in [0., d].into_iter().enumerate() {
                    let z = ordinate(heights[i][k]);
                    stroke(start, z, knee, z, 1.5, ink);
                    stroke(knee, z, inner[i], ordinate(v), 1.5, ink)
                }
            }
            for z in [ordinate(0.), ordinate(d)] {
                stroke(inner[0], z, inner[1], z, 1.5, ink)
            }
        },
    )
    .w_full()
}

pub(super) fn drawing(
    s: &State,
    entity: Entity<Shell>,
    height: f32,
    preview: Option<&Preview>,
) -> Div {
    let p = &s.project;
    let c = Colors::new(s);
    let button = |label: &str, a| control(&entity, label, a, c);
    let mut bar = row()
        .h(px(29.))
        .bg(rgb(c.rail))
        .child(button("一覧形式", Action::SectionView(false)));
    let Some(i) = s.selected else {
        return bar.child("部材を選択してください");
    };
    let m = &p.members[i];
    let n = p.members.len();
    let girder = m.kind == "大梁";
    let show_splices = preview.is_none() && crate::editing::splice::primary(p, m).is_ok();
    let (ends, rules) = preview.map_or_else(
        || (p.profile_ends(m), &p.model().girder_profiles),
        |v| (v.ends, &v.rules),
    );
    let rule = |side: usize| ends[side].map(|e| &rules[e.rule]);
    let override_shape = |j: usize| {
        if j == 1 {
            None
        } else {
            rule(j / 2).and_then(|r| r.shape.as_ref())
        }
    };
    let length_mm = match m.actual.as_slice() {
        [a, b] => sepika_app::geometry::vec3::dist(*a, *b),
        _ => 0.,
    };
    bar = bar
        .child(button("前", Action::Select((i + n - 1) % n)))
        .child(button("次", Action::Select((i + 1) % n)))
        .child(bold(format!(
            "{}　{}　{}　{}",
            p.story(m),
            p.mark(m),
            m.key,
            p.material(m)
        )))
        .child(spacer())
        .when(preview.is_some(), |b| {
            b.child(bold("変更案").text_color(rgb(HOT)))
        })
        .when(ends != [None; 2], |b| {
            b.child(
                div()
                    .text_color(rgb(HOT))
                    .child("自重は実形状・弾性剛性は中央断面"),
            )
        })
        .when(m.kind == "柱" && show_splices, |b| {
            let key = m
                .element
                .and_then(|i| p.model().elements.get(i))
                .and_then(|e| p.model().column_foot(e))
                .and_then(|(_, sid)| p.model().standard_base(sid))
                .unwrap_or("—");
            b.child(button(
                &format!("標準柱脚 {key}"),
                Action::Build(Build::Begin(Tool::ColumnBase)),
            ))
        })
        .when(girder, |b| {
            b.child(button("両端", Action::Build(Build::ProfileEnd(2))))
        });
    if m.plate() {
        return div().child(bar).child(
            row()
                .child(button("板厚", Action::Build(Build::Begin(Tool::Resize))))
                .child(p.size(m, 1)),
        );
    }
    let mut captions = row();
    let cuts = std::array::from_fn(|j| {
        let shape = override_shape(j).or_else(|| p.section(m, j)?.shape.as_ref());
        shape.and_then(Cut::new)
    });
    let align = ends.map(|v| v.map_or(ProfileAlignment::Center, |e| rules[e.rule].alignment));
    for (j, label) in ["i 端", "中央", "j 端"].into_iter().enumerate() {
        let mut action = Build::Begin(Tool::Resize);
        let description = if j == 1 {
            let clear_mm = length_mm - ends.iter().flatten().map(|e| e.extent_mm()).sum::<f64>();
            if ends == [None; 2] {
                format!("全長 {} mm", m.length())
            } else {
                format!("中央 {clear_mm:.1} / 全長 {length_mm:.1} mm")
            }
        } else {
            let side = j / 2;
            action = Build::ProfileEnd(side);
            if let Some(end) = ends[side] {
                let r: &GirderEndProfile = &rules[end.rule];
                let mut name = String::new();
                if let GirderEnd::Axis(axis) = &r.end {
                    name = format!("{axis}端 ");
                    if let Some(k) = p.axes.iter().position(|a| a.name == *axis) {
                        action = Build::ProfileEnd(3 + k)
                    }
                }
                let base = if r.from_face { "柱面" } else { "材端" };
                let level = match r.alignment {
                    ProfileAlignment::Top => "上端".into(),
                    ProfileAlignment::Center => "中心".into(),
                    ProfileAlignment::Bottom => "下端".into(),
                    ProfileAlignment::OffsetMm(v) => format!("偏心{v:+}"),
                };
                format!(
                    "{name}{base}・{level}　端部 {:.1} / ハンチ {:.1} mm",
                    end.constant_mm, end.haunch_mm
                )
            } else if m.sections[j] == m.sections[1] {
                "中央と同じ".into()
            } else {
                "割当断面・長さ未指定".into()
            }
        };
        let size = override_shape(j)
            .map(SectionShape::dimension_label)
            .unwrap_or_else(|| {
                p.section(m, j)
                    .and_then(|sec| sec.shape.as_ref())
                    .map_or_else(|| p.size(m, j), SectionShape::dimension_label)
            });
        captions = captions.child(
            div()
                .flex_1()
                .child(
                    row()
                        .justify_center()
                        .child(if j == 1 || girder || m.kind == "柱" {
                            button(label, Action::Build(action))
                        } else {
                            bold(label)
                        })
                        .child(bold(size)),
                )
                .when(show_splices, |d| {
                    let spec = crate::editing::splice::specification(p, m, j).unwrap_or("未設定");
                    d.child(row().justify_center().child(button(
                        &format!("継手　{spec}"),
                        Action::Build(Build::SpliceSpec(j)),
                    )))
                })
                .child(div().text_size(px(12.)).text_center().child(description)),
        );
    }
    let ink = if preview.is_some() { HOT } else { c.beam };
    let caption_height = if show_splices { 112. } else { 86. };
    div()
        .bg(rgb(c.paper))
        .child(bar)
        .child(
            diagram(cuts, ends, align, length_mm, c, ink).h(px((height - caption_height).max(22.))),
        )
        .child(captions)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 端部の上下縁は中央上端を零とし任意偏心は上向き正() {
        assert_eq!(levels(700., 500., ProfileAlignment::Top), [0., 700.]);
        assert_eq!(levels(700., 500., ProfileAlignment::Bottom), [-200., 500.]);
        assert_eq!(levels(700., 500., ProfileAlignment::Center), [-100., 600.]);
        assert_eq!(
            levels(700., 500., ProfileAlignment::OffsetMm(50.)),
            [-150., 550.]
        );
    }
}
