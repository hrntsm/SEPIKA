use super::*;
use crate::scene::results::{MAX_MIN, color};
use gpui::{PathBuilder, canvas, point};

const MARGIN: f32 = 17.;

#[derive(Clone, Copy, PartialEq, Debug)]
struct Station {
    mm: f64,
    name: &'static str,
}

fn read_position(stops: &[Station], x: f32, width: f32, free: bool) -> f64 {
    let length_mm = stops.last().unwrap().mm;
    let x_mm = f64::from(x.clamp(0., width)) * length_mm / f64::from(width);
    if !free
        && let Some(stop) = stops
            .iter()
            .min_by(|a, b| (a.mm - x_mm).abs().total_cmp(&(b.mm - x_mm).abs()))
        && (stop.mm - x_mm).abs() * f64::from(width) <= 5. * length_mm
    {
        return stop.mm;
    }
    x_mm.clamp(0., length_mm)
}

fn components(weak: bool) -> [ForceComponent; 3] {
    use ForceComponent::*;
    if weak { [My, Qz, N] } else { [Mz, Qy, N] }
}

pub(super) fn reading(v: f64) -> String {
    if v != 0. && (v.abs() < 0.0005 || v.abs() >= 100000.) {
        format!("{v:.2e}")
    } else {
        sidebars::values([v], 3)
    }
}

fn chart(
    samples: &[Vec<(f64, [f64; 6])>],
    stops: &[Station],
    cursor_mm: f64,
    component: ForceComponent,
    readings: &[f64],
    c: Colors,
) -> impl IntoElement + use<> {
    let length_mm = stops.last().unwrap().mm;
    let k = component.force_index();
    let peak = samples
        .iter()
        .flatten()
        .map(|(_, f)| f[k].abs())
        .fold(0., f64::max);
    let scale = component.plot_sign() / peak.max(0.001 / component.display_scale());
    let data: Vec<_> = samples
        .iter()
        .map(|line| {
            line.iter()
                .map(|&(mm, f)| (mm / length_mm, f[k]))
                .collect::<Vec<_>>()
        })
        .collect();
    let guides: Vec<_> = stops.iter().map(|s| s.mm / length_mm).collect();
    let envelope = samples.len() == 2;
    let dots: Vec<_> = readings
        .iter()
        .enumerate()
        .map(|(i, &v)| (v * scale, if envelope { MAX_MIN[i % 2] } else { color(v) }))
        .collect();
    canvas(
        |_, _, _| (),
        move |bounds, _, window, _| {
            let [x, y] = xy(bounds.origin);
            let w = f32::from(bounds.size.width);
            let h = f32::from(bounds.size.height);
            let pos = |t: f64, value: f64| {
                point(
                    px(x + t as f32 * w),
                    px(y + h * 0.5 - value as f32 * (h * 0.5 - 5.)),
                )
            };
            let mut stroke = |a, b, thick: f32, ink: u32| {
                let mut path = PathBuilder::stroke(px(thick));
                path.move_to(a);
                path.line_to(b);
                if let Ok(path) = path.build() {
                    window.paint_path(path, rgb(ink))
                }
            };
            for t in [0.25, 0.5, 0.75] {
                stroke(pos(t, -1.), pos(t, 1.), 1., c.rail);
            }
            for t in guides {
                stroke(pos(t, -1.), pos(t, 1.), 1., c.line);
            }
            stroke(pos(0., 0.), pos(1., 0.), 1.2, 0x94aaa4);
            for (bound, line) in data.iter().enumerate() {
                for pair in line.windows(2) {
                    let [(ta, a), (tb, b)] = [pair[0], pair[1]];
                    let p = pos(ta, a * scale);
                    let q = pos(tb, b * scale);
                    if envelope {
                        stroke(p, q, if bound == 0 { 3. } else { 1.7 }, MAX_MIN[bound]);
                    } else if ta == tb {
                        if a != b {
                            stroke(p, q, 1.3, 0x96a4a0)
                        }
                    } else if a * b < 0. {
                        let z = pos(ta + (tb - ta) * a / (a - b), 0.);
                        stroke(p, z, 2., color(a));
                        stroke(z, q, 2., color(b));
                    } else {
                        stroke(
                            p,
                            q,
                            2.,
                            if a == 0. && b == 0. {
                                c.beam
                            } else {
                                color(if a == 0. { b } else { a })
                            },
                        );
                    }
                }
            }
            let t = cursor_mm / length_mm;
            stroke(pos(t, -1.1), pos(t, 1.1), 1.5, ORANGE);
            for (v, ink) in dots {
                let center = pos(t, v);
                let a = center - point(px(0.), px(3.5));
                let b = center + point(px(0.), px(3.5));
                stroke(a, b, 9., WHITE);
                stroke(a, b, 6., ink);
            }
        },
    )
    .size_full()
}

struct Series {
    samples: Vec<Vec<(f64, [f64; 6])>>,
    stops: Vec<Station>,
    x_mm: f64,
    last: f64,
}

fn series(s: &State, id: sepika_app::ids::ElemId) -> Option<Series> {
    let preview = s.project.linear.as_ref()?;
    let rows = preview.single.response.members.get(&id)?;
    let mut samples = vec![Vec::new(); if preview.envelope.is_some() { 2 } else { 1 }];
    let mut stops = Vec::new();
    for (i, r) in rows.iter().enumerate() {
        stops.push(Station {
            mm: r.segment.range_mm[0],
            name: if i == 0 { "i端" } else { "分割点" },
        });
        let start = samples[0].len();
        let [lo, hi] = r.segment.range_mm;
        for (line, trace) in samples.iter_mut().zip(preview.traces(id, i)) {
            line.extend(
                trace
                    .iter()
                    .map(|&(xi, values)| (if xi == 1. { hi } else { lo + xi * (hi - lo) }, values)),
            );
        }
        for pair in samples[0][start..].windows(2) {
            if pair[0].0 == pair[1].0 {
                stops.push(Station {
                    mm: pair[0].0,
                    name: "集中荷重",
                });
            }
        }
    }
    let last = rows.last()?.segment.range_mm[1];
    stops.push(Station {
        mm: last,
        name: "j端",
    });
    let default_mm = if stops.len() > 2 {
        stops[1].mm
    } else {
        last / 2.
    };
    let x_mm = s
        .cursor_mm
        .filter(|x| (0.0..=last).contains(x))
        .unwrap_or(default_mm);
    Some(Series {
        samples,
        stops,
        x_mm,
        last,
    })
}

enum Readout<'a> {
    Single(f64, Option<f64>),
    Envelope(sepika_app::envelope::EnvelopeCut<'a>),
}

fn readout(
    preview: &sepika_app::analysis::LinearPreview,
    id: sepika_app::ids::ElemId,
    mm: f64,
) -> Result<[Readout<'_>; 6], String> {
    if let Some(env) = &preview.envelope {
        return Ok(env.cut_mm(id, mm)?.map(Readout::Envelope));
    }
    let cut = preview.single.response.member_cut_mm(id, mm)?;
    Ok(std::array::from_fn(|i| {
        Readout::Single(cut.forces[i], cut.j_side.map(|v| v[i]))
    }))
}

pub(super) fn report(s: &State) -> Option<String> {
    use std::fmt::Write as _;
    if !s.show_detail() {
        return None;
    }
    let project = &s.project;
    let id = project.model().elements[project.members[s.selected?].element?].id;
    let mm = series(s, id)?.x_mm;
    let mut text = format!("{}　i端から {mm:.2} mm", s.result_label());
    let values = match readout(project.linear.as_ref()?, id, mm) {
        Ok(values) => values,
        Err(reason) => return Some(format!("{text}\n{reason}")),
    };
    for c in components(s.weak_axis) {
        let format_value = |v: f64| {
            format!(
                "{} {} {}",
                c.label(),
                reading(v * c.display_scale()),
                c.unit()
            )
        };
        match &values[c.force_index()] {
            Readout::Single(i, j) => {
                if let Some(j) = j {
                    let _ = write!(
                        text,
                        "\ni端側 {}\nj端側 {}",
                        format_value(*i),
                        format_value(*j)
                    );
                } else {
                    let _ = write!(text, "\n{}", format_value(*i));
                }
            }
            Readout::Envelope(pair) => {
                for (label, side) in ["i端側 ", "j端側 "]
                    .into_iter()
                    .zip(std::iter::once(&pair.i).chain(pair.j.as_ref()))
                {
                    let label = if pair.j.is_some() { label } else { "" };
                    for (kind, ex) in ["最大", "最小"].into_iter().zip(side) {
                        let _ = write!(
                            text,
                            "\n{label}{kind} {}　{}",
                            format_value(ex.value),
                            ex.names.join("・")
                        );
                    }
                }
            }
        }
    }
    Some(text)
}

impl Controls<'_, '_> {
    pub(super) fn detail(&self, f: &Frame, w: f32) -> gpui::AnyElement {
        let s = self.s;
        if s.stage == 4 && s.detail {
            return self.ratio_detail(f, w).into_any_element();
        }
        if !s.show_detail() {
            return self.inspector(f, w).into_any_element();
        }
        let c = self.c;
        let project = &s.project;
        let m = &project.members[s.selected.unwrap()];
        let id = project.model().elements[m.element.unwrap()].id;
        let preview = project.linear.as_ref().unwrap();
        let result = &preview.single.response;
        let rows = &result.members[&id];
        let Some(Series {
            samples,
            stops,
            x_mm,
            last,
        }) = series(s, id)
        else {
            return self.inspector(f, w).into_any_element();
        };
        let label = stops
            .iter()
            .find(|v| v.mm == x_mm)
            .map_or("材内", |s| s.name);
        let left = w - f.inspector;
        let width = f.inspector - MARGIN * 2.;
        let height = f.bottom - f.top;
        let (heading_h, buttons_h, above) = if self.compact {
            (44., 44., 141.)
        } else {
            (36., 28., 106.)
        };
        let step = ((height - above - 124.) / 3.).max(if s.show_envelope() {
            112.
        } else if self.compact {
            84.
        } else {
            49.
        });
        #[cfg(target_arch = "wasm32")]
        let free = self.free_readout;
        #[cfg(not(target_arch = "wasm32"))]
        let free = false;
        let mut panel = at(left, f.top, f.inspector, height)
            .id("member-detail")
            .overflow_y_scroll()
            .bg(rgb(WHITE))
            .text_size(px(12.))
            .child(
                at(0., 0., f.inspector, heading_h)
                    .flex()
                    .items_center()
                    .px(px(9.))
                    .bg(rgb(c.mint))
                    .when(!self.compact, |d| {
                        d.child(bold("部材詳細図").text_size(px(14.)))
                    })
                    .child(
                        bold(format!(
                            "　{}  {}　{}",
                            project.mark(m),
                            m.key,
                            s.result_label()
                        ))
                        .flex_1()
                        .truncate(),
                    )
                    .child(self.panel_button(
                        "問合せ",
                        Action::Contact(contact::Source::Screen),
                        false,
                    ))
                    .child(self.panel_button("部材情報", Action::Detail(false), false))
                    .child(self.panel_button("閉じる", Action::Inspector, false)),
            )
            .child(
                at(9., heading_h + 4., f.inspector - 18., buttons_h)
                    .flex()
                    .items_center()
                    .gap(px(4.))
                    .child(self.panel_button("Mz・Qy", Action::DetailAxis(false), !s.weak_axis))
                    .child(self.panel_button("My・Qz", Action::DetailAxis(true), s.weak_axis))
                    .child(spacer())
                    .map(|d| {
                        #[cfg(target_arch = "wasm32")]
                        if self.compact {
                            return d.child(self.panel_button(
                                "スナップ",
                                Action::ToggleReadoutSnap,
                                !free,
                            ));
                        }
                        d.child(format!("{} 区間　L = {last:.1} mm", rows.len()))
                    }),
            )
            .child(
                at(
                    9.,
                    heading_h + buttons_h + 9.,
                    f.inspector - 18.,
                    buttons_h + 1.,
                )
                .rounded(px(7.))
                .bg(rgb(PEACH))
                .flex()
                .items_center()
                .justify_between()
                .child(
                    self.panel_button(
                        "◀",
                        Action::Station(
                            stops
                                .iter()
                                .rev()
                                .find(|v| v.mm < x_mm)
                                .map_or(0., |v| v.mm),
                        ),
                        false,
                    ),
                )
                .child(bold(format!("{label}　i端から {x_mm:.2} mm")).text_color(rgb(HOT)))
                .child(self.panel_button(
                    "▶",
                    Action::Station(stops.iter().find(|v| v.mm > x_mm).map_or(last, |v| v.mm)),
                    false,
                )),
            );
        let section = match readout(preview, id, x_mm) {
            Ok(result) => result,
            Err(reason) => {
                return panel
                    .child(
                        at(10., above + 4., width, 50.)
                            .text_color(rgb(HOT))
                            .child(reason),
                    )
                    .into_any_element();
            }
        };
        let tap_stops = stops.clone();
        let snap_stops = stops.clone();
        let mut graphs = at(0., above, f.inspector, step * 3.)
            .cursor(gpui::CursorStyle::Crosshair)
            .on_mouse_down(
                MouseButton::Left,
                self.cx.listener(move |shell, e: &MouseDownEvent, _, cx| {
                    let x = xy(e.position)[0] - left - MARGIN;
                    shell.run(
                        Action::Station(read_position(
                            &tap_stops,
                            x,
                            width,
                            free || e.modifiers.alt,
                        )),
                        cx,
                    );
                }),
            )
            .on_mouse_move(self.cx.listener(move |shell, e: &MouseMoveEvent, _, cx| {
                if e.pressed_button.is_some() {
                    return;
                }
                let x = xy(e.position)[0] - left - MARGIN;
                let mm = read_position(&snap_stops, x, width, free || e.modifiers.alt);
                if shell.state.cursor_mm != Some(mm) {
                    shell.state.cursor_mm = Some(mm);
                    cx.notify();
                }
            }));
        for (i, component) in components(s.weak_axis).into_iter().enumerate() {
            let y = step * i as f32;
            let title = ["曲げ", "せん断", "軸力"][i];
            let mut values = Vec::new();
            let mut heading = at(9., y, f.inspector - 18., 22.)
                .flex()
                .items_center()
                .gap(px(if f.inspector < 390. { 4. } else { 8. }))
                .text_size(px(if f.inspector < 390. { 11. } else { 13. }))
                .child(bold(format!(
                    "{title} {} ({})",
                    component.label(),
                    component.unit()
                )))
                .child(spacer());
            let mut graph_top = 23.;
            match &section[component.force_index()] {
                Readout::Envelope(extremes) => {
                    graph_top = 64.;
                    let both = extremes.j.is_some();
                    let gap = if both { 24. } else { 0. };
                    let cell = (f.inspector - 58. - gap) / if both { 2. } else { 1. };
                    if both {
                        graphs = graphs
                            .child(at(49. + cell + gap * 0.5, y + 4., 1., 54.).bg(rgb(c.line)));
                    }
                    for (j, side) in std::iter::once(&extremes.i)
                        .chain(extremes.j.as_ref())
                        .enumerate()
                    {
                        let x = 49. + j as f32 * (cell + gap);
                        if both {
                            graphs = graphs.child(
                                at(x, y, cell, 21.)
                                    .text_center()
                                    .text_color(rgb(c.accent))
                                    .child(["i端側", "j端側"][j]),
                            );
                        }
                        for (b, ex) in side.iter().enumerate() {
                            let yy = y + 21. + b as f32 * 20.;
                            let ink = rgb(MAX_MIN[b]);
                            values.push(ex.value);
                            if j == 0 {
                                graphs = graphs.child(
                                    at(9., yy, 40., 20.)
                                        .text_color(ink)
                                        .child(bold(["最大", "最小"][b])),
                                );
                            }
                            let names = ex.names.join("・");
                            let label = if ex.names.len() == 1
                                && names.chars().count() <= 15
                                && cell >= 176.
                            {
                                names
                            } else {
                                let ids = preview.single.signed_short.as_ref().unwrap();
                                if ex.names.len() == ids.len() {
                                    "全組合せ".into()
                                } else {
                                    ids.iter()
                                        .enumerate()
                                        .filter(|(_, idx)| {
                                            ex.names.contains(
                                                &preview.single.sources[**idx].name.as_str(),
                                            )
                                        })
                                        .map(|(n, _)| format!("S{}", n + 1))
                                        .collect::<Vec<_>>()
                                        .join("・")
                                }
                            };
                            graphs = graphs.child(
                                at(x, yy, cell, 20.)
                                    .flex()
                                    .items_center()
                                    .gap(px(4.))
                                    .text_size(px(if cell < 176. { 11. } else { 12. }))
                                    .child(
                                        bold(reading(ex.value * component.display_scale()))
                                            .text_color(ink),
                                    )
                                    .child(spacer())
                                    .child(div().truncate().child(label)),
                            );
                        }
                    }
                }
                Readout::Single(i, j) => {
                    values.push(*i);
                    values.extend(*j);
                    for (j, &value) in values.iter().enumerate() {
                        if values.len() == 2 {
                            heading = heading.child(["i端側", "j端側"][j])
                        }
                        let n = value * component.display_scale();
                        heading =
                            heading.child(bold(reading(n)).text_color(rgb(if n.abs() < 0.0005 {
                                c.ink
                            } else {
                                color(n)
                            })));
                    }
                }
            }
            graphs = graphs.child(heading).child(
                at(MARGIN, y + graph_top, width, step - graph_top - 3.)
                    .child(chart(&samples, &stops, x_mm, component, &values, c)),
            );
        }
        panel = panel.child(graphs).child(
            at(10., above + step * 3., f.inspector - 20., 24.)
                .flex()
                .items_center()
                .justify_between()
                .text_color(rgb(c.accent))
                .child("i端")
                .child(if self.compact {
                    "タップで断面力を読取り"
                } else {
                    "図上で読取り　Alt でスナップ解除"
                })
                .child("j端"),
        );
        panel = panel.child(
            at(10., above + 26. + step * 3., f.inspector - 20., 96.)
                .when(self.compact, |d| {
                    d.child(format!("{} 区間　L = {last:.1} mm", rows.len()))
                })
                .child(project.section_summary(m)),
        );
        if s.show_envelope()
            && let Ok(ids) = &preview.single.signed_short
        {
            let mut key = at(
                10.,
                above + 122. + step * 3.,
                f.inspector - 20.,
                ids.len() as f32 * 22.,
            )
            .flex()
            .flex_col();
            for (n, &index) in ids.iter().enumerate() {
                key = key.child(div().child(format!(
                    "S{}　{}",
                    n + 1,
                    preview.single.sources[index].name
                )));
            }
            panel = panel.child(key);
        }
        panel.into_any_element()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 共通カーソルは近い分割点へスナップし自由移動時は直近の材内も読める() {
        let stops = [0., 2400., 2460., 9000.].map(|mm| Station { mm, name: "" });
        let at = |x, free| read_position(&stops, x, 300., free);
        assert_eq!(at(-8., false), 0.);
        assert_eq!(at(79., false), 2400.);
        assert_eq!(at(81.9, false), 2460.);
        assert_eq!(at(79., true), 2370.);
        assert_eq!(at(145., false), 4350.);
        assert_eq!(at(303., true), 9000.);
    }

    #[test]
    fn 小数三桁でゼロに丸まる非零値は指数表示する() {
        assert_eq!(reading(-0.00002), "-2.00e-5");
        assert_eq!(reading(0.), "0.000");
        assert_eq!(reading(-0.), "0.000");
        assert_eq!(reading(3.85298), "3.853");
    }

    #[test]
    fn 局所軸ごとに曲げとせん断を対にし軸力は下段に保つ() {
        assert_eq!(components(false).map(|c| c.label()), ["Mz", "Qy", "N"]);
        assert_eq!(components(true).map(|c| c.label()), ["My", "Qz", "N"]);
    }
}
