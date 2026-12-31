use super::*;
use seismic::{kn, numeric};
use sepika_app::app::frame_review::{LayerResponse, PreparedSeismic, PreparedTarget, drift_target};

pub(super) fn angle_text(angle: f64) -> String {
    if angle == 0. {
        "0".into()
    } else if angle.recip() >= 1e6 || angle >= 1. {
        format!("{angle:.3e}")
    } else {
        format!("1/{:.1}", angle.recip())
    }
}

fn maxima(rows: &[LayerResponse]) -> [f64; 3] {
    let mut max = [0.0_f64; 3];
    for r in rows {
        max[0] = max[0].max(r.shear_n.abs());
        if let Ok(Some(d)) = &r.record.drift {
            max[1] = max[1].max(d.member.drift);
            max[2] = max[2].max(d.angle);
        }
    }
    max
}

fn cell(label: impl Into<gpui::SharedString>) -> Div {
    div()
        .flex_1()
        .min_w_0()
        .truncate()
        .text_right()
        .child(label.into())
}

fn bar(label: String, value: f64, max: f64, color: u32) -> Div {
    let ratio = if max > 0. { value.abs() / max } else { 0. };
    cell(label).child(
        div().w_full().h(px(4.)).child(
            div()
                .w(gpui::relative(ratio as f32))
                .h_full()
                .bg(rgb(color)),
        ),
    )
}

pub(super) fn detail(layer: &str, r: &LayerResponse) -> Div {
    let text = match &r.record.drift {
        Ok(Some(d)) => {
            let [x, y] = d.member.pos;
            format!(
                "{}　上端 X {} / Y {} mm　層間変位 {} mm　層間変形角 {:.5e} rad",
                drift_target(r).unwrap().0,
                numeric(x),
                numeric(y),
                numeric(d.member.drift),
                d.angle
            )
        }
        Ok(None) => "層間変位の算定対象なし".into(),
        Err(reason) => format!("層間変位を算定できません　{reason}"),
    };
    div()
        .child(format!(
            "{}層せん断力 {} kN　{text}",
            if layer.is_empty() {
                String::new()
            } else {
                format!("{layer}　")
            },
            kn(r.shear_n)
        ))
        .when(!r.record.drift_separate_checks.is_empty(), |d| {
            d.child(div().text_color(rgb(HOT)).child(format!(
                "別途照査　{}",
                r.record.drift_separate_checks.join("／")
            )))
        })
}

fn response_row(
    r: &LayerResponse,
    name: Option<String>,
    data: &PreparedSeismic,
    i: usize,
    max: [f64; 3],
    c: Colors,
) -> Div {
    let layer = &data.table.rows[i];
    let mut line = row()
        .w_full()
        .h(px(31.))
        .child(cell(layer.name.clone()).text_left())
        .child(cell(data.floors[i].name.clone()).text_left())
        .child(cell(numeric(r.record.height_mm)))
        .child(cell(kn(layer.qi)))
        .child(cell(kn(layer.pi)))
        .child(bar(kn(r.shear_n), r.shear_n, max[0], c.bar));
    match &r.record.drift {
        Ok(Some(d)) => {
            line = line
                .child(bar(numeric(d.member.drift), d.member.drift, max[1], c.beam))
                .child(bar(angle_text(d.angle), d.angle, max[2], c.accent));
        }
        _ => line = line.child(cell("—")).child(cell("—")),
    }
    let label = if !r.record.drift_separate_checks.is_empty() {
        cell("別途照査").text_color(rgb(HOT))
    } else if let Some(name) = name {
        cell(name)
    } else if r.record.drift.is_err() {
        cell("算定不能").text_color(rgb(HOT))
    } else {
        cell("対象なし")
    };
    line.child(label)
}

impl Shell {
    pub(super) fn show_drift_target(
        &mut self,
        level: usize,
        target: Option<PreparedTarget>,
        cx: &mut Context<Self>,
    ) {
        if let Some(target) = target
            && let Some(i) = self
                .state
                .project
                .members
                .iter()
                .position(|m| match target {
                    PreparedTarget::Member(id) | PreparedTarget::Segment(id, _) => {
                        m.element == Some(id.index())
                    }
                    PreparedTarget::Wall(id) => m.wall == Some(id),
                })
        {
            self.choose(i, Selection::Replace, cx);
        }
        self.view_seismic_floor(level, cx);
    }
}

impl Controls<'_, '_> {
    pub(super) fn response_rows(
        &self,
        mut area: Div,
        data: &PreparedSeismic,
        dir: SeismicDir,
        current: Option<usize>,
        h: f32,
    ) -> Div {
        let rows = match data.response(dir) {
            Some(Ok(rows)) => rows,
            Some(Err(reason)) => {
                return area
                    .child(bold("層応答　未算定").text_color(rgb(HOT)))
                    .child(reason.to_owned());
            }
            None => return area.child("層応答　未計算"),
        };
        let max = maxima(rows);
        let c = self.c;
        let owner = self.cx.entity();
        area = area.child("標準地震力と線形解析結果　棒の長さは各列の絶対値の最大を基準に表示　行を選んで最大層間変位の位置へ");
        if let Some(i) = current {
            area = area.child(detail(&data.table.rows[i].name, &rows[i]));
        }
        let titles = [
            "層",
            "上端床",
            "階高 mm",
            "設計 Qi kN",
            "床外力 Pi kN",
            "層せん断力 kN",
            "層間変位 mm",
            "層間変形角",
            "最大位置",
        ];
        area.child(seismic::cells(titles.map(String::from)).bg(rgb(c.rail)))
            .child(
                gpui::uniform_list("story-response", rows.len(), move |range, _, cx| {
                    let shell = owner.read(cx);
                    let s = &shell.state;
                    range
                        .filter_map(|index| {
                            let data =
                                s.project.review.as_ref()?.seismic.as_ref()?.as_ref().ok()?;
                            let i = data.floors.len().checked_sub(index + 1)?;
                            let r = data.response(dir)?.ok()?.get(i)?;
                            let level = data.floors[i].top.index();
                            let (name, target) = drift_target(r).unzip();
                            let o = owner.clone();
                            Some(
                                response_row(r, name, data, i, max, c)
                                    .cursor_pointer()
                                    .when(s.level == level, |d| {
                                        d.bg(rgb(c.mint)).font_weight(gpui::FontWeight::SEMIBOLD)
                                    })
                                    .hover(move |d| d.bg(rgb(c.mint)))
                                    .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                        o.update(cx, |sh, cx| {
                                            sh.show_drift_target(level, target, cx)
                                        });
                                    }),
                            )
                        })
                        .collect()
                })
                .w_full()
                .h(px((h - 100.).max(31.))),
            )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 変形角はゼロと微小値を区別して逆数で示す() {
        assert_eq!(angle_text(0.), "0");
        assert_eq!(angle_text(0.005), "1/200.0");
        assert_eq!(angle_text(1e-8), "1.000e-8");
    }
}
