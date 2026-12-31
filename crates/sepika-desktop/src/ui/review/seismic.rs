use super::*;
use sepika_app::{
    analysis::{AiMode, SoilClass},
    app::frame_review::{PreparedSeismic, SeismicFloor},
    model::StoryLevelKind,
    units::to_display::force_kn,
};

#[derive(Default, Clone, Copy, PartialEq)]
pub(in crate::ui) enum Page {
    #[default]
    Layers,
    Destinations,
    Compare,
    Response,
}

pub(super) struct Before {
    summary: String,
    rows: Vec<(sepika_app::ids::StoryId, [String; 3])>,
}

fn forces(data: &PreparedSeismic, i: usize) -> [String; 3] {
    let r = &data.table.rows[i];
    let prefix = if matches!(r.level_kind, StoryLevelKind::Normal) {
        ""
    } else {
        "K "
    };
    [format!("{prefix}{}", numeric(r.ci)), kn(r.qi), kn(r.pi)]
}

impl Before {
    pub(super) fn new(data: &PreparedSeismic) -> Self {
        Self {
            summary: summary(data),
            rows: data
                .floors
                .iter()
                .enumerate()
                .map(|(i, f)| (f.top, forces(data, i)))
                .collect(),
        }
    }

    pub(super) fn matches(&self, data: &PreparedSeismic) -> bool {
        self.rows
            .iter()
            .map(|(id, _)| *id)
            .eq(data.floors.iter().map(|f| f.top))
    }

    pub(super) fn values(&self, data: &PreparedSeismic, i: usize) -> [String; 8] {
        let [ci, qi, pi] = forces(data, i);
        let [old_ci, old_qi, old_pi] = self.rows[i].1.clone();
        [
            data.table.rows[i].name.clone(),
            data.floors[i].name.clone(),
            old_ci,
            ci,
            old_qi,
            qi,
            old_pi,
            pi,
        ]
    }
}

pub(super) fn numeric(v: f64) -> String {
    if v != 0. && (v.abs() < 0.0005 || v.abs() >= 1e6) {
        format!("{v:.2e}")
    } else {
        format!("{v:.3}")
    }
}

pub(super) fn kn(n: f64) -> String {
    numeric(force_kn(n))
}

pub(super) fn cells<const N: usize>(items: [String; N]) -> Div {
    row()
        .w_full()
        .h(px(25.))
        .children(items.into_iter().enumerate().map(|(i, item)| {
            div()
                .flex_1()
                .min_w_0()
                .truncate()
                .when(i > 1, |d| d.text_right())
                .child(item)
        }))
}

pub(super) fn values(data: &PreparedSeismic, i: usize, dir: SeismicDir) -> [String; 11] {
    let floor = &data.floors[i];
    let r = &data.table.rows[i];
    let [ci, qi, pi] = forces(data, i);
    let normal = matches!(r.level_kind, StoryLevelKind::Normal);
    let axis = usize::from(dir == SeismicDir::Y);
    let factor = |v| if normal { numeric(v) } else { "—".into() };
    [
        r.name.clone(),
        floor.name.clone(),
        floor
            .calculated_weight_n
            .map(kn)
            .unwrap_or_else(|| "—".into()),
        format!("{}{}", if floor.manual { "手 " } else { "" }, kn(r.weight)),
        kn(r.cumulative_weight),
        factor(r.alpha),
        factor(r.ai),
        ci,
        qi,
        pi,
        floor.resultants[axis]
            .as_ref()
            .map(|v| numeric(v.transverse_coordinate_m))
            .unwrap_or_else(|_| "未算定".into()),
    ]
}

pub(in crate::ui) fn report(data: &PreparedSeismic, level: usize, dir: SeismicDir) -> String {
    let axis = if dir == SeismicDir::X { "X" } else { "Y" };
    let mut text = format!("{axis}方向　{}", summary(data));
    if let Some(i) = data.floors.iter().position(|f| f.top.index() == level) {
        let [story, floor, auto, weight, total, alpha, ai, ci, qi, pi, _] = values(data, i, dir);
        text.push_str(&format!("\n{story}　{floor}　重量（kN） 自動 {auto} ／ 採用 {weight} ／ 累積 {total}\nα {alpha}　Ai {ai}　Ci / K {ci}　Qi {qi} kN　Pi {pi} kN"));
    }
    text
}

pub(super) fn summary(data: &PreparedSeismic) -> String {
    let t = &data.table;
    let mode = match t.t_mode {
        AiMode::Approx => "略算",
        AiMode::SemiPrecise => "精算",
    };
    let soil = match t.soil {
        SoilClass::I => "第1種",
        SoilClass::II => "第2種",
        SoilClass::III => "第3種",
    };
    format!(
        "{mode} T {:.3} s　{soil}地盤 Tc {:.3} s　Rt {:.3}　Z {}　C0 {}　基部 Q1 {} kN",
        t.t,
        t.tc,
        t.rt,
        t.z,
        t.c0,
        kn(t.base_shear)
    )
}

impl Controls<'_, '_> {
    pub(super) fn seismic_rows(
        &self,
        data: &Result<PreparedSeismic, String>,
        dir: SeismicDir,
        panel: &Panel,
        h: f32,
    ) -> Div {
        let page = panel.page;
        let button = |label, cmd, on| self.button(label, Action::Review(cmd), on);
        let mut top = row()
            .h(px(30.))
            .child(button("診断へ", Cmd::Seismic(None), false))
            .child(button("地震力条件", Cmd::Conditions, false))
            .child(button("重量内訳", Cmd::Weights(WeightView::Floors), false));
        let mut area = div().text_size(px(12.));
        let data = match data {
            Ok(v) => v,
            Err(reason) => {
                return area
                    .child(top)
                    .child(bold("標準 EX・EY　未算定").text_color(rgb(HOT)))
                    .child(reason.clone());
            }
        };
        let current = data
            .floors
            .iter()
            .position(|f| f.top.index() == self.s.level);
        for (label, axis) in [("EX", SeismicDir::X), ("EY", SeismicDir::Y)] {
            top = top.child(button(label, Cmd::Seismic(Some(axis)), dir == axis));
        }
        top = top
            .child(button(
                "各層",
                Cmd::Page(Page::Layers),
                page == Page::Layers,
            ))
            .child(button(
                "載荷節点",
                Cmd::Page(Page::Destinations),
                page == Page::Destinations,
            ))
            .when(panel.before.is_some(), |d| {
                d.child(button(
                    "変更前後",
                    Cmd::Page(Page::Compare),
                    page == Page::Compare,
                ))
            });
        top = top.child(button("層応答", Cmd::Response, page == Page::Response));
        if page == Page::Response {
            return self.response_rows(area.child(top), data, dir, current, h);
        }
        let before = panel.before.as_ref().filter(|_| page == Page::Compare);
        if let Some(old) = before {
            top = top.child("Qi・Pi は kN　K は地下の水平震度");
            area = area
                .child(top)
                .child(div().h(px(22.)).child(format!("変更前　{}", old.summary)));
            top = div()
                .h(px(22.))
                .text_color(rgb(self.c.bar))
                .child(format!("変更後　{}", summary(data)));
        } else {
            area = area.child(top);
            top = div()
                .h(px(22.))
                .text_color(rgb(self.c.bar))
                .child(summary(data));
        }
        area = area.child(top);
        let coord = if dir == SeismicDir::X { "Y" } else { "X" };
        if page == Page::Destinations {
            let Some(i) = current else {
                return area.child("「各層」で載荷床を選択してください");
            };
            return self.destinations(area, &data.floors[i], data.table.rows[i].pi, dir, h - 22.);
        }
        let headers = [
            "層",
            "上端床",
            "自動 Wi",
            "採用 Wi",
            "ΣWj",
            "αi",
            "Ai",
            "Ci / K",
            "Qi",
            "Pi",
            if dir == SeismicDir::X {
                "合力 Y (m)"
            } else {
                "合力 X (m)"
            },
        ];
        let c = self.c;
        let owner = self.cx.entity();
        let hint = format!(
            "行を選んで載荷床の伏図へ　重量・力は kN　手＝手入力　K＝地下の水平震度　合力 {coord} は当該層以上の作用位置"
        );
        let compare = before.is_some();
        if compare {
            area = area.child(
                cells(
                    [
                        "層",
                        "上端床",
                        "前 Ci / K",
                        "後 Ci / K",
                        "前 Qi",
                        "後 Qi",
                        "前 Pi",
                        "後 Pi",
                    ]
                    .map(String::from),
                )
                .bg(rgb(c.rail)),
            );
        } else {
            area = area
                .child(div().h(px(22.)).text_color(rgb(c.bar)).child(hint))
                .child(cells(headers.map(String::from)).bg(rgb(c.rail)));
        }
        area.child(
            gpui::uniform_list("ai-layers", data.floors.len(), move |range, _, cx| {
                let shell = owner.read(cx);
                let s = &shell.state;
                range
                    .filter_map(|index| {
                        let report = s.project.review.as_ref()?;
                        let data = report.seismic.as_ref()?.as_ref().ok()?;
                        let i = data.floors.len().checked_sub(index + 1)?;
                        let level = data.floors[i].top.index();
                        let o = owner.clone();
                        let row = if compare {
                            cells(shell.review.before.as_ref()?.values(data, i))
                        } else {
                            cells(values(data, i, dir))
                        };
                        Some(
                            row.cursor_pointer()
                                .when(s.level == level, |d| {
                                    d.bg(rgb(c.mint)).font_weight(gpui::FontWeight::SEMIBOLD)
                                })
                                .hover(move |d| d.bg(rgb(c.mint)))
                                .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                    o.update(cx, |sh, cx| {
                                        sh.view_seismic_floor(level, cx);
                                    })
                                }),
                        )
                    })
                    .collect()
            })
            .w_full()
            .h(px((h - 101.).max(26.))),
        )
    }

    fn destinations(
        &self,
        area: Div,
        floor: &SeismicFloor,
        pi_n: f64,
        dir: SeismicDir,
        h: f32,
    ) -> Div {
        let axis = usize::from(dir == SeismicDir::Y);
        let coord = if axis == 0 { "Y" } else { "X" };
        let result = match &floor.resultants[axis] {
            Ok(r) => format!(
                "層せん断力の合力 {} kN　{coord} = {} m",
                numeric(r.total_force_kn),
                numeric(r.transverse_coordinate_m)
            ),
            Err(reason) => format!("合力位置は未算定　{reason}"),
        };
        let owner = self.cx.entity();
        let level = floor.top;
        area.child(div().min_h(px(23.)).child(format!(
            "{}　E{dir:?}　水平外力 Pi {} kN　{} 節点　{result}",
            floor.name,
            kn(pi_n),
            floor.loads_n.len()
        )))
        .child(
            cells(
                [
                    "載荷節点",
                    "種別",
                    "X (mm)",
                    "Y (mm)",
                    "Z (mm)",
                    "負担 (kN)",
                ]
                .map(String::from),
            )
            .bg(rgb(self.c.rail)),
        )
        .child(
            gpui::uniform_list(
                ("ai-nodes", level.index()),
                floor.loads_n.len(),
                move |range, _, cx| {
                    let s = &owner.read(cx).state;
                    let project = &s.project;
                    let Some(frame) = project.prepared() else {
                        return vec![];
                    };
                    let Some(floor) = project.seismic_floor(level.index()) else {
                        return vec![];
                    };
                    range
                        .filter_map(|i| {
                            let &(node, n) = floor.loads_n.get(i)?;
                            let [x, y, z] = frame.nodes_mm.get(node.index())?.map(numeric);
                            let master = frame
                                .diaphragms
                                .iter()
                                .any(|d| d.story == level && d.master == node);
                            Some(cells([
                                format!("#{}", node.0),
                                if master { "剛床代表" } else { "節点" }.into(),
                                x,
                                y,
                                z,
                                kn(n),
                            ]))
                        })
                        .collect()
                },
            )
            .w_full()
            .h(px((h - 80.).max(26.))),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_app::{edit::SetStoryLevelKind, ids::StoryId};

    #[test]
    fn 地下の水平震度と一般層の係数を区別し合力の座標を方向別に示す() {
        let mut project = Project::example();
        project
            .commit(
                vec![Box::new(SetStoryLevelKind {
                    story: StoryId(1),
                    level_kind: StoryLevelKind::Basement { depth_mm: 2000. },
                })],
                "地下",
            )
            .unwrap();
        let review = project.session.frame_review_task(None, 1., true)();
        let data = review.seismic.unwrap().unwrap();
        let x = values(&data, 0, SeismicDir::X);
        assert_eq!(&x[0..2], ["1階", "2階"]);
        assert_eq!(&x[5..8], ["—", "—", "K 0.095"]);
        assert_eq!(x[10], "6.000");
        assert_eq!(values(&data, 0, SeismicDir::Y)[10], "10.500");
        let upper = values(&data, 1, SeismicDir::X);
        assert_eq!(&upper[5..8], ["1.000", "1.000", "0.200"]);
    }
}
