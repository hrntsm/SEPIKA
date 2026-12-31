use super::seismic::{cells, kn, numeric};
use super::*;
use sepika_app::{
    app::frame_review::{PreparedWeights, WeightReceiver, WeightSource},
    ids::WallPlateId,
    model::SupportMemberId,
};
use std::collections::HashMap;

#[derive(Clone, Copy, PartialEq)]
pub(in crate::ui) enum WeightView {
    Floors,
    Floor,
    Member,
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Target {
    Support(SupportMemberId),
    Wall(WallPlateId),
}

fn target(source: WeightSource) -> Option<Target> {
    use WeightSource::*;
    match source {
        Member(id)
        | Upstand(id)
        | Damper(id)
        | Secondary(WeightReceiver::Member(id))
        | Slab(WeightReceiver::Member(id))
        | Gravity {
            receiver: WeightReceiver::Member(id),
            ..
        } => Some(Target::Support(SupportMemberId::Primary(id))),
        FullHeightWall(id) => Some(Target::Support(SupportMemberId::Secondary(id))),
        Wall(id) => Some(Target::Wall(id)),
        _ => None,
    }
}

pub(super) struct Index {
    pub view: WeightView,
    members: HashMap<Target, usize>,
    rows: HashMap<usize, Vec<(usize, usize)>>,
}

impl Index {
    pub fn new(p: &Project) -> Self {
        let mut members = HashMap::new();
        for (i, m) in p.members.iter().enumerate() {
            if let Some(id) = m.support {
                members.insert(Target::Support(id), i);
            }
            if let Some(id) = m.wall {
                members.insert(Target::Wall(id), i);
            }
        }
        let mut rows = HashMap::<_, Vec<_>>::new();
        if let Some(data) = data(p) {
            for (level, floor) in data.floors.iter().enumerate().rev() {
                for (row, &(origin, _)) in floor.entries.iter().enumerate() {
                    if let Some(i) = target(origin).and_then(|key| members.get(&key)) {
                        rows.entry(*i).or_default().push((level, row));
                    }
                }
            }
        }
        Self {
            view: WeightView::Floors,
            members,
            rows,
        }
    }

    fn selected(&self, s: &State) -> &[(usize, usize)] {
        s.selected
            .and_then(|i| self.rows.get(&i))
            .map(Vec::as_slice)
            .unwrap_or_default()
    }
}

fn data(p: &Project) -> Option<&PreparedWeights> {
    p.review.as_ref()?.weights.as_ref()?.as_ref().ok()
}

fn label(source: WeightSource, weights: &PreparedWeights) -> (String, String) {
    use WeightSource::*;
    let receiver = |to| match to {
        WeightReceiver::Member(id) => format!("部材 #{}", id.0),
        WeightReceiver::Node(id) => format!("節点 {}", id.0),
    };
    match source {
        Member(id) => (
            "部材自重・付加".into(),
            receiver(WeightReceiver::Member(id)),
        ),
        Upstand(id) => ("梁の嵩上げ".into(), receiver(WeightReceiver::Member(id))),
        Damper(id) => ("ダンパー".into(), receiver(WeightReceiver::Member(id))),
        Added(id) => ("節点付加".into(), receiver(WeightReceiver::Node(id))),
        Wall(id) => ("壁版の階帯".into(), format!("壁版 {}", id.0)),
        FullHeightWall(id) => ("階高全体の壁".into(), format!("小梁 {}", id.0)),
        Slab(to) => ("床板自重 →".into(), receiver(to)),
        Secondary(to) => ("二次部材 →".into(), receiver(to)),
        Gravity {
            case,
            manual,
            receiver: to,
        } => {
            let name = weights
                .cases
                .get(&case)
                .filter(|s| !s.is_empty())
                .cloned()
                .unwrap_or_else(|| format!("ケース {}", case.0));
            (
                format!("{} {name} →", if manual { "手入力" } else { "自動" }),
                receiver(to),
            )
        }
        RemainingDead(id) => ("DL残分 →".into(), receiver(WeightReceiver::Node(id))),
    }
}

impl Controls<'_, '_> {
    pub(super) fn weight_rows(
        &self,
        result: &Result<PreparedWeights, String>,
        index: &Index,
        h: f32,
    ) -> Div {
        let compact = self.compact;
        let button = |label, cmd, on| self.panel_button(label, Action::Review(cmd), on);
        let mut top = row()
            .when(compact, |d| d.flex_wrap())
            .when(!compact, |d| d.h(px(30.)))
            .child(button("診断へ", Cmd::Seismic(None), false))
            .child(button(
                "階重量・地震力",
                Cmd::Seismic(Some(SeismicDir::X)),
                false,
            ));
        let area = div().text_size(px(12.));
        let data = match result {
            Ok(v) => v,
            Err(reason) => {
                return area
                    .child(top)
                    .child(bold("重量内訳　未算定").text_color(rgb(HOT)))
                    .child(reason.clone());
            }
        };
        let view = index.view;
        for (text, mode) in [
            ("全階", WeightView::Floors),
            ("この階", WeightView::Floor),
            ("選択材", WeightView::Member),
        ] {
            top = top.child(button(text, Cmd::Weights(mode), view == mode));
        }
        let level = self.s.level;
        let current = data.floors.get(level);
        let c = self.c;
        let owner = self.cx.entity();
        let height = px(if compact {
            (h - 230.).max(170.)
        } else {
            (h - 79.).max(26.)
        });
        if view == WeightView::Floors {
            let headers = [
                "階",
                "指定",
                "自動地震用重量",
                "採用地震用重量",
                "物理質量相当重量",
                "物理質量 (t)",
            ];
            let hint = "階を選ぶと伏図と内訳を表示します。物理質量は要素質量の控除前で、直接指定の影響を受けません。";
            let list =
                gpui::uniform_list("weight-floors", data.floors.len(), move |range, _, cx| {
                    let s = &owner.read(cx).state;
                    range
                        .filter_map(|row| {
                            let floors = &self::data(&s.project)?.floors;
                            let i = floors.len().checked_sub(row + 1)?;
                            let floor = &floors[i];
                            let w = floor.automatic;
                            let o = owner.clone();
                            let values = [
                                floor.name.clone(),
                                if floor.override_n.is_some() {
                                    "手"
                                } else {
                                    "自動"
                                }
                                .into(),
                                kn(w.design_n),
                                kn(floor.override_n.unwrap_or(w.design_n)),
                                kn(w.physical_n),
                                numeric(w.mass_t()),
                            ];
                            Some(
                                if compact {
                                    let [name, mode, auto, adopted, weight, mass] = values;
                                    div()
                                        .w_full()
                                        .h(px(78.))
                                        .p(px(6.))
                                        .border_b_1()
                                        .border_color(rgb(c.line))
                                        .child(bold(format!("{name}　{mode}　採用 {adopted} kN")))
                                        .child(format!("自動地震用重量　{auto} kN"))
                                        .child(format!("物理質量　{mass} t　相当重量 {weight} kN"))
                                } else {
                                    cells(values)
                                }
                                .cursor_pointer()
                                .when(s.level == i, |d| d.bg(rgb(c.mint)))
                                .hover(move |d| d.bg(rgb(c.mint)))
                                .on_mouse_down(
                                    MouseButton::Left,
                                    move |_, _, cx| {
                                        o.update(cx, |sh, cx| {
                                            if let Some(index) = &mut sh.review.weights {
                                                index.view = WeightView::Floor;
                                            }
                                            sh.view_seismic_floor(i, cx);
                                        });
                                    },
                                ),
                            )
                        })
                        .collect()
                });
            return area
                .child(top.child("重量は kN　手＝階重量の直接指定"))
                .child(div().min_h(px(22.)).text_color(rgb(c.bar)).child(hint))
                .when(!compact, |d| {
                    d.child(cells(headers.map(String::from)).bg(rgb(c.rail)))
                })
                .child(list.w_full().h(height));
        }
        let count = if view == WeightView::Floor {
            let Some(floor) = current else {
                return area.child(top).child("「全階」で階を選択してください");
            };
            let w = floor.automatic;
            top = top.child(format!(
                "{}　自動 {} kN　採用 {}{} kN　物理質量 {} t",
                floor.name,
                kn(w.design_n),
                if floor.override_n.is_some() {
                    "手 "
                } else {
                    ""
                },
                kn(floor.override_n.unwrap_or(w.design_n)),
                numeric(w.mass_t())
            ));
            floor.entries.len()
        } else {
            let Some(m) = self.s.selected.and_then(|i| self.s.project.members.get(i)) else {
                return area.child(top).child("図から部材を選択してください");
            };
            top = top.child(format!("{} {}　全階の自重と受けた荷重", m.kind, m.key));
            index.selected(self.s).len()
        };
        if count == 0 {
            return area.child(top).child(
                "該当する重量記録がありません。床板・二次部材の伝達分は受け先で確認してください。",
            );
        }
        area.child(top)
            .child(div().min_h(px(22.)).text_color(rgb(c.bar)).child(
                "→ は荷重の受け先　DL残分は仕上げ・配分差等　部材行を選ぶと図上で選択　重量は kN",
            ))
            .when(!compact, |d| {
                d.child(
                    cells(
                        [
                            "階",
                            "内訳",
                            "対象・受け先",
                            "自動地震用重量",
                            "物理質量相当重量",
                            "物理質量 (t)",
                        ]
                        .map(String::from),
                    )
                    .bg(rgb(c.rail)),
                )
            })
            .child(
                gpui::uniform_list("weight-details", count, move |range, _, cx| {
                    let shell = owner.read(cx);
                    let s = &shell.state;
                    let p = &s.project;
                    range
                        .filter_map(|r| {
                            let index = shell.review.weights.as_ref()?;
                            let weights = self::data(p)?;
                            let (i, j) = if view == WeightView::Floor {
                                (level, r)
                            } else {
                                *index.selected(s).get(r)?
                            };
                            let floor = weights.floors.get(i)?;
                            let &(origin, w) = floor.entries.get(j)?;
                            let (kind, mut name) = label(origin, weights);
                            let member = target(origin)
                                .and_then(|key| index.members.get(&key))
                                .copied();
                            if let Some(m) = member.and_then(|k| p.members.get(k)) {
                                name = format!("{} {}", p.member_label(m), m.key);
                            }
                            let o = owner.clone();
                            Some(
                                if compact {
                                    div()
                                        .w_full()
                                        .h(px(92.))
                                        .p(px(5.))
                                        .border_b_1()
                                        .border_color(rgb(c.line))
                                        .child(bold(format!("{}　{kind}", floor.name)).truncate())
                                        .child(div().truncate().child(name))
                                        .child(format!("自動地震用重量　{} kN", kn(w.design_n)))
                                        .child(format!(
                                            "物理質量　{} t　相当重量 {} kN",
                                            numeric(w.mass_t()),
                                            kn(w.physical_n)
                                        ))
                                } else {
                                    cells([
                                        floor.name.clone(),
                                        kind,
                                        name,
                                        kn(w.design_n),
                                        kn(w.physical_n),
                                        numeric(w.mass_t()),
                                    ])
                                }
                                .when_some(member, move |d, k| {
                                    d.cursor_pointer()
                                        .when(
                                            if view == WeightView::Floor {
                                                s.selected == Some(k)
                                            } else {
                                                s.level == i
                                            },
                                            |d| d.bg(rgb(c.mint)),
                                        )
                                        .hover(move |d| d.bg(rgb(c.mint)))
                                        .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                            o.update(cx, |sh, cx| {
                                                sh.choose(k, Selection::Replace, cx);
                                                if sh.state.level != i {
                                                    sh.view_seismic_floor(i, cx);
                                                }
                                            });
                                        })
                                }),
                            )
                        })
                        .collect()
                })
                .w_full()
                .h(height),
            )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 準備済みの架構を再確認しても柱の上下二階分を同じ入力材から追える() {
        let mut s = State::default();
        let p = &mut s.project;
        let initial = p.session.frame_review_task(None, 1., true)()
            .weights
            .unwrap()
            .unwrap();
        p.session.run_preparation();
        let saved = p.model().seismic_weight_generation.clone();
        assert!(saved.is_some());
        p.review = Some(p.session.frame_review_task(None, 1., true)());
        assert_eq!(p.model().seismic_weight_generation, saved);
        assert_eq!(initial.floors, data(p).unwrap().floors);
        let index = Index::new(p);
        let i = p.members.iter().position(|m| m.kind == "柱").unwrap();
        s.selected = Some(i);
        let ids = index
            .selected(&s)
            .iter()
            .filter_map(|&(level, row)| {
                let (origin, w) = initial.floors[level].entries[row];
                assert_eq!(index.members[&target(origin).unwrap()], i);
                matches!(origin, WeightSource::Member(_)).then_some((level, w))
            })
            .collect::<Vec<_>>();
        assert_eq!(ids.len(), 2);
        assert_eq!(ids[0].0, ids[1].0 + 1);
        assert_eq!(ids[0].1, ids[1].1);
        assert!(ids[0].1.design_n > ids[0].1.physical_n);
    }
}
