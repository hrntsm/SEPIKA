use super::*;
use crate::ui::section_figure::figure;
use sections::{Field, Form, HOOPS, Kind, PAGE, Pick};
use sepika_app::{
    catalog::{self, CatalogShape},
    model::{PropertyBasis, Section, SectionShape, StandardRebar},
};

impl Editor {
    fn open_library(&mut self, s: &State, command: &mut String, change: bool) -> Result<()> {
        ensure!(
            self.library.is_none() && self.draft.ops.is_empty(),
            "現在の変更案を確定または取り消してください"
        );
        let usage = self.usage(s);
        let mut f = if change {
            Form::change(s)?
        } else {
            Form::new(s, usage)
        };
        if change && self.tool == Some(Tool::Resize) && self.mode == 0 {
            f.story_only = false;
        }
        let suspended = self
            .tool
            .is_some()
            .then(|| (Box::new(std::mem::take(self)), std::mem::take(command)));
        *command = f.field(f.focus).to_owned();
        *self = Self {
            tool: Some(Tool::Sections),
            library: Some(f),
            suspended,
            ..Self::default()
        };
        Ok(())
    }
    fn close_library(&mut self, command: &mut String, added: Option<SectionId>) {
        let back = self.suspended.take();
        *self = Self::default();
        command.clear();
        if let Some((prior, input)) = back {
            *self = *prior;
            *command = input;
            if let Some(id) = added {
                self.section = Some(id);
            }
        }
    }
}
impl Shell {
    pub(super) fn section_action(&mut self, pick: Pick) -> Result<String> {
        match pick {
            Pick::Add | Pick::Change => {
                self.editor
                    .open_library(&self.state, &mut self.command, pick == Pick::Change)?;
                self.state.inspect = true;
                self.state.detail = false;
                self.state.stage = 0;
                self.state.expanded = false;
                self.state.dock = Dock::Command;
                if self.state.layer == Layer::Prepared {
                    self.state.layer = Layer::Input;
                }
                self.state.commit_pick();
                self.sheets.clear();
                Ok("断面を入力し、変更内容を確認してください".into())
            }
            Pick::Back => {
                if self
                    .editor
                    .library
                    .as_ref()
                    .is_some_and(|f| f.check(&self.state).is_err())
                {
                    self.editor.suspended = None;
                }
                self.editor.close_library(&mut self.command, None);
                if self.editor.tool.is_none() {
                    self.state.dock = Dock::Sections;
                }
                Ok("断面の入力を取り消しました".into())
            }
            _ => {
                self.editor.reset_draft();
                self.editor
                    .library
                    .as_mut()
                    .ok_or_else(|| anyhow!("断面編集を開き直してください"))?
                    .pick(&self.state, pick, &mut self.command)?;
                Ok("入力欄を選んで入力してください".into())
            }
        }
    }
    pub(super) fn submit_section(&mut self) -> Result<String> {
        let f = self
            .editor
            .library
            .as_mut()
            .ok_or_else(|| anyhow!("断面編集を開き直してください"))?;
        if self.editor.draft.ops.is_empty() {
            let d = f.prepare(&self.state, &self.command)?;
            let message = format!("{}　内容を確認して確定してください", d.text);
            self.editor.draft = d;
            self.sheets.clear();
            return Ok(message);
        }
        f.check(&self.state)?;
        let id = f
            .preview
            .take()
            .ok_or_else(|| anyhow!("変更を確認してください"))?
            .id;
        let add = f.source.is_none();
        let mut d = std::mem::take(&mut self.editor.draft);
        if add {
            d.select.extend(
                self.state
                    .selection
                    .iter()
                    .map(|&i| self.state.project.members[i].key.clone()),
            );
        }
        self.state.project.commit(
            d.ops,
            if add {
                "断面登録"
            } else {
                "断面詳細変更"
            },
        )?;
        self.refresh_after_edit(&d.select);
        if !add {
            self.editor.suspended = None;
        }
        self.editor
            .close_library(&mut self.command, add.then_some(id));
        if self.editor.tool.is_none() {
            self.state.dock = Dock::Sections;
        }
        Ok(format!("{} を確定しました", d.text))
    }
}

fn properties(sec: &Section) -> Div {
    use PropertyBasis::*;
    let b = &sec.property_basis;
    let mut block = div()
        .text_size(px(12.))
        .child(bold(sec.shape.as_ref().map_or_else(
            || format!("{} × {} mm", sec.depth, sec.width),
            SectionShape::dimension_label,
        )));
    for (name, v, basis) in [
        ("A", sec.area, b.area),
        ("Asy", sec.as_y, b.as_y),
        ("Asz", sec.as_z, b.as_z),
        ("Iy", sec.iy, b.iy),
        ("Iz", sec.iz, b.iz),
        ("J", sec.j, b.j),
    ] {
        let unit = if name.starts_with('A') {
            "mm²"
        } else {
            "mm⁴"
        };
        let value = match basis {
            PendingShape => "算定待ち".into(),
            Supplied => format!("{v:.3} {unit}　表値・指定"),
            Shape => format!("{v:.3} {unit}　形状"),
        };
        block = block.child(row().justify_between().child(name).child(value));
    }
    block
}
impl Controls<'_, '_> {
    pub(super) fn section_fields(&self, f: &Form, input: &str) -> Div {
        use FrameSectionUse as U;
        let button = |text: String, p, on| {
            self.panel_button(text, Action::Build(Command::Library(p)), on)
                .px(px(5.))
                .min_h(px(26.))
        };
        let group = || row().flex_wrap().gap(px(3.));
        let val = |field| {
            if f.focus == field {
                input
            } else {
                f.field(field)
            }
        };
        let field = |name: &str, i| {
            button(
                format!("{}　{}", name, val(i)),
                Pick::Focus(i),
                f.focus == i,
            )
            .w_full()
            .justify_start()
        };
        let m = self.s.project.model();
        let old = f.source.and_then(|id| m.section(id));
        let mut panel = div()
            .flex()
            .flex_col()
            .gap(px(5.))
            .text_size(px(12.))
            .child(
                row()
                    .justify_between()
                    .child(bold(if old.is_some() {
                        "断面詳細変更"
                    } else {
                        "断面登録"
                    }))
                    .child(button(
                        if self.compact { "戻る" } else { "戻る Esc" }.into(),
                        Pick::Back,
                        false,
                    )),
            );
        if let Some(sec) = old {
            panel = panel.child(bold(format!("{}　{}", f.usage.label(), sec.display_name())));
            if let Some(i) = f.selected
                && editing::story_resize_member(self.s).is_some()
            {
                let floor = self.s.project.story(&self.s.project.members[i]);
                panel = panel.child(
                    group()
                        .child(button(
                            format!("{floor}のみ"),
                            Pick::Story(true),
                            f.story_only,
                        ))
                        .child(button(
                            "共有先すべて".into(),
                            Pick::Story(false),
                            !f.story_only,
                        )),
                );
            } else {
                panel = panel.child("共有先すべて");
            }
        } else {
            if f.locked_use {
                panel = panel.child(bold(f.usage.label()));
            } else {
                panel = panel.child(
                    group().children(
                        [U::Column, U::Girder, U::Brace, U::Beam, U::Post, U::Slab]
                            .map(|u| button(u.label().into(), Pick::Use(u), f.usage == u)),
                    ),
                );
            }
            panel = panel
                .child(bold("登録階"))
                .child(
                    group()
                        .child(button("共通".into(), Pick::Floor(None), f.floor.is_none()))
                        .children(m.stories.iter().enumerate().map(|(i, l)| {
                            button(l.name.clone(), Pick::Floor(Some(i)), f.floor == Some(i))
                        })),
                )
                .child(field("符号", Field::Mark));
        }
        let steel = old
            .and_then(|sec| sec.shape.as_ref())
            .map(SectionShape::is_steel);
        if f.usage != U::Slab && steel != Some(false) {
            panel = panel.child(bold("鋼材規格")).child(
                group().children(
                    CatalogShape::ALL
                        .map(|k| button(k.label().into(), Pick::Catalog(k), f.catalog == Some(k))),
                ),
            );
        }
        panel = panel.child(bold("寸法入力　mm")).child(
            group().children(
                Kind::choices(f.usage)
                    .into_iter()
                    .filter(|k| {
                        steel.is_none_or(|s| {
                            s != matches!(k, Kind::Beam | Kind::Column | Kind::Circle | Kind::Slab)
                        })
                    })
                    .map(|k| {
                        button(
                            k.label().into(),
                            Pick::Shape(k),
                            f.catalog.is_none() && f.kind == k,
                        )
                    }),
            ),
        );
        let shape =
            if let Some(shape) = f.catalog {
                let q = val(Field::Search);
                let matches = f.matches(q);
                let pages = matches.len().div_ceil(PAGE).max(1);
                let page = if q == f.query {
                    f.page.min(pages - 1)
                } else {
                    0
                };
                panel =
                    panel
                        .child(group().children(
                            catalog::families(shape).iter().enumerate().map(|(i, n)| {
                                button(n.to_string(), Pick::Family(i), f.family == i)
                            }),
                        ))
                        .child(field("検索", Field::Search))
                        .child(
                            row()
                                .justify_between()
                                .when(page > 0, |r| {
                                    r.child(button("前".into(), Pick::Page(page - 1), false))
                                })
                                .child(format!("{}件　{} / {pages}", matches.len(), page + 1))
                                .when(page + 1 < pages, |r| {
                                    r.child(button("次".into(), Pick::Page(page + 1), false))
                                }),
                        )
                        .children(matches.into_iter().skip(page * PAGE).take(PAGE).map(
                            |(i, n)| {
                                button(n.into(), Pick::Entry(i), q == f.query && f.entry == Some(i))
                                    .w_full()
                                    .justify_start()
                            },
                        ));
                if q == f.query {
                    f.catalog_section(SectionId(0)).ok().and_then(|v| v.shape)
                } else {
                    None
                }
            } else {
                if matches!(f.kind, Kind::Column | Kind::Beam) {
                    panel = panel.child("各段は外側から 4,2 のように入力");
                }
                if f.kind == Kind::Box {
                    panel = panel.child("角Rは必須。直角は 0 を明示");
                }
                for (i, &name) in f.kind.labels().iter().enumerate() {
                    let key = Field::Value(i);
                    panel = panel.child(field(name, key));
                    if key == f.focus {
                        match name {
                            "主筋径" | "あばら筋径" | "帯筋径" => {
                                panel = panel.child("呼び名を選択、または数値径を入力").child(
                                    group().children(StandardRebar::ALL.map(|bar| {
                                        button(
                                            bar.to_string(),
                                            Pick::Bar(bar),
                                            input == bar.to_string(),
                                        )
                                    })),
                                );
                            }
                            "帯筋形式" => {
                                panel = panel.child(group().children(HOOPS.map(|(label, _)| {
                                    button(label.into(), Pick::Fill(label), input == label)
                                })))
                            }
                            _ => {}
                        }
                    }
                }
                let mut values = f.values.clone();
                if let Field::Value(i) = f.focus {
                    values[i] = input.into();
                }
                f.kind.parse(&values).ok()
            };
        if let Some(sh) = shape {
            panel = panel.child(figure(&sh, self.c));
        }
        if let Some(sec) = &f.preview {
            if self.compact {
                panel = div()
                    .flex()
                    .flex_col()
                    .gap(px(7.))
                    .child(bold("断面の変更案"));
                if let Some(shape) = &sec.shape {
                    panel = panel.child(figure(shape, self.c));
                }
            }
            panel = panel.child(bold(self.editor.draft.text.clone()));
            if let Some(before) = old {
                panel = panel.child(bold("変更前")).child(properties(before));
            }
            panel = panel.child(bold("確定内容")).child(properties(sec));
            if let Some(src) = f.source
                && !f.affected.is_empty()
            {
                let owner = self.cx.entity();
                panel = panel.child(bold("変更対象　階・部材番号・位置")).child(
                    gpui::uniform_list("section-targets", f.affected.len(), move |range, _, cx| {
                        let shell = owner.read(cx);
                        let p = &shell.state.project;
                        range
                            .filter_map(|row| {
                                let &i = shell.editor.library.as_ref()?.affected.get(row)?;
                                let m = p.members.get(i)?;
                                let ends = p.profile_ends(m);
                                let parts = ["i端", "中央", "j端"]
                                    .into_iter()
                                    .enumerate()
                                    .filter_map(|(j, label)| {
                                        if j != 1
                                            && (m.plate()
                                                || ends[j / 2].is_some_and(|end| {
                                                    p.model().girder_profiles[end.rule]
                                                        .shape
                                                        .is_some()
                                                }))
                                        {
                                            return None;
                                        }
                                        (m.sections[j] == Some(src)).then_some(label)
                                    })
                                    .collect::<Vec<_>>()
                                    .join("・");
                                Some(div().h(px(22.)).child(format!(
                                    "{}　{}　{}",
                                    p.story(m),
                                    m.key,
                                    parts
                                )))
                            })
                            .collect::<Vec<_>>()
                    })
                    .w_full()
                    .h(px(22. * f.affected.len().min(6) as f32)),
                );
            }
        }
        panel = panel.child(
            self.panel_button(
                if f.preview.is_some() {
                    if self.compact {
                        "確定"
                    } else {
                        "確定　Enter"
                    }
                } else {
                    if self.compact {
                        "内容を確認"
                    } else {
                        "内容を確認　Enter"
                    }
                },
                Action::Build(Command::Apply),
                true,
            )
            .w_full()
            .min_h(px(28.)),
        );
        if f.preview.is_some() && !self.compact {
            panel = panel.child(self.button("入力を修正", Action::Build(Command::Revise), false));
        }
        if !(f.locked_use || self.compact && f.preview.is_some()) {
            panel = panel
                .child(bold("登録済み断面を編集（共有先すべて）"))
                .children(
                    m.sections
                        .iter()
                        .filter(|s| s.frame_use.is_some_and(|u| u != U::Wall) && s.shape.is_some())
                        .map(|sec| {
                            button(
                                format!(
                                    "{}　{}",
                                    sec.display_name(),
                                    sec.shape.as_ref().unwrap().dimension_label()
                                ),
                                Pick::Registered(sec.id),
                                false,
                            )
                            .truncate()
                            .w_full()
                        }),
                );
        }
        panel
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 大梁の始点と位置保持を残し新規登録と配置を別に取り消せる() {
        let mut s = State::default();
        let mut command = "1200".to_string();
        let mut e = Editor {
            tool: Some(Tool::Girder),
            first: Some(Snap {
                point: SnapPoint::Node(NodeId(0)),
                mm: [0.; 3],
            }),
            keep_end: [Some(true), Some(false)],
            source: Some(View::Plan),
            ..Editor::default()
        };
        e.open_library(&s, &mut command, false).unwrap();
        let f = e.library.as_mut().unwrap();
        assert!(f.locked_use);
        assert!(
            f.pick(&s, Pick::Use(FrameSectionUse::Column), &mut command)
                .is_err()
        );
        f.pick(&s, Pick::Entry(0), &mut command).unwrap();
        let d = f.prepare(&s, "G80").unwrap();
        let id = f.preview.as_ref().unwrap().id;
        s.project.commit(d.ops, "断面登録").unwrap();
        e.close_library(&mut command, Some(id));
        assert_eq!(e.tool, Some(Tool::Girder));
        assert_eq!(e.section, Some(id));
        assert_eq!(e.first.unwrap().node_id().unwrap(), NodeId(0));
        assert_eq!(e.keep_end, [Some(true), Some(false)]);
        assert!(e.source == Some(View::Plan));
        assert_eq!(command, "1200");
        e.open_library(&s, &mut command, false).unwrap();
        e.close_library(&mut command, None);
        assert_eq!(e.section, Some(id));
        drop(e);
        assert_eq!(s.project.model().section(id).unwrap().name, "G80");
        s.project.history(false).unwrap();
        assert!(s.project.model().section(id).is_none());
    }
}
