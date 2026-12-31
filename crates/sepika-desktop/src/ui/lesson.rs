use super::*;
use crate::scene::results::ratio_text;
use sepika_app::app::ratio_preview::RatioPreview;
use sepika_app::ids::ElemId;

#[derive(Default)]
pub(super) struct Lesson {
    pub(super) enabled: bool,
    before: Option<[String; 2]>,
}

fn target(project: &Project) -> Option<(usize, ElemId)> {
    let i = project.members.iter().position(|m| {
        m.kind == "大梁"
            && project.mark(m) == "G1"
            && m.reference.len() == 2
            && m.reference.contains(&[6000., 0., 3600.])
            && m.reference.contains(&[15000., 0., 3600.])
    })?;
    Some((i, project.model().elements[project.members[i].element?].id))
}

fn peaks(ratios: &RatioPreview, id: ElemId) -> Option<[String; 2]> {
    let mut values = [String::new(), String::new()];
    for (value, period) in values.iter_mut().zip([&ratios.long, &ratios.short]) {
        let peak = &period.members.get(&id)?.peak;
        *value = format!("{} {} {}", ratio_text(peak), peak.combination, peak.item);
        if peak.incomplete || !period.failures.is_empty() {
            value.push_str("（未検定あり）");
        }
    }
    Some(values)
}

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Step {
    Locate,
    Change,
    Hide,
}

impl Lesson {
    pub(super) fn capture(&mut self, p: &Project, v: &RatioPreview) {
        if self.enabled
            && self.before.is_none()
            && let Some((_, id)) = target(p)
        {
            self.before = peaks(v, id);
        }
    }
}

impl Shell {
    pub(super) fn begin_lesson(&mut self) {
        self.lesson.enabled = true;
        self.locate_girder();
        self.log("例題　2階 Y1通り X2〜X3 の大梁 G1 を選択しました。一括検定で初回の検定比を確認できます".into());
    }

    fn locate_girder(&mut self) -> bool {
        let s = &mut self.state;
        let Some((i, _)) = target(&s.project) else {
            return false;
        };
        s.stage = 0;
        s.layer = Layer::Building;
        s.set_layout(Layout::Triple);
        s.set_level(1);
        if let Some(axis) = s.project.axes.iter().position(|a| a.name == "Y1") {
            s.set_axis(axis)
        }
        s.select([i], Selection::Replace);
        s.commit_pick();
        s.dock = Dock::Command;
        s.expanded = false;
        self.dirty = true;
        true
    }

    pub(super) fn lesson_step(&mut self, step: Step, cx: &mut Context<Self>) {
        if !self.lesson.enabled || self.editor.tool.is_some() {
            return;
        }
        if step == Step::Hide {
            self.lesson.enabled = false;
            self.dirty = true;
        } else if !self.locate_girder() {
            self.log("例題の対象梁が見つかりません".into());
        } else if step == Step::Change && self.lesson.before.is_some() {
            let result = self
                .build_action(Build::Begin(Tool::Resize), cx)
                .and_then(|_| {
                    self.command = "600,200,11,17,13".into();
                    self.build_action(Build::Apply, cx)
                });
            self.note_build(result, cx);
        }
        cx.notify();
    }
}

impl Controls<'_, '_> {
    pub(super) fn lesson_rows(&self, shell: &Shell) -> Option<Div> {
        let lesson = &shell.lesson;
        if !lesson.enabled || shell.editor.tool.is_some() || shell.editor.guard.is_some() {
            return None;
        }
        let p = &self.s.project;
        let mut line = row()
            .gap(px(7.))
            .flex_wrap()
            .child(bold("例題　2階 Y1通り"))
            .child(self.panel_button(
                if self.compact {
                    "G1 を選択"
                } else {
                    "G1 を三図で確認"
                },
                Action::Lesson(Step::Locate),
                false,
            ));
        if lesson.before.is_some() {
            line = line
                .child(self.panel_button("② 2階の断面を変更", Action::Lesson(Step::Change), false))
                .child(self.panel_button("③ 再検定", Action::Check, true));
        } else {
            line = line.child(self.panel_button("① 一括検定", Action::Check, true));
        }
        let mut body = div()
            .flex()
            .flex_col()
            .gap(px(3.))
            .p(px(6.))
            .bg(rgb(self.c.rail))
            .child(line.child(spacer()).child(self.panel_button(
                "案内を閉じる",
                Action::Lesson(Step::Hide),
                false,
            )));
        if let Some(before) = &lesson.before
            && let Some((_, id)) = target(p)
        {
            let now = p
                .ratios
                .as_ref()
                .and_then(|r| r.as_ref().ok())
                .and_then(|v| peaks(v, id));
            for (i, name) in ["長期", "短期"].iter().enumerate() {
                let current = now.as_ref().map_or("再検定が必要", |v| v[i].as_str());
                body = body.child(format!("{name}　初回 {}　→　現在 {current}", before[i]));
            }
        }
        Some(body)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 青葉事務所で床板と大梁の断面変更と再計算を確認する() {
        let mut s = State::default();
        s.load(Project::office().unwrap());
        assert!(!s.project.unsaved(), "閲覧だけで保存を求めない");
        assert_eq!(s.project.model().slabs.len(), 24);
        assert!(
            s.project
                .model()
                .slabs
                .iter()
                .all(|floor| floor.usage().is_some())
        );
        let (i, id) = target(&s.project).unwrap();
        assert_eq!(s.project.story(&s.project.members[i]), "2階");
        assert_eq!(s.project.mark(&s.project.members[i]), "G1");
        s.select([i], Selection::Replace);
        let initial = s.project.session.ratio_preview_task()().unwrap();
        let before = peaks(&initial, id).unwrap();
        let d = crate::editing::resize(&s, "600,200,11,17,13", true).unwrap();
        assert_eq!(d.lines.len(), 17);
        s.project.commit(d.ops, "階別寸法").unwrap();
        assert_eq!(target(&s.project).unwrap().1, id);
        let after = s.project.session.ratio_preview_task()().unwrap();
        assert_ne!(before, peaks(&after, id).unwrap());
        for (a, b) in [(&initial.long, &after.long), (&initial.short, &after.short)] {
            assert!(a.failures.is_empty() && b.failures.is_empty());
            assert_ne!(
                a.members[&id].peak.ratio.unwrap(),
                b.members[&id].peak.ratio.unwrap()
            );
        }
        assert!(s.project.unsaved());
        assert!(
            Project::office()
                .unwrap()
                .model()
                .sections
                .iter()
                .all(|s| s.floor.is_none())
        );
        let run = s.project.session.calculation_task(
            sepika_app::app::calculation::CalculationScope::Design,
            |_| Ok(()),
        )()
        .unwrap();
        s.project.session.apply_calculation(run).unwrap();
        let bytes = s.project.session.ovika_bytes().unwrap();
        let read = Project::from_ovika("青葉.ovika".into(), &bytes).unwrap();
        assert_eq!(
            peaks(&read.session.recorded_ratios().unwrap(), id),
            peaks(&after, id)
        );
    }
}
