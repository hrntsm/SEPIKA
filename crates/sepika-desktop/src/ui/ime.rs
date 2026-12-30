use super::*;
use gpui::{Bounds, ElementInputHandler, EntityInputHandler, Pixels, Point, UTF16Selection};
use std::ops::Range;

impl Shell {
    pub(super) fn command_input(&self, cx: &Context<Self>) -> impl IntoElement + use<> {
        let view = cx.entity();
        let focus = self.focus.clone();
        gpui::canvas(
            |_, _, _| (),
            move |bounds, _, window, cx| {
                window.handle_input(&focus, ElementInputHandler::new(bounds, view), cx);
            },
        )
        .absolute()
        .size_full()
    }

    fn composing_text(&self) -> String {
        format!("{}{}", self.command, self.preedit.as_deref().unwrap_or(""))
    }
}

impl EntityInputHandler for Shell {
    fn text_for_range(
        &mut self,
        range: Range<usize>,
        adjusted: &mut Option<Range<usize>>,
        _: &mut Window,
        _: &mut Context<Self>,
    ) -> Option<String> {
        let units: Vec<_> = self.composing_text().encode_utf16().collect();
        let slice = units.get(range.clone())?;
        *adjusted = Some(range);
        String::from_utf16(slice).ok()
    }
    fn selected_text_range(
        &mut self,
        _: bool,
        _: &mut Window,
        _: &mut Context<Self>,
    ) -> Option<UTF16Selection> {
        let end = self.composing_text().encode_utf16().count();
        Some(UTF16Selection {
            range: end..end,
            reversed: false,
        })
    }
    fn marked_text_range(&self, _: &mut Window, _: &mut Context<Self>) -> Option<Range<usize>> {
        let start = self.command.encode_utf16().count();
        Some(start..start + self.preedit.as_ref()?.encode_utf16().count())
    }
    fn unmark_text(&mut self, _: &mut Window, cx: &mut Context<Self>) {
        self.preedit = None;
        cx.notify();
    }
    fn replace_text_in_range(
        &mut self,
        range: Option<Range<usize>>,
        text: &str,
        _: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.preedit = None;
        cx.notify();
        if text.chars().any(char::is_control) || self.command.len() + text.len() > 2048 {
            return;
        }
        if let Some(r) = range {
            let mut units: Vec<_> = self.command.encode_utf16().collect();
            if r.start > r.end || r.end > units.len() {
                return;
            }
            units.splice(r, text.encode_utf16());
            if let Ok(command) = String::from_utf16(&units) {
                self.command = command;
            } else {
                return;
            }
        } else if !text.is_empty() && !self.editor.edit_field(&mut self.command, text) {
            self.command.push_str(text);
        }
        self.editor.input_changed();
        self.dirty = true;
    }
    fn replace_and_mark_text_in_range(
        &mut self,
        _: Option<Range<usize>>,
        text: &str,
        _: Option<Range<usize>>,
        _: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.preedit = Some(text.to_owned());
        cx.notify();
    }
    fn bounds_for_range(
        &mut self,
        _: Range<usize>,
        bounds: Bounds<Pixels>,
        _: &mut Window,
        _: &mut Context<Self>,
    ) -> Option<Bounds<Pixels>> {
        Some(bounds)
    }
    fn character_index_for_point(
        &mut self,
        _: Point<Pixels>,
        _: &mut Window,
        _: &mut Context<Self>,
    ) -> Option<usize> {
        None
    }
}
