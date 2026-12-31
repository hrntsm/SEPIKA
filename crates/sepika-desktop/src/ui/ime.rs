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
        if let Some(form) = &self.contact {
            return form.composing(self.preedit.as_deref().unwrap_or(""));
        }
        format!("{}{}", self.command, self.preedit.as_deref().unwrap_or(""))
    }
    fn input_offset(&self) -> usize {
        self.contact.as_ref().map_or_else(
            || self.command.encode_utf16().count(),
            contact::Form::offset,
        )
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
        if let Some(form) = &self.contact
            && form.select_all
            && self.preedit.is_none()
        {
            return Some(UTF16Selection {
                range: 0..form.text().encode_utf16().count(),
                reversed: false,
            });
        }
        let end =
            self.input_offset() + self.preedit.as_deref().unwrap_or("").encode_utf16().count();
        Some(UTF16Selection {
            range: end..end,
            reversed: false,
        })
    }
    fn marked_text_range(&self, _: &mut Window, _: &mut Context<Self>) -> Option<Range<usize>> {
        let start = self.input_offset();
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
        self.commit_text(range, text);
        cx.notify();
    }
    fn replace_and_mark_text_in_range(
        &mut self,
        _: Option<Range<usize>>,
        text: &str,
        _: Option<Range<usize>>,
        _: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if self.accepts_text() {
            self.preedit = (!text.is_empty()).then(|| text.to_owned());
        }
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

impl Shell {
    fn accepts_text(&self) -> bool {
        if let Some(form) = &self.contact {
            return form.editing();
        }
        !self.loading
            && !self.review.editing_conditions()
            && self.editor.guard.is_none()
            && (!self.start.visible || self.start_accepts_text())
    }

    pub(super) fn commit_text(&mut self, range: Option<Range<usize>>, text: &str) {
        let marked = self.preedit.take();
        if let Some(form) = &mut self.contact {
            if !text.chars().any(char::is_control) {
                let range = range.filter(|r| {
                    !(r.start == form.offset()
                        && marked
                            .as_ref()
                            .is_some_and(|m| r.end == r.start + m.encode_utf16().count()))
                });
                form.insert(text, range);
            }
            return;
        }
        if !self.accepts_text() || text.chars().any(char::is_control) {
            return;
        }
        let digits;
        let text = if self.new_dimensions() || self.editor.numeric_input() {
            digits = dimension_input(text);
            &digits
        } else {
            text
        };
        let end = self.command.encode_utf16().count();
        let range = range.filter(|r| {
            !(r.start == end
                && (r.end == end
                    || marked
                        .as_deref()
                        .is_some_and(|m| r.end == end + m.encode_utf16().count())))
        });
        if let Some(range) = range {
            let Some(next) = replace_utf16(&self.command, range, text) else {
                return;
            };
            self.command = next;
        } else {
            if text.is_empty() || self.command.len() + text.len() > 2048 {
                return;
            }
            if !self.editor.edit_field(&mut self.command, text) {
                self.command.push_str(text);
            }
        }
        if self.start.visible {
            self.reset_start_search();
        }
        self.editor.input_changed();
        self.dirty = true;
    }
}

fn dimension_input(text: &str) -> String {
    text.chars()
        .map(|ch| match ch {
            '０'..='９' => char::from(b'0' + (ch as u32 - '０' as u32) as u8),
            '，' | '、' => ',',
            '．' => '.',
            '－' | '−' => '-',
            '＋' => '+',
            '＝' => '=',
            '＊' => '*',
            '／' => '/',
            '　' => ' ',
            _ => ch,
        })
        .collect()
}

fn replace_utf16(command: &str, range: Range<usize>, text: &str) -> Option<String> {
    let mut units: Vec<_> = command.encode_utf16().collect();
    units.get(range.clone())?;
    units.splice(range, text.encode_utf16());
    let next = String::from_utf16(&units).ok()?;
    (next.len() <= 2048).then_some(next)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 寸法の入力で全角数字と区切りを半角にする() {
        assert_eq!(
            dimension_input("６０００、５２００　／３５００／４０００．５"),
            "6000,5200 /3500/4000.5"
        );
        assert_eq!(dimension_input("－９，＋８,−3 梁Ａ"), "-9,+8,-3 梁Ａ");
        assert_eq!(dimension_input("＊＝０．９"), "*=0.9");
    }
    #[test]
    fn 日本語の再変換はutf16単位で置換しサロゲートの分断を拒む() {
        assert_eq!(
            replace_utf16("梁𠮷ばしら", 3..6, "柱").as_deref(),
            Some("梁𠮷柱")
        );
        assert_eq!(replace_utf16("梁𠮷", 1..2, "柱"), None);
        assert_eq!(replace_utf16("梁𠮷", 3..4, "柱"), None);
    }
}
