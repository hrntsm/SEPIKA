//! お問い合わせは編集中の物件やコマンドから独立させ、公開操作は GitHub に委ねる。
mod attachment;
mod context;
mod draft;
mod view;

use super::*;
use draft::{Draft, FIELDS, KINDS};
use gpui::{ClipboardEntry, ClipboardItem, Image};
use std::sync::Arc;

const NOTICES: [&str; 3] = [
    "投稿は一般公開され、件名や本文がブラウザの履歴に残ることを理解しました。",
    "本文・画像・添付に実物件や個人の情報、ファイルパス、公開権限のない資料は含みません。",
    "脆弱性の報告ではありません。",
];

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Source {
    Screen,
    Diagnostic(usize),
    Message(usize),
    Segment(usize),
}

#[derive(Default)]
pub(super) struct Form {
    draft: Draft,
    field: usize,
    edit_scroll: gpui::ScrollHandle,
    reveal_field: std::cell::Cell<bool>,
    cursor: usize,
    pub(super) select_all: bool,
    preview: bool,
    checked: [bool; NOTICES.len()],
    share_model: bool,
    note: String,
    image: Option<Arc<Image>>,
    // 非同期の読み出しが古いフォーム・入力欄へ書き込むのを防ぐ。
    pending: Option<Arc<()>>,
}

#[derive(Clone, Copy)]
enum Op {
    Select(usize),
    Focus(usize),
    Include(usize),
    Check(usize),
    ShareModel,
    ExportModel,
    Preview,
    Copy,
    Open,
    Paste,
    Image,
    CopyImage,
    Remove,
    Close,
}

impl Form {
    fn can_open(&self) -> bool {
        self.preview && self.checked.iter().all(|v| *v)
    }

    fn toggle_preview(&mut self) {
        if !self.preview
            && let Some(field) = self.draft.fields[..2]
                .iter()
                .position(|v| v.trim().is_empty())
        {
            self.focus(field);
            self.note = format!("{}を入力してください。", FIELDS[field].0);
            return;
        }
        self.checked.fill(false);
        self.share_model = false;
        self.preview = !self.preview;
    }

    pub(super) fn editing(&self) -> bool {
        !self.preview
    }
    fn focus(&mut self, field: usize) {
        self.field = field;
        self.reveal_field.set(true);
        self.select_all = false;
        self.cursor = self.text().len();
    }
    pub(super) fn text(&self) -> &str {
        &self.draft.fields[self.field]
    }
    pub(super) fn composing(&self, mark: &str) -> String {
        if self.select_all && !mark.is_empty() {
            return mark.to_owned();
        }
        let (before, after) = self.text().split_at(self.cursor);
        format!("{before}{mark}{after}")
    }
    pub(super) fn offset(&self) -> usize {
        if self.select_all {
            return 0;
        }
        self.text()[..self.cursor].encode_utf16().count()
    }
    pub(super) fn insert(&mut self, text: &str, range: Option<std::ops::Range<usize>>) {
        if self.preview {
            return;
        }
        self.pending = None;
        let value = &mut self.draft.fields[self.field];
        let mut next = value.clone();
        let mut cursor = self.cursor;
        if self.select_all {
            next.clear();
            cursor = 0;
        } else if let Some(r) = range
            && r.start < r.end
            && r.end <= value.encode_utf16().count()
        {
            let units: Vec<_> = value.encode_utf16().collect();
            let (Ok(pre), Ok(post)) = (
                String::from_utf16(&units[..r.start]),
                String::from_utf16(&units[r.end..]),
            ) else {
                return;
            };
            cursor = pre.len();
            next = pre + &post;
        }
        let cleaned: String = text
            .chars()
            .filter(|c| !c.is_control() || (*c == '\n' && self.field != 0))
            .collect();
        if cleaned.is_empty() && !text.is_empty() {
            return;
        }
        next.insert_str(cursor, &cleaned);
        let limit = if self.field == 0 { 100 } else { 4000 };
        if next.chars().count() > limit {
            self.note = format!("この欄は {limit} 文字までです。入力内容は変更していません。");
            return;
        }
        self.note.clear();
        self.select_all = false;
        *value = next;
        self.cursor = cursor + cleaned.len();
    }
    fn move_cursor(&mut self, backward: bool, delete: bool) {
        let value = &mut self.draft.fields[self.field];
        if std::mem::take(&mut self.select_all) {
            if delete {
                value.clear();
            }
            self.cursor = if backward { 0 } else { value.len() };
            return;
        }
        let pos = self.cursor;
        let other = if backward {
            value[..pos]
                .char_indices()
                .next_back()
                .map_or(0, |(i, _)| i)
        } else {
            pos + value[pos..].chars().next().map_or(0, char::len_utf8)
        };
        if delete {
            self.cursor = pos.min(other);
            value.replace_range(self.cursor..pos.max(other), "");
        } else {
            self.cursor = other
        }
    }
    fn paste(&mut self, item: Option<ClipboardItem>, only_image: bool) {
        if let Some(image) = item.as_ref().and_then(|item| {
            item.entries().iter().find_map(|entry| match entry {
                ClipboardEntry::Image(image) if image.format == gpui::ImageFormat::Png => {
                    Some(image)
                }
                _ => None,
            })
        }) {
            self.image = Some(Arc::new(image.clone()));
            self.note =
                "画像は端末内にあります。内容を確認後、GitHub に手動で貼り付けてください。".into();
        } else if !only_image && let Some(text) = item.and_then(|i| i.text()) {
            self.insert(&text, None);
        } else {
            self.note =
                "読み取れませんでした。コピーの内容とクリップボードの権限を確認してください。"
                    .into();
        }
    }
}

impl Shell {
    pub(super) fn open_contact(&mut self, source: Source, cx: &mut Context<Self>) {
        self.contact = Some(Form {
            draft: Draft::capture(self, source),
            ..Default::default()
        });
        self.drag = None;
        self.picking = None;
        #[cfg(target_arch = "wasm32")]
        {
            show_contact(true);
            self.waiting = None;
            self.hover_wait = None;
        }
        self.dirty = true;
        cx.notify();
    }

    fn contact_op(&mut self, op: Op, cx: &mut Context<Self>) {
        let Some(form) = &mut self.contact else {
            return;
        };
        if self.preedit.is_some() {
            return;
        }
        form.pending = None;
        form.note.clear();
        match op {
            Op::Close => {
                #[cfg(target_arch = "wasm32")]
                show_contact(false);
                self.contact = None;
                self.dirty = true;
            }
            Op::Select(kind) => form.draft.kind = kind,
            Op::Focus(field) => form.focus(field),
            Op::Include(i) => form.draft.evidence[i].included ^= true,
            Op::Preview => form.toggle_preview(),
            Op::Check(i) => form.checked[i] ^= true,
            Op::ShareModel => form.share_model ^= true,
            Op::ExportModel => self.export_contact_model(cx),
            Op::Copy => {
                let issue = form.draft.issue();
                let text = if form.preview && issue.link().1 {
                    issue.body
                } else {
                    issue.text()
                };
                cx.write_to_clipboard(ClipboardItem::new_string(text));
                form.note = "貼り付け先で内容をご確認ください。画像は別途コピーします。".into();
            }
            Op::Open if form.can_open() => {
                let issue = form.draft.issue();
                let (url, copy) = issue.link();
                if copy {
                    cx.write_to_clipboard(ClipboardItem::new_string(issue.body));
                }
                cx.open_url(&url);
                form.note = if copy {
                    "GitHub の本文欄に貼り付けてください。必要なら「本文をコピー」で再試行できます。"
                } else {
                    "投稿は GitHub で確定します。開かない場合はポップアップの許可を確認してください。"
                }.into();
            }
            Op::Open => form.note = "「公開前の確認」の 3 項目にチェックしてください。".into(),
            Op::Paste | Op::Image => {
                let token = Arc::new(());
                form.pending = Some(token.clone());
                let read = cx.read_from_clipboard_async();
                cx.spawn(async move |this, cx| {
                    let item = read.await.ok().flatten();
                    let _ = this.update(cx, |sh, cx| {
                        if let Some(form) = &mut sh.contact
                            && form
                                .pending
                                .as_ref()
                                .is_some_and(|v| Arc::ptr_eq(v, &token))
                        {
                            form.pending = None;
                            form.paste(item, matches!(op, Op::Image));
                            cx.notify();
                        }
                    });
                })
                .detach();
            }
            Op::Remove => {
                form.image = None;
                form.checked.fill(false);
            }
            Op::CopyImage => {
                if let Some(image) = &form.image {
                    #[cfg(windows)]
                    cx.write_to_clipboard(ClipboardItem::new_image(image));
                    #[cfg(target_arch = "wasm32")]
                    copy_png(image.bytes());
                    form.note =
                        "GitHub の本文欄で Ctrl＋V を押し、添付された画像を確認してください。"
                            .into();
                }
            }
        }
        cx.notify();
    }

    pub(super) fn contact_key(&mut self, e: &KeyDownEvent, cx: &mut Context<Self>) {
        let Some(form) = &mut self.contact else {
            return;
        };
        form.pending = None;
        let k = &e.keystroke;
        let key = k.key.as_str();
        if key == "escape" {
            let op = if form.preview { Op::Preview } else { Op::Close };
            self.contact_op(op, cx);
            return;
        }
        if form.preview {
            return;
        }
        if k.modifiers.control {
            #[cfg(target_arch = "wasm32")]
            if matches!(key, "a" | "c" | "x" | "v") {
                cx.stop_propagation();
            }
            match key {
                "v" => self.contact_op(Op::Paste, cx),
                "a" => {
                    form.select_all = !form.text().is_empty();
                    cx.notify();
                }
                "c" | "x" if form.select_all => {
                    cx.write_to_clipboard(ClipboardItem::new_string(form.text().to_owned()));
                    if key == "x" {
                        form.insert("", None);
                    }
                    cx.notify();
                }
                "enter" => self.contact_op(Op::Preview, cx),
                _ => {}
            }
            return;
        }
        match key {
            "tab" => {
                let n = FIELDS.len();
                form.focus((form.field + if k.modifiers.shift { n - 1 } else { 1 }) % n);
            }
            "enter" if form.field == 0 => form.focus(1),
            "enter" => form.insert("\n", None),
            "left" | "right" | "backspace" | "delete" => form.move_cursor(
                matches!(key, "left" | "backspace"),
                matches!(key, "backspace" | "delete"),
            ),
            "home" => {
                form.select_all = false;
                form.cursor = 0;
            }
            "end" => form.focus(form.field),
            #[cfg(target_arch = "wasm32")]
            _ => {
                if let Some(t) = k
                    .key_char
                    .as_deref()
                    .or_else(|| (key.len() == 1).then_some(key))
                {
                    form.insert(t, None);
                }
            }
            #[cfg(windows)]
            _ => {}
        }
        cx.notify();
    }
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen]
extern "C" {
    #[wasm_bindgen::prelude::wasm_bindgen(js_name=sepikaShowContact)]
    fn show_contact(active: bool);
    #[wasm_bindgen::prelude::wasm_bindgen(js_name=sepikaCopyContactPng)]
    fn copy_png(data: &[u8]);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 必須欄と全注意事項を確認した下書きだけを開ける() {
        let mut f = Form::default();
        f.insert("質問", None);
        f.toggle_preview();
        assert!(!f.preview && !f.can_open());
        assert_eq!(f.field, 1);
        f.insert("梁の検定について", None);
        f.toggle_preview();
        assert!(f.preview && !f.can_open());
        f.checked.fill(true);
        assert!(f.can_open());
        for i in 0..NOTICES.len() {
            f.checked[i] = false;
            assert!(!f.can_open());
            f.checked[i] = true;
        }
        f.share_model = true;
        f.toggle_preview();
        assert!(!f.can_open());
        f.toggle_preview();
        assert_eq!(f.checked, [false; NOTICES.len()]);
        assert!(!f.share_model);
    }

    #[test]
    fn 全選択で元の入力を保持し上限超過で切り詰めない() {
        let mut f = Form::default();
        f.insert("あ🌸梁", None);
        f.select_all = true;
        f.insert(&"あ".repeat(101), None);
        assert_eq!(f.text(), "あ🌸梁");
        f.insert("柱脚", None);
        assert_eq!(f.text(), "柱脚");
        f.move_cursor(true, false);
        f.insert("の", None);
        assert_eq!(f.text(), "柱の脚");
    }
}
