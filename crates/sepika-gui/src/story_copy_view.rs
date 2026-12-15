//! 階への複製のダイアログ（`① 準備計算 > 階の定義 > ⧉`）。
//!
//! ある階で決めた断面・荷重・床割り・二次部材を、同じ平面位置の相手へ配る。
//! 実務では下の階で決めてから上の階へ配り、階ごとに差分を直すという進め方をとるため、
//! その「配る」操作をひとまとめにしたものである。
//!
//! 複製の規則は [`sepika_edit::CopyStory`] が持つ。ここは複製元・複製先・対象の
//! 選択と、実行前の見込み表示だけを受け持つ。
//!
//! # 実行前に見せるもの
//!
//! 複製は断面を新しく作り、床を増やし、荷重を載せ替える。取り消せるとはいえ影響が
//! 広いため、[`CopyStory::preview`] でモデルを変えずに試した結果を先に見せる。
//! 新しく作る断面の符号＋階も列挙し、断面表がどう増えるかを実行前に確かめられる。

use crate::app::App;
use sepika_core::ids::StoryId;
use sepika_edit::{CopyStory, CopyStoryReport, CopyTargets};

/// 事前表示が依存するもの。モデルの版（[`sepika_edit::UndoStack::revision`]）を
/// 含めるため、複製元・複製先・対象が同じでもモデルを編集すれば計算し直される。
type PreviewKey = (StoryId, Vec<StoryId>, CopyTargets, bool, u64);

/// 事前表示のキャッシュ。
///
/// [`CopyStory::preview`] はモデルを丸ごと複製して試算するため、毎フレーム呼ぶと
/// モデルの大きさに比例した複製が 60 回／秒で走る。選択とモデルの版が変わったときだけ
/// 計算し直す。
#[derive(Debug, Clone)]
struct PreviewCache {
    key: PreviewKey,
    report: CopyStoryReport,
}

/// ダイアログの入力状態。`App` が保持し、ウィンドウを閉じても内容を保つ。
#[derive(Debug, Clone)]
pub struct StoryCopyState {
    pub open: bool,
    /// 複製元の階。階の削除で消えることがあるため、毎フレーム実在を確かめる。
    pub from: Option<StoryId>,
    /// 複製先の選択（`model.stories` と同順・同数）。
    pub to: Vec<bool>,
    pub targets: CopyTargets,
    /// 複製先の既存を上書きするか（既定 ON）。真なら複製元の状態をそのまま写す。
    pub overwrite: bool,
    /// 直前の実行結果（実行後もダイアログへ残して結果を確認できるようにする）。
    pub report: Option<CopyStoryReport>,
    /// 事前表示のキャッシュ。
    preview: Option<PreviewCache>,
}

impl Default for StoryCopyState {
    fn default() -> Self {
        Self {
            open: false,
            from: None,
            to: Vec::new(),
            targets: CopyTargets::default(),
            overwrite: true,
            report: None,
            preview: None,
        }
    }
}

impl StoryCopyState {
    /// 選択中の複製先を [`StoryId`] の並びにする。
    fn targets_to(&self) -> Vec<StoryId> {
        self.to
            .iter()
            .enumerate()
            .filter(|(_, on)| **on)
            .map(|(i, _)| StoryId(i as u32))
            .collect()
    }
}

/// ダイアログを開く（複製元を選び直し、前回の結果を消す）。
///
/// 複製する対象は選び直させる。複製は削除・解除も行うため、開いてすぐ実行を押した
/// だけで入力が消えることのないようにする。
pub fn open(app: &mut App, from: StoryId) {
    app.ui.scoped.story_copy.open = true;
    app.ui.scoped.story_copy.from = Some(from);
    app.ui.scoped.story_copy.report = None;
    app.ui.scoped.story_copy.preview = None;
    app.ui.scoped.story_copy.to = vec![false; app.session.core.model.stories.len()];
    app.ui.scoped.story_copy.targets = CopyTargets::default();
    app.ui.scoped.story_copy.overwrite = true;
}

/// ダイアログのウィンドウを描く。
pub fn story_copy_window(ctx: &egui::Context, app: &mut App) {
    if !app.ui.scoped.story_copy.open {
        return;
    }
    let n = app.session.core.model.stories.len();
    app.ui.scoped.story_copy.to.resize(n, false);
    if app
        .ui
        .scoped
        .story_copy
        .from
        .is_some_and(|s| s.index() >= n)
    {
        app.ui.scoped.story_copy.from = None;
    }

    let mut open = true;
    let mut run = false;
    let window = egui::Window::new("階への複製")
        .open(&mut open)
        .resizable(true)
        .default_width(460.0)
        .show(ctx, |ui| {
            if n == 0 {
                ui.label(
                    "階が定義されていません。先に階を追加するか、準備計算を実行してください。",
                );
                return;
            }
            if !app
                .session
                .core
                .model
                .nodes
                .iter()
                .any(|nd| nd.story.is_some())
            {
                ui.colored_label(
                    crate::theme::WARN_TEXT,
                    "⚠ 節点の所属階が未設定です。先に準備計算を実行してください\
                     （所属階が無いと複製する相手を見つけられません）。",
                );
                ui.separator();
            }

            from_section(ui, app);
            ui.add_space(4.0);
            to_section(ui, app);
            ui.add_space(4.0);
            targets_section(ui, app);
            ui.separator();
            run = preview_section(ui, app);
        });
    if let Some(window) = window {
        crate::theme::window_outline(&window.response);
    }

    if let (true, Some(from), Some(cache)) = (
        run,
        app.ui.scoped.story_copy.from,
        app.ui.scoped.story_copy.preview.as_ref(),
    ) {
        let report = cache.report.clone();
        let cmd = CopyStory {
            from,
            to: app.ui.scoped.story_copy.targets_to(),
            targets: app.ui.scoped.story_copy.targets,
            overwrite: app.ui.scoped.story_copy.overwrite,
        };
        if app
            .session
            .core
            .scoped
            .undo
            .run(&mut app.session.core.model, Box::new(cmd))
        {
            app.session.core.scoped.staleness.mark_edited();
            app.session
                .report_notice(format!("階へ複製しました: {}", report.summary()));
            app.ui.scoped.story_copy.report = Some(report);
        } else if let Some(reason) = app.session.core.scoped.undo.last_error().map(str::to_owned) {
            app.report_error(format!("階への複製: {reason}"));
        } else {
            app.session.report_notice("複製するものがありませんでした");
        }
    }
    if !open {
        app.ui.scoped.story_copy.open = false;
    }
}

/// 複製元の選択。
fn from_section(ui: &mut egui::Ui, app: &mut App) {
    let names: Vec<(StoryId, String)> = app
        .session
        .core
        .model
        .stories
        .iter()
        .map(|s| (s.id, s.name.clone()))
        .collect();
    ui.horizontal(|ui| {
        ui.strong("複製元:");
        let current = app
            .ui
            .scoped
            .story_copy
            .from
            .and_then(|f| names.iter().find(|(id, _)| *id == f))
            .map(|(_, n)| n.as_str())
            .unwrap_or("（選択してください）");
        egui::ComboBox::from_id_salt("story_copy_from")
            .selected_text(current)
            .show_ui(ui, |ui| {
                for (id, name) in names.iter().rev() {
                    ui.selectable_value(&mut app.ui.scoped.story_copy.from, Some(*id), name);
                }
            });
    });
    if let Some(f) = app.ui.scoped.story_copy.from {
        if let Some(on) = app.ui.scoped.story_copy.to.get_mut(f.index()) {
            *on = false;
        }
    }
}

/// 複製先の選択（複数可）。
fn to_section(ui: &mut egui::Ui, app: &mut App) {
    let names: Vec<String> = app
        .session
        .core
        .model
        .stories
        .iter()
        .map(|s| s.name.clone())
        .collect();
    let from = app.ui.scoped.story_copy.from;
    ui.group(|ui| {
        ui.horizontal(|ui| {
            ui.strong("複製先:");
            if ui.small_button("すべて選択").clicked() {
                for (i, on) in app.ui.scoped.story_copy.to.iter_mut().enumerate() {
                    *on = from != Some(StoryId(i as u32));
                }
            }
            if ui.small_button("すべて解除").clicked() {
                app.ui.scoped.story_copy.to.fill(false);
            }
        });
        ui.horizontal_wrapped(|ui| {
            for (i, name) in names.iter().enumerate().rev() {
                let id = StoryId(i as u32);
                ui.add_enabled_ui(from != Some(id), |ui| {
                    ui.checkbox(&mut app.ui.scoped.story_copy.to[i], name);
                });
            }
        });
    });
}

/// 複製する対象と、既存の扱いの選択。
fn targets_section(ui: &mut egui::Ui, app: &mut App) {
    ui.group(|ui| {
        ui.strong("複製する対象");
        let t = &mut app.ui.scoped.story_copy.targets;
        ui.checkbox(&mut t.sections, "断面の割当")
            .on_hover_text(
                "部材・床・二次部材の断面を配ります。複製先の階名で断面を複製してから                 割り当てます（符号は変えません）",
            );
        ui.checkbox(&mut t.loads, "荷重")
            .on_hover_text("手入力の節点荷重・部材荷重と、床の面荷重・用途を配ります");
        ui.checkbox(&mut t.slabs, "床")
            .on_hover_text("床の境界の形を配ります");
        ui.checkbox(&mut t.secondary, "二次部材")
            .on_hover_text("小梁・間柱を配ります");
        ui.separator();
        ui.checkbox(&mut app.ui.scoped.story_copy.overwrite, "既存を上書きする")
            .on_hover_text(
                "ON: 複製元の状態をそのまま写します。複製元に無いもの（未割当の断面・\
                 床・荷重）は複製先からも取り除きます。\n\
                 OFF: 複製先が空いているところにだけ入れます。既存には触れません。",
            );
    });
}

/// 事前表示を必要なときだけ作り直す。
fn refresh_preview(app: &mut App, from: StoryId, to: Vec<StoryId>) -> &PreviewCache {
    let key: PreviewKey = (
        from,
        to.clone(),
        app.ui.scoped.story_copy.targets,
        app.ui.scoped.story_copy.overwrite,
        app.session.core.scoped.undo.revision(),
    );
    if app
        .ui
        .scoped
        .story_copy
        .preview
        .as_ref()
        .is_none_or(|c| c.key != key)
    {
        let cmd = CopyStory {
            from,
            to,
            targets: app.ui.scoped.story_copy.targets,
            overwrite: app.ui.scoped.story_copy.overwrite,
        };
        app.ui.scoped.story_copy.preview = Some(PreviewCache {
            key,
            report: cmd.preview(&app.session.core.model),
        });
    }
    app.ui
        .scoped
        .story_copy
        .preview
        .as_ref()
        .expect("直前に埋めているので必ずある")
}

/// 実行前の見込みと実行ボタン。押されたら真を返す。
#[must_use]
fn preview_section(ui: &mut egui::Ui, app: &mut App) -> bool {
    let Some(from) = app.ui.scoped.story_copy.from else {
        ui.colored_label(crate::theme::UI_MUTED, "複製元の階を選んでください。");
        return false;
    };
    let to = app.ui.scoped.story_copy.targets_to();
    if to.is_empty() {
        ui.colored_label(crate::theme::UI_MUTED, "複製先の階を選んでください。");
        return false;
    }
    if !app.ui.scoped.story_copy.targets.any() {
        ui.colored_label(crate::theme::UI_MUTED, "複製する対象を選んでください。");
        return false;
    }

    let cache = refresh_preview(app, from, to);
    if cache.report.removes_input() {
        ui.colored_label(
            crate::theme::WARN_TEXT,
            format!("⚠ 入力が減ります — 見込み: {}", cache.report.summary()),
        );
    } else {
        ui.label(format!("見込み: {}", cache.report.summary()));
    }
    if !cache.report.created_sections.is_empty() {
        ui.collapsing(
            format!("新しく作る断面 {} 件", cache.report.created_sections.len()),
            |ui| {
                for label in &cache.report.created_sections {
                    ui.label(label);
                }
            },
        );
    }
    if !cache.report.mismatched_sections.is_empty() {
        ui.collapsing(
            format!(
                "寸法が複製元と違う既存断面 {} 件",
                cache.report.mismatched_sections.len()
            ),
            |ui| {
                ui.label(
                    "既にある断面をそのまま使うため、複製しても寸法はそろいません。\
                     そろえる場合は断面タブで直してください。",
                );
                for label in &cache.report.mismatched_sections {
                    ui.label(label);
                }
            },
        );
    }

    let clicked = ui
        .add_enabled(
            cache.report.changed(),
            egui::Button::new("✅ この内容で複製"),
        )
        .on_hover_text("undo 1 回で元に戻せます")
        .on_disabled_hover_text("この組み合わせで配れるものがありません")
        .clicked();

    if let Some(done) = &app.ui.scoped.story_copy.report {
        ui.separator();
        ui.colored_label(
            crate::theme::GOOD_GREEN,
            format!("実行結果: {}", done.summary()),
        );
    }
    clicked
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::{
        frame_gen::{frame_model, FrameSpec},
        ids::SectionId,
        model::{FrameSectionUse, Section},
    };

    fn text_center(shape: &egui::Shape, text: &str) -> Option<egui::Pos2> {
        match shape {
            egui::Shape::Text(value) if value.galley.text().contains(text) => {
                Some(value.visual_bounding_rect().center())
            }
            egui::Shape::Vec(values) => values.iter().find_map(|s| text_center(s, text)),
            _ => None,
        }
    }

    #[test]
    fn 階複製画面は床の用途衝突を示し形状だけを複製する() {
        let mut model = frame_model(&FrameSpec {
            x_spans: vec![4000.0],
            y_spans: vec![3000.0],
            ..Default::default()
        })
        .unwrap();
        for node in &mut model.nodes {
            node.story = model
                .stories
                .iter()
                .find(|s| s.sl_mm() == Some(node.coord[2]))
                .map(|s| s.id);
        }
        let from = StoryId(1);
        let to = StoryId(2);
        let at_destination = |model: &sepika_core::model::Model,
                              slab: &sepika_core::model::Slab| {
            slab.boundary_nodes(model).is_some_and(|nodes| {
                nodes
                    .iter()
                    .all(|id| model.node(*id).unwrap().story == Some(to))
            })
        };
        let destination = model
            .slabs
            .iter()
            .find(|slab| at_destination(&model, slab))
            .unwrap()
            .id;
        let mut app = App::default();
        assert!(app.session.core.scoped.undo.run(
            &mut model,
            Box::new(sepika_edit::DeleteSlab { id: destination })
        ));
        let symbol = model.sections[0].name.clone();
        model.sections[0].floor = Some("2F".into());
        model.sections.push(Section {
            floor: Some("3F".into()),
            frame_use: Some(FrameSectionUse::Girder),
            ..Section::zero(SectionId(model.sections.len() as u32), symbol.clone())
        });
        assert!(app.load_model(model));
        let before = app.session.core.model.clone();
        open(&mut app, from);
        app.ui.scoped.story_copy.to[to.index()] = true;
        app.ui.scoped.story_copy.targets.slabs = true;
        app.ui.scoped.story_copy.targets.sections = true;

        let ctx = egui::Context::default();
        crate::app::install_japanese_fonts(&ctx);
        let frame = |app: &mut App, events| {
            ctx.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| story_copy_window(ui.ctx(), app),
            )
        };
        frame(&mut app, vec![]);
        let output = frame(&mut app, vec![]);
        let position_of = |text: &str| {
            output
                .shapes
                .iter()
                .find_map(|s| text_center(&s.shape, text))
        };
        assert!(position_of("3F の新規床板").is_some());
        assert!(position_of(&format!("{symbol} (3F)")).is_some());
        let position = position_of("この内容で複製").unwrap();
        for pressed in [true, false] {
            frame(
                &mut app,
                vec![
                    egui::Event::PointerMoved(position),
                    egui::Event::PointerButton {
                        pos: position,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: Default::default(),
                    },
                ],
            );
        }
        let report = app.ui.scoped.story_copy.report.as_ref().unwrap();
        assert_eq!((report.slabs_created, report.sections_rejected), (1, 1));
        assert!(report.summary().contains("一致しません"));
        assert!(report.mismatched_sections.is_empty());
        assert_eq!(app.session.core.model.sections, before.sections);
        assert_eq!(
            app.session
                .core
                .model
                .slabs
                .iter()
                .find(|slab| at_destination(&app.session.core.model, slab))
                .unwrap()
                .section(),
            None
        );
        let copied = app.session.core.model.clone();
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(app.session.core.model.eq_ignoring_dofmap(&before));
        app.session
            .core
            .scoped
            .undo
            .redo(&mut app.session.core.model);
        assert!(app.session.core.model.eq_ignoring_dofmap(&copied));
    }
}
