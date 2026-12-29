//! モデルタブの断面作成画面。
//! 鋼 H / 箱 / L / C / T / 丸、RC 矩形 / 丸の寸法を指定してモデルに断面を追加する。

use crate::app::App;
use sepika_app::catalog::CatalogShape;
use sepika_app::edit::{
    AddCatalogSection, AddSectionShape, EditCommand, EditSectionShape, ResetSectionShearArea,
    SectionField, SetSectionField, SetSectionName, SetSectionSurfaceRadius,
};
use sepika_app::ids::SectionId;
use sepika_app::model::{
    BeamStirrup, CircleColumnHoop, CircleColumnHoopKind, RcBeamRebar, RcCircleColumnRebar,
    RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape, StandardRebar, WallBar, WallBars,
};
use sepika_app::model::{FrameSectionUse, PropertyBasis, Section};

/// 断面作成UIのドラフト状態。App に保持して UI を跨いで維持。
#[derive(Debug, Clone)]
pub struct SectionEditorDraft {
    pub kind: ShapeKind,
    pub frame_use: Option<FrameSectionUse>,
    /// 断面符号。階と組で断面の同一性キーになる。
    pub name: String,
    /// 階（空欄は「階の指定なし」）。
    pub floor: String,
    /// 断面一覧からフォームへ読み込んだ断面。編集中は同じ断面の値で上書きしない。
    pub synced_focus: Option<SectionId>,
    pub synced_shape: Option<SectionShape>,
    pub synced_frame_use: Option<FrameSectionUse>,
    pub(crate) shear_area_input: Option<(egui::Id, String)>,
    pub(crate) shape_origin: ShapeDraftOrigin,
    pub h: f64,
    pub b: f64,
    pub tw: f64,
    pub tf: f64,
    pub t: f64,
    pub horizontal_thick: f64,
    /// H のフィレット半径、角形鋼管の角R `[mm]`。未入力は H 形だけ 0 とする。
    pub r: Option<f64>,
    pub leg_a: f64,
    pub leg_b: f64,
    pub leg_thick: f64,
    pub outer_dia: f64,
    pub thick: f64,
    pub rc_b: f64,
    pub rc_d: f64,
    pub main_dia: RebarSize,
    pub main_top: Vec<u32>,
    pub main_bottom: Vec<u32>,
    pub main_x: Vec<u32>,
    pub main_y: Vec<u32>,
    pub circle_count: u32,
    pub circle_hoop_kind: CircleColumnHoopKind,
    pub cover: f64,
    pub shear_dia: RebarSize,
    pub shear_pitch: f64,
    pub shear_legs: u32,
    pub shear_legs_x: u32,
    pub shear_legs_y: u32,
    pub wall_bars: WallBars,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ShapeDraftOrigin {
    Manual,
    CurrentSelection,
    PreviousSelection,
}

impl Default for SectionEditorDraft {
    fn default() -> Self {
        Self {
            kind: ShapeKind::SteelH,
            frame_use: None,
            name: "断面1".to_string(),
            floor: String::new(),
            synced_focus: None,
            synced_shape: None,
            synced_frame_use: None,
            shear_area_input: None,
            shape_origin: ShapeDraftOrigin::Manual,
            h: 400.0,
            b: 200.0,
            tw: 8.0,
            tf: 12.0,
            t: 12.0,
            horizontal_thick: 12.0,
            r: None,
            leg_a: 75.0,
            leg_b: 75.0,
            leg_thick: 9.0,
            outer_dia: 216.0,
            thick: 8.0,
            rc_b: 400.0,
            rc_d: 600.0,
            main_dia: RebarSize::Standard(StandardRebar::D19),
            main_top: vec![3],
            main_bottom: vec![3],
            main_x: vec![3],
            main_y: vec![3],
            circle_count: 8,
            circle_hoop_kind: CircleColumnHoopKind::SingleSpiral,
            cover: 40.0,
            shear_dia: RebarSize::Standard(StandardRebar::D13),
            shear_pitch: 100.0,
            shear_legs: 2,
            shear_legs_x: 2,
            shear_legs_y: 2,
            wall_bars: empty_wall_bars(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShapeKind {
    SteelH,
    SteelBox,
    SteelAngle,
    SteelChannel,
    SteelTee,
    SteelPipe,
    SteelFlatBar,
    SteelRoundBar,
    RcBeamRect,
    RcColumnRect,
    RcColumnCircle,
    RcSlab,
    RcWall,
}

impl ShapeKind {
    pub fn label(self) -> &'static str {
        match self {
            ShapeKind::SteelH => "鋼 H形",
            ShapeKind::SteelBox => "鋼 箱形",
            ShapeKind::SteelAngle => "鋼 L形",
            ShapeKind::SteelChannel => "鋼 C形",
            ShapeKind::SteelTee => "鋼 T形",
            ShapeKind::SteelPipe => "鋼 丸鋼管",
            ShapeKind::SteelFlatBar => "鋼 平鋼",
            ShapeKind::SteelRoundBar => "鋼 中実丸鋼",
            ShapeKind::RcBeamRect => "RC 矩形梁",
            ShapeKind::RcColumnRect => "RC 矩形柱",
            ShapeKind::RcColumnCircle => "RC 円形柱",
            ShapeKind::RcSlab => "RC スラブ",
            ShapeKind::RcWall => "RC 耐震壁",
        }
    }
    pub const ALL: [ShapeKind; 13] = [
        ShapeKind::SteelH,
        ShapeKind::SteelBox,
        ShapeKind::SteelAngle,
        ShapeKind::SteelChannel,
        ShapeKind::SteelTee,
        ShapeKind::SteelPipe,
        ShapeKind::SteelFlatBar,
        ShapeKind::SteelRoundBar,
        ShapeKind::RcBeamRect,
        ShapeKind::RcColumnRect,
        ShapeKind::RcColumnCircle,
        ShapeKind::RcSlab,
        ShapeKind::RcWall,
    ];
}

/// カタログ選択UIの選択状態（Shape→Family→Name の3段階）。
#[derive(Debug, Clone)]
pub struct CatalogDraft {
    pub shape: CatalogShape,
    pub family: Option<String>,
    pub name: Option<String>,
}

impl Default for CatalogDraft {
    fn default() -> Self {
        Self {
            shape: CatalogShape::H,
            family: None,
            name: None,
        }
    }
}

/// 断面カタログ選択パネル（日本国内規格）。Shape → Family → Name の順に絞り込み、
/// 選んだ断面をそのまま `Section` として追加する。パラメトリック作成（[`section_editor_panel`]）
/// とは別の独立した UI。
pub fn catalog_section_panel(ui: &mut egui::Ui, app: &mut App) {
    ui.group(|ui| {
        crate::theme::panel_heading(ui, "断面カタログから選択（日本国内規格）", "形状・寸法");
        ui.separator();

        ui.horizontal(|ui| {
            ui.label("Shape:");
            for s in CatalogShape::ALL {
                let cur = app.ui.scoped.catalog_draft.shape;
                if ui.selectable_label(cur == s, s.label()).clicked() && cur != s {
                    app.ui.scoped.catalog_draft.shape = s;
                    app.ui.scoped.catalog_draft.family = None;
                    app.ui.scoped.catalog_draft.name = None;
                }
            }
        });

        let families = sepika_app::catalog::families(app.ui.scoped.catalog_draft.shape);
        if families.is_empty() {
            ui.label("該当する断面がありません");
            return;
        }
        let family = app
            .ui
            .scoped
            .catalog_draft
            .family
            .clone()
            .filter(|f| families.contains(&f.as_str()))
            .unwrap_or_else(|| families[0].to_string());
        if app.ui.scoped.catalog_draft.family.as_deref() != Some(family.as_str()) {
            app.ui.scoped.catalog_draft.family = Some(family.clone());
            app.ui.scoped.catalog_draft.name = None;
        }

        ui.horizontal(|ui| {
            ui.label("Family:");
            egui::ComboBox::from_id_salt("catalog_family_select")
                .selected_text(&family)
                .show_ui(ui, |ui| {
                    for f in &families {
                        if ui.selectable_label(family == *f, *f).clicked() {
                            app.ui.scoped.catalog_draft.family = Some((*f).to_string());
                            app.ui.scoped.catalog_draft.name = None;
                        }
                    }
                });
        });

        let entries = sepika_app::catalog::entries_in(app.ui.scoped.catalog_draft.shape, &family);
        if entries.is_empty() {
            return;
        }
        let name = app
            .ui
            .scoped
            .catalog_draft
            .name
            .clone()
            .filter(|n| entries.iter().any(|e| &e.name == n))
            .unwrap_or_else(|| entries[0].name.clone());
        if app.ui.scoped.catalog_draft.name.as_deref() != Some(name.as_str()) {
            app.ui.scoped.catalog_draft.name = Some(name.clone());
        }

        ui.horizontal(|ui| {
            ui.label("Name:");
            egui::ComboBox::from_id_salt("catalog_name_select")
                .selected_text(&name)
                .show_ui(ui, |ui| {
                    for e in &entries {
                        if ui.selectable_label(name == e.name, &e.name).clicked() {
                            app.ui.scoped.catalog_draft.name = Some(e.name.clone());
                        }
                    }
                });
        });

        let Some(entry) = entries.iter().find(|e| e.name == name) else {
            return;
        };
        ui.separator();
        ui.label(format!(
            "算定: A = {:.3e} mm²   Iy = {:.3e} mm⁴   Iz = {:.3e} mm⁴   J = {:.3e} mm⁴",
            entry.area, entry.iy, entry.iz, entry.j
        ));

        let new_id = SectionId(app.session.state().model.sections.len() as u32);
        let mut sec = sepika_app::catalog::to_section(entry, new_id);
        section_use_picker(
            ui,
            "カタログの断面用途",
            &mut app.ui.scoped.section_draft.frame_use,
            |_| true,
        );
        sec.frame_use = app.ui.scoped.section_draft.frame_use;
        let taken = sepika_app::model::section_key_taken(
            &app.session.state().model.sections,
            sec.key(),
            None,
        );
        let add_resp = ui.add_enabled(
            !taken && sec.frame_use.is_some(),
            egui::Button::new("+ 追加"),
        );
        if taken {
            add_resp.on_hover_text(format!(
                "符号「{}」の断面が既にあります（符号は断面作成パネルで変更できます）",
                sec.name
            ));
        } else if add_resp.clicked() {
            app.apply_model_edit(Box::new(AddCatalogSection { section: sec }));
        }
    });
}

fn section_use_picker(
    ui: &mut egui::Ui,
    label: &str,
    selected: &mut Option<FrameSectionUse>,
    allowed: impl Fn(FrameSectionUse) -> bool,
) {
    egui::ComboBox::from_label(label)
        .selected_text(selected.map_or("未設定", FrameSectionUse::label))
        .show_ui(ui, |ui| {
            for usage in FrameSectionUse::ALL
                .into_iter()
                .filter(|&usage| allowed(usage))
            {
                ui.selectable_value(selected, Some(usage), usage.label());
            }
        });
}

/// 断面作成パネル。モデルタブの断面サブタブに併置。
pub fn section_editor_panel(ui: &mut egui::Ui, app: &mut App) {
    secondary_beam_bolt_panel(ui, app);
    let mut pending_tp: Option<(SectionId, f64)> = None;
    let mut pending_add = None;
    let mut pending_rename = None;
    let mut pending_shape = None;

    let focused = focused_section_index(
        app.ui.scoped.nav.focus_section,
        &app.session.state().model.sections,
    )
    .map(|idx| &app.session.state().model.sections[idx]);
    sync_selected_section(&mut app.ui.scoped.section_draft, focused);

    let focused_radius = focused.and_then(|sec| {
        let radius = match sec.shape.as_ref()? {
            SectionShape::SteelH { root_r, .. } => *root_r,
            SectionShape::SteelBox { corner_r, .. } => *corner_r,
            _ => return None,
        };
        Some((sec.id, radius, sec.shape.clone()?))
    });
    if let Some(command) = shear_area_fields(
        ui,
        focused,
        app.session.state().scoped.undo.revision(),
        &mut app.ui.scoped.section_draft.shear_area_input,
    ) {
        app.apply_model_edit(command);
    }
    if let Some((section, mut radius, shape)) = focused_radius {
        ui.horizontal(|ui| {
            let is_h = matches!(shape, SectionShape::SteelH { .. });
            ui.label(if is_h {
                "選択断面のフィレット半径 [mm]（空欄・0＝直角）"
            } else {
                "選択断面の角R [mm]（0＝直角）"
            });
            if radius_field(ui, &mut radius, if is_h { "0で算定" } else { "未知" }) {
                match app.session.state().model.sections[section.index()]
                    .with_surface_radius(radius)
                {
                    Ok(_) => {
                        app.apply_model_edit(Box::new(SetSectionSurfaceRadius {
                            section,
                            radius_mm: radius,
                        }));
                    }
                    Err(error) => {
                        ui.colored_label(egui::Color32::RED, error);
                    }
                }
            }
        });
        if let Some((mut t1, mut t2)) = shape.box_thicknesses() {
            let original = (t1, t2);
            ui.horizontal(|ui| {
                ui.label("選択断面の左右板厚 t1 [mm]:");
                num_field(ui, &mut t1);
                ui.label("上下板厚 t2 [mm]:");
                num_field(ui, &mut t2);
            });
            if (t1, t2) != original {
                let current = &app.session.state().model.sections[section.index()];
                let mut new_shape = current.shape.clone().unwrap();
                if let SectionShape::SteelBox {
                    thick,
                    horizontal_thick,
                    ..
                } = &mut new_shape
                {
                    *thick = t1;
                    *horizontal_thick = t2;
                }
                match new_shape.validate_surface_radius() {
                    Ok(()) => {
                        let frame_use = current.frame_use;
                        app.apply_model_edit(Box::new(EditSectionShape {
                            section,
                            new_shape,
                            frame_use,
                        }));
                    }
                    Err(error) => {
                        ui.colored_label(egui::Color32::RED, error);
                    }
                }
            }
        }
    }

    let draft = &mut app.ui.scoped.section_draft;

    ui.group(|ui| {
        crate::theme::panel_heading(ui, "断面作成", "材料・寸法を編集");
        ui.separator();

        ui.horizontal(|ui| {
            ui.label("種別:");
            for k in ShapeKind::ALL {
                if ui.selectable_label(draft.kind == k, k.label()).clicked() {
                    let from_previous = draft.shape_origin == ShapeDraftOrigin::PreviousSelection;
                    if k == ShapeKind::RcColumnCircle && (draft.kind != k || from_previous) {
                        draft.circle_hoop_kind = CircleColumnHoopKind::SingleSpiral;
                    }
                    if from_previous {
                        draft.shape_origin = ShapeDraftOrigin::CurrentSelection;
                    }
                    draft.kind = k;
                }
            }
        });

        ui.horizontal(|ui| {
            ui.label("符号:");
            ui.add(egui::TextEdit::singleline(&mut draft.name).desired_width(120.0));
            ui.label("階:");
            ui.add(egui::TextEdit::singleline(&mut draft.floor).desired_width(80.0))
                .on_hover_text(
                    "同じ符号の断面を階ごとに分けて持つための欄です。\
                     空欄なら階の指定なしとして扱います",
                );
        });
        ui.separator();

        let predicted_id = SectionId(app.session.state().model.sections.len() as u32);

        match draft.kind {
            ShapeKind::SteelH => {
                steel_h_fields(ui, draft);
            }
            ShapeKind::SteelBox => {
                steel_box_fields(ui, draft);
            }
            ShapeKind::SteelAngle => {
                steel_angle_fields(ui, draft);
            }
            ShapeKind::SteelChannel => {
                steel_channel_fields(ui, draft);
            }
            ShapeKind::SteelTee => {
                steel_channel_fields(ui, draft);
            }
            ShapeKind::SteelPipe => {
                steel_pipe_fields(ui, draft);
            }
            ShapeKind::SteelFlatBar => {
                steel_flat_bar_fields(ui, draft);
            }
            ShapeKind::SteelRoundBar => {
                steel_round_bar_fields(ui, draft);
            }
            ShapeKind::RcBeamRect => {
                rc_beam_fields(ui, draft);
            }
            ShapeKind::RcColumnRect => {
                rc_rect_column_fields(ui, draft);
            }
            ShapeKind::RcColumnCircle => {
                rc_circle_column_fields(ui, draft);
            }
            ShapeKind::RcWall => {
                ui.horizontal(|ui| {
                    ui.label("壁厚 t [mm]");
                    ui.add(egui::DragValue::new(&mut draft.thick).speed(1.0));
                });
                wall_bar_fields(ui, draft);
            }
            ShapeKind::RcSlab => {
                ui.horizontal(|ui| {
                    ui.label("板厚 t [mm]");
                    ui.add(egui::DragValue::new(&mut draft.thick).speed(1.0));
                });
            }
        }

        ui.separator();

        let shape = build_shape(draft);
        let rebar_validation = shape.validate_wall_bars().and_then(|()|shape.validate_corner_radius_input()).and_then(|()|shape.validate_rebar().map_err(|e| e.to_string()))
            .and_then(|()| shape.rounded_steel_properties().map(|_| ()));
        if let Err(error) = &rebar_validation {
            ui.colored_label(egui::Color32::RED, format!("断面入力エラー: {error}"));
        }
        let sec = if shape.has_unequal_box_thickness() {
            shape.input_section(predicted_id, draft.name.clone())
        } else {
            shape.try_to_section(predicted_id, draft.name.clone())
        };
        let preview = shape.input_section(
            SectionId(app.session.state().model.sections.len() as u32),
            draft.name.clone(),
        );
        if let Ok(preview) = &preview {
            let format_property = |value: f64, basis| {
                if basis == sepika_app::model::PropertyBasis::PendingShape {
                    "未算定".into()
                } else {
                    format!("{value:.3e}")
                }
            };
            ui.label(format!(
                "形状からの算定値　A = {} mm²   Iy = {} mm⁴   Iz = {} mm⁴   J = {} mm⁴",
                format_property(preview.area, preview.property_basis.area),
                format_property(preview.iy, preview.property_basis.iy),
                format_property(preview.iz, preview.property_basis.iz),
                preview.resolved_j().map(|j| format!("{j:.3e}")).unwrap_or_else(|_| "未算定".into())
            ));
        }

        if let Err(error) = &sec {
            ui.colored_label(egui::Color32::RED, format!("断面算定エラー: {error}"));
        }

        ui.separator();

        let draft_floor = non_empty(&draft.floor);
        let focus = focused_section_index(app.ui.scoped.nav.focus_section, &app.session.state().model.sections);
        let key_free_for_add = !sepika_app::model::section_key_taken(
            &app.session.state().model.sections,
            (draft.name.as_str(), draft_floor.as_deref()),
            None,
        );
        let key_free_for_rename = !sepika_app::model::section_key_taken(
            &app.session.state().model.sections,
            (draft.name.as_str(), draft_floor.as_deref()),
            focus,
        );
        let key_label = match &draft_floor {
            Some(f) => format!("{} ({})", draft.name, f),
            None => draft.name.clone(),
        };

        section_use_picker(ui, "断面用途", &mut draft.frame_use, |usage| {
            sec.as_ref().ok().is_none_or(|section| {
                let mut candidate = section.clone();
                candidate.frame_use = Some(usage);
                candidate.registered_use().is_ok()
            })
        });
        let frame_use = draft.frame_use;
        let purpose_validation = sec.as_ref().ok().map(|section| {
            let mut candidate = section.clone();
            candidate.frame_use = frame_use;
            candidate.registered_use().map(|_| ())
        }).unwrap_or(Ok(()));
        if let Err(reason) = &purpose_validation {
            ui.colored_label(egui::Color32::RED, reason);
        }

        ui.horizontal(|ui| {
            let needs_use = frame_use.is_none();
            let can_add = !needs_use && purpose_validation.is_ok() && key_free_for_add && !draft.name.trim().is_empty() && rebar_validation.is_ok() && sec.is_ok();
            let add_resp = ui.add_enabled(can_add, egui::Button::new("+ 追加"));
            if !can_add {
                add_resp.on_disabled_hover_text(if let Err(error) = &rebar_validation {error.clone()} else if draft.name.trim().is_empty() {
                    "符号を入力してください".to_string()
                } else if needs_use {
                    "断面用途を選択してください".to_string()
                } else if let Err(reason) = &purpose_validation {
                    reason.clone()
                } else if let Err(error) = &sec {
                    error.clone()
                } else {
                    format!("符号＋階「{key_label}」の断面が既にあります。符号か階を変えてください")
                });
            } else if add_resp.clicked() {
                pending_add = Some(AddSectionShape {
                    shape: shape.clone(),
                    new_id: predicted_id,
                    name: draft.name.clone(),
                    floor: draft_floor.clone(),
                    frame_use,
                });
            }
            ui.separator();

            let needs_kind_selection = draft.shape_origin == ShapeDraftOrigin::PreviousSelection;
            let apply_resp = ui.add_enabled(!needs_kind_selection && purpose_validation.is_ok() && focus.is_some() && rebar_validation.is_ok() && sec.is_ok(), egui::Button::new("✏ 選択断面へ適用"));
            match focus {
                Some(idx) => {
                    let sid = app.session.state().model.sections[idx].id;
                    let name = app.session.state().model.sections[idx].display_name();
                    let used = app.session
                        .state().model
                        .elements
                        .iter()
                        .filter(|e| crate::tables::members::assigned_sections(&app.session.state().model,e).any(|id| id == sid))
                        .count();
                    let apply_resp = if needs_kind_selection {
                        apply_resp.on_disabled_hover_text("形状を適用するには「種別」を選び直してください")
                    } else {
                        apply_resp.on_hover_text(format!(
                            "現在のフォーム内容を断面 {name} に適用します\
（この断面を使う全 {used} 部材に波及。符号と階は維持されます）"
                        ))
                    };
                    if apply_resp.clicked() {
                        pending_shape = Some(EditSectionShape {
                            section: sid,
                            new_shape: shape.clone(),
                            frame_use,
                        });
                    }
                    let can_rename = key_free_for_rename && !draft.name.trim().is_empty();
                    let rename_resp =
                        ui.add_enabled(can_rename, egui::Button::new("✏ 符号・階を変更"));
                    if !can_rename {
                        rename_resp.on_hover_text(if draft.name.trim().is_empty() {
                            "符号を入力してください".to_string()
                        } else {
                            format!("符号＋階「{key_label}」の断面が既にあります")
                        });
                    } else if rename_resp
                        .on_hover_text(format!(
                            "選択中の断面 {name} の符号・階をフォームの内容（{key_label}）へ変更します"
                        ))
                        .clicked()
                    {
                        pending_rename = Some(SetSectionName {
                            id: sid,
                            name: draft.name.clone(),
                            floor: draft_floor.clone(),
                        });
                    }
                    let section = &app.session.state().model.sections[idx];
                    panel_thickness_field(ui, sid, section, &mut pending_tp);
                }
                None => {
                    apply_resp.on_hover_text("断面テーブルで対象断面を選択してください");
                }
            }

            ui.separator();
            ui.label(format!("現在: {}/セクション", app.session.state().model.sections.len()));
        });
    });

    if let Some(command) = pending_add {
        if app.apply_model_edit(Box::new(command)) {
            app.ui.scoped.section_draft.name =
                format!("断面{}", app.session.state().model.sections.len() + 1);
        }
    }
    if let Some(command) = pending_rename {
        app.apply_model_edit(Box::new(command));
    }
    if let Some(command) = pending_shape {
        app.apply_model_edit(Box::new(command));
    }
    if let Some((id, value)) = pending_tp {
        app.apply_model_edit(Box::new(SetSectionField {
            id,
            field: SectionField::PanelThickness,
            value,
        }));
    }
}

pub(crate) fn secondary_beam_bolt_panel(ui: &mut egui::Ui, app: &mut App) {
    let Some(index) = focused_section_index(
        app.ui.scoped.nav.focus_section,
        &app.session.state().model.sections,
    ) else {
        return;
    };
    let symbol = app.session.state().model.sections[index].name.clone();
    let old = app
        .session
        .state()
        .model
        .secondary_beam_bolts
        .get(&symbol)
        .cloned();
    let mut input = old.clone();
    egui::CollapsingHeader::new(format!("小梁端部の高力ボルト（断面符号 {symbol}）"))
        .id_salt(("secondary_beam_bolts", &symbol))
        .show(ui, |ui| {
            ui.label(
                "同じ符号の全小梁・各支持端に共通です。鋼小梁には準備計算・検定の前に片端1本以上を設定してください。",
            );
            let mut enabled = input.is_some();
            if ui.checkbox(&mut enabled, "接合条件を設定").changed() {
                input = enabled.then(Default::default);
            }
            if let Some(i) = &mut input {
                beam_bolt_fields(ui, i);
                ui.label("小梁は床荷重による端部せん断力のみを検定します。軸力を伴う接合と片持ち支持端の曲げは別途照査してください。");
            }
        });
    if input != old {
        app.apply_model_edit(Box::new(sepika_app::edit::SetSecondaryBeamBolts {
            symbol,
            input,
        }));
    }
}
pub(crate) fn beam_bolt_fields(
    ui: &mut egui::Ui,
    i: &mut sepika_app::model::SecondaryBeamBoltConnection,
) {
    use sepika_app::model::HighStrengthBolt;
    egui::ComboBox::from_id_salt("bolt_grade")
        .selected_text(i.bolt.label())
        .show_ui(ui, |ui| {
            for bolt in [HighStrengthBolt::F10T, HighStrengthBolt::F8TGalvanized] {
                ui.selectable_value(&mut i.bolt, bolt, bolt.label());
            }
        });
    egui::ComboBox::from_id_salt("bolt_diameter")
        .selected_text(format!("M{}", i.diameter_mm))
        .show_ui(ui, |ui| {
            let diameters: &[u32] = if i.bolt == HighStrengthBolt::F10T {
                &[12, 16, 20, 22, 24, 27, 30]
            } else {
                &[16, 20, 22, 24, 27, 30]
            };
            for d in diameters {
                ui.selectable_value(&mut i.diameter_mm, *d, format!("M{d}"));
            }
        });
    egui::ComboBox::from_id_salt("bolt_surfaces")
        .selected_text(format!("{}面摩擦", i.friction_surfaces))
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut i.friction_surfaces, 1, "1面摩擦");
            ui.selectable_value(&mut i.friction_surfaces, 2, "2面摩擦");
        });
    ui.horizontal(|ui| {
        ui.label("片端本数（正の整数・0は未設定）");
        ui.add(egui::DragValue::new(&mut i.count).range(0..=u32::MAX));
    });
    ui.checkbox(
        &mut i.nonstandard_friction_surface,
        "標準外の摩擦面を使用（別途検討）",
    );
    ui.label(format!("設計条件　{}", i.friction_surface_label()));
    if !i.nonstandard_friction_surface {
        ui.label(match i.bolt {
            HighStrengthBolt::F10T => "公共建築工事標準仕様書7.4.2に従い、赤さび処理またはブラスト処理を行う前提です。",
            HighStrengthBolt::F8TGalvanized => "公共建築工事標準仕様書7.12.5と採用した認定セットの施工条件を満たし、許容値表を適用できる前提です。",
        });
    }
    ui.label("ボルト群の面内せん断を検定します。偏心付加力は非考慮です。");
    ui.label(
        "ボルト軸方向の引張・支圧・破断・溶接・配置・縁端距離・曲げ伝達は別途確認してください。",
    );
}

/// 選択断面が存在すればインデックスを返し、失われた参照は `None`。
fn focused_section_index(
    focus_section: Option<SectionId>,
    sections: &[sepika_app::model::Section],
) -> Option<usize> {
    let sid = focus_section?;
    let idx = sid.index();
    if idx < sections.len() && sections[idx].id == sid {
        Some(idx)
    } else {
        None
    }
}

fn shear_area_fields(
    ui: &mut egui::Ui,
    section: Option<&Section>,
    revision: u64,
    input: &mut Option<(egui::Id, String)>,
) -> Option<Box<dyn EditCommand>> {
    let previous = input.take();
    let section = section?;
    let id = section.id;
    let mut command: Option<Box<dyn EditCommand>> = None;
    for (field, label) in [
        (SectionField::AsZ, "Asz（Qy）"),
        (SectionField::AsY, "Asy（Qz）"),
    ] {
        let (area_mm2, basis) = field.steel_shear_area_mm2(section)?;
        if field == SectionField::AsZ {
            ui.label(format!(
                "{}　初期弾性解析のせん断有効断面積 [mm²]",
                section.display_name()
            ));
            ui.label("Enter でこの断面を使う全ての部材・端部に反映します。空欄でその方向のみ自動に戻します。");
        }
        let supplied = (basis == PropertyBasis::Supplied).then_some(area_mm2);
        let input_id = egui::Id::new(("section_shear_area", id, label, revision));
        let mut text = previous
            .as_ref()
            .filter(|(saved, _)| *saved == input_id)
            .map_or_else(
                || supplied.map_or_else(String::new, |v| v.to_string()),
                |(_, text)| text.clone(),
            );
        ui.horizontal(|ui| {
            ui.label(label);
            let response = ui.add(
                egui::TextEdit::singleline(&mut text)
                    .id(input_id)
                    .desired_width(110.)
                    .hint_text("自動"),
            );
            let source = if supplied.is_some() {
                "指定"
            } else {
                "自動"
            };
            ui.label(format!("現在　{source} {area_mm2}"));
            let enter = response.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            match crate::tables::steel_attrs::parse_positive_input(&text, label) {
                Ok(value) if enter && value != supplied => {
                    command = Some(match value {
                        Some(value) => Box::new(SetSectionField { id, field, value }),
                        None => Box::new(ResetSectionShearArea { id, field }),
                    });
                }
                Err(reason) => {
                    ui.colored_label(crate::theme::ERROR_RED, reason);
                    if enter {
                        response.request_focus();
                    }
                }
                _ => {}
            }
            if response.has_focus() {
                *input = Some((input_id, text));
            }
        });
    }
    command
}

fn steel_h_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("H せい:");
        num_field(ui, &mut d.h);
        ui.label("B 幅:");
        num_field(ui, &mut d.b);
        ui.label("tw:");
        num_field(ui, &mut d.tw);
        ui.label("tf:");
        num_field(ui, &mut d.tf);
        ui.label("フィレット半径 [mm]（空欄・0＝直角）:");
        radius_field(ui, &mut d.r, "0で算定");
    });
}

fn steel_box_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("H せい:");
        num_field(ui, &mut d.h);
        ui.label("B 幅:");
        num_field(ui, &mut d.b);
        ui.label("t1 左右板厚:");
        num_field(ui, &mut d.t);
        ui.label("t2 上下板厚:");
        num_field(ui, &mut d.horizontal_thick);
        ui.label("角R [mm]（0＝直角）:");
        radius_field(ui, &mut d.r, "未知");
    });
}

fn radius_field(ui: &mut egui::Ui, radius: &mut Option<f64>, unset_label: &str) -> bool {
    let mut known = radius.is_some();
    let mut changed = ui.checkbox(&mut known, "寸法既知").changed();
    if changed {
        *radius = known.then_some(0.0);
    }
    if let Some(value) = radius {
        changed |= ui.add(egui::DragValue::new(value).speed(1.0)).changed();
    } else {
        ui.label(unset_label);
    }
    changed
}

fn steel_angle_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("A 脚長:");
        num_field(ui, &mut d.leg_a);
        ui.label("B 脚長:");
        num_field(ui, &mut d.leg_b);
        ui.label("t 厚:");
        num_field(ui, &mut d.leg_thick);
    });
}

fn steel_channel_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("H せい:");
        num_field(ui, &mut d.h);
        ui.label("B 幅:");
        num_field(ui, &mut d.b);
        ui.label("tw:");
        num_field(ui, &mut d.tw);
        ui.label("tf:");
        num_field(ui, &mut d.tf);
    });
}

fn steel_pipe_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("D 外径:");
        num_field(ui, &mut d.outer_dia);
        ui.label("t 板厚:");
        num_field(ui, &mut d.thick);
    });
}

fn steel_flat_bar_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("B 幅:");
        num_field(ui, &mut d.b);
        ui.label("t 板厚:");
        num_field(ui, &mut d.t);
    });
}

fn steel_round_bar_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("D 径:");
        num_field(ui, &mut d.outer_dia);
    });
}

fn rc_rect_dimensions(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("B 幅:");
        num_field(ui, &mut d.rc_b);
        ui.label("D せい:");
        num_field(ui, &mut d.rc_d);
    });
}

fn rc_beam_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    rc_rect_dimensions(ui, d);
    rc_common_fields(ui, d);
    rebar_layers(ui, "上端筋", &mut d.main_top);
    rebar_layers(ui, "下端筋", &mut d.main_bottom);
    ui.horizontal(|ui| {
        ui.label("あばら筋 径:");
        size_field(ui, "sec_beam_stirrup_dia", &mut d.shear_dia);
        ui.label("ピッチ:");
        num_field(ui, &mut d.shear_pitch);
        ui.label("脚数:");
        int_field(ui, &mut d.shear_legs);
    });
}

fn rc_rect_column_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    rc_rect_dimensions(ui, d);
    rc_common_fields(ui, d);
    rebar_layers(ui, "X 主筋", &mut d.main_x);
    rebar_layers(ui, "Y 主筋", &mut d.main_y);
    ui.horizontal(|ui| {
        ui.label("帯筋 径:");
        size_field(ui, "sec_column_hoop_dia", &mut d.shear_dia);
        ui.label("ピッチ:");
        num_field(ui, &mut d.shear_pitch);
        ui.label("X 脚数:");
        int_field(ui, &mut d.shear_legs_x);
        ui.label("Y 脚数:");
        int_field(ui, &mut d.shear_legs_y);
    });
}

fn rc_circle_column_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.horizontal(|ui| {
        ui.label("D 径:");
        num_field(ui, &mut d.rc_d);
    });
    rc_common_fields(ui, d);
    ui.horizontal(|ui| {
        ui.label("主筋 総本数:");
        int_field(ui, &mut d.circle_count);
        ui.label("帯筋 径:");
        size_field(ui, "sec_circle_hoop_dia", &mut d.shear_dia);
        ui.label("ピッチ:");
        num_field(ui, &mut d.shear_pitch);
    });
    let label = |kind| match kind {
        CircleColumnHoopKind::SingleSpiral => "一重の円形スパイラル筋",
        CircleColumnHoopKind::WeldedClosed => "溶接閉鎖型",
        CircleColumnHoopKind::Other => "その他・未特定",
    };
    egui::ComboBox::from_label("帯筋形式")
        .selected_text(label(d.circle_hoop_kind))
        .show_ui(ui, |ui| {
            for kind in [
                CircleColumnHoopKind::SingleSpiral,
                CircleColumnHoopKind::WeldedClosed,
                CircleColumnHoopKind::Other,
            ] {
                ui.selectable_value(&mut d.circle_hoop_kind, kind, label(kind));
            }
        });
}

fn rc_common_fields(ui: &mut egui::Ui, d: &mut SectionEditorDraft) {
    ui.separator();
    ui.strong("配筋");
    ui.label("鉄筋・せん断補強筋の材料は断面テーブルで割り当てます");
    ui.horizontal(|ui| {
        ui.label("主筋径:");
        size_field(ui, "sec_main_dia", &mut d.main_dia);
        ui.label("かぶり:");
        num_field(ui, &mut d.cover);
    });
}

fn rebar_layers(ui: &mut egui::Ui, label: &str, layers: &mut Vec<u32>) {
    ui.strong(label);
    let mut remove = None;
    for (index, count) in layers.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            ui.label(format!("段{} 本数:", index + 1));
            int_field(ui, count);
            if ui.button("削除").clicked() {
                remove = Some(index);
            }
        });
    }
    if let Some(index) = remove {
        layers.remove(index);
    }
    if ui.button("段を追加").clicked() {
        layers.push(3);
    }
}

fn empty_wall_bars() -> WallBars {
    let bar = WallBar {
        dia: StandardRebar::D10,
        pitch_mm: 0.,
        double: false,
    };
    WallBars {
        vertical: bar,
        horizontal: bar,
    }
}

fn wall_bar_fields(ui: &mut egui::Ui, draft: &mut SectionEditorDraft) {
    for (label, bar) in [
        ("縦筋", &mut draft.wall_bars.vertical),
        ("横筋", &mut draft.wall_bars.horizontal),
    ] {
        ui.horizontal_wrapped(|ui| {
            ui.label(label);
            egui::ComboBox::from_id_salt(("rc_wall", label))
                .selected_text(bar.dia.to_string())
                .show_ui(ui, |ui| {
                    for dia in StandardRebar::ALL {
                        ui.selectable_value(&mut bar.dia, dia, dia.to_string());
                    }
                });
            ui.label("間隔 [mm]");
            ui.add(egui::DragValue::new(&mut bar.pitch_mm).speed(1.));
            ui.selectable_value(&mut bar.double, false, "単配筋");
            ui.selectable_value(&mut bar.double, true, "複配筋");
        });
    }
    if let ([Some(v), Some(h)], Some(minimum)) = (
        draft.wall_bars.ratios(draft.thick),
        draft.wall_bars.minimum_ratio(draft.thick),
    ) {
        ui.label(format!(
            "縦筋比 {:.4}%　横筋比 {:.4}%　直交最小筋比 {:.4}%",
            100. * v,
            100. * h,
            100. * minimum
        ));
    }
    ui.label("壁の配置前に断面表で縦筋・横筋の材料も指定してください。");
}

fn size_field(ui: &mut egui::Ui, id: &str, val: &mut RebarSize) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(val.to_string())
        .show_ui(ui, |ui| {
            for size in StandardRebar::ALL {
                ui.selectable_value(val, RebarSize::Standard(size), size.to_string());
            }
            if ui
                .selectable_label(matches!(val, RebarSize::DiameterMm(_)), "数値径を入力")
                .clicked()
            {
                *val = RebarSize::DiameterMm(val.designation_or_diameter_mm());
            }
        });
    if let RebarSize::DiameterMm(diameter) = val {
        ui.add(
            egui::DragValue::new(diameter)
                .speed(0.1)
                .range(0.0..=f64::MAX)
                .clamp_existing_to_range(false),
        )
        .on_hover_text("数値径 [mm]");
    }
}

fn num_field(ui: &mut egui::Ui, val: &mut f64) {
    ui.add(
        egui::DragValue::new(val)
            .speed(1.0)
            .range(0.0..=1e6)
            .clamp_existing_to_range(false)
            .max_decimals(1),
    );
}

fn int_field(ui: &mut egui::Ui, val: &mut u32) {
    let mut tmp = *val as f64;
    let resp = ui.add(
        egui::DragValue::new(&mut tmp)
            .speed(1.0)
            .range(0.0..=10_000.0)
            .clamp_existing_to_range(false)
            .max_decimals(0),
    );
    if resp.changed() {
        let n = tmp.round() as u32;
        if n != *val {
            *val = n;
        }
    }
}

/// 空白のみの入力は「未設定」として `None` にする。
fn non_empty(s: &str) -> Option<String> {
    let t = s.trim();
    (!t.is_empty()).then(|| t.to_string())
}

fn sync_selected_section(draft: &mut SectionEditorDraft, section: Option<&Section>) {
    let Some(section) = section else {
        draft.synced_focus = None;
        draft.synced_shape = None;
        draft.synced_frame_use = None;
        return;
    };
    let focus_changed = draft.synced_focus != Some(section.id);
    if focus_changed {
        draft.name = section.name.clone();
        draft.floor = section.floor.clone().unwrap_or_default();
        draft.synced_focus = Some(section.id);
    }
    let shape_changed = focus_changed
        || !sepika_app::app::same_loaded_shape(draft.synced_shape.as_ref(), section.shape.as_ref());
    if shape_changed {
        if section
            .shape
            .as_ref()
            .is_some_and(|shape| sync_concrete_shape(draft, shape))
        {
            draft.shape_origin = ShapeDraftOrigin::CurrentSelection;
        } else if draft.shape_origin == ShapeDraftOrigin::CurrentSelection {
            draft.shape_origin = ShapeDraftOrigin::PreviousSelection;
        }
        draft.synced_shape.clone_from(&section.shape);
    }
    if shape_changed || draft.synced_frame_use != section.frame_use {
        draft.frame_use = section.frame_use;
        draft.synced_frame_use = section.frame_use;
    }
}

fn sync_concrete_shape(draft: &mut SectionEditorDraft, shape: &SectionShape) -> bool {
    match shape {
        SectionShape::RcBeamRect { b, d, rebar } => {
            draft.kind = ShapeKind::RcBeamRect;
            (draft.rc_b, draft.rc_d) = (*b, *d);
            draft.main_dia = rebar.main_dia;
            draft.main_top.clone_from(&rebar.top);
            draft.main_bottom.clone_from(&rebar.bottom);
            draft.cover = rebar.cover;
            draft.shear_dia = rebar.stirrup.dia;
            draft.shear_pitch = rebar.stirrup.pitch;
            draft.shear_legs = rebar.stirrup.legs;
        }
        SectionShape::RcColumnRect { b, d, rebar } => {
            draft.kind = ShapeKind::RcColumnRect;
            (draft.rc_b, draft.rc_d) = (*b, *d);
            draft.main_dia = rebar.main_dia;
            draft.main_x.clone_from(&rebar.x);
            draft.main_y.clone_from(&rebar.y);
            draft.cover = rebar.cover;
            draft.shear_dia = rebar.hoop.dia;
            draft.shear_pitch = rebar.hoop.pitch;
            draft.shear_legs_x = rebar.hoop.legs_x;
            draft.shear_legs_y = rebar.hoop.legs_y;
        }
        SectionShape::RcColumnCircle { d, rebar } => {
            draft.kind = ShapeKind::RcColumnCircle;
            draft.rc_d = *d;
            draft.main_dia = rebar.main_dia;
            draft.circle_count = rebar.count;
            draft.cover = rebar.cover;
            draft.shear_dia = rebar.hoop.dia;
            draft.shear_pitch = rebar.hoop.pitch;
            draft.circle_hoop_kind = rebar.hoop.kind;
        }
        SectionShape::RcWall {
            thickness, bars, ..
        } => {
            draft.kind = ShapeKind::RcWall;
            draft.thick = *thickness;
            draft.wall_bars = *bars;
        }
        _ => return false,
    }
    true
}

fn build_shape(d: &SectionEditorDraft) -> SectionShape {
    match d.kind {
        ShapeKind::SteelH => SectionShape::SteelH {
            height: d.h,
            width: d.b,
            web_thick: d.tw,
            flange_thick: d.tf,
            root_r: d.r,
        },
        ShapeKind::SteelBox => SectionShape::SteelBox {
            height: d.h,
            width: d.b,
            thick: d.t,
            horizontal_thick: d.horizontal_thick,
            corner_r: d.r,
        },
        ShapeKind::SteelAngle => SectionShape::SteelAngle {
            leg_a: d.leg_a,
            leg_b: d.leg_b,
            thick: d.leg_thick,
        },
        ShapeKind::SteelChannel => SectionShape::SteelChannel {
            height: d.h,
            width: d.b,
            web_thick: d.tw,
            flange_thick: d.tf,
        },
        ShapeKind::SteelTee => SectionShape::SteelTee {
            height: d.h,
            width: d.b,
            web_thick: d.tw,
            flange_thick: d.tf,
        },
        ShapeKind::SteelPipe => SectionShape::SteelPipe {
            outer_dia: d.outer_dia,
            thick: d.thick,
        },
        ShapeKind::SteelFlatBar => SectionShape::SteelFlatBar {
            width: d.b,
            thick: d.t,
        },
        ShapeKind::SteelRoundBar => SectionShape::SteelRoundBar { dia: d.outer_dia },
        ShapeKind::RcBeamRect => {
            let rebar = RcBeamRebar {
                main_dia: d.main_dia,
                top: d.main_top.clone(),
                bottom: d.main_bottom.clone(),
                cover: d.cover,
                stirrup: BeamStirrup {
                    dia: d.shear_dia,
                    pitch: d.shear_pitch,
                    legs: d.shear_legs,
                },
            };
            SectionShape::RcBeamRect {
                b: d.rc_b,
                d: d.rc_d,
                rebar,
            }
        }
        ShapeKind::RcColumnRect => {
            let rebar = RcRectColumnRebar {
                main_dia: d.main_dia,
                x: d.main_x.clone(),
                y: d.main_y.clone(),
                cover: d.cover,
                hoop: RectColumnHoop {
                    dia: d.shear_dia,
                    pitch: d.shear_pitch,
                    legs_x: d.shear_legs_x,
                    legs_y: d.shear_legs_y,
                },
            };
            SectionShape::RcColumnRect {
                b: d.rc_b,
                d: d.rc_d,
                rebar,
            }
        }
        ShapeKind::RcColumnCircle => SectionShape::RcColumnCircle {
            d: d.rc_d,
            rebar: RcCircleColumnRebar {
                main_dia: d.main_dia,
                count: d.circle_count,
                cover: d.cover,
                hoop: CircleColumnHoop {
                    dia: d.shear_dia,
                    pitch: d.shear_pitch,
                    kind: d.circle_hoop_kind,
                },
            },
        },
        ShapeKind::RcSlab => SectionShape::RcSlab { thickness: d.thick },
        ShapeKind::RcWall => SectionShape::rc_wall(d.thick, d.wall_bars),
    }
}

/// 選択中の断面へ仕口パネルの板厚を入力する欄。
fn panel_thickness_field(
    ui: &mut egui::Ui,
    sid: SectionId,
    section: &Section,
    pending: &mut Option<(SectionId, f64)>,
) {
    let current = section.panel_thickness.unwrap_or(0.0);
    let id_buf = ui.id().with(("panel_thickness", sid.0));
    let mut buf: String = ui.data_mut(|d| d.get_temp(id_buf)).unwrap_or_else(|| {
        if current > 0.0 {
            format!("{current:.1}")
        } else {
            String::new()
        }
    });

    ui.horizontal(|ui| {
        ui.label("パネル板厚 tp [mm]");
        let resp = ui.add(egui::TextEdit::singleline(&mut buf).desired_width(60.0));
        let help = if matches!(section.shape, Some(SectionShape::SteelPipe { .. })) {
            "円形鋼管の仕口パネルの板厚。解析では全周で一様な厚さを入力します。\
             板厚中心径を保ったときに内径が正になる厚さを指定してください。\
             空欄・0なら鋼管の実壁厚を使います。"
        } else {
            "柱梁接合部の仕口パネルの板厚。ダイアフラム補強・ダブラープレートで\
             増厚した場合に入力します。空欄・0なら柱の断面形状から算定します\
             （H 形の強軸＝ウェブ厚、弱軸＝フランジ厚、鋼管＝壁厚）。"
        };
        let resp = resp.on_hover_text(help);
        if resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
            let value = buf.trim().parse::<f64>().unwrap_or(0.0).max(0.0);
            if (value - current).abs() > 1e-9 {
                *pending = Some((sid, value));
            }
        }
        if current > 0.0 {
            ui.label("（形状からの算定値を上書き中）");
        }
    });

    ui.data_mut(|d| d.insert_temp(id_buf, buf));
}
#[cfg(test)]
mod tests {
    use super::*;

    fn render_size_field(
        context: &egui::Context,
        val: &mut RebarSize,
        events: Vec<egui::Event>,
    ) -> Vec<(String, egui::Rect)> {
        let output = context.run_ui(
            egui::RawInput {
                events,
                ..Default::default()
            },
            |ui| size_field(ui, "test_rebar_dia", val),
        );
        rendered_text(&output)
    }

    fn rendered_text(output: &egui::FullOutput) -> Vec<(String, egui::Rect)> {
        fn collect(shape: &egui::Shape, texts: &mut Vec<(String, egui::Rect)>) {
            match shape {
                egui::Shape::Text(text) => texts.push((
                    text.galley.text().to_owned(),
                    text.galley.rect.translate(text.pos.to_vec2()),
                )),
                egui::Shape::Vec(shapes) => {
                    for shape in shapes {
                        collect(shape, texts);
                    }
                }
                _ => {}
            }
        }
        let mut texts = Vec::new();
        for shape in &output.shapes {
            collect(&shape.shape, &mut texts);
        }
        texts
    }

    #[test]
    fn wall_editor_requires_both_bar_spacings_instead_of_guessing_from_ratios() {
        let mut app = App::default();
        let sid = SectionId(0);
        let shape = SectionShape::RcWall {
            thickness: 180.0,
            bars: {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                WallBars::both(WallBar::single(StandardRebar::D10, 0.0))
            },
        };
        assert!(app.load_model(sepika_core::model::Model {
            sections: vec![sepika_core::model::Section {
                frame_use: Some(FrameSectionUse::Wall),
                ..shape.to_section(sid, "W1".into())
            }],
            ..Default::default()
        }));
        app.ui.scoped.nav.focus_section = Some(sid);

        let output = egui::Context::default().run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, &mut app)
        });
        let text = rendered_text(&output);
        for label in ["縦筋", "横筋", "間隔 [mm]", "単配筋", "複配筋"] {
            assert!(text.iter().any(|(actual, _)| actual == label), "{text:?}");
        }
        assert!(!text.iter().any(|(label, _)| label.contains("概算数量")));
    }

    fn click_at(pos: egui::Pos2) -> Vec<egui::Event> {
        vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: Default::default(),
            },
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: Default::default(),
            },
        ]
    }

    #[test]
    fn rebar_size_display_preserves_numeric_diameter_and_section_data() {
        for (dia, label) in [
            (RebarSize::DiameterMm(28.6), "28.6 mm"),
            (RebarSize::DiameterMm(19.0), "19 mm"),
            (RebarSize::Standard(StandardRebar::D19), "D19"),
            (RebarSize::Standard(StandardRebar::D29), "D29"),
        ] {
            for kind in [
                ShapeKind::RcBeamRect,
                ShapeKind::RcColumnRect,
                ShapeKind::RcColumnCircle,
            ] {
                let mut draft = SectionEditorDraft {
                    kind,
                    main_dia: dia,
                    shear_dia: dia,
                    ..Default::default()
                };
                let shape = build_shape(&draft);
                let mut reopened = SectionEditorDraft::default();
                sync_concrete_shape(&mut reopened, &shape);
                assert_eq!(build_shape(&reopened), shape);
                let context = egui::Context::default();
                for value in [&mut draft.main_dia, &mut draft.shear_dia] {
                    let texts = render_size_field(&context, value, Vec::new());
                    assert!(texts.iter().any(|(text, _)| text == label), "{texts:?}");
                    assert_eq!(*value, dia);
                }
                let after = build_shape(&draft);
                assert_eq!(after, shape);
            }
        }
    }

    #[test]
    fn rebar_size_selection_replaces_numeric_diameter_with_standard_size() {
        for target in [StandardRebar::D25, StandardRebar::D29] {
            let context = egui::Context::default();
            let mut dia = RebarSize::DiameterMm(28.6);
            let texts = render_size_field(&context, &mut dia, Vec::new());
            let button = texts.iter().find(|(text, _)| text == "28.6 mm").unwrap().1;
            render_size_field(&context, &mut dia, click_at(button.center()));
            let texts = render_size_field(&context, &mut dia, Vec::new());
            assert_eq!(dia, RebarSize::DiameterMm(28.6));
            assert!(!texts.iter().any(|(text, _)| text == "D28"));
            let option = texts
                .iter()
                .find(|(text, _)| text == &target.to_string())
                .unwrap()
                .1;
            render_size_field(&context, &mut dia, click_at(option.center()));
            assert_eq!(dia, RebarSize::Standard(target));
            let texts = render_size_field(&context, &mut dia, Vec::new());
            assert!(texts.iter().any(|(text, _)| text == &target.to_string()));
        }
    }

    #[test]
    fn editing_rebar_size_preserves_loaded_layer_counts_including_invalid_gaps() {
        let shape = SectionShape::RcBeamRect {
            b: 400.0,
            d: 600.0,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(19.0),
                top: vec![3, 0, 2],
                bottom: vec![3],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::Standard(StandardRebar::D10),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        };
        let mut draft = SectionEditorDraft::default();
        sync_concrete_shape(&mut draft, &shape);
        draft.main_dia = RebarSize::Standard(StandardRebar::D19);
        let edited = build_shape(&draft);
        assert!(matches!(
            edited.validate_rebar(),
            Err(sepika_core::error::RebarGeometryError::InvalidLayer {
                layer: 1,
                count: 0,
                ..
            })
        ));
        let SectionShape::RcBeamRect { rebar, .. } = edited else {
            unreachable!()
        };
        assert_eq!(rebar.top, [3, 0, 2]);
        assert_eq!(rebar.main_dia, RebarSize::Standard(StandardRebar::D19));
    }

    #[test]
    fn rebar_form_keeps_loaded_dimensions_outside_the_interactive_range() {
        let source = SectionEditorDraft {
            kind: ShapeKind::RcBeamRect,
            shear_pitch: 2_000_000.0,
            shear_legs: 10_001,
            ..Default::default()
        };
        let shape = build_shape(&source);
        assert!(shape.validate_rebar().is_ok());
        let mut draft = SectionEditorDraft::default();
        sync_concrete_shape(&mut draft, &shape);
        let context = egui::Context::default();
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            rc_beam_fields(ui, &mut draft)
        });
        draft.main_dia = RebarSize::DiameterMm(19.0);
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            rc_beam_fields(ui, &mut draft)
        });

        let SectionShape::RcBeamRect { rebar, .. } = build_shape(&draft) else {
            unreachable!()
        };
        assert_eq!(rebar.main_dia, RebarSize::DiameterMm(19.0));
        assert_eq!(rebar.stirrup.pitch, source.shear_pitch);
        assert_eq!(rebar.stirrup.legs, source.shear_legs);
    }

    #[test]
    fn selected_rebar_draft_updates_on_undo_and_redo_without_overwriting_unapplied_edits() {
        let sid = SectionId(0);
        let standard_size = RebarSize::Standard(StandardRebar::D19);
        let numeric_size = RebarSize::DiameterMm(19.0);
        let mut draft = SectionEditorDraft {
            kind: ShapeKind::RcBeamRect,
            ..Default::default()
        };
        let mut section = build_shape(&draft).to_section(sid, "梁".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        let mut model = sepika_core::model::Model {
            sections: vec![section],
            ..Default::default()
        };
        let mut undo = sepika_edit::UndoStack::new();
        sync_selected_section(&mut draft, Some(&model.sections[0]));
        assert_eq!(draft.main_dia, standard_size);

        draft.main_dia = numeric_size;
        sync_selected_section(&mut draft, Some(&model.sections[0]));
        assert_eq!(draft.main_dia, numeric_size);
        assert!(undo.run(
            &mut model,
            Box::new(EditSectionShape {
                section: sid,
                new_shape: build_shape(&draft),
                frame_use: Some(FrameSectionUse::Girder),
            })
        ));
        sync_selected_section(&mut draft, Some(&model.sections[0]));
        assert_eq!(draft.main_dia, numeric_size);
        undo.undo(&mut model);
        sync_selected_section(&mut draft, Some(&model.sections[0]));
        assert_eq!(draft.main_dia, standard_size);
        undo.redo(&mut model);
        sync_selected_section(&mut draft, Some(&model.sections[0]));
        assert_eq!(draft.main_dia, numeric_size);
    }

    #[test]
    fn editing_an_rc_post_preserves_use_and_rejects_an_assigned_use_change() {
        use sepika_core::model::{
            Model, SecondaryMember, SecondaryMemberEnds, SecondaryMemberKind,
        };

        let sid = SectionId(0);
        let source = SectionEditorDraft {
            kind: ShapeKind::RcColumnRect,
            ..Default::default()
        };
        let shape = build_shape(&source);
        let mut section = shape.to_section(sid, "間柱".into());
        section.frame_use = Some(FrameSectionUse::Post);
        let mut app = App::default();
        assert!(app.load_model(Model {
            sections: vec![section],
            unassigned_posts: vec![SecondaryMember {
                kind: SecondaryMemberKind::Post,
                ends: SecondaryMemberEnds::Detached([[0.0; 3], [0.0, 0.0, 3_000.0]]),
                section: Some(sid),
                ..Default::default()
            }],
            ..Default::default()
        }));
        app.ui.scoped.nav.focus_section = Some(sid);
        let context = egui::Context::default();
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, &mut app)
        });
        assert_eq!(
            app.ui.scoped.section_draft.frame_use,
            Some(FrameSectionUse::Post)
        );

        let numeric = RebarSize::DiameterMm(19.0);
        app.ui.scoped.section_draft.main_dia = numeric;
        let apply = "✏ 選択断面へ適用";
        click_panel_text(&context, &mut app, apply);
        let section = &app.session.core.model.sections[0];
        assert_eq!(section.frame_use, Some(FrameSectionUse::Post));
        assert_eq!(
            section.shape.as_ref().unwrap().rebar_sizes(),
            Some((numeric, source.shear_dia))
        );
        let edited_shape = section.shape.clone().unwrap();

        let before = app.session.core.model.clone();
        let revision = app.session.core.scoped.undo.revision();
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, &mut app)
        });
        app.ui.scoped.section_draft.frame_use = Some(FrameSectionUse::Column);
        click_panel_text(&context, &mut app, apply);
        assert!(app.session.core.model.eq_ignoring_dofmap(&before));
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_deref()
            .unwrap()
            .contains("割当中"));
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        let draft = &mut app.ui.scoped.section_draft;
        sync_selected_section(draft, Some(&app.session.core.model.sections[0]));
        assert_eq!(draft.frame_use, Some(FrameSectionUse::Post));
        app.session
            .core
            .scoped
            .undo
            .redo(&mut app.session.core.model);
        sync_selected_section(draft, Some(&app.session.core.model.sections[0]));
        assert_eq!(draft.frame_use, Some(FrameSectionUse::Post));
        assert_eq!(build_shape(draft), edited_shape);
    }

    fn click_panel_text(context: &egui::Context, app: &mut App, label: &str) {
        let output = context.run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, app)
        });
        let point = rendered_text(&output)
            .into_iter()
            .find(|(text, _)| text == label)
            .unwrap_or_else(|| panic!("missing control {label}"))
            .1
            .center();
        for pressed in [true, false] {
            let _ = context.run_ui(
                egui::RawInput {
                    events: vec![
                        egui::Event::PointerMoved(point),
                        egui::Event::PointerButton {
                            pos: point,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: Default::default(),
                        },
                    ],
                    ..Default::default()
                },
                |ui| section_editor_panel(ui, app),
            );
        }
    }

    #[test]
    fn せん断有効断面積を方向別に指定し空欄で片方向を自動に戻す() {
        let context = egui::Context::default();
        let mut app = App::default();
        let id = SectionId(0);
        let mut section = build_shape(&SectionEditorDraft {
            tf: 13.,
            r: Some(0.),
            ..Default::default()
        })
        .to_section(id, "G1".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        assert!(app.load_model(sepika_core::model::Model {
            sections: vec![section],
            ..Default::default()
        }));
        app.ui.scoped.nav.focus_section = Some(id);
        let draw = |app: &mut App, events| {
            context.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| {
                    section_editor_panel(ui, app);
                },
            )
        };
        let enter = |app: &mut App, label: &str, text: &str| {
            let revision = app.session.core.scoped.undo.revision();
            let input = egui::Id::new(("section_shear_area", id, label, revision));
            let _ = draw(app, vec![]);
            context.memory_mut(|m| m.request_focus(input));
            let _ = draw(app, vec![]);
            let key = |key, modifiers| egui::Event::Key {
                key,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers,
            };
            let _ = draw(
                app,
                vec![
                    key(egui::Key::A, egui::Modifiers::COMMAND),
                    key(egui::Key::Backspace, egui::Modifiers::NONE),
                    egui::Event::Text(text.into()),
                ],
            );
            let _ = draw(app, vec![key(egui::Key::Enter, egui::Modifiers::NONE)]);
        };
        let output = draw(&mut app, vec![]);
        let labels = rendered_text(&output);
        assert!(labels.iter().any(|(text, _)| text == "現在　自動 3200"));
        assert!(labels.iter().any(|(text, _)| text == "現在　自動 5200"));
        enter(&mut app, "Asz（Qy）", "1234.56789");
        let section = &app.session.core.model.sections[0];
        assert_eq!(section.as_z, 1234.56789);
        assert_eq!(section.property_basis.as_z, PropertyBasis::Supplied);
        assert_eq!(section.property_basis.as_y, PropertyBasis::Shape);
        enter(&mut app, "Asy（Qz）", "4500");
        enter(&mut app, "Asy（Qz）", "NaN");
        assert_eq!(app.session.core.model.sections[0].as_y, 4500.);
        app.ui.scoped.nav.focus_section = None;
        let _ = draw(&mut app, vec![]);
        app.ui.scoped.nav.focus_section = Some(id);
        let output = draw(&mut app, vec![]);
        assert!(!rendered_text(&output).iter().any(|(text, _)| text == "NaN"));
        enter(&mut app, "Asy（Qz）", "");
        let section = &app.session.core.model.sections[0];
        assert_eq!((section.as_z, section.as_y), (1234.56789, 5200.));
        assert_eq!(section.property_basis.as_y, PropertyBasis::Shape);
        let output = draw(&mut app, vec![]);
        assert!(rendered_text(&output)
            .iter()
            .any(|(text, _)| text == "現在　指定 1234.56789"));
    }

    #[test]
    fn gui_registration_requires_a_section_use() {
        let context = egui::Context::default();
        let mut app = App::default();
        app.ui.scoped.section_draft.r = Some(0.0);
        click_panel_text(&context, &mut app, "+ 追加");
        assert!(app.session.core.model.sections.is_empty());
        assert!(!app.session.core.scoped.undo.can_undo());

        app.ui.scoped.section_draft.frame_use = Some(FrameSectionUse::Beam);
        click_panel_text(&context, &mut app, "+ 追加");
        assert_eq!(app.session.core.model.sections.len(), 1);
        assert_eq!(
            app.session.core.model.sections[0].frame_use,
            Some(FrameSectionUse::Beam)
        );
    }

    #[test]
    fn changing_to_a_steel_section_requires_choosing_a_shape_before_applying() {
        use sepika_core::model::Model;
        let concrete_id = SectionId(0);
        let steel_id = SectionId(1);
        let other_steel_id = SectionId(2);
        let rc = build_shape(&SectionEditorDraft {
            kind: ShapeKind::RcBeamRect,
            ..Default::default()
        });
        let steel_form = SectionEditorDraft {
            r: Some(0.0),
            ..Default::default()
        };
        let steel = build_shape(&SectionEditorDraft {
            h: 450.0,
            ..steel_form.clone()
        });
        let mut app = App::default();
        assert!(app.load_model(Model {
            sections: vec![
                rc.to_section(concrete_id, "RC梁".into()),
                steel.to_section(steel_id, "鋼梁".into()),
                steel.to_section(other_steel_id, "鋼梁2".into()),
            ]
            .into_iter()
            .map(|mut section| {
                section.frame_use = Some(FrameSectionUse::Girder);
                section
            })
            .collect(),
            ..Default::default()
        }));
        app.ui.scoped.section_draft = steel_form.clone();
        let context = egui::Context::default();
        let apply = "✏ 選択断面へ適用";

        app.ui.scoped.nav.focus_section = Some(concrete_id);
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, &mut app)
        });
        assert_eq!(app.ui.scoped.section_draft.kind, ShapeKind::RcBeamRect);
        click_panel_text(&context, &mut app, ShapeKind::RcColumnRect.label());
        assert_eq!(app.ui.scoped.section_draft.kind, ShapeKind::RcColumnRect);
        app.ui.scoped.nav.focus_section = Some(steel_id);
        click_panel_text(&context, &mut app, apply);
        assert_eq!(
            app.session.core.model.sections[1].shape.as_ref(),
            Some(&steel)
        );

        assert!(app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(EditSectionShape {
                section: steel_id,
                new_shape: rc.clone(),
                frame_use: Some(FrameSectionUse::Girder),
            })
        ));
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, &mut app)
        });
        assert_eq!(app.ui.scoped.section_draft.kind, ShapeKind::RcBeamRect);
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        click_panel_text(&context, &mut app, apply);
        assert_eq!(
            app.session.core.model.sections[1].shape.as_ref(),
            Some(&steel)
        );

        click_panel_text(&context, &mut app, ShapeKind::SteelH.label());
        click_panel_text(&context, &mut app, apply);
        assert_eq!(
            app.session.core.model.sections[1].shape,
            Some(build_shape(&steel_form))
        );

        app.ui.scoped.nav.focus_section = Some(other_steel_id);
        click_panel_text(&context, &mut app, apply);
        assert_eq!(
            app.session.core.model.sections[2].shape.as_ref(),
            Some(&steel)
        );
    }

    #[test]
    fn selected_rebar_draft_can_repair_a_nan_diameter_from_ovika() {
        use sepika_core::model::PropertyBasis;

        const DIRECT_J_MM4: f64 = 2.5e9;
        let sid = SectionId(0);
        let source = SectionEditorDraft {
            kind: ShapeKind::RcBeamRect,
            ..Default::default()
        };
        let mut section = build_shape(&source).to_section(sid, "梁".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        section.j = DIRECT_J_MM4;
        section.property_basis.j = PropertyBasis::Supplied;
        section.panel_thickness = Some(24.0);
        let Some(SectionShape::RcBeamRect { rebar, .. }) = section.shape.as_mut() else {
            unreachable!()
        };
        rebar.main_dia = RebarSize::DiameterMm(f64::NAN);
        let model = sepika_core::model::Model {
            sections: vec![section],
            ..Default::default()
        };
        let path =
            std::env::temp_dir().join(format!("sepika-1584-nan-{}.ovika", uuid::Uuid::new_v4()));
        sepika_io::ovika::save_ovika(&path, &model, Default::default()).unwrap();
        let mut app = App::default();
        app.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        app.ui.scoped.nav.focus_section = Some(sid);
        let context = egui::Context::default();
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, &mut app)
        });
        assert!(matches!(
            app.ui.scoped.section_draft.main_dia,
            RebarSize::DiameterMm(diameter) if diameter.is_nan()
        ));

        app.ui.scoped.section_draft.main_dia = RebarSize::Standard(StandardRebar::D19);
        let _ = context.run_ui(egui::RawInput::default(), |ui| {
            section_editor_panel(ui, &mut app)
        });
        let repaired_shape = build_shape(&app.ui.scoped.section_draft);
        assert!(repaired_shape.validate_rebar().is_ok());
        assert!(app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(EditSectionShape {
                section: sid,
                new_shape: repaired_shape,
                frame_use: Some(FrameSectionUse::Girder),
            })
        ));
        let section = &app.session.core.model.sections[0];
        assert_eq!(
            section.shape.as_ref().unwrap().rebar_sizes(),
            Some((RebarSize::Standard(StandardRebar::D19), source.shear_dia)),
        );
        assert_eq!(section.resolved_j().unwrap(), DIRECT_J_MM4);
        assert_eq!(section.property_basis.j, PropertyBasis::Supplied);
        assert_eq!(section.panel_thickness, Some(24.0));
    }

    #[test]
    fn wall_edit_recomputes_ratios_from_standard_bar_areas_layers_and_thickness() {
        let mut draft = SectionEditorDraft {
            kind: ShapeKind::RcWall,
            thick: 200.,
            ..Default::default()
        };
        assert!(build_shape(&draft)
            .validate_wall_bars()
            .unwrap_err()
            .contains("縦筋"));
        draft.wall_bars.vertical = WallBar {
            dia: StandardRebar::D13,
            pitch_mm: 200.,
            double: true,
        };
        assert!(build_shape(&draft)
            .validate_wall_bars()
            .unwrap_err()
            .contains("横筋"));
        draft.wall_bars.horizontal.pitch_mm = 100.;
        let shape = build_shape(&draft);
        assert!(shape.validate_wall_bars().is_ok());
        let mut restored = SectionEditorDraft::default();
        sync_concrete_shape(&mut restored, &shape);
        assert_eq!(build_shape(&restored), shape);
        let [Some(v), Some(h)] = shape.wall_ratios().unwrap() else {
            panic!()
        };
        assert!((v - 0.006335).abs() < 1e-12 && (h - 0.0035665).abs() < 1e-12);

        restored.thick = 100.;
        assert_eq!(
            build_shape(&restored).wall_ratios().unwrap()[1],
            Some(2. * h)
        );
    }

    #[test]
    fn test_build_shape_steel_h_uses_draft_fields() {
        let d = SectionEditorDraft {
            h: 500.0,
            b: 250.0,
            tw: 10.0,
            tf: 15.0,
            ..SectionEditorDraft::default()
        };
        let s = build_shape(&d);
        if let SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            root_r,
        } = s
        {
            assert_eq!(height, 500.0);
            assert_eq!(width, 250.0);
            assert_eq!(web_thick, 10.0);
            assert_eq!(flange_thick, 15.0);
            assert_eq!(root_r, None);
        } else {
            panic!("expected SteelH");
        }
    }

    #[test]
    fn test_build_shape_surface_radius_states() {
        for r in [None, Some(0.0), Some(13.0)] {
            for kind in [ShapeKind::SteelH, ShapeKind::SteelBox] {
                let draft = SectionEditorDraft {
                    kind,
                    r,
                    ..Default::default()
                };
                let shape = build_shape(&draft);
                let radius = match shape {
                    SectionShape::SteelH { root_r, .. } => root_r,
                    SectionShape::SteelBox { corner_r, .. } => corner_r,
                    _ => panic!("半径入力対象"),
                };
                assert_eq!(radius, r);
            }
        }
    }

    #[test]
    fn test_build_shape_steel_box_wires_corner_r() {
        let d = SectionEditorDraft {
            kind: ShapeKind::SteelBox,
            h: 300.0,
            b: 300.0,
            t: 12.0,
            r: Some(30.0),
            ..SectionEditorDraft::default()
        };
        let s = build_shape(&d);
        if let SectionShape::SteelBox {
            height,
            width,
            thick,
            horizontal_thick: _,
            corner_r,
        } = s
        {
            assert_eq!(height, 300.0);
            assert_eq!(width, 300.0);
            assert_eq!(thick, 12.0);
            assert_eq!(corner_r, Some(30.0));
        } else {
            panic!("expected SteelBox");
        }
        assert_eq!(SectionEditorDraft::default().r, None, "r の既定値は未知");
    }

    #[test]
    fn test_build_shape_rc_kinds_keep_real_rebar() {
        let d = SectionEditorDraft {
            kind: ShapeKind::RcBeamRect,
            rc_b: 400.0,
            rc_d: 800.0,
            main_top: vec![4, 2],
            main_bottom: vec![3, 3],
            ..SectionEditorDraft::default()
        };
        let SectionShape::RcBeamRect { b, d: depth, rebar } = build_shape(&d) else {
            panic!("RcBeamRect");
        };
        assert_eq!((b, depth), (400.0, 800.0));
        assert_eq!(rebar.top, vec![4, 2]);
        assert_eq!(rebar.bottom, vec![3, 3]);

        let d = SectionEditorDraft {
            kind: ShapeKind::RcColumnRect,
            main_x: vec![4, 2],
            main_y: vec![3],
            shear_legs_x: 3,
            shear_legs_y: 4,
            ..SectionEditorDraft::default()
        };
        let SectionShape::RcColumnRect { rebar, .. } = build_shape(&d) else {
            panic!("RcColumnRect");
        };
        assert_eq!(rebar.x, vec![4, 2]);
        assert_eq!(rebar.y, vec![3]);
        assert_eq!((rebar.hoop.legs_x, rebar.hoop.legs_y), (3, 4));
        assert!(SectionShape::RcColumnRect {
            b: 400.0,
            d: 600.0,
            rebar
        }
        .validate_rebar()
        .is_err());

        let d = SectionEditorDraft {
            kind: ShapeKind::RcColumnCircle,
            circle_count: 12,
            ..SectionEditorDraft::default()
        };
        let SectionShape::RcColumnCircle { rebar, .. } = build_shape(&d) else {
            panic!("RcColumnCircle");
        };
        assert_eq!(rebar.count, 12);
        assert!(!ShapeKind::ALL
            .iter()
            .any(|kind| kind.label().contains("円形梁")));
    }

    #[test]
    fn circle_hoop_kind_defaults_to_spiral_and_preserves_explicit_edits() {
        let id = SectionId(0);
        let use_kind = Some(FrameSectionUse::Column);
        let mut draft = SectionEditorDraft {
            kind: ShapeKind::RcColumnCircle,
            frame_use: use_kind,
            ..Default::default()
        };
        let mut model = sepika_core::model::Model::default();
        let mut undo = sepika_edit::UndoStack::new();
        assert!(undo.run(
            &mut model,
            Box::new(AddSectionShape {
                shape: build_shape(&draft),
                new_id: id,
                name: "C1".into(),
                floor: None,
                frame_use: use_kind,
            }),
        ));
        let hoop_kind = |model: &sepika_core::model::Model| {
            model.sections[0]
                .shape
                .as_ref()
                .unwrap()
                .circle_column_rebar()
                .unwrap()
                .hoop
                .kind
        };
        assert_eq!(hoop_kind(&model), CircleColumnHoopKind::SingleSpiral);

        draft.circle_hoop_kind = CircleColumnHoopKind::WeldedClosed;
        let area = model.sections[0].area;
        assert!(undo.run(
            &mut model,
            Box::new(EditSectionShape {
                section: id,
                new_shape: build_shape(&draft),
                frame_use: use_kind,
            }),
        ));
        assert_eq!(hoop_kind(&model), CircleColumnHoopKind::WeldedClosed);
        assert_eq!(model.sections[0].area, area);

        undo.undo(&mut model);
        assert_eq!(hoop_kind(&model), CircleColumnHoopKind::SingleSpiral);
        undo.redo(&mut model);
        let mut reopened = SectionEditorDraft::default();
        sync_selected_section(&mut reopened, model.sections.first());
        assert_eq!(
            reopened.circle_hoop_kind,
            CircleColumnHoopKind::WeldedClosed
        );
    }

    #[test]
    fn switching_to_a_new_circle_column_uses_the_spiral_default() {
        let circle = SectionEditorDraft {
            kind: ShapeKind::RcColumnCircle,
            circle_hoop_kind: CircleColumnHoopKind::WeldedClosed,
            ..Default::default()
        };
        let rectangular = SectionEditorDraft {
            kind: ShapeKind::RcColumnRect,
            ..Default::default()
        };
        let steel = SectionEditorDraft {
            r: Some(0.0),
            ..Default::default()
        };
        let sections = [circle, rectangular, steel]
            .iter()
            .enumerate()
            .map(|(index, draft)| Section {
                frame_use: Some(FrameSectionUse::Column),
                ..build_shape(draft).to_section(SectionId(index as u32), format!("C{index}"))
            })
            .collect();
        let mut app = App::default();
        assert!(app.load_model(sepika_core::model::Model {
            sections,
            ..Default::default()
        }));
        let context = egui::Context::default();
        let circle_kind = ShapeKind::RcColumnCircle.label();
        let hoop_kind = |section: &Section| {
            section
                .shape
                .as_ref()
                .unwrap()
                .circle_column_rebar()
                .unwrap()
                .hoop
                .kind
        };
        app.ui.scoped.nav.focus_section = Some(SectionId(0));
        click_panel_text(&context, &mut app, circle_kind);
        app.ui.scoped.section_draft.name = "C0-複製".into();
        click_panel_text(&context, &mut app, "+ 追加");
        assert_eq!(
            hoop_kind(&app.session.core.model.sections[3]),
            CircleColumnHoopKind::WeldedClosed
        );

        for (id, name) in [(SectionId(1), "新規1"), (SectionId(2), "新規2")] {
            app.ui.scoped.nav.focus_section = Some(SectionId(0));
            click_panel_text(&context, &mut app, circle_kind);
            app.ui.scoped.nav.focus_section = Some(id);
            click_panel_text(&context, &mut app, circle_kind);
            app.ui.scoped.section_draft.name = name.into();
            click_panel_text(&context, &mut app, "+ 追加");
            let section = app.session.core.model.sections.last().unwrap();
            assert_eq!(section.name, name);
            assert_eq!(hoop_kind(section), CircleColumnHoopKind::SingleSpiral);
        }
    }

    #[test]
    fn test_to_section_preview_matches_drafted_shape() {
        let mut d = SectionEditorDraft::default();
        for (radius, expected_area_mm2) in [
            (None, 7808.0),
            (Some(0.0), 7808.0),
            (Some(13.0), 7953.070841543326),
        ] {
            d.r = radius;
            let sec = build_shape(&d)
                .try_to_section(SectionId(0), "test".into())
                .unwrap();
            assert!((sec.area - expected_area_mm2).abs() < 1e-9);
        }
    }

    #[test]
    fn test_edit_section_shape_via_undo_recomputes_and_reverts() {
        use sepika_core::model::Model;
        use sepika_edit::UndoStack;

        let old_draft = SectionEditorDraft {
            r: Some(13.0),
            ..Default::default()
        };
        let old_shape = build_shape(&old_draft);
        let sid = SectionId(0);
        let mut old_sec = old_shape.to_section(sid, "既存断面".to_string());
        old_sec.frame_use = Some(FrameSectionUse::Girder);
        let old_area = old_sec.area;

        let mut model = Model::default();
        model.sections.push(old_sec);

        let new_draft = SectionEditorDraft {
            r: Some(20.0),
            h: 500.0,
            b: 250.0,
            tw: 10.0,
            tf: 15.0,
            frame_use: Some(FrameSectionUse::Girder),
            ..SectionEditorDraft::default()
        };
        let new_shape = build_shape(&new_draft);
        let new_area_expected = new_shape.to_section(sid, "既存断面".into()).area;
        assert!((new_area_expected - old_area).abs() > 1e-6);

        let mut undo = UndoStack::new();
        undo.run(
            &mut model,
            Box::new(EditSectionShape {
                section: sid,
                new_shape,
                frame_use: new_draft.frame_use,
            }),
        );

        assert!((model.sections[0].area - new_area_expected).abs() < 1e-6);
        assert_eq!(model.sections[0].name, "既存断面");

        undo.undo(&mut model);
        assert!((model.sections[0].area - old_area).abs() < 1e-6);
        assert_eq!(model.sections[0].name, "既存断面");
    }
}
