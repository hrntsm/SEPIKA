use super::finite_input::{parse_finite, EmptyInput};
use crate::app::App;
use sepika_app::edit::{
    AddMaterial, DeleteMaterial, MaterialField, SetMaterialCategory, SetMaterialField,
    SetMaterialName,
};
use sepika_app::model::MaterialCategory;
use sepika_app::model::{material_presets, MaterialPreset};
use sepika_app::units::ConcreteClass;

const STRENGTH_FACTOR_HELP: &str = "保有水平耐力計算（増分解析）の材料強度割増係数。\
    鋼材は材種に対応する1.1または1.05を使用。\
    告示第2464号の対象となる普通強度JIS主筋・壁縦筋はFyに基準強度を入力し、割増は空欄または1.0～1.1。\
    SD490の主筋・壁縦筋はFy=490 N/mm²、割増は空欄または1.0。\
    任意登録した梁・柱の主筋は、割増が空欄なら1.0。指定した場合はFyとの積を使用。大臣認定品の適用条件は認定・指定書で確認。";
const YIELD_STRENGTH_HELP: &str =
    "鋼材は時刻歴応答解析等の公称降伏応力度。設計用の基準強度 F は、対応する材種と実板厚で決まります。";
const APPROVED_REBAR_HELP: &str =
    "大臣認定品の梁・柱主筋に指定された長期用・短期用の基準強度 [N/mm²]。\
    指定書で値と適用条件を確認してください。空欄は未指定です。名称や区分の変更で両欄を消去します。";

/// プリセット追加 UI の選択状態（区分・グレード名）。
/// `ui.data`/`data_mut` の temp storage に保持する。
#[derive(Clone, Debug)]
struct PresetDraft {
    category: MaterialCategory,
    name: String,
}

impl PresetDraft {
    fn new(presets: &[MaterialPreset], category: MaterialCategory) -> Self {
        Self {
            category,
            name: first_name_in(presets, category),
        }
    }
}

fn first_name_in(presets: &[MaterialPreset], category: MaterialCategory) -> String {
    presets
        .iter()
        .find(|p| p.category == category)
        .map(|p| p.name.to_string())
        .unwrap_or_default()
}

/// プリセットのグレード選択に添えるホバーテキスト（主要値の要約）。
fn preset_hover_text(p: &MaterialPreset) -> String {
    match p.category {
        MaterialCategory::Steel => format!(
            "公称Fy={}。設計用Fは実板厚によります",
            p.fy.unwrap_or_default()
        ),
        MaterialCategory::Rebar => format!("降伏点 {}", p.fy.unwrap_or_default()),
        MaterialCategory::Concrete => format!("Fc={}, Ec={:.0}", p.fc.unwrap_or_default(), p.young),
    }
}

fn young_editable(category: MaterialCategory, concrete_class: ConcreteClass) -> bool {
    !(category == MaterialCategory::Concrete && concrete_class == ConcreteClass::Normal)
}

/// 材料タブ：プリセット追加・カスタム追加・一覧編集・削除。
pub fn materials_table(ui: &mut egui::Ui, app: &mut App) {
    use crate::table_util::{self, Col};

    if app.ui.scoped.reset_material_inputs {
        clear_material_inputs(ui);
        app.ui.scoped.reset_material_inputs = false;
    }
    let presets = material_presets();
    let id_preset_draft = egui::Id::new("material_preset_draft");
    let mut draft = ui
        .data(|d| d.get_temp::<PresetDraft>(id_preset_draft))
        .unwrap_or_else(|| PresetDraft::new(&presets, MaterialCategory::Steel));

    ui.horizontal(|ui| {
        ui.label("プリセット追加:");
        for cat in [
            MaterialCategory::Steel,
            MaterialCategory::Rebar,
            MaterialCategory::Concrete,
        ] {
            if ui
                .selectable_label(draft.category == cat, cat.label())
                .clicked()
                && draft.category != cat
            {
                draft.category = cat;
                draft.name = first_name_in(&presets, cat);
            }
        }
    });

    let grades: Vec<&MaterialPreset> = presets
        .iter()
        .filter(|p| p.category == draft.category)
        .collect();
    if !grades.iter().any(|p| p.name == draft.name) {
        draft.name = grades
            .first()
            .map(|p| p.name.to_string())
            .unwrap_or_default();
    }

    ui.horizontal(|ui| {
        ui.label("グレード:");
        egui::ComboBox::from_id_salt("material_preset_select")
            .selected_text(&draft.name)
            .show_ui(ui, |ui| {
                for p in &grades {
                    let hover = preset_hover_text(p);
                    if ui
                        .selectable_label(draft.name == p.name, p.name)
                        .on_hover_text(hover)
                        .clicked()
                    {
                        draft.name = p.name.to_string();
                    }
                }
            });

        let selected = grades.iter().find(|p| p.name == draft.name).copied();
        if let Some(preset) = selected {
            let (name, density) = (preset.name.to_string(), preset.density);
            if ui.button("+ 追加").clicked() {
                app.apply_model_edit(Box::new(AddMaterial {
                    name,
                    category: draft.category,
                    young: preset.young,
                    poisson: preset.poisson,
                    density,
                    fc: preset.fc,
                    fy: preset.fy,
                    strength_factor: None,
                    concrete_class: Default::default(),
                }));
            }
        }
    });
    ui.data_mut(|d| d.insert_temp(id_preset_draft, draft));

    let id_draft = egui::Id::new("material_custom_draft");
    let mut draft: [String; 7] = ui
        .data(|d| d.get_temp::<[String; 7]>(id_draft))
        .unwrap_or_else(|| {
            [
                "新規材料".into(),
                "205000".into(),
                "0.3".into(),
                format!("{:.4e}", sepika_app::units::STEEL_MASS_DENSITY_TON_MM3),
                String::new(),
                String::new(),
                String::new(),
            ]
        });
    let mut do_add_custom = false;
    let id_cat = ui.id().with("custom_material_category");
    let mut custom_category: MaterialCategory = ui
        .data_mut(|d| d.get_temp(id_cat))
        .unwrap_or(MaterialCategory::Steel);
    ui.horizontal(|ui| {
        ui.label("直接入力:");
        ui.add(egui::TextEdit::singleline(&mut draft[0]).desired_width(80.0))
            .on_hover_text("名称");
        egui::ComboBox::from_id_salt(id_cat)
            .selected_text(custom_category.label())
            .width(100.0)
            .show_ui(ui, |ui| {
                for cat in [
                    MaterialCategory::Steel,
                    MaterialCategory::Rebar,
                    MaterialCategory::Concrete,
                ] {
                    ui.selectable_value(&mut custom_category, cat, cat.label());
                }
            })
            .response
            .on_hover_text("区分。S 造 / RC 造の判定と検定式の選択に用います");
        for (k, label) in [(1, "E"), (2, "ν"), (3, "ρ"), (4, "Fc"), (5, "Fy")] {
            ui.label(label);
            let resp = ui.add(egui::TextEdit::singleline(&mut draft[k]).desired_width(60.0));
            if let Err(reason) = parse_finite(
                &draft[k],
                if k <= 3 {
                    EmptyInput::Required
                } else {
                    EmptyInput::Optional
                },
            ) {
                resp.on_hover_text(format!("材料追加 {label}: {reason}"));
            }
        }
        if custom_category != MaterialCategory::Steel {
            ui.label("割増");
            ui.add(egui::TextEdit::singleline(&mut draft[6]).desired_width(50.0))
                .on_hover_text(STRENGTH_FACTOR_HELP);
        } else {
            draft[6].clear();
        }
        let parsed = parse_material_draft(&draft);
        if let Err(reason) = &parsed {
            ui.colored_label(crate::theme::ERROR_RED, reason);
        }
        let ok = parsed.is_ok();
        if ui
            .add_enabled(ok, egui::Button::new("+ 追加"))
            .on_hover_text("E・ν・ρ は必須。Fc・Fy・割増は空欄可")
            .clicked()
        {
            do_add_custom = true;
        }
    });
    if do_add_custom {
        match parse_material_draft(&draft) {
            Ok(values) => {
                app.apply_model_edit(Box::new(AddMaterial {
                    name: draft[0].clone(),
                    category: custom_category,
                    young: values[0].unwrap(),
                    poisson: values[1].unwrap(),
                    density: values[2].unwrap(),
                    fc: values[3],
                    fy: values[4],
                    strength_factor: values[5],
                    concrete_class: if custom_category == MaterialCategory::Concrete {
                        ConcreteClass::UserDefined
                    } else {
                        Default::default()
                    },
                }));
            }
            Err(reason) => app.report_error(reason),
        }
    }
    ui.data_mut(|d| d.insert_temp(id_cat, custom_category));
    ui.data_mut(|d| d.insert_temp(id_draft, draft));
    ui.separator();

    let active_id = egui::Id::new("material_active_field");
    let material_id_revision = app.ui.scoped.material_id_revision;
    if let Some((id, field, revision)) =
        ui.data(|d| d.get_temp::<(sepika_app::ids::MaterialId, MaterialField, u64)>(active_id))
    {
        if revision != material_id_revision
            || app
                .session
                .state()
                .model
                .materials
                .get(id.index())
                .is_none_or(|m| m.id != id)
        {
            let cell_id = material_cell_id(id, field, revision);
            let draft = ui
                .data(|d| d.get_temp::<String>(cell_id))
                .unwrap_or_default();
            app.report_error(format!(
                "材料 {} {:?}: 参照不明（保留入力: {draft}）",
                id.0, field
            ));
            ui.memory_mut(|m| m.surrender_focus(cell_id));
            ui.data_mut(|d| {
                d.remove::<(sepika_app::ids::MaterialId, MaterialField, u64)>(active_id)
            });
        }
    }
    let n = app.session.state().model.materials.len();
    ui.label(format!("材料一覧（{} 件）", n));
    let mut approved = app
        .session
        .state()
        .model
        .materials
        .iter()
        .filter(|m| m.supports_approved_rebar_input())
        .peekable();
    if approved.peek().is_some() {
        ui.colored_label(
            crate::theme::WARN_TEXT,
            sepika_app::check_view::APPROVED_REBAR_WARNING,
        );
        ui.horizontal_wrapped(|ui| {
            for mat in approved {
                ui.label(format!(
                    "#{} {} {}",
                    mat.id.0,
                    mat.name,
                    sepika_app::check_view::approved_rebar_limits(mat)
                ));
            }
        });
    }
    let mut pending_name: Option<(u32, String)> = None;
    let mut pending_category: Option<(u32, MaterialCategory)> = None;
    let mut pending_field: Option<(sepika_app::ids::MaterialId, MaterialField, String)> = None;
    let mut pending_delete: Option<u32> = None;
    let mut pending_focus: Option<sepika_app::ids::MaterialId> = None;

    table_util::standard_table(
        ui,
        "materials_tbl",
        &[
            Col::id(),
            Col::name("名称"),
            Col::name("区分").hover(
                "S 造 / RC 造の判定に用います。剛域長・仕口パネルの対象・\
                 断面検定の式がこの値で変わります",
            ),
            Col::num("E [N/mm²]"),
            Col::num("ν"),
            Col::num("ρ [t/mm³]"),
            Col::num("Fc"),
            Col::num("Fy").hover(YIELD_STRENGTH_HELP),
            Col::num("割増").hover(STRENGTH_FACTOR_HELP),
            Col::num("長期用F").hover(APPROVED_REBAR_HELP),
            Col::num("短期用F").hover(APPROVED_REBAR_HELP),
            Col::actions(),
        ],
        n,
        |row| {
            let idx = row.index();
            let mat = &app.session.state().model.materials[idx];
            let mat_id = mat.id;
            row.col(|ui| {
                let is_sel = app.ui.scoped.nav.focus_material == Some(mat_id);
                if table_util::id_cell(ui, is_sel, mat_id.0, "クリックで選択") {
                    pending_focus = Some(mat_id);
                }
            });
            row.col(|ui| {
                let cell_id = material_name_id(app, mat_id);
                let mut name = ui
                    .data(|d| d.get_temp::<String>(cell_id))
                    .unwrap_or_else(|| mat.name.clone());
                let resp = ui.add(
                    egui::TextEdit::singleline(&mut name)
                        .id(cell_id)
                        .desired_width(ui.available_width()),
                );
                crate::theme::focus_outline(ui, &resp);
                if resp.changed() {
                    ui.data_mut(|d| d.insert_temp(cell_id.with("changed"), true));
                }
                if resp.lost_focus() {
                    let dirty =
                        ui.data(|d| d.get_temp::<bool>(cell_id.with("changed")).unwrap_or(false));
                    if dirty && name != mat.name {
                        pending_name = Some((mat_id.0, name));
                    }
                    ui.data_mut(|d| {
                        d.remove::<String>(cell_id);
                        d.remove::<bool>(cell_id.with("changed"));
                    });
                } else if resp.has_focus() {
                    ui.data_mut(|d| {
                        d.insert_temp(cell_id, name);
                        let cells = d.get_temp_mut_or_default::<Vec<egui::Id>>(egui::Id::new(
                            "material_cell_ids",
                        ));
                        if !cells.contains(&cell_id) {
                            cells.push(cell_id);
                        }
                    });
                }
            });
            row.col(|ui| {
                let mut category = mat.category;
                table_util::cell_combo(ui, ("mat_category", mat_id.0), category.label(), |ui| {
                    for cat in [
                        MaterialCategory::Steel,
                        MaterialCategory::Rebar,
                        MaterialCategory::Concrete,
                    ] {
                        ui.selectable_value(&mut category, cat, cat.label());
                    }
                });
                if category != mat.category {
                    pending_category = Some((mat_id.0, category));
                }
            });
            let cells = [
                (MaterialField::Young, format!("{}", mat.young), true),
                (MaterialField::Poisson, format!("{}", mat.poisson), true),
                (MaterialField::Density, format!("{:.3e}", mat.density), true),
                (
                    MaterialField::Fc,
                    mat.fc.map(|v| format!("{}", v)).unwrap_or_default(),
                    false,
                ),
                (
                    MaterialField::Fy,
                    mat.fy.map(|v| format!("{}", v)).unwrap_or_default(),
                    false,
                ),
                (
                    MaterialField::StrengthFactor,
                    mat.strength_factor
                        .map(|v| format!("{}", v))
                        .unwrap_or_default(),
                    false,
                ),
                (
                    MaterialField::LongTermF,
                    mat.approved_rebar
                        .long_term_n_mm2
                        .map(|v| v.to_string())
                        .unwrap_or_default(),
                    false,
                ),
                (
                    MaterialField::ShortTermF,
                    mat.approved_rebar
                        .short_term_n_mm2
                        .map(|v| v.to_string())
                        .unwrap_or_default(),
                    false,
                ),
            ];
            for (field, current, required) in cells {
                row.col(|ui| {
                    if matches!(field, MaterialField::LongTermF | MaterialField::ShortTermF)
                        && !mat.supports_approved_rebar_input()
                    {
                        ui.label("—").on_hover_text(APPROVED_REBAR_HELP);
                        return;
                    }
                    if field == MaterialField::StrengthFactor
                        && mat.category == MaterialCategory::Steel
                    {
                        let factor = sepika_app::model::steel_grade_base(&mat.name)
                            .map(|_| sepika_app::model::material_strength_factor_steel(mat));
                        ui.label(factor.map_or("—".into(), |factor| factor.to_string()))
                            .on_hover_text(STRENGTH_FACTOR_HELP);
                        return;
                    }
                    let editable = field != MaterialField::Young
                        || young_editable(mat.category, mat.concrete_class);
                    let cell_id = material_cell_id(mat_id, field, material_id_revision);
                    ui.data_mut(|d| {
                        let cells = d.get_temp_mut_or_default::<Vec<egui::Id>>(egui::Id::new(
                            "material_cell_ids",
                        ));
                        if !cells.contains(&cell_id) {
                            cells.push(cell_id);
                        }
                    });
                    let mut buf = ui
                        .data(|d| d.get_temp::<String>(cell_id))
                        .unwrap_or_else(|| current.clone());
                    let resp = ui
                        .add_enabled_ui(editable, |ui| {
                            let width = ui.available_width();
                            ui.add(
                                egui::TextEdit::singleline(&mut buf)
                                    .id(cell_id)
                                    .desired_width(width),
                            )
                        })
                        .inner;
                    if !editable {
                        resp.clone()
                            .on_disabled_hover_text(format!("材料 {} E: 編集不可", mat_id.0));
                    }
                    let policy = if required {
                        EmptyInput::Required
                    } else {
                        EmptyInput::Optional
                    };
                    if let Err(reason) = parse_finite(&buf, policy) {
                        resp.clone()
                            .on_hover_text(format!("材料 {} {:?}: {reason}", mat_id.0, field));
                        ui.painter().rect_filled(
                            resp.rect,
                            0.0,
                            crate::theme::translucent(crate::theme::ERROR_RED, 60),
                        );
                    }
                    if resp.has_focus() {
                        ui.data_mut(|d| {
                            d.insert_temp(active_id, (mat_id, field, material_id_revision))
                        });
                    }
                    let dirty_id = cell_id.with("changed");
                    if resp.changed() {
                        ui.data_mut(|d| d.insert_temp(dirty_id, true));
                    }
                    let dirty = ui.data(|d| d.get_temp::<bool>(dirty_id).unwrap_or(false));
                    if resp.lost_focus() && dirty {
                        pending_field = Some((mat_id, field, buf.clone()));
                    }
                    if resp.lost_focus() && !dirty {
                        // 無変更の表示キャッシュを残すと、Undo/Redoや別入口の更新が隠れる。
                        ui.data_mut(|d| {
                            d.remove::<String>(cell_id);
                            d.remove::<bool>(dirty_id);
                        });
                    } else if resp.has_focus()
                        || ui.data(|d| d.get_temp::<String>(cell_id).is_some())
                    {
                        ui.data_mut(|d| d.insert_temp(cell_id, buf));
                    }
                });
            }
            row.col(|ui| {
                let in_use = app.session.state().model.sections.iter().any(|s| {
                    [s.material, s.rebar_material, s.shear_rebar_material].contains(&Some(mat_id))
                });
                let blocked = in_use.then_some("断面から参照中のため削除できません");
                if table_util::delete_cell(ui, "この材料を削除", blocked) {
                    pending_delete = Some(mat_id.0);
                }
            });
        },
    );

    if let Some((id, field, text)) = pending_field {
        ui.data_mut(|d| d.remove::<(sepika_app::ids::MaterialId, MaterialField, u64)>(active_id));
        if apply_material_text(app, id, field, &text).is_ok() {
            ui.data_mut(|d| {
                let cell_id = material_cell_id(id, field, material_id_revision);
                d.remove::<String>(cell_id);
                d.remove::<bool>(cell_id.with("changed"));
            });
        }
    }
    let clear_strengths = |id| {
        for field in [MaterialField::LongTermF, MaterialField::ShortTermF] {
            let cell_id = material_cell_id(id, field, material_id_revision);
            ui.memory_mut(|m| m.surrender_focus(cell_id));
            ui.data_mut(|d| {
                d.remove::<String>(cell_id);
                d.remove::<bool>(cell_id.with("changed"));
            });
        }
    };
    if let Some((id, name)) = pending_name {
        let id = sepika_app::ids::MaterialId(id);
        if app.apply_model_edit(Box::new(SetMaterialName { id, name })) {
            clear_strengths(id);
        }
    }
    if let Some((id, category)) = pending_category {
        let id = sepika_app::ids::MaterialId(id);
        if app.apply_model_edit(Box::new(SetMaterialCategory { id, category })) {
            clear_strengths(id);
        }
    }
    apply_pending_actions(app, pending_focus, pending_delete);
}

/// load_model が UI scoped を破棄した後、材料表に属する temp だけを破棄する。
pub(crate) fn clear_material_inputs(ui: &mut egui::Ui) {
    let registry = egui::Id::new("material_cell_ids");
    let cells = ui.data(|d| d.get_temp::<Vec<egui::Id>>(registry).unwrap_or_default());
    for cell in &cells {
        ui.memory_mut(|m| m.surrender_focus(*cell));
    }
    ui.data_mut(|d| {
        for cell in cells {
            d.remove::<String>(cell);
            d.remove::<bool>(cell.with("changed"));
        }
        d.remove::<Vec<egui::Id>>(registry);
        d.remove::<(sepika_app::ids::MaterialId, MaterialField, u64)>(egui::Id::new(
            "material_active_field",
        ));
        d.remove::<[String; 7]>(egui::Id::new("material_custom_draft"));
        d.remove::<PresetDraft>(egui::Id::new("material_preset_draft"));
    });
}

pub(super) fn material_cell_id(
    id: sepika_app::ids::MaterialId,
    field: MaterialField,
    revision: u64,
) -> egui::Id {
    egui::Id::new(("mat_cell", revision, id.0, field as u8))
}

pub(super) fn material_name_id(app: &App, id: sepika_app::ids::MaterialId) -> egui::Id {
    egui::Id::new((
        "mat_name",
        &app.session.state().scoped.references.project,
        app.ui.scoped.material_id_revision,
        id.0,
    ))
}

fn parse_material_draft(draft: &[String; 7]) -> Result<[Option<f64>; 6], String> {
    let mut values = [None; 6];
    for (k, field) in ["E", "ν", "ρ", "Fc", "Fy", "割増"].iter().enumerate() {
        values[k] = parse_finite(
            &draft[k + 1],
            if k < 3 {
                EmptyInput::Required
            } else {
                EmptyInput::Optional
            },
        )
        .map_err(|reason| format!("材料追加 {field}: {reason}"))?;
    }
    Ok(values)
}

fn apply_material_text(
    app: &mut App,
    id: sepika_app::ids::MaterialId,
    field: MaterialField,
    text: &str,
) -> Result<bool, ()> {
    let policy = match field {
        MaterialField::Young | MaterialField::Poisson | MaterialField::Density => {
            EmptyInput::Required
        }
        _ => EmptyInput::Optional,
    };
    match parse_finite(text, policy) {
        Ok(value) => app
            .try_apply_model_edit(Box::new(SetMaterialField { id, field, value }))
            .map_err(|_| ()),
        Err(reason) => {
            app.report_error(format!("材料 {} {:?}: {reason}", id.0, field));
            Err(())
        }
    }
}

pub(crate) fn apply_pending_actions(
    app: &mut App,
    pending_focus: Option<sepika_app::ids::MaterialId>,
    pending_delete: Option<u32>,
) {
    if let Some(mid) = pending_focus {
        app.ui.scoped.nav.focus_material = Some(mid);
    }
    if let Some(id) = pending_delete {
        app.apply_model_edit(Box::new(DeleteMaterial {
            id: sepika_app::ids::MaterialId(id),
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn issue546_commit_rechecks_target_and_standard_e_without_consuming_redo() {
        use sepika_core::ids::MaterialId;
        let mut app = App::default();
        assert!(app.apply_model_edit(Box::new(AddMaterial {
            name: "direct".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: None,
            strength_factor: None,
            concrete_class: ConcreteClass::Normal
        })));
        assert!(
            apply_material_text(&mut app, MaterialId(0), MaterialField::Young, "204000").unwrap()
        );
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        let revision = app.session.core.scoped.undo.revision();
        assert!(
            apply_material_text(&mut app, MaterialId(99), MaterialField::Young, "203000").is_err()
        );
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("参照不明"));
        app.session.core.model.materials[0].category = MaterialCategory::Concrete;
        let before = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
        assert!(
            apply_material_text(&mut app, MaterialId(0), MaterialField::Young, "203000").is_err()
        );
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("編集不可"));
        assert_eq!(
            rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
            before
        );
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert!(app.session.core.scoped.undo.can_redo());
        app.session.core.model.materials[0].category = MaterialCategory::Steel;
        app.session
            .core
            .scoped
            .undo
            .redo(&mut app.session.core.model);
        assert_eq!(app.session.core.model.materials[0].young, 204000.0);
        app.session.core.model.materials.clear();
        assert!(apply_material_text(&mut app, MaterialId(0), MaterialField::Density, "1").is_err());
    }

    #[test]
    fn standard_concrete_young_is_not_editable_but_direct_input_is() {
        assert!(!young_editable(
            MaterialCategory::Concrete,
            ConcreteClass::Normal
        ));
        assert!(young_editable(
            MaterialCategory::Concrete,
            ConcreteClass::UserDefined
        ));
        assert!(young_editable(
            MaterialCategory::Steel,
            ConcreteClass::Normal
        ));
    }

    #[test]
    fn imported_standard_concrete_young_is_not_editable() {
        let preset = material_presets()
            .into_iter()
            .find(|p| p.name == "Fc24")
            .unwrap();
        assert!(!young_editable(preset.category, ConcreteClass::Normal));
        assert!(young_editable(
            MaterialCategory::Concrete,
            ConcreteClass::UserDefined,
        ));
    }
}
