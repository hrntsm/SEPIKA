use crate::app::App;
use sepika_core::ids::LoadCaseId;
use sepika_core::model::{LoadCaseKind, MemberLoad, MemberLoadKind};
use sepika_edit::{
    AddCombination, AddLoadCase, DeleteCombination, DeleteMemberLoad, DeleteNodalLoad,
    SetLoadCaseKind, SetLoadCaseName, SetNodalLoad,
};

/// `LoadCaseKind` の全種別（UI の選択肢一覧・順序を1箇所に集約する）。
const LOAD_CASE_KINDS: [LoadCaseKind; 7] = [
    LoadCaseKind::Dead,
    LoadCaseKind::Live,
    LoadCaseKind::LiveSeismic,
    LoadCaseKind::Snow,
    LoadCaseKind::Wind,
    LoadCaseKind::Seismic,
    LoadCaseKind::Other,
];

use crate::app::load_case_kind_label;

#[derive(Clone, Debug)]
pub(crate) struct LoadCaseNameDraft {
    id: LoadCaseId,
    original: String,
    text: String,
}

fn load_case_name_id(id: LoadCaseId) -> egui::Id {
    egui::Id::new(("load_case_name", id.0))
}

pub fn loads_table(ui: &mut egui::Ui, app: &mut App) {
    use crate::table_util::{self, Col};

    ui.label(format!(
        "スラブ: {} 枚（モデルタブの「スラブ」で床荷重を追加できます。分配結果は結果タブ/モデルタブの3Dビューで表示モード「CMQ図」を選ぶと確認できます）",
        app.session.core.model.floor_regions.len()
    ));
    ui.add_space(4.0);

    ui.horizontal(|ui| {
        ui.strong("荷重ケース");
        if ui
            .button("+ ケース追加")
            .on_hover_text("新しい荷重ケースを追加します")
            .clicked()
        {
            let name = format!("LC{}", app.session.core.model.load_cases.len());
            app.session
                .core
                .scoped
                .undo
                .run(&mut app.session.core.model, Box::new(AddLoadCase { name }));
            app.ui.scoped.nav.focus_load_case =
                app.session.core.model.load_cases.last().map(|lc| lc.id);
            app.session.core.scoped.staleness.mark_edited();
        }
    });
    let n_lc = app.session.core.model.load_cases.len();
    let mut pending_name: Vec<(usize, String)> = Vec::new();
    let mut pending_kind: Vec<(LoadCaseId, LoadCaseKind)> = Vec::new();
    let mut pending_delete: Option<LoadCaseId> = None;
    let name_draft = app.ui.scoped.load_case_name_draft.take().filter(|draft| {
        app.session
            .core
            .model
            .load_cases
            .iter()
            .any(|lc| lc.id == draft.id && lc.name == draft.original)
    });
    let mut next_name_draft = name_draft.clone();

    table_util::standard_table(
        ui,
        "load_cases_tbl",
        &[
            Col::id(),
            Col::name("名称"),
            Col::name("種別"),
            Col::num("荷重数"),
            Col::actions(),
        ],
        n_lc,
        |row| {
            let i = row.index();
            let lc = &app.session.core.model.load_cases[i];
            let is_sel = app.ui.scoped.nav.focus_load_case == Some(lc.id);
            let automatic = sepika_core::model::standard_seismic_case_axis(&lc.name).is_some();
            row.col(|ui| {
                if table_util::id_cell(ui, is_sel, lc.id.0, "クリックで下の荷重編集の対象にする")
                {
                    app.ui.scoped.nav.focus_load_case = Some(lc.id);
                }
            });
            row.col(|ui| {
                if automatic {
                    ui.label(&lc.name).on_hover_text("Ai 地震力の自動生成専用");
                    return;
                }
                let mut text = name_draft
                    .as_ref()
                    .filter(|draft| draft.id == lc.id && draft.original == lc.name)
                    .map_or_else(|| lc.name.clone(), |draft| draft.text.clone());
                let response = ui.add(
                    egui::TextEdit::singleline(&mut text)
                        .id(load_case_name_id(lc.id))
                        .desired_width(ui.available_width()),
                );
                crate::theme::focus_outline(ui, &response);
                let cancelled = (response.has_focus() || response.lost_focus())
                    && ui.input(|input| input.key_pressed(egui::Key::Escape));
                let was_editing = name_draft.as_ref().is_some_and(|draft| draft.id == lc.id);
                if (response.lost_focus() || (was_editing && !response.has_focus())) && !cancelled {
                    let name = text.trim();
                    if !name.is_empty() && name != lc.name {
                        pending_name.push((i, name.to_owned()));
                    }
                }
                if response.has_focus() && !cancelled {
                    next_name_draft = Some(LoadCaseNameDraft {
                        id: lc.id,
                        original: lc.name.clone(),
                        text,
                    });
                } else if next_name_draft
                    .as_ref()
                    .is_some_and(|draft| draft.id == lc.id)
                {
                    next_name_draft = None;
                }
            });
            row.col(|ui| {
                if automatic {
                    ui.label(load_case_kind_label(lc.kind));
                    return;
                }
                table_util::cell_combo(
                    ui,
                    ("load_case_kind", lc.id.0),
                    load_case_kind_label(lc.kind),
                    |ui| {
                        for kind in LOAD_CASE_KINDS {
                            if ui
                                .selectable_label(lc.kind == kind, load_case_kind_label(kind))
                                .clicked()
                                && lc.kind != kind
                            {
                                pending_kind.push((lc.id, kind));
                            }
                        }
                    },
                );
            });
            row.col(|ui| {
                ui.label((lc.nodal.len() + lc.member.len()).to_string());
            });
            row.col(|ui| {
                let referenced = app
                    .session
                    .core
                    .model
                    .combinations
                    .iter()
                    .any(|c| c.terms.iter().any(|(id, _)| *id == lc.id));
                let blocked = referenced.then_some("荷重組合せから参照中のため削除できません");
                if table_util::delete_cell(ui, "ケースと中身の荷重をまとめて削除", blocked)
                {
                    pending_delete = Some(lc.id);
                }
            });
        },
    );

    if let Some(draft) = &next_name_draft {
        if !ui.memory(|memory| memory.has_focus(load_case_name_id(draft.id))) {
            let name = draft.text.trim();
            if !name.is_empty() && name != draft.original {
                if let Some(index) = app
                    .session
                    .core
                    .model
                    .load_cases
                    .iter()
                    .position(|lc| lc.id == draft.id)
                {
                    pending_name.push((index, name.to_owned()));
                }
            }
            next_name_draft = None;
        }
    }
    app.ui.scoped.load_case_name_draft = next_name_draft;
    let had_name = !pending_name.is_empty() || !pending_kind.is_empty();
    for (i, name) in pending_name {
        let lc_id = LoadCaseId(app.session.core.model.load_cases[i].id.0);
        app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(SetLoadCaseName { id: lc_id, name }),
        );
    }
    for (id, kind) in pending_kind {
        app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(SetLoadCaseKind { id, kind }),
        );
    }
    if let Some(lc_id) = pending_delete {
        app.delete_load_case_action(lc_id);
    }
    if had_name {
        app.session.core.scoped.staleness.mark_edited();
    }

    ui.add_space(8.0);
    combinations_section(ui, app);

    ui.add_space(8.0);
    egui::CollapsingHeader::new("荷重計算条件")
        .id_salt("load_cfg_section")
        .default_open(false)
        .show(ui, |ui| {
            crate::tables::load_cfg::load_cfg_panel(ui, app);
        });

    ui.add_space(8.0);

    ui.strong("節点荷重");
    if app.session.core.model.load_cases.is_empty() {
        ui.label("荷重ケースがありません。「+ ケース追加」で作成してください。");
        return;
    }
    let lc_idx = app
        .ui
        .scoped
        .nav
        .focus_load_case
        .and_then(|id| {
            app.session
                .core
                .model
                .load_cases
                .iter()
                .position(|lc| lc.id == id)
        })
        .or_else(|| {
            app.session
                .core
                .scoped
                .last_static
                .and_then(|key| match key {
                    crate::app::StaticKey::Case(crate::app::StaticCaseKey::User(id)) => app
                        .session
                        .core
                        .model
                        .load_cases
                        .iter()
                        .position(|lc| lc.id == id),
                    crate::app::StaticKey::Case(crate::app::StaticCaseKey::Seismic(_))
                    | crate::app::StaticKey::Combo(_) => None,
                })
        })
        .unwrap_or(0);
    let lc_id = app.session.core.model.load_cases[lc_idx].id;
    ui.label(format!(
        "ケース: {} ({})",
        lc_id.0, app.session.core.model.load_cases[lc_idx].name
    ));

    let nodal_count = app.session.core.model.load_cases[lc_idx].nodal.len();
    let mut pending_load: Vec<(usize, [f64; 6])> = Vec::new();
    let mut pending_name_edit: Vec<(usize, String)> = Vec::new();
    let mut pending_nodal_delete: Option<usize> = None;
    let mut value_bufs: Vec<[String; 6]> = app.session.core.model.load_cases[lc_idx]
        .nodal
        .iter()
        .map(|n| n.values.map(|v| format!("{:.2}", v)))
        .collect();
    let mut nodal_name_bufs: Vec<String> = app.session.core.model.load_cases[lc_idx]
        .nodal
        .iter()
        .map(|n| n.name.clone())
        .collect();

    table_util::standard_table(
        ui,
        "nodal_loads_tbl",
        &[
            Col::name("名称"),
            Col::id_named("節点"),
            Col::num("Fx"),
            Col::num("Fy"),
            Col::num("Fz"),
            Col::num("Mx"),
            Col::num("My"),
            Col::num("Mz"),
            Col::actions(),
        ],
        nodal_count,
        |row| {
            let i = row.index();
            let nodal = &app.session.core.model.load_cases[lc_idx].nodal[i];
            let is_auto = nodal.source.is_auto();
            row.col(|ui| {
                if is_auto {
                    table_util::muted_cell(ui, AUTO_LOAD_LABEL, AUTO_LOAD_HOVER);
                } else {
                    let resp = table_util::cell_text_edit(ui, &mut nodal_name_bufs[i]);
                    if resp.lost_focus() && resp.changed() {
                        pending_name_edit.push((i, nodal_name_bufs[i].trim().to_string()));
                    }
                }
            });
            row.col(|ui| {
                table_util::id_label(ui, nodal.node.0);
            });
            for k in 0..6 {
                row.col(|ui| {
                    if is_auto {
                        ui.label(format!("{:.2}", nodal.values[k]));
                        return;
                    }
                    let buf = &mut value_bufs[i][k];
                    let resp = table_util::cell_text_edit(ui, buf);
                    if resp.lost_focus() && resp.changed() {
                        if let Ok(val) = buf.trim().parse::<f64>() {
                            if (val - nodal.values[k]).abs() > 1e-9 {
                                let mut new_vals = nodal.values;
                                new_vals[k] = val;
                                pending_load.push((i, new_vals));
                            }
                        }
                    }
                    if buf.trim().parse::<f64>().is_err() {
                        ui.painter().rect_filled(
                            resp.rect,
                            0.0,
                            crate::theme::translucent(crate::theme::ERROR_RED, 60),
                        );
                    }
                });
            }
            row.col(|ui| {
                let blocked = is_auto.then_some(AUTO_LOAD_HOVER);
                if table_util::delete_cell(ui, "この節点荷重を削除", blocked) {
                    pending_nodal_delete = Some(i);
                }
            });
        },
    );

    let mut had_load = false;
    for (index, values) in pending_load {
        let mut load = app.session.core.model.load_cases[lc_idx].nodal[index].clone();
        load.values = values;
        had_load |= app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(SetNodalLoad {
                lc: lc_id,
                index,
                load,
            }),
        );
    }
    for (index, name) in pending_name_edit {
        let mut load = app.session.core.model.load_cases[lc_idx].nodal[index].clone();
        if load.name == name {
            continue;
        }
        load.name = name;
        had_load |= app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(SetNodalLoad {
                lc: lc_id,
                index,
                load,
            }),
        );
    }
    if let Some(index) = pending_nodal_delete {
        had_load |= app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(DeleteNodalLoad { lc: lc_id, index }),
        );
    }
    if had_load {
        app.session.core.scoped.staleness.mark_edited();
    }

    ui.add_space(8.0);
    ui.strong("部材荷重");

    let mut pending_delete: Option<usize> = None;
    {
        let member_loads = &app.session.core.model.load_cases[lc_idx].member;
        if member_loads.is_empty() {
            ui.label("部材荷重なし");
        } else {
            for (i, ml) in member_loads.iter().enumerate() {
                ui.horizontal(|ui| {
                    let is_auto = ml.source.is_auto();
                    let label = format!(
                        "{} / 部材#{} / {} / {} / {}",
                        if is_auto {
                            AUTO_LOAD_LABEL.to_string()
                        } else {
                            member_load_display_name(ml)
                        },
                        ml.elem.0,
                        match ml.extent {
                            sepika_core::model::MemberLoadExtent::FullLengthUniform => "全長追従",
                            sepika_core::model::MemberLoadExtent::FixedDistance => "固定距離",
                        },
                        member_load_kind_text(&ml.kind),
                        format_args!("dir=({:.1},{:.1},{:.1})", ml.dir[0], ml.dir[1], ml.dir[2]),
                    );
                    if is_auto {
                        ui.colored_label(crate::theme::UI_MUTED, label)
                            .on_hover_text(AUTO_LOAD_HOVER);
                    } else {
                        ui.label(label);
                    }
                    let btn = ui.add_enabled(!is_auto, egui::Button::new("削除"));
                    if is_auto {
                        btn.on_disabled_hover_text(AUTO_LOAD_HOVER);
                    } else if btn.clicked() {
                        pending_delete = Some(i);
                    }
                });
            }
        }
    }
    if let Some(index) = pending_delete {
        app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(DeleteMemberLoad { lc: lc_id, index }),
        );
        app.session.core.scoped.staleness.mark_edited();
    }

    ui.add_space(4.0);
    ui.colored_label(
        crate::theme::UI_MUTED,
        "荷重の追加は左パネルのナビゲータで、荷重ケースを右クリックして行います\
         （対象の節点・部材を 3D ビューで選べます）。",
    );
}

/// 自動生成された荷重であることを示す表示名。
pub(crate) const AUTO_LOAD_LABEL: &str = "（自動計算）";

/// 自動生成された荷重を編集・削除できない理由。
pub(crate) const AUTO_LOAD_HOVER: &str =
    "準備計算が生成した荷重です。実行のたびに作り直されるため編集・削除できません";

/// 部材荷重の種別・諸元の表示文字列。
pub(crate) fn member_load_kind_text(kind: &MemberLoadKind) -> String {
    match *kind {
        MemberLoadKind::Point { a, p } => format!("中間集中 a={:.0} P={:.1}", a, p),
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            format!("分布 [{:.0},{:.0}] w1={:.2} w2={:.2}", a, b, w1, w2)
        }
    }
}

/// 部材荷重の表示名。名称が未入力なら種別から自動ラベルを作る。
pub(crate) fn member_load_display_name(ml: &MemberLoad) -> String {
    if ml.name.trim().is_empty() {
        member_load_kind_text(&ml.kind)
    } else {
        ml.name.clone()
    }
}

/// 節点荷重の表示名。名称が未入力なら零でない成分から自動ラベルを作る。
pub(crate) fn nodal_load_display_name(nl: &sepika_core::model::NodalLoad) -> String {
    if !nl.name.trim().is_empty() {
        return nl.name.clone();
    }
    const COMPONENTS: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
    let parts: Vec<String> = nl
        .values
        .iter()
        .enumerate()
        .filter(|(_, v)| v.abs() > 1e-9)
        .map(|(k, v)| format!("{}={:.1}", COMPONENTS[k], v))
        .collect();
    if parts.is_empty() {
        "0".to_string()
    } else {
        parts.join(" ")
    }
}

/// 荷重ケース名を引く（見つからなければ空文字）。
fn load_case_name(model: &sepika_core::model::Model, id: LoadCaseId) -> String {
    model
        .load_cases
        .iter()
        .find(|lc| lc.id == id)
        .map(|lc| lc.name.clone())
        .unwrap_or_default()
}

/// 荷重ケース選択 ComboBox。`allow_none` の場合のみ「（なし）」を選択できる。
fn combo_case_selector(
    ui: &mut egui::Ui,
    id_salt: &str,
    label: &str,
    model: &sepika_core::model::Model,
    selected: &mut Option<LoadCaseId>,
    allow_none: bool,
) {
    ui.horizontal(|ui| {
        ui.label(label);
        let text = selected
            .and_then(|id| model.load_cases.iter().find(|lc| lc.id == id))
            .map(|lc| format!("[{}] {}", lc.id.0, lc.name))
            .unwrap_or_else(|| "（なし）".to_string());
        egui::ComboBox::from_id_salt(id_salt)
            .selected_text(text)
            .show_ui(ui, |ui| {
                if allow_none
                    && ui
                        .selectable_label(selected.is_none(), "（なし）")
                        .clicked()
                {
                    *selected = None;
                }
                for lc in &model.load_cases {
                    if ui
                        .selectable_label(
                            *selected == Some(lc.id),
                            format!("[{}] {}", lc.id.0, lc.name),
                        )
                        .clicked()
                    {
                        *selected = Some(lc.id);
                    }
                }
            });
    });
}

/// 荷重組合せセクション：既存組合せの一覧・削除と、標準組合せの自動生成 UI。
fn combinations_section(ui: &mut egui::Ui, app: &mut App) {
    ui.strong("荷重組合せ");

    if app.session.core.model.load_cases.is_empty() {
        ui.label("荷重ケースがありません。組合せを作成するにはまず荷重ケースを追加してください。");
        return;
    }

    let mut pending_delete: Option<usize> = None;
    if app.session.core.model.combinations.is_empty() {
        ui.label("組合せがありません。下の「自動生成」で作成できます。");
    } else {
        for (i, combo) in app.session.core.model.combinations.iter().enumerate() {
            ui.horizontal(|ui| {
                let terms_str = combo
                    .terms
                    .iter()
                    .map(|(id, factor)| {
                        format!(
                            "{:.2}×[{}]{}",
                            factor,
                            id.0,
                            load_case_name(&app.session.core.model, *id)
                        )
                    })
                    .collect::<Vec<_>>()
                    .join(" + ");
                ui.label(format!("{}: {}", combo.name, terms_str));
                if ui
                    .button("🗑")
                    .on_hover_text("この荷重組合せを削除")
                    .clicked()
                {
                    pending_delete = Some(i);
                }
            });
        }
    }
    if let Some(idx) = pending_delete {
        app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(DeleteCombination { index: idx }),
        );
        app.session.core.scoped.staleness.mark_edited();
    }

    ui.add_space(4.0);
    ui.strong("自動生成");
    combo_case_selector(
        ui,
        "combo_draft_dl",
        "DL用:",
        &app.session.core.model,
        &mut app.ui.scoped.combo_draft.dl,
        false,
    );
    combo_case_selector(
        ui,
        "combo_draft_ll",
        "LL用:",
        &app.session.core.model,
        &mut app.ui.scoped.combo_draft.ll,
        false,
    );
    combo_case_selector(
        ui,
        "combo_draft_seismic_x",
        "地震X用:",
        &app.session.core.model,
        &mut app.ui.scoped.combo_draft.seismic_x,
        true,
    );
    combo_case_selector(
        ui,
        "combo_draft_seismic_y",
        "地震Y用:",
        &app.session.core.model,
        &mut app.ui.scoped.combo_draft.seismic_y,
        true,
    );
    combo_case_selector(
        ui,
        "combo_draft_snow",
        "積雪用:",
        &app.session.core.model,
        &mut app.ui.scoped.combo_draft.snow,
        true,
    );

    let mut cfg = app.session.core.analysis_cfg;
    ui.checkbox(&mut cfg.heavy_snow_zone, "多雪区域")
        .on_hover_text(
        "有効にすると長期 G+P+δ1・S、短期地震 G+P+δ3・S±K の組合せも生成します（施行令86条・82条）",
    );
    if cfg.heavy_snow_zone {
        ui.horizontal(|ui| {
            ui.label("積雪低減係数:").on_hover_text(
                "多雪区域の積雪荷重低減係数（平12建告1455号。既定 δ1=0.7、δ3=0.35）",
            );
            ui.label("δ1(長期)");
            ui.add(
                egui::DragValue::new(&mut cfg.snow_delta1)
                    .speed(0.01)
                    .range(0.0..=1.0),
            );
            ui.label("δ3(地震時)");
            ui.add(
                egui::DragValue::new(&mut cfg.snow_delta3)
                    .speed(0.01)
                    .range(0.0..=1.0),
            );
        });
    }

    app.commit_analysis_settings(cfg);
    let can_generate =
        app.ui.scoped.combo_draft.dl.is_some() && app.ui.scoped.combo_draft.ll.is_some();
    ui.horizontal(|ui| {
        if ui
            .add_enabled(can_generate, egui::Button::new("⚙ 標準組合せを生成"))
            .on_hover_text(
                "DL/LL（必須）と地震X/Y・積雪（任意）から長期・短期の標準組合せを生成します",
            )
            .clicked()
        {
            if let (Some(dl), Some(ll)) = (app.ui.scoped.combo_draft.dl, app.ui.scoped.combo_draft.ll) {
                let input = sepika_core::load_combo::ComboInput {
                    dl,
                    ll,
                    seismic_x: app.ui.scoped.combo_draft.seismic_x,
                    seismic_y: app.ui.scoped.combo_draft.seismic_y,
                    snow: app.ui.scoped.combo_draft.snow,
                    heavy_snow_zone: app.session.core.analysis_cfg.heavy_snow_zone,
                    snow_factors: Some(sepika_core::load_combo::SnowFactors {
                        delta1: app.session.core.analysis_cfg.snow_delta1,
                        delta3: app.session.core.analysis_cfg.snow_delta3,
                    }),
                };
                let combos = sepika_core::load_combo::standard_combinations(&input);
                for combo in combos {
                    app.session.core.scoped.undo
                        .run(&mut app.session.core.model, Box::new(AddCombination { combo }));
                }
                app.session.core.scoped.staleness.mark_edited();
                app.session.core.scoped.combo_error = None;
            }
        }
        if ui
            .button("⚙ 種別から自動生成")
            .on_hover_text(
                "荷重ケースの種別から固定(必須)・積載(必須)・積雪・風を各先頭1件選んで標準組合せを生成します。\
                 種別が特定できない場合はエラーになります",
            )
            .clicked()
        {
            app.auto_generate_combinations_action();
        }
    });
    if let Some(err) = &app.session.core.scoped.combo_error {
        ui.colored_label(crate::theme::ERROR_RED, err);
    }
}

#[cfg(test)]
#[path = "load_case_name_tests.rs"]
mod load_case_name_tests;
