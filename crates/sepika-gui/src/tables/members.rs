use crate::app::App;
use sepika_app::analysis::FrameAnalysisMethod;
use sepika_app::analysis::PreparedFrameAnalysis;
use sepika_app::edit::{
    AddDamper, AddMember, DeleteMember, DeleteWallPlate, SetDamperProps, SetElementSection,
    SetMemberEndSections, SetMemberForceRegime, SetMemberHysteresis, SetMemberHysteresisTh,
    SetMemberRcBeamLongShearCracking, SetMemberRcBeamReference,
};
use sepika_app::geometry::with_wall_index;
use sepika_app::ids::{ElemId, NodeId, SectionId};
use sepika_app::model::{
    AnalysisKind, DamperDef, DamperKind, DamperProps, ElementData, ElementKind, EndCondition,
    ForceRegime, HysteresisModel, LocalAxis, Model, RC_COLUMN_SPRING_LABEL,
    STEEL_NM_END_SPRING_LABEL,
};
use sepika_app::units::to_display::{force_kn, stiffness_kn_per_mm, viscous_c0_kn};
use sepika_app::units::to_internal;

pub(crate) fn assigned_sections(
    model: &Model,
    elem: &ElementData,
) -> impl Iterator<Item = SectionId> {
    let [i, j] = model.member_end_sections(elem.id);
    [
        elem.section,
        i.filter(|_| i != elem.section),
        j.filter(|_| j != elem.section && j != i),
    ]
    .into_iter()
    .flatten()
}

pub(crate) fn end_section_label(model: &Model, elem: &ElementData) -> String {
    let name = |id: Option<SectionId>| id.map_or_else(|| "中央".into(), |id| format!("S{}", id.0));
    match model.member_end_sections(elem.id) {
        [None, None] => "全長共通".into(),
        [Some(i), Some(j)] if i == j => format!("両端共通 S{}", i.0),
        [i, j] => format!("i {} / j {}", name(i), name(j)),
    }
}

pub(crate) fn show_section_positions(ui: &mut egui::Ui, model: &Model, elem: &ElementData) {
    use sepika_app::model::MemberPosition::{Center, I, J};
    for (label, position) in [("i端", I), ("中央", Center), ("j端", J)] {
        if let Some(section) = model.member_section_at(elem, position) {
            crate::theme::name_label(
                ui,
                &format!("{label} S{} {}", section.id.0, section.display_name()),
            );
        }
    }
}

pub(crate) fn end_section_editor(
    ui: &mut egui::Ui,
    model: &Model,
    elem: &ElementData,
) -> Option<SetMemberEndSections> {
    let Some(center) = elem.section.filter(|_| elem.kind == ElementKind::Beam) else {
        ui.label("―");
        return None;
    };
    let current = model.member_end_sections(elem.id);
    let mut choice = current;
    crate::table_util::cell_combo(
        ui,
        ("end_sections", elem.id),
        end_section_label(model, elem),
        |ui| {
            ui.label(format!("中央 S{}（弾性剛性・自重）", center.0));
            ui.selectable_value(&mut choice, [None; 2], "全長共通");
            ui.separator();
            ui.label("両端共通 または 両端個別（i端・j端）");
            ui.horizontal(|ui| {
                ui.label("中央に従う");
                ui.selectable_value(&mut choice, [None, current[1]], "i端");
                ui.selectable_value(&mut choice, [current[0], None], "j端");
            });
            for section in &model.sections {
                let s = Some(section.id);
                if model.validate_member_end_sections(elem.id, [s; 2]).is_err() {
                    continue;
                }
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut choice, [s; 2], "両端");
                    ui.selectable_value(&mut choice, [s, current[1]], "i端");
                    ui.selectable_value(&mut choice, [current[0], s], "j端");
                    ui.label(format!("S{} {}", section.id.0, section.display_name()));
                });
            }
        },
    )
    .response
    .on_hover_text("中央と同じ用途・構造種別から選択します。RC大梁は幅・せい・材料も同一です。");
    (current != choice).then_some(SetMemberEndSections {
        elem: elem.id,
        sections: choice,
    })
}

/// 要素の節点 ID をカンマ区切りで並べたセル文字列。
/// 要素が見つからない場合は空文字列。
fn elem_nodes_label(model: &Model, elem_id: ElemId) -> String {
    model
        .element(elem_id)
        .map(|e| {
            e.nodes
                .iter()
                .map(|n| n.0.to_string())
                .collect::<Vec<_>>()
                .join(",")
        })
        .unwrap_or_default()
}

/// 「制振ダンパーの定義から選択」の選択中インデックスを、定義削除後も選択中の
/// 定義名で追従させる（純関数。テスト容易）。`stored` は前回選択していた
/// `(インデックス, その時点の定義名)`。そのインデックスの位置にある定義の名前が
/// 変わっていなければそのまま、変わっていれば同名の定義を探して追従し、
/// 見つからなければ選択解除（`None`）する。
fn resolve_damper_def_selection(
    defs: &[DamperDef],
    stored: Option<(usize, String)>,
) -> Option<(usize, String)> {
    let (i, name) = stored?;
    if defs.get(i).map(|d| d.name.as_str()) == Some(name.as_str()) {
        return Some((i, name));
    }
    defs.iter().position(|d| d.name == name).map(|i| (i, name))
}

/// 部材表の履歴則コンボを編集できるか。
///
/// 生成壁の `ElemId` は入力モデルの `elements` に存在しないため、
/// [`SetMemberHysteresis`] は存在検証で Noop になる。履歴則は壁版のフィールドでもない。
fn member_hysteresis_editable(is_generated_wall: bool, kind: ElementKind) -> bool {
    !is_generated_wall && matches!(kind, ElementKind::Beam | ElementKind::Wall)
}

fn auto_hysteresis_label(
    elem: &ElementData,
    model: &Model,
    kind: AnalysisKind,
    prepared: Option<&PreparedFrameAnalysis>,
) -> String {
    use sepika_app::analysis::{adopted_hysteresis, AdoptedHysteresis};
    match adopted_hysteresis(elem, model, kind, prepared) {
        Some(AdoptedHysteresis::Rule(rule)) => format!("自動（{}）", rule.label()),
        Some(AdoptedHysteresis::RcColumnSpring) => RC_COLUMN_SPRING_LABEL.into(),
        Some(AdoptedHysteresis::SteelNmEndSpring) => STEEL_NM_END_SPRING_LABEL.into(),
        None => "自動".into(),
    }
}

fn force_regime_label(method: ForceRegime) -> &'static str {
    match method {
        ForceRegime::ByRole => "用途別の既定",
        ForceRegime::Fiber => "ファイバー",
        ForceRegime::ConcentratedSpring => "材端集中ばね",
    }
}

fn slab_tension_areas(ui: &mut egui::Ui, areas: &mut [Option<u32>; 2]) -> bool {
    ui.label("定着した協力筋（上端主筋と同材種・同重心高さ）");
    let mut changed = false;
    for (end, area) in ["i端", "j端"].into_iter().zip(areas) {
        ui.horizontal(|ui| {
            ui.label(end);
            if let Some(value) = area {
                changed |= ui.add(egui::DragValue::new(value).suffix(" mm²")).changed();
                if ui.button("未確認に戻す").clicked() {
                    *area = None;
                    changed = true;
                }
            } else if ui.button("未確認 → 0 mm² を指定").clicked() {
                *area = Some(0);
                changed = true;
            }
        });
    }
    changed
}

fn cutoff_pair(ui: &mut egui::Ui, label: &str, lengths_mm: &mut [Option<f64>; 2]) {
    ui.horizontal(|ui| {
        ui.label(label);
        for (side, length_mm) in ["i側", "j側"].into_iter().zip(lengths_mm) {
            ui.label(side);
            let id = ui.id().with((label, side));
            let mut text = ui
                .data(|d| d.get_temp::<(Option<f64>, String)>(id))
                .filter(|(saved, _)| saved == length_mm)
                .map_or_else(
                    || length_mm.map_or_else(String::new, |v| v.to_string()),
                    |(_, text)| text,
                );
            let response = ui.add(
                egui::TextEdit::singleline(&mut text)
                    .id(id)
                    .desired_width(80.0)
                    .hint_text("未指定"),
            );
            let parsed = if text.trim().is_empty() {
                Some(None)
            } else {
                text.trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && *v > 0.0)
                    .map(Some)
            };
            if parsed.is_none() {
                ui.colored_label(crate::theme::ERROR_RED, "正の実長を入力してください");
            }
            if response.lost_focus() {
                if let Some(value) = parsed {
                    *length_mm = value;
                }
                ui.data_mut(|d| d.remove::<(Option<f64>, String)>(id));
            } else if response.has_focus() {
                ui.data_mut(|d| d.insert_temp(id, (*length_mm, text)));
            }
        }
    });
}

fn slit_factor_editor(ui: &mut egui::Ui, app: &mut App) {
    let model = &app.session.state().model;
    let Some(e) = app
        .ui
        .scoped
        .selection
        .active_member()
        .and_then(|id| model.element(id))
        .filter(|e| e.kind == ElementKind::Beam)
    else {
        return;
    };
    let id = e.id;
    let original = model.slit_factors(id);
    let mut planes = original;
    let column = model.element_section(e).and_then(|s| s.rc_frame_use())
        == Some(sepika_app::model::FrameSectionUse::Column);
    if original == [None; 2]
        && model
            .element_section(e)
            .and_then(|s| s.rc_frame_use())
            .is_none()
    {
        return;
    }
    egui::CollapsingHeader::new(format!("部材 #{}　完全スリット付き雑壁の剛性倍率", id.0))
        .id_salt(("slit_factors", id))
        .show(ui, |ui| {
            ui.label("雑壁の付く面内のみ有効。指定するとJSCA式より優先します。");
            if model.stress_cfg.rc_frame_stiffness.slit
                == sepika_app::model::SlitStiffness::WeightOnly
            {
                ui.label("現在の設定は重量のみです。入力した倍率は使いません。");
            }
            for (plane, pair) in planes.iter_mut().enumerate() {
                if !column && plane == 1 && pair.is_none() {
                    continue;
                }
                ui.horizontal(|ui| {
                    let mut enabled = pair.is_some();
                    if ui
                        .checkbox(
                            &mut enabled,
                            format!("局所{}変位方向を指定", ["y", "z"][plane]),
                        )
                        .changed()
                    {
                        *pair = enabled.then_some([1.; 2]);
                    }
                    if let Some(values) = pair {
                        for (label, v) in ["EI", "GA"].into_iter().zip(values) {
                            ui.label(label);
                            ui.add(
                                egui::DragValue::new(v)
                                    .speed(0.01)
                                    .range(f64::MIN_POSITIVE..=f64::MAX)
                                    .max_decimals(6),
                            );
                        }
                    }
                });
            }
        });
    if planes != original {
        app.apply_model_edit(Box::new(sepika_app::edit::SetSlitFactors {
            elem: id,
            planes,
        }));
    }
}

fn rc_member_cutoff_editor(ui: &mut egui::Ui, app: &mut App) {
    use sepika_app::model::{RcCutoffLengths, SectionShape};
    let model = &app.session.state().model;
    let Some(elem) = app
        .ui
        .scoped
        .selection
        .active_member()
        .and_then(|id| model.element(id))
        .filter(|e| e.kind == ElementKind::Beam)
    else {
        return;
    };
    let id = elem.id;
    let original = match model.element_section(elem).and_then(|s| s.shape.as_ref()) {
        Some(SectionShape::RcBeamRect { .. }) => {
            RcCutoffLengths::Girder(model.rc_girder_cutoff_lengths(id))
        }
        Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }) => {
            RcCutoffLengths::Column(model.rc_column_cutoff_lengths(id))
        }
        _ => return,
    };
    let mut values = original;
    egui::CollapsingHeader::new(format!("部材 #{}　RC主筋の打切り実長 [mm]", id.0))
        .id_salt(("rc_member_cutoff", id))
        .show(ui, |ui| {
            ui.label("正の値を入力し、欄から離れて確定します。空欄で明示入力を解除します。");
            match &mut values {
                RcCutoffLengths::Girder(rows) => {
                    ui.label("端部筋は柱内法面から中央へ、中央筋は内法中央から各端へ測ります。");
                    ui.label(if model.is_general_rc_girder(elem) {
                        "空欄は一般RC大梁の標準図から仮定します。"
                    } else {
                        "この梁には一般RC大梁の標準図の仮定を適用しません。"
                    });
                    for (label, pair) in ["端部上端筋", "端部下端筋", "中央下端筋"]
                        .into_iter()
                        .zip(rows)
                    {
                        cutoff_pair(ui, label, pair);
                    }
                }
                RcCutoffLengths::Column(pair) => {
                    ui.label("柱中央に最も近い大梁面から中央へ測ります。空欄は自動算定です。");
                    cutoff_pair(ui, "柱追加筋", pair);
                }
            }
        });
    if original != values {
        app.apply_model_edit(Box::new(sepika_app::edit::SetRcMemberCutoff {
            elem: id,
            lengths_mm: Some(values),
        }));
    }
}

pub fn members_table(ui: &mut egui::Ui, app: &mut App) {
    use crate::table_util::{self, Col};

    super::beam_placement::beam_eccentricities(ui, app, None);
    slit_factor_editor(ui, app);
    rc_member_cutoff_editor(ui, app);

    if app.session.state().model.nodes.len() < 2 {
        ui.label("梁を追加するには節点が2つ以上必要です");
    } else {
        let id_i = egui::Id::new("add_member_sel_i");
        let id_j = egui::Id::new("add_member_sel_j");

        let mut sel_i: Option<NodeId> = ui
            .data(|d| d.get_temp::<Option<NodeId>>(id_i))
            .flatten()
            .or_else(|| app.session.state().model.nodes.first().map(|n| n.id));
        let mut sel_j: Option<NodeId> = ui
            .data(|d| d.get_temp::<Option<NodeId>>(id_j))
            .flatten()
            .or_else(|| app.session.state().model.nodes.get(1).map(|n| n.id));

        let id_damper_def_sel = egui::Id::new("add_member_damper_def_sel");
        let stored_damper_def_sel =
            ui.data(|d| d.get_temp::<Option<(usize, String)>>(id_damper_def_sel));
        let mut damper_def_sel: Option<usize> = resolve_damper_def_selection(
            &app.session.state().model.damper_defs,
            stored_damper_def_sel.flatten(),
        )
        .map(|(i, _)| i);

        let mut do_add = false;
        let mut do_add_damper = false;

        ui.horizontal(|ui| {
            ui.label("梁追加:");

            let i_text = sel_i
                .map(|n| format!("N{}", n.0))
                .unwrap_or_else(|| "―".to_string());
            egui::ComboBox::from_id_salt("add_member_i")
                .selected_text(i_text)
                .show_ui(ui, |ui| {
                    for node in &app.session.state().model.nodes {
                        let label = format!("N{}", node.id.0);
                        if ui
                            .selectable_label(sel_i == Some(node.id), &label)
                            .clicked()
                        {
                            sel_i = Some(node.id);
                        }
                    }
                });

            let j_text = sel_j
                .map(|n| format!("N{}", n.0))
                .unwrap_or_else(|| "―".to_string());
            egui::ComboBox::from_id_salt("add_member_j")
                .selected_text(j_text)
                .show_ui(ui, |ui| {
                    for node in &app.session.state().model.nodes {
                        let label = format!("N{}", node.id.0);
                        if ui
                            .selectable_label(sel_j == Some(node.id), &label)
                            .clicked()
                        {
                            sel_j = Some(node.id);
                        }
                    }
                });

            let enabled = matches!((sel_i, sel_j), (Some(i), Some(j)) if i != j);
            if ui
                .add_enabled(enabled, egui::Button::new("+ 部材追加"))
                .clicked()
            {
                do_add = true;
            }

            ui.separator();
            if ui
                .add_enabled(enabled, egui::Button::new("+ 制振ダンパー追加"))
                .on_hover_text(
                    "選択中の定義（未選択なら既定諸元）で制振ダンパーを追加（諸元は下部の一覧で編集）",
                )
                .clicked()
            {
                do_add_damper = true;
            }
        });

        ui.data_mut(|d| d.insert_temp(id_i, sel_i));
        ui.data_mut(|d| d.insert_temp(id_j, sel_j));

        ui.horizontal(|ui| {
            ui.label("制振ダンパーの定義:");
            let text = damper_def_sel
                .and_then(|i| app.session.state().model.damper_defs.get(i))
                .map(|d| d.name.clone())
                .unwrap_or_else(|| "（既定諸元）".to_string());
            egui::ComboBox::from_id_salt("add_member_damper_def")
                .selected_text(text)
                .show_ui(ui, |ui| {
                    if ui
                        .selectable_label(damper_def_sel.is_none(), "（既定諸元）")
                        .clicked()
                    {
                        damper_def_sel = None;
                    }
                    for (i, def) in app.session.state().model.damper_defs.iter().enumerate() {
                        if ui
                            .selectable_label(damper_def_sel == Some(i), &def.name)
                            .clicked()
                        {
                            damper_def_sel = Some(i);
                        }
                    }
                });
            if app.session.state().model.damper_defs.is_empty() {
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    "（定義がありません。「断面」タブの「制振要素」パネルで作成できます）",
                );
            }
        });
        let to_store = damper_def_sel.and_then(|i| {
            app.session
                .state()
                .model
                .damper_defs
                .get(i)
                .map(|d| (i, d.name.clone()))
        });
        ui.data_mut(|d| d.insert_temp(id_damper_def_sel, to_store));

        if do_add {
            if let (Some(i_node), Some(j_node)) = (sel_i, sel_j) {
                let new_id = ElemId(app.session.state().model.elements.len() as u32);
                let elem = ElementData {
                    id: new_id,
                    kind: ElementKind::Beam,
                    nodes: [i_node, j_node].into_iter().collect(),
                    section: None,
                    local_axis: LocalAxis {
                        ref_vector: [0.0, 0.0, 1.0],
                    },
                    end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                    force_regime: ForceRegime::default(),
                    rigid_zone: Default::default(),
                    end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                    plastic_zone: None,
                    spring: None,
                };
                if app.apply_model_edit(Box::new(AddMember { elem })) {
                    app.clear_generated_member_selection();
                }
            }
        }

        if do_add_damper {
            if let (Some(i_node), Some(j_node)) = (sel_i, sel_j) {
                let new_id = ElemId(app.session.state().model.elements.len() as u32);
                let elem = ElementData {
                    id: new_id,
                    kind: ElementKind::Damper,
                    nodes: [i_node, j_node].into_iter().collect(),
                    section: None,
                    local_axis: LocalAxis {
                        ref_vector: [0.0, 0.0, 1.0],
                    },
                    end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                    force_regime: ForceRegime::default(),
                    rigid_zone: Default::default(),
                    end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                    plastic_zone: None,
                    spring: None,
                };
                let props = damper_def_sel
                    .and_then(|i| app.session.state().model.damper_defs.get(i))
                    .map(|d| d.props)
                    .unwrap_or_default();
                if app.apply_model_edit(Box::new(AddDamper { elem, props })) {
                    app.select_member(new_id);
                }
            }
        }
    }
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        crate::viewer::ModelingAnalysis::selector(ui, &mut app.ui.scoped.modeling_analysis);
    });
    let analysis_kind = app.ui.scoped.modeling_analysis.kind();
    let prepared = app.prepared_frame_analysis();
    if let Err(reason) = prepared {
        ui.label(reason);
    }

    let mut pending_ends = None;
    let (
        wall_index,
        pending_section,
        pending_force_regime,
        pending_hysteresis,
        pending_hysteresis_th,
        pending_rc_reference,
        pending_attachment,
        pending_rc_long_shear_cracking,
        pending_delete,
        selected_member,
    ) = {
        let (view, wall_index) = with_wall_index(&app.session.state().model);
        if wall_index.as_ref().is_some_and(|index| !index.is_empty()) {
            ui.label(
                egui::RichText::new(
                    "耐震壁（Wall）は壁版から生成された解析要素です。断面の変更は「壁版」タブ、\
                     削除も壁版の削除で行います（履歴則はこの一覧から編集できます）。",
                )
                .color(crate::theme::UI_MUTED)
                .small(),
            );
            ui.separator();
        }

        if app
            .session
            .state()
            .model
            .wall_plates
            .iter()
            .any(|p| !app.session.state().model.wall_plate_becomes_element(p))
        {
            ui.label(
                egui::RichText::new(
                    "解析要素にならない壁版（間柱で分割\
                     された壁など）は、本表には現れません。「壁版」タブで一覧・編集できます。",
                )
                .color(crate::theme::UI_MUTED)
                .small(),
            );
            ui.separator();
        }

        let n = view.elements.len();
        let mut pending_section: Vec<(ElemId, u32)> = Vec::new();
        let mut pending_force_regime = None;
        let mut pending_hysteresis: Vec<(ElemId, HysteresisModel)> = Vec::new();
        let mut pending_hysteresis_th: Vec<(ElemId, Option<HysteresisModel>)> = Vec::new();
        let mut pending_rc_reference = Vec::new();
        let mut pending_attachment = None;
        let mut pending_rc_long_shear_cracking = None;
        let mut pending_delete: Option<ElemId> = None;
        let mut selected_member: Option<ElemId> = None;

        table_util::standard_table(
            ui,
            "members_tbl",
            &[
                Col::id(),
                Col::label("種別"),
                Col::text("非線形解析方式"),
                Col::text("準備計算の方式判定"),
                Col::wide_num("節点"),
                Col::name("断面（中央）"),
                Col::text("端部断面"),
                Col::name("材料（中央）"),
                Col::text("履歴則(増分)"),
                Col::text("履歴則(時刻歴)"),
                Col::text("RC梁基準"),
                Col::text("外周スラブ"),
                Col::text("スラブ取付き"),
                Col::text("長期せん断ひび割れ"),
                Col::actions(),
            ],
            n,
            |row| {
                let i = row.index();
                let elem = &view.elements[i];
                let steel_nm_end_spring = view.uses_steel_nm_end_springs(elem);
                let steel_elastic_wall_girder = steel_nm_end_spring
                    && matches!(
                        prepared.ok().and_then(|report| {
                            report.decision(elem.id, Some(AnalysisKind::Incremental))
                        }),
                        Some(Ok(decision)) if decision.method == FrameAnalysisMethod::Elastic
                    );
                let generated_wall = wall_index
                    .as_ref()
                    .and_then(|index| index.plate_of(elem.id));
                let is_focus = app.ui.scoped.selection.active_member() == Some(elem.id);
                row.col(|ui| {
                    if table_util::id_cell(ui, is_focus, elem.id.0, "クリックで部材を選択")
                    {
                        selected_member = Some(elem.id);
                    }
                });
                row.col(|ui| {
                    let label = if generated_wall.is_some() {
                        "Wall(壁版)"
                    } else {
                        match elem.kind {
                            ElementKind::Beam => "Beam",
                            ElementKind::Wall => "Wall",
                            ElementKind::Brace => "Brace",
                            ElementKind::Damper => "Damper",
                            ElementKind::NodalSpring => "NodalSpring",
                            ElementKind::PanelZone => "PanelZone",
                        }
                    };
                    ui.label(label).on_hover_text(if generated_wall.is_some() {
                        "壁版から生成された耐震壁要素（解析専用）"
                    } else {
                        ""
                    });
                });
                row.col(|ui| {
                    if elem.kind == ElementKind::Brace {
                        table_util::text_cell(ui, "材端集中（軸）");
                        return;
                    }
                    if elem.kind != ElementKind::Beam {
                        table_util::text_cell(ui, "―");
                        return;
                    }
                    table_util::cell_combo(
                        ui,
                        ("member_force_regime", elem.id),
                        force_regime_label(view.member_force_regime(elem)),
                        |ui| {
                            let mut method = elem.force_regime;
                            for choice in [
                                ForceRegime::ByRole,
                                ForceRegime::Fiber,
                                ForceRegime::ConcentratedSpring,
                            ] {
                                ui.selectable_value(
                                    &mut method,
                                    choice,
                                    force_regime_label(choice),
                                );
                            }
                            if method != elem.force_regime {
                                pending_force_regime = Some(SetMemberForceRegime {
                                    elem: elem.id,
                                    method,
                                });
                            }
                        },
                    );
                });
                row.col(|ui| {
                    if !matches!(elem.kind, ElementKind::Beam) {
                        ui.label("―");
                        return;
                    }
                    match prepared
                        .ok()
                        .and_then(|report| report.decision(elem.id, analysis_kind))
                    {
                        Some(Ok(prepared)) => ui.label(match prepared.method {
                            FrameAnalysisMethod::Elastic => "弾性",
                            FrameAnalysisMethod::ConcentratedSpring => "材端集中ばね",
                            FrameAnalysisMethod::Fiber => "ファイバー",
                        }),
                        Some(Err(issue)) => ui
                            .label(match issue {
                                sepika_app::analysis::PreparedFrameIssue::Inapplicable(_) => {
                                    "適用外"
                                }
                                sepika_app::analysis::PreparedFrameIssue::Unconfirmed(_) => {
                                    "確認不可"
                                }
                            })
                            .on_hover_text(issue.reason()),
                        None => ui.label("未確認"),
                    };
                });
                row.col(|ui| {
                    let ids: Vec<String> = elem.nodes.iter().map(|n| n.0.to_string()).collect();
                    table_util::text_cell(ui, &ids.join(","));
                });
                row.col(|ui| {
                    let selected = elem.section.map(|s| s.0).unwrap_or(u32::MAX);
                    let hover = if generated_wall.is_some() {
                        "壁版由来の耐震壁です。断面は壁版タブでも編集できます"
                    } else {
                        ""
                    };
                    table_util::cell_combo(
                        ui,
                        format!("elem_sec_{}", i),
                        elem.section
                            .map(|s| format!("S{}", s.0))
                            .unwrap_or_else(|| "―".to_string()),
                        |ui| {
                            if ui.selectable_label(selected == u32::MAX, "―").clicked() {
                                pending_section.push((elem.id, u32::MAX));
                            }
                            for sec in &app.session.state().model.sections {
                                if !sec
                                    .frame_use
                                    .is_some_and(|usage| usage.accepts_element(elem.kind))
                                {
                                    continue;
                                }
                                if elem.kind == ElementKind::Wall
                                    && app.session.state().model.wall_section_uses_steel(sec)
                                {
                                    continue;
                                }
                                if ui
                                    .selectable_label(
                                        selected == sec.id.0,
                                        format!("S{} {}", sec.id.0, sec.name),
                                    )
                                    .clicked()
                                {
                                    pending_section.push((elem.id, sec.id.0));
                                }
                            }
                        },
                    )
                    .response
                    .on_hover_text(hover);
                });
                row.col(|ui| {
                    if let Some(edit) = end_section_editor(ui, &view, elem) {
                        pending_ends = Some(edit);
                    }
                });
                row.col(|ui| match view.element_material(elem) {
                    Some(m) => {
                        let name = m.name.clone();
                        ui.label(&name).on_hover_text(format!(
                            "{name}（断面が持つ材料です。変更は断面テーブルで行ってください）"
                        ));
                    }
                    None => table_util::muted_cell(
                        ui,
                        "―",
                        "断面に材料が割り当てられていません（断面テーブルで割り当てます）",
                    ),
                });
                row.col(|ui| {
                    if steel_elastic_wall_girder {
                        table_util::muted_cell(ui, "―", "耐震壁の上下梁は弾性部材です。");
                        return;
                    }
                    if view.uses_rc_column_springs(elem, AnalysisKind::Incremental) {
                        table_util::text_cell(ui, RC_COLUMN_SPRING_LABEL);
                        return;
                    }
                    if steel_nm_end_spring {
                        table_util::text_cell(ui, STEEL_NM_END_SPRING_LABEL);
                        return;
                    }
                    let current = app.session.state().model.member_hysteresis(elem.id);
                    let selected_text = match current {
                        None | Some(HysteresisModel::Auto) => auto_hysteresis_label(elem, view.as_ref(), AnalysisKind::Incremental, prepared.ok()),
                        Some(r) => r.label().to_string(),
                    };
                    let enabled = member_hysteresis_editable(generated_wall.is_some(), elem.kind);
                    ui.add_enabled_ui(enabled, |ui| {
                        table_util::cell_combo(
                            ui,
                            format!("elem_hyst_{}", i),
                            selected_text,
                            |ui| {
                                for m in HysteresisModel::ALL {
                                    let is_sel = match current {
                                        Some(c) => m == c,
                                        None => m == HysteresisModel::Auto,
                                    };
                                    if ui.selectable_label(is_sel, m.label()).clicked() {
                                        pending_hysteresis.push((elem.id, m));
                                    }
                                }
                            },
                        )
                        .response
                        .on_hover_text(if generated_wall.is_some() {
                            "壁版由来の耐震壁は入力モデルに要素として存在しないため、\
                             履歴則の個別指定はできません（解析時は壁の既定＝原点指向型）"
                        } else {
                            "増分解析（保有水平耐力計算）の履歴則。\
                                  材端集中ばねは回転ばね、ファイバーはコンクリートの履歴則を指定します。\
                                  採用方式が未確認または適用外の場合、自動の解決結果を表示しません。"
                        });
                    });
                });
                row.col(|ui| {
                    if steel_elastic_wall_girder {
                        table_util::muted_cell(ui, "―", "耐震壁の上下梁は弾性部材です。");
                        return;
                    }
                    if steel_nm_end_spring {
                        table_util::text_cell(ui, STEEL_NM_END_SPRING_LABEL);
                        return;
                    }
                    let current_th_raw = app.session.state().model.member_hysteresis_th_raw(elem.id);
                    let selected_text = match current_th_raw {
                        None => "増分と同じ".to_string(),
                        Some(HysteresisModel::Auto) => auto_hysteresis_label(elem, view.as_ref(), AnalysisKind::TimeHistory, prepared.ok()),
                        Some(r) => r.label().to_string(),
                    };
                    let enabled = member_hysteresis_editable(generated_wall.is_some(), elem.kind);
                    ui.add_enabled_ui(enabled, |ui| {
                        table_util::cell_combo(
                            ui,
                            format!("elem_hyst_th_{}", i),
                            selected_text,
                            |ui| {
                                if ui
                                        .selectable_label(current_th_raw.is_none(), "増分と同じ")
                                        .clicked()
                                {
                                    pending_hysteresis_th.push((elem.id, None));
                                }
                                for m in HysteresisModel::ALL {
                                    let is_sel=current_th_raw==Some(m);
                                    if ui.selectable_label(is_sel, m.label()).clicked() {
                                        pending_hysteresis_th.push((elem.id, Some(m)));
                                    }
                                }
                            },
                        )
                        .response
                        .on_hover_text(if generated_wall.is_some() {
                            "壁版由来の耐震壁は入力モデルに要素として存在しないため、\
                             履歴則の個別指定はできません（解析時は壁の既定）"
                        } else {
                            "時刻歴応答解析の履歴則。「増分と同じ」で増分用の指定に従う。\
                                  採用方式が未確認または適用外の場合、自動の解決結果を表示しません。"
                        });
                    });
                });
                row.col(|ui| {
                    if sepika_app::analysis::is_elastic_wall_girder(&view, elem) {
                        table_util::muted_cell(
                            ui,
                            "対象外（壁上下の剛梁）",
                            "壁上下の剛梁は弾性で扱うため、材端集中ばね専用のRC梁基準を適用しません。",
                        );
                        return;
                    }
                    let enabled = generated_wall.is_none() && elem.kind == ElementKind::Beam && matches!(view.element_section(elem).and_then(|section| section.shape.as_ref()), Some(sepika_app::model::SectionShape::RcBeamRect { .. }));
                    use sepika_app::model::RcBeamReference;
                    let current = app.session.state().model.resolved_rc_beam_reference(elem.id);
                    let reference = RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce;
                    let label = "逆対称・同一半部材（軸力なし）";
                    let current_label = match current {
                        Some(RcBeamReference::DirectionalHalfSpan { .. }) => "材端別（軸力なし）",
                        Some(RcBeamReference::AntisymmetricHalfMember) => "要再指定",
                        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce) => label,
                        None => "未指定",
                    };
                    ui.add_enabled_ui(enabled, |ui| {
                        table_util::cell_combo(ui, format!("elem_rc_reference_{i}"), current_label, |ui| {
                            if ui.selectable_label(current.is_none(), if elem.force_regime == ForceRegime::ByRole { "用途別の既定" } else { "未指定" }).clicked() { pending_rc_reference.push((elem.id, None)); }
                            if ui.selectable_label(current == Some(reference), label).clicked() { pending_rc_reference.push((elem.id, Some(reference))); }
                            if let Some(RcBeamReference::DirectionalHalfSpan { mut slab_tension_area_mm2 }) = current {
                                if slab_tension_areas(ui, &mut slab_tension_area_mm2) {
                                    pending_rc_reference.push((elem.id, Some(RcBeamReference::DirectionalHalfSpan { slab_tension_area_mm2 })));
                                }
                            } else if ui.selectable_label(false, "材端別（軸力なし）").clicked() {
                                pending_rc_reference.push((elem.id, Some(RcBeamReference::DirectionalHalfSpan { slab_tension_area_mm2: [None; 2] })));
                            }
                        }).response.on_hover_text("RC梁の曲げ骨格に軸力を見込まない基準です。材端別は各端で可撓長の半分を用い、正負別に評価します。T形は定着したスラブ引張筋面積の指定が必要です。");
                    });
                });
                row.col(|ui| {
                    use sepika_app::model::PerimeterMode::*;
                    let model = &app.session.state().model;
                    if !model.is_girder(elem.id) {
                        table_util::text_cell(ui, "―");
                        return;
                    }
                    let mut setting = model.girder_slab(elem.id);
                    let current = setting.perimeter;
                    let label = |a| match a {
                        Auto => "自動",
                        Off => "出なし",
                        FullLeft => "全長に出あり（左）",
                        FullRight => "全長に出あり（右）",
                    };
                    table_util::cell_combo(
                        ui,
                        format!("elem_perimeter_{i}"),
                        label(current),
                        |ui| {
                            for option in [Auto, Off, FullLeft, FullRight] {
                                if ui
                                    .selectable_label(current == option, label(option))
                                    .clicked()
                                    && current != option
                                {
                                    setting.perimeter = option;
                                    pending_attachment =
                                        Some(sepika_app::edit::SetSlabAttachment::new(setting));
                                }
                            }
                        },
                    );
                });
                row.col(|ui| {
                    use sepika_app::model::SlabAttachment::*;
                    let model = &app.session.state().model;
                    if !model.is_rc_rect_girder(elem.id) {
                        table_util::text_cell(ui, "―");
                        return;
                    }
                    let current = model.slab_attachment(elem.id);
                    let label = |a| match a {
                        None => "なし（1.0倍）",
                        Some(OneSide) => "片側（1.5倍）",
                        Some(BothSides) => "両側（2.0倍）",
                    };
                    let name = match (current, model.girder_slab(elem.id).bending_factor) {
                        (Some(OneSide), Some(v)) => format!("片側（{v}倍）"),
                        (Some(BothSides), Some(v)) => format!("両側（{v}倍）"),
                        _ => label(current).to_owned(),
                    };
                    table_util::cell_combo(ui, format!("elem_slab_{i}"), name, |ui| {
                        for option in [None, Some(OneSide), Some(BothSides)] {
                            if ui
                                .selectable_label(current == option, label(option))
                                .clicked()
                                && current != option
                            {
                                let mut setting = model.girder_slab(elem.id);
                                setting.sides = option;
                                setting.bending_factor = None;
                                pending_attachment =
                                    Some(sepika_app::edit::SetSlabAttachment::new(setting));
                            }
                        }
                    });
                });
                row.col(|ui| {
                    if !app.session.state().model.can_set_rc_beam_long_shear_cracking(elem.id) {
                        table_util::text_cell(ui, "―");
                        return;
                    }
                    let mut allow = app.session.state().model.rc_beam_allows_long_shear_cracking(elem.id);
                    if ui
                        .checkbox(&mut allow, "許容")
                        .on_hover_text("このRC大梁の長期せん断検定に式(15.2)を用います。指定しない場合は式(15.1)です。")
                        .changed()
                    {
                        pending_rc_long_shear_cracking = Some(SetMemberRcBeamLongShearCracking::new(elem.id, allow));
                    }
                });
                row.col(|ui| {
                    let delete_hover = if generated_wall.is_some() {
                        "壁版由来の耐震壁を削除します（対応する壁版も削除されます）"
                    } else {
                        "部材を削除（関連する部材荷重も削除されます）"
                    };
                    if table_util::delete_cell(ui, delete_hover, None) {
                        pending_delete = Some(elem.id);
                    }
                });
            },
        );

        (
            wall_index,
            pending_section,
            pending_force_regime,
            pending_hysteresis,
            pending_hysteresis_th,
            pending_rc_reference,
            pending_attachment,
            pending_rc_long_shear_cracking,
            pending_delete,
            selected_member,
        )
    };

    if let Some(id) = selected_member {
        app.select_member(id);
    }
    if let Some(edit) = pending_force_regime {
        app.apply_model_edit(Box::new(edit));
    }
    if let Some(edit) = pending_ends {
        app.apply_model_edit(Box::new(edit));
    }

    for (elem_id, sec_id) in pending_section {
        let section = if sec_id == u32::MAX {
            None
        } else {
            Some(SectionId(sec_id))
        };
        if let Some(plate_id) = wall_index
            .as_ref()
            .and_then(|index| index.plate_of(elem_id))
        {
            super::wall_plates::set_wall_plate_section(app, plate_id, section);
        } else {
            app.apply_model_edit(Box::new(SetElementSection {
                elem: elem_id,
                section,
            }));
        }
    }
    for (elem_id, rule) in pending_hysteresis {
        app.apply_model_edit(Box::new(SetMemberHysteresis {
            elem: elem_id,
            rule,
        }));
    }
    for (elem_id, rule_th) in pending_hysteresis_th {
        app.apply_model_edit(Box::new(SetMemberHysteresisTh {
            elem: elem_id,
            rule_th,
        }));
    }
    for (elem, reference) in pending_rc_reference {
        app.apply_model_edit(Box::new(SetMemberRcBeamReference { elem, reference }));
    }
    if let Some(edit) = pending_attachment {
        app.apply_model_edit(Box::new(edit));
    }
    if let Some(edit) = pending_rc_long_shear_cracking {
        app.apply_model_edit(Box::new(edit));
    }
    if let Some(elem_id) = pending_delete {
        let applied = if let Some(plate_id) = wall_index
            .as_ref()
            .and_then(|index| index.plate_of(elem_id))
        {
            app.apply_model_edit(Box::new(DeleteWallPlate { id: plate_id }))
        } else {
            delete_frame_member(app, elem_id)
        };
        if applied {
            app.clear_geometry_selection();
        }
    }

    dampers_table(ui, app);
}

/// 制振ダンパー要素（`ElementKind::Damper`）の諸元編集・削除の一覧
/// （非線形動的解析の制振要素）。種別（マクスウェル＝速度依存型／
/// 履歴型バイリニア＝鋼材系）を選択し、種別に応じた諸元を編集する。
fn dampers_table(ui: &mut egui::Ui, app: &mut App) {
    use crate::table_util::{self, Col};

    let dampers: Vec<(ElemId, DamperProps)> = app
        .session
        .state()
        .model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Damper)
        .map(|e| {
            (
                e.id,
                app.session
                    .state()
                    .model
                    .damper_props(e.id)
                    .unwrap_or_default(),
            )
        })
        .collect();
    if dampers.is_empty() {
        return;
    }

    ui.separator();
    ui.strong("制振ダンパー");
    ui.label(
        egui::RichText::new(
            "マクスウェル（速度依存）: Kd[kN/mm]・C0[kN·(s/mm)^α]・α。\
             履歴型バイリニア（鋼材系）: Kd=k1[kN/mm]・Qy[kN]・k2/k1。",
        )
        .color(crate::theme::UI_MUTED)
        .small(),
    );

    let mut pending_props: Vec<(ElemId, DamperProps)> = Vec::new();
    let mut pending_del: Option<ElemId> = None;

    if !app.session.state().model.damper_defs.is_empty() {
        let id_bulk_sel = egui::Id::new("dampers_table_bulk_def_sel");
        let mut bulk_sel: Option<usize> = ui
            .data(|d| d.get_temp::<Option<usize>>(id_bulk_sel))
            .flatten()
            .filter(|i| *i < app.session.state().model.damper_defs.len());
        ui.horizontal(|ui| {
            ui.label("一覧の全ダンパーへ一括適用:");
            let text = bulk_sel
                .and_then(|i| app.session.state().model.damper_defs.get(i))
                .map(|d| d.name.clone())
                .unwrap_or_else(|| "（定義を選択）".to_string());
            egui::ComboBox::from_id_salt("dampers_table_bulk_def")
                .selected_text(text)
                .show_ui(ui, |ui| {
                    for (i, def) in app.session.state().model.damper_defs.iter().enumerate() {
                        if ui
                            .selectable_label(bulk_sel == Some(i), &def.name)
                            .clicked()
                        {
                            bulk_sel = Some(i);
                        }
                    }
                });
            if ui
                .add_enabled(
                    bulk_sel.is_some(),
                    egui::Button::new("この一覧の全ダンパーへ適用"),
                )
                .on_hover_text(
                    "選択中の定義の諸元を、上の一覧に表示されている全ダンパーへコピーします",
                )
                .clicked()
            {
                if let Some(props) = bulk_sel
                    .and_then(|i| app.session.state().model.damper_defs.get(i))
                    .map(|d| d.props)
                {
                    for (elem_id, _) in &dampers {
                        pending_props.push((*elem_id, props));
                    }
                }
            }
        });
        ui.data_mut(|d| d.insert_temp(id_bulk_sel, bulk_sel));
    }

    table_util::standard_table(
        ui,
        "dampers_table",
        &[
            Col::id(),
            Col::wide_num("節点"),
            Col::name("種別"),
            Col::num("Kd"),
            Col::num("C0"),
            Col::num("α"),
            Col::num("Qy"),
            Col::num("k2/k1"),
            Col::actions(),
        ],
        dampers.len(),
        |row| {
            let (elem_id, props) = dampers[row.index()];
            let mut props = props;
            let is_maxwell = props.kind == DamperKind::Maxwell;
            row.col(|ui| {
                table_util::id_label(ui, elem_id.0);
            });
            row.col(|ui| {
                table_util::text_cell(ui, &elem_nodes_label(&app.session.state().model, elem_id));
            });
            row.col(|ui| {
                let label = match props.kind {
                    DamperKind::Maxwell => "マクスウェル",
                    DamperKind::HystereticBilinear => "履歴型ﾊﾞｲﾘﾆｱ",
                };
                table_util::cell_combo(ui, format!("damper_kind_{}", elem_id.0), label, |ui| {
                    for k in [DamperKind::Maxwell, DamperKind::HystereticBilinear] {
                        let l = match k {
                            DamperKind::Maxwell => "マクスウェル",
                            DamperKind::HystereticBilinear => "履歴型ﾊﾞｲﾘﾆｱ",
                        };
                        if ui.selectable_label(props.kind == k, l).clicked() && props.kind != k {
                            props.kind = k;
                            pending_props.push((elem_id, props));
                        }
                    }
                });
            });
            row.col(|ui| {
                let mut kd_kn = stiffness_kn_per_mm(props.kd);
                let resp = table_util::cell_drag_value(
                    ui,
                    true,
                    egui::DragValue::new(&mut kd_kn)
                        .speed(1.0)
                        .range(0.0..=1.0e9),
                );
                if resp.changed() {
                    props.kd = to_internal::stiffness_kn_per_mm(kd_kn);
                    pending_props.push((elem_id, props));
                }
            });
            row.col(|ui| {
                let mut c0_kn = viscous_c0_kn(props.c0);
                let resp = table_util::cell_drag_value(
                    ui,
                    is_maxwell,
                    egui::DragValue::new(&mut c0_kn)
                        .speed(0.1)
                        .range(0.0..=1.0e9),
                );
                if resp.changed() {
                    props.c0 = to_internal::viscous_c0_kn(c0_kn);
                    pending_props.push((elem_id, props));
                }
            });
            row.col(|ui| {
                let resp = table_util::cell_drag_value(
                    ui,
                    is_maxwell,
                    egui::DragValue::new(&mut props.alpha)
                        .speed(0.01)
                        .range(0.05..=2.0),
                );
                if resp.changed() {
                    pending_props.push((elem_id, props));
                }
            });
            row.col(|ui| {
                let mut qy_kn = force_kn(props.qy);
                let resp = table_util::cell_drag_value(
                    ui,
                    !is_maxwell,
                    egui::DragValue::new(&mut qy_kn)
                        .speed(1.0)
                        .range(0.0..=1.0e9),
                );
                if resp.changed() {
                    props.qy = to_internal::force_kn(qy_kn);
                    pending_props.push((elem_id, props));
                }
            });
            row.col(|ui| {
                let resp = table_util::cell_drag_value(
                    ui,
                    !is_maxwell,
                    egui::DragValue::new(&mut props.k2_ratio)
                        .speed(0.005)
                        .range(0.0..=0.99),
                );
                if resp.changed() {
                    pending_props.push((elem_id, props));
                }
            });
            row.col(|ui| {
                if table_util::delete_cell(ui, "制振ダンパーを削除", None) {
                    pending_del = Some(elem_id);
                }
            });
        },
    );

    for (elem_id, props) in pending_props {
        app.apply_model_edit(Box::new(SetDamperProps {
            elem: elem_id,
            props: Some(props),
        }));
    }
    if let Some(elem_id) = pending_del {
        if app.apply_model_edit(Box::new(DeleteMember { id: elem_id })) {
            app.clear_geometry_selection();
        }
    }
}

pub(crate) fn delete_frame_member(app: &mut App, id: ElemId) -> bool {
    app.apply_model_edit(Box::new(DeleteMember { id }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn text_center(shape: &egui::Shape, label: &str) -> Option<egui::Pos2> {
        match shape {
            egui::Shape::Text(t) if t.galley.text() == label => Some(t.pos + t.galley.size() * 0.5),
            egui::Shape::Vec(parts) => parts.iter().find_map(|part| text_center(part, label)),
            _ => None,
        }
    }

    fn draw(ctx: &egui::Context, app: &mut App, events: Vec<egui::Event>) -> egui::FullOutput {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(3200.0, 1000.0),
                )),
                events,
                ..Default::default()
            },
            |ui| members_table(ui, app),
        )
    }

    fn click_table_label(ctx: &egui::Context, app: &mut App, label: &str, in_menu: bool) {
        let output = draw(ctx, app, vec![]);
        let mut positions = output
            .shapes
            .iter()
            .filter_map(|shape| text_center(&shape.shape, label));
        let pos = if in_menu {
            positions.next_back()
        } else {
            positions.next()
        }
        .unwrap_or_else(|| panic!("部材表の表示なし: {label}"));
        for pressed in [true, false] {
            draw(
                ctx,
                app,
                vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
    }

    #[test]
    fn member_end_sections_部材表のメニューから両端と片端を変更し解除する() {
        let ctx = egui::Context::default();
        let mut model = crate::sample::portal_frame();
        let mut end = model.sections[0].clone();
        end.id = SectionId(2);
        end.name = "柱端部".into();
        model.sections.push(end);
        let mut app = App::default();
        assert!(app.load_model(model));
        for (current, action, expected) in [
            ("全長共通", "両端", [Some(SectionId(2)); 2]),
            ("両端共通 S2", "i端", [None, Some(SectionId(2))]),
            ("i 中央 / j S2", "全長共通", [None; 2]),
        ] {
            click_table_label(&ctx, &mut app, current, false);
            click_table_label(
                &ctx,
                &mut app,
                action,
                action == "両端" || action == "全長共通",
            );
            assert_eq!(
                app.session.core.model.member_end_sections(ElemId(0)),
                expected
            );
        }
    }

    #[test]
    fn rc_beam_reference_table_excludes_only_elastic_wall_girders_before_preparation() {
        let mut model = crate::app::rc_wall_side_column_tests::fixture::input_model();
        let reference =
            sepika_app::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce;
        model.set_member_rc_beam_reference(ElemId(2), Some(reference));
        model.elements[3].force_regime = ForceRegime::ByRole;
        let mut app = App::default();
        let ctx = egui::Context::default();
        for wall in [true, false] {
            if !wall {
                model.wall_plates.clear();
                model.wall_regions.clear();
            }
            assert!(app.load_model(model.clone()));
            let output = draw(&ctx, &mut app, vec![]);
            let count = |label| {
                output
                    .shapes
                    .iter()
                    .filter(|shape| text_center(&shape.shape, label).is_some())
                    .count()
            };
            assert_eq!(count("対象外（壁上下の剛梁）"), if wall { 2 } else { 0 });
            assert_eq!(count("逆対称・同一半部材（軸力なし）"), usize::from(!wall));
            assert_eq!(count("材端別（軸力なし）"), usize::from(!wall));
            assert_eq!(
                app.session.core.model.member_rc_beam_reference(ElemId(2)),
                Some(reference)
            );
        }
    }

    #[test]
    fn rc_beam_long_shear_cracking_is_a_saved_member_edit() {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::{FrameSectionUse, MaterialCategory, PanelZoneMode};
        use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, SectionShape};

        let ctx = egui::Context::default();
        let mut model = crate::sample::portal_frame();
        model.panel_zone = PanelZoneMode::None;
        let mut concrete = model.materials[0].clone();
        concrete.id = MaterialId(1);
        concrete.category = MaterialCategory::Concrete;
        concrete.name = "Fc24".into();
        concrete.fc = Some(24.0);
        concrete.fy = None;
        concrete.young = 23_000.0;
        model.materials.push(concrete);
        let section = SectionShape::RcBeamRect {
            b: 400.0,
            d: 700.0,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(25.0),
                top: vec![3],
                bottom: vec![3],
                cover: 50.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 150.0,
                    legs: 2,
                },
            },
        };
        model.sections[1] = section.to_section(SectionId(1), "G1".into());
        model.sections[1].frame_use = Some(FrameSectionUse::Girder);
        model.sections[1].material = Some(MaterialId(1));
        let mut app = App::default();
        assert!(
            app.load_model(model),
            "{:?}",
            app.session.core.scoped.last_error
        );
        let beam = ElemId(2);
        assert!(!app
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(beam));
        app.session.core.scoped.staleness.design_stale = false;
        let output = draw(&ctx, &mut app, vec![]);
        let pos = output
            .shapes
            .iter()
            .find_map(|shape| text_center(&shape.shape, "許容"))
            .unwrap();
        for pressed in [true, false] {
            draw(
                &ctx,
                &mut app,
                vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
        assert!(app
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(beam));
        assert!(app.session.core.scoped.staleness.design_stale);
        app.undo_action();
        assert!(!app
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(beam));
        app.redo_action();
        assert!(app
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(beam));

        let path = std::env::temp_dir().join(format!(
            "sepika-rc-beam-cracking-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.save_project_to(path.clone());
        assert!(app.session.core.scoped.last_error.is_none());
        let mut reopened = App::default();
        reopened.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(reopened
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(beam));

        assert!(delete_frame_member(&mut reopened, ElemId(0)));
        let remapped = ElemId(1);
        assert!(reopened
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(remapped));
        assert!(!reopened
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(beam));
        assert!(delete_frame_member(&mut reopened, remapped));
        assert!(reopened
            .session
            .core
            .model
            .rc_beam_long_shear_cracking
            .is_empty());
        reopened.undo_action();
        assert!(reopened
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(remapped));
        reopened.undo_action();
        assert!(reopened
            .session
            .core
            .model
            .rc_beam_allows_long_shear_cracking(beam));
    }

    #[test]
    fn table_method_edit_and_undo_redo_invalidate_results_and_prepared_labels() {
        let ctx = egui::Context::default();
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        assert!(app.load_model(model));
        app.session.core.analysis_cfg.push_apply_long_term = false;
        app.session.core.analysis_cfg.push_steps = 2;
        let id = ElemId(0);
        let label = |app: &App, kind| {
            auto_hysteresis_label(
                app.session.core.model.element(id).unwrap(),
                &app.session.core.model,
                kind,
                app.prepared_frame_analysis().ok(),
            )
        };
        let incremental = AnalysisKind::Incremental;
        let history = AnalysisKind::TimeHistory;
        assert_eq!(
            app.session.core.model.element(id).unwrap().force_regime,
            ForceRegime::ByRole
        );
        app.run_preparation();
        assert_eq!(label(&app, incremental), "自動");
        assert_eq!(label(&app, history), "自動");
        app.run_pushover();
        assert!(
            app.displayed_pushover().is_some(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        assert!(!app.session.core.scoped.staleness.results_stale);

        let adopted = app
            .prepared_frame_analysis()
            .unwrap()
            .decision(id, Some(incremental))
            .unwrap()
            .as_ref()
            .unwrap();
        assert_eq!(adopted.method, FrameAnalysisMethod::Fiber);
        click_table_label(&ctx, &mut app, "ファイバー", false);
        click_table_label(&ctx, &mut app, "材端集中ばね", true);
        assert!(app.prepared_frame_analysis().is_err());
        assert_eq!(
            app.session.core.model.element(id).unwrap().force_regime,
            ForceRegime::ConcentratedSpring
        );
        assert!(app.session.core.scoped.staleness.results_stale);
        app.undo_action();
        assert_eq!(
            app.session.core.model.element(id).unwrap().force_regime,
            ForceRegime::ByRole
        );
        assert!(app.prepared_frame_analysis().is_err());
        app.redo_action();
        assert_eq!(
            app.session.core.model.element(id).unwrap().force_regime,
            ForceRegime::ConcentratedSpring
        );
        assert!(app.prepared_frame_analysis().is_err());
        app.run_preparation();
        assert_eq!(label(&app, incremental), STEEL_NM_END_SPRING_LABEL);
        assert_eq!(label(&app, history), STEEL_NM_END_SPRING_LABEL);

        click_table_label(&ctx, &mut app, "材端集中ばね", false);
        click_table_label(&ctx, &mut app, "ファイバー", true);
        assert_eq!(
            app.session.core.model.element(id).unwrap().force_regime,
            ForceRegime::Fiber
        );
    }

    #[test]
    fn steel_end_spring_table_keeps_both_coupled_after_reopening() {
        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        let girder = ElemId(2);
        model.elements[2].force_regime = ForceRegime::ConcentratedSpring;
        model.set_member_hysteresis(girder, HysteresisModel::OriginOriented);
        let mut app = App::default();
        assert!(app.load_model(model));
        app.run_preparation();

        let ctx = egui::Context::default();
        let visible = |app: &mut App, label| {
            draw(&ctx, app, vec![])
                .shapes
                .iter()
                .any(|shape| text_center(&shape.shape, label).is_some())
        };
        assert!(visible(&mut app, STEEL_NM_END_SPRING_LABEL));
        click_table_label(&ctx, &mut app, STEEL_NM_END_SPRING_LABEL, false);
        assert!(!visible(&mut app, "座屈考慮型"));
        assert!(!app.apply_model_edit(Box::new(SetMemberHysteresis {
            elem: girder,
            rule: HysteresisModel::SteelBuckling,
        })));
        assert!(!app.apply_model_edit(Box::new(SetMemberHysteresisTh {
            elem: girder,
            rule_th: Some(HysteresisModel::SteelBuckling)
        })));
        let path = std::env::temp_dir().join(format!(
            "sepika-steel-end-spring-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.save_project_to(path.clone());
        assert!(app.session.core.scoped.last_error.is_none());
        let mut reopened = App::default();
        reopened.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            reopened.session.core.model.member_hysteresis_th_raw(girder),
            None
        );
        reopened.run_preparation();
        assert!(visible(&mut reopened, STEEL_NM_END_SPRING_LABEL));
        let cells = draw(&ctx, &mut reopened, vec![])
            .shapes
            .into_iter()
            .filter(|shape| text_center(&shape.shape, STEEL_NM_END_SPRING_LABEL).is_some())
            .count();
        assert!(cells >= 2);
    }

    #[test]
    fn rc_fiber_table_shows_incremental_auto_even_with_a_time_history_setting() {
        let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
        model.elements.pop();
        let column = ElemId(0);
        for id in [ElemId(1), ElemId(2), ElemId(3)] {
            model.set_member_hysteresis(id, HysteresisModel::Retrograde);
        }
        let mut app = App::default();
        assert!(app.load_model(model));
        let ctx = egui::Context::default();
        for (rule_th, expected) in [
            (HysteresisModel::Auto, "自動（原点指向型）"),
            (HysteresisModel::OriginOriented, "原点指向型"),
        ] {
            assert!(app.apply_model_edit(Box::new(SetMemberHysteresisTh {
                elem: column,
                rule_th: Some(rule_th),
            })));
            assert_eq!(
                app.session.core.model.member_hysteresis(column),
                Some(HysteresisModel::Auto)
            );
            app.run_preparation();
            let displayed = draw(&ctx, &mut app, vec![]);
            for label in ["自動（逆行型）", expected] {
                assert!(
                    displayed
                        .shapes
                        .iter()
                        .any(|shape| text_center(&shape.shape, label).is_some()),
                    "部材表の表示なし: {label}"
                );
            }
        }
    }

    fn def(name: &str) -> DamperDef {
        DamperDef {
            name: name.to_string(),
            props: DamperProps::default(),
        }
    }

    #[test]
    fn test_resolve_damper_def_selection_unchanged_when_still_valid() {
        let defs = vec![def("A"), def("B")];
        let got = resolve_damper_def_selection(&defs, Some((1, "B".to_string())));
        assert_eq!(got, Some((1, "B".to_string())));
    }

    #[test]
    fn test_resolve_damper_def_selection_follows_by_name_after_earlier_delete() {
        let defs = vec![def("B")];
        let got = resolve_damper_def_selection(&defs, Some((1, "B".to_string())));
        assert_eq!(got, Some((0, "B".to_string())));
    }

    #[test]
    fn test_resolve_damper_def_selection_clears_when_deleted() {
        let defs = vec![def("A")];
        let got = resolve_damper_def_selection(&defs, Some((1, "B".to_string())));
        assert_eq!(got, None);
    }

    #[test]
    fn test_resolve_damper_def_selection_none_stays_none() {
        let defs = vec![def("A")];
        assert_eq!(resolve_damper_def_selection(&defs, None), None);
    }

    #[test]
    fn members_table_view_includes_generated_walls() {
        use sepika_core::dof::Dof6Mask;
        use sepika_core::ids::{NodeId, SectionId, WallPlateId, WallRegionId};
        use sepika_core::model::{ElementKind, Model, Node, Section, WallPlate, WallRegion};

        fn node(id: u32, x: f64, y: f64, z: f64) -> Node {
            Node {
                id: NodeId(id),
                coord: [x, y, z],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            }
        }

        let mut model = Model::default();
        for (id, (x, y, z)) in [
            (0, (0.0, 0.0, 0.0)),
            (1, (4000.0, 0.0, 0.0)),
            (2, (4000.0, 0.0, 3000.0)),
            (3, (0.0, 0.0, 3000.0)),
        ] {
            model.nodes.push(node(id, x, y, z));
        }
        model.sections.push(Section {
            id: SectionId(0),
            name: "壁 t150".into(),
            frame_use: None,
            area: 150.0 * 3000.0,
            iy: 1.0,
            iz: 1.0,
            j: 1.0,
            depth: 3000.0,
            width: 150.0,
            as_y: 1.0,
            as_z: 1.0,
            floor: None,
            panel_thickness: None,
            thickness: Some(150.0),
            shape: None,
            material: None,
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        });
        model.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: None,
                self_weight_shares: Vec::new(),
                id: WallPlateId(0),
                section: Some(SectionId(0)),
                opening_weight: 0.0,
                openings: Vec::new(),
                loads: vec![],
                slit: Default::default(),
            },
        );
        model.wall_regions.push(WallRegion {
            id: WallRegionId(0),
            name: String::new(),
            boundary: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            wall_plate_ids: vec![WallPlateId(0)],
            posts: Vec::new(),
        });

        let base = model.elements.len();
        let (view, wall_index) = with_wall_index(&model);
        assert_eq!(view.elements.len(), base + 1);
        assert!(
            view.elements.iter().any(|e| e.kind == ElementKind::Wall),
            "生成壁が部材表ビューに含まれる"
        );
        let wall = view
            .elements
            .iter()
            .find(|e| e.kind == ElementKind::Wall)
            .expect("wall");
        assert_eq!(
            wall_index.as_ref().and_then(|i| i.plate_of(wall.id)),
            Some(WallPlateId(0))
        );
    }

    #[test]
    fn members_table_view_borrows_without_wall_plates() {
        let model = Model::default();
        let (view, wall_index) = with_wall_index(&model);
        assert!(matches!(view, std::borrow::Cow::Borrowed(_)));
        assert!(wall_index.is_none());
    }

    #[test]
    fn generated_wall_hysteresis_is_not_editable() {
        assert!(!member_hysteresis_editable(true, ElementKind::Wall));
        assert!(member_hysteresis_editable(false, ElementKind::Beam));
        assert!(member_hysteresis_editable(false, ElementKind::Wall));
        assert!(!member_hysteresis_editable(false, ElementKind::Damper));
    }
}
