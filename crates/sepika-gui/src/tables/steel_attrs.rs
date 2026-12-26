//! S 造部材の断面検定用属性を編集する UI。
//! 対象は柱・大梁・ブレース。
//! 編集は `sepika_app::edit::{SetSteelDesignAttr, RemoveSteelDesignAttr}` 経由
//! （undo 対応）。空（すべて既定値）を適用した場合は削除として扱う
//! （[`SteelDesignAttr::is_empty`]）。

use crate::app::App;
use sepika_app::design::{is_steel_girder, is_symmetric_h_column};
use sepika_app::edit::{RemoveSteelDesignAttr, SetSteelDesignAttr};
use sepika_app::ids::ElemId;
use sepika_app::model::{ColumnEndSupports, ElementKind, SteelDesignAttr};

/// S造検定属性フォームのドラフト状態（GUI 専用）。
/// 対象部材を選択すると `synced_for` の部材の現在値でバッファを初期化し、
/// 「適用」で `SetSteelDesignAttr`（空なら `RemoveSteelDesignAttr`）を発行する。
#[derive(Clone, Debug, Default)]
pub struct SteelAttrDraft {
    /// 編集対象の部材要素。
    pub elem: Option<ElemId>,
    /// バッファを初期化した対象（`elem` と異なれば model 値で再同期する）。
    pub synced_for: Option<ElemId>,
    /// 横座屈長さ lb 直接入力・始端 `[mm]` の入力バッファ（空欄=自動）。
    pub lb_start: String,
    /// 横座屈長さ lb 直接入力・中央 `[mm]` の入力バッファ（空欄=自動）。
    pub lb_mid: String,
    /// 横座屈長さ lb 直接入力・終端 `[mm]` の入力バッファ（空欄=自動）。
    pub lb_end: String,
    /// 等間隔横補剛の本数の入力バッファ（空欄=なし）。
    pub lateral_brace_count: String,
    pub column_lateral_buckling_end_supports: Option<ColumnEndSupports>,
    /// 強軸まわり座屈長さ lk_y の直接入力 `[mm]`（空欄は未指定）。
    pub lk_y_direct: String,
    /// 弱軸まわり座屈長さ lk_z の直接入力 `[mm]`（空欄は未指定）。
    pub lk_z_direct: String,
    pub shear_areas_mm2: [String; 2],
}

impl SteelAttrDraft {
    /// モデルの鋼材設計属性から入力バッファを埋め、同期済みの対象を `attr.elem` にする。
    ///
    /// 表の「編集」ボタンと、対象部材が切り替わったときの再同期の 2 か所から呼ぶ。
    /// バッファは全項目を上書きする（前の対象の値が残ると、編集していない項目まで
    /// 別部材の値で保存されてしまう）。
    ///
    /// 座屈長さ lb/lk_y/lk_z は元の値を復元できる桁を保持する。未設定の長さは空欄にする。
    fn sync_from(&mut self, attr: &SteelDesignAttr) {
        self.elem = Some(attr.elem);
        self.synced_for = Some(attr.elem);
        let (lb_s, lb_m, lb_e) = attr
            .lb_direct
            .map(|(s, m, e)| (s.to_string(), m.to_string(), e.to_string()))
            .unwrap_or_default();
        self.lb_start = lb_s;
        self.lb_mid = lb_m;
        self.lb_end = lb_e;
        self.lateral_brace_count = attr
            .lateral_brace_count
            .map(|n| n.to_string())
            .unwrap_or_default();
        self.column_lateral_buckling_end_supports =
            attr.column_lateral_buckling_end_supports.clone();
        self.lk_y_direct = attr.lk_y_direct.map(|v| v.to_string()).unwrap_or_default();
        self.shear_areas_mm2 = attr
            .shear_areas_mm2
            .map(|v| v.map(|x| x.to_string()).unwrap_or_default());
        self.lk_z_direct = attr.lk_z_direct.map(|v| v.to_string()).unwrap_or_default();
    }
}

/// 横座屈長さ lb 直接入力（始端/中央/終端）をパースする。3 欄すべて空欄なら
/// `None`（自動）、いずれか 1 つでも入力があれば 3 欄とも数値必須とする
/// （egui 非依存の純関数）。
fn parse_lb_direct(start: &str, mid: &str, end: &str) -> Result<Option<(f64, f64, f64)>, String> {
    let (s, m, e) = (start.trim(), mid.trim(), end.trim());
    if s.is_empty() && m.is_empty() && e.is_empty() {
        return Ok(None);
    }
    if s.is_empty() || m.is_empty() || e.is_empty() {
        return Err(
            "横座屈長さ lb の直接入力は始端/中央/終端をすべて入力してください\
             （すべて空欄なら自動）"
                .to_string(),
        );
    }
    let parse_one = |v: &str, label: &str| -> Result<f64, String> {
        v.parse()
            .map_err(|_| format!("不正な{label}側 lb「{v}」: 数値ではありません"))
    };
    Ok(Some((
        parse_one(s, "始端")?,
        parse_one(m, "中央")?,
        parse_one(e, "終端")?,
    )))
}

/// 等間隔横補剛本数をパースする。空欄は `None`（補剛なし）とする
/// （egui 非依存の純関数）。
fn parse_brace_count(s: &str) -> Result<Option<u32>, String> {
    let s = s.trim();
    if s.is_empty() {
        return Ok(None);
    }
    let n: u32 = s
        .parse()
        .map_err(|_| format!("不正な横補剛本数「{s}」: 0以上の整数を入力してください"))?;
    Ok(Some(n))
}

/// 座屈長さ lk_y/lk_z の直接入力をパースする。空欄は `None`（未指定）、
/// 入力があれば有限な正値を要求する。
fn parse_positive_input(s: &str, label: &str) -> Result<Option<f64>, String> {
    let s = s.trim();
    if s.is_empty() {
        return Ok(None);
    }
    let v: f64 = s
        .parse()
        .map_err(|_| format!("不正な{label}「{s}」: 数値ではありません"))?;
    if !v.is_finite() || v <= 0.0 {
        return Err(format!(
            "{label}は有限な正の値で入力してください（空欄=未指定）"
        ));
    }
    Ok(Some(v))
}

/// 横座屈長さ lb 直接入力の表示文字列。
fn lb_direct_desc(v: Option<(f64, f64, f64)>) -> String {
    match v {
        Some((s, m, e)) => format!("{s}/{m}/{e}"),
        None => "自動".to_string(),
    }
}

/// 座屈長さ lk_y/lk_z 直接入力の表示文字列。
fn opt_len_desc(v: Option<f64>) -> String {
    match v {
        Some(x) => x.to_string(),
        None => "未指定".to_string(),
    }
}

/// 等間隔横補剛本数の表示文字列。
fn opt_count_desc(v: Option<u32>) -> String {
    match v {
        Some(n) => n.to_string(),
        None => "なし".to_string(),
    }
}

const STEEL_BUCKLING_GUIDANCE: &str =
    "S部材の座屈長さは軸ごとに直接入力を優先します。空欄は柱では支持条件・接続架構から自動算定（算定不能時は直接指定）、梁・ブレースでは節点間距離です。";

pub fn steel_attrs_table(ui: &mut egui::Ui, app: &mut App) {
    ui.label("鋼大梁の横補剛位置は、小梁一覧で採用した取付きと大梁の実材軸端から決まります。");
    ui.label(STEEL_BUCKLING_GUIDANCE);
    ui.separator();

    let model = &app.session.state().model;
    let target_elems: Vec<ElemId> = model
        .elements
        .iter()
        .filter(|e| matches!(e.kind, ElementKind::Beam | ElementKind::Brace))
        .map(|e| e.id)
        .collect();

    if target_elems.is_empty() {
        ui.label("対象となる部材(柱・梁・ブレース)がありません。");
        return;
    }

    let mut pending_remove: Option<ElemId> = None;
    let mut pending_edit: Option<SteelDesignAttr> = None;
    if app.session.state().model.steel_design_attrs.is_empty() {
        ui.label("設定済みのS造検定属性はありません。");
    } else {
        for attr in &app.session.state().model.steel_design_attrs {
            ui.horizontal(|ui| {
                ui.label(format!(
                    "部材#{}: lk_y={} lk_z={}",
                    attr.elem.0,
                    opt_len_desc(attr.lk_y_direct),
                    opt_len_desc(attr.lk_z_direct),
                ));
                if app
                    .session
                    .state()
                    .model
                    .element(attr.elem)
                    .is_some_and(|elem| !is_steel_girder(&app.session.state().model, elem))
                {
                    ui.label(format!(
                        "lb={} / 横補剛n={}",
                        lb_direct_desc(attr.lb_direct),
                        opt_count_desc(attr.lateral_brace_count),
                    ));
                }
                for (axis, area) in ["y", "z"].into_iter().zip(attr.shear_areas_mm2) {
                    if let Some(area) = area {
                        ui.label(format!("検定用A{axis}={area} mm²"));
                    }
                }
                if attr.column_lateral_buckling_end_supports.is_some() {
                    ui.label("柱の両実材端支持の確認記録あり");
                }
                if ui
                    .button("✏")
                    .on_hover_text("フォームへ読み込んで編集")
                    .clicked()
                {
                    pending_edit = Some(attr.clone());
                }
                if ui
                    .button("🗑")
                    .on_hover_text("このS造検定属性を削除")
                    .clicked()
                {
                    pending_remove = Some(attr.elem);
                }
            });
        }
    }
    if let Some(attr) = pending_edit {
        app.ui.scoped.steel_attr_draft.sync_from(&attr);
    }
    if let Some(elem) = pending_remove {
        app.apply_model_edit(Box::new(RemoveSteelDesignAttr { elem }));
    }

    ui.separator();
    ui.strong("S造検定属性を設定");

    ui.horizontal(|ui| {
        ui.label("対象部材:");
        let text = app
            .ui
            .scoped
            .steel_attr_draft
            .elem
            .map(|e| format!("部材#{}", e.0))
            .unwrap_or_else(|| "―".to_string());
        egui::ComboBox::from_id_salt("steel_attr_elem")
            .selected_text(text)
            .show_ui(ui, |ui| {
                for &eid in &target_elems {
                    if ui
                        .selectable_label(
                            app.ui.scoped.steel_attr_draft.elem == Some(eid),
                            format!("部材#{}", eid.0),
                        )
                        .clicked()
                    {
                        app.ui.scoped.steel_attr_draft.elem = Some(eid);
                    }
                }
            });
    });
    if app.ui.scoped.steel_attr_draft.elem != app.ui.scoped.steel_attr_draft.synced_for {
        if let Some(eid) = app.ui.scoped.steel_attr_draft.elem {
            let existing = app
                .session
                .state()
                .model
                .steel_design_attrs
                .iter()
                .find(|a| a.elem == eid)
                .cloned();
            let attr = existing.unwrap_or(SteelDesignAttr {
                elem: eid,
                lb_direct: None,
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                shear_areas_mm2: [None; 2],
            });
            app.ui.scoped.steel_attr_draft.sync_from(&attr);
        }
    }

    let uses_geometry_bracing = app
        .ui
        .scoped
        .steel_attr_draft
        .elem
        .and_then(|id| app.session.state().model.element(id))
        .is_some_and(|elem| is_steel_girder(&app.session.state().model, elem));
    if !uses_geometry_bracing {
        ui.horizontal(|ui| {
            ui.label("横座屈長さ lb 直接入力[mm] 始端:");
            ui.add(
                egui::TextEdit::singleline(&mut app.ui.scoped.steel_attr_draft.lb_start)
                    .desired_width(70.0),
            );
            ui.label("中央:");
            ui.add(
                egui::TextEdit::singleline(&mut app.ui.scoped.steel_attr_draft.lb_mid)
                    .desired_width(70.0),
            );
            ui.label("終端:");
            ui.add(
                egui::TextEdit::singleline(&mut app.ui.scoped.steel_attr_draft.lb_end)
                    .desired_width(70.0),
            );
        })
        .response
        .on_hover_text("対象部材で確認した横座屈長さ。3欄すべて空欄の場合は指定しません。");

        ui.horizontal(|ui| {
            ui.label("等間隔横補剛本数:");
            ui.add(
                egui::TextEdit::singleline(&mut app.ui.scoped.steel_attr_draft.lateral_brace_count)
                    .desired_width(50.0),
            )
            .on_hover_text("柱では中間横補剛の有無を記録します。本数から支持点は決まりません。");
        });
    }

    let model = &app.session.state().model;
    if let Some(elem) = app
        .ui
        .scoped
        .steel_attr_draft
        .elem
        .and_then(|id| model.element(id))
        .filter(|elem| is_symmetric_h_column(model, elem))
    {
        let current = model.column_end_supports(elem);
        let recorded = &mut app
            .ui
            .scoped
            .steel_attr_draft
            .column_lateral_buckling_end_supports;
        let mut confirmed = current.is_some() && *recorded == current;
        if ui
            .add_enabled(
                current.is_some(),
                egui::Checkbox::new(
                    &mut confirmed,
                    "柱の両実材端で横移動・ねじれを拘束し、中間横補剛なし",
                ),
            )
            .on_hover_text(
                "検定する荷重状態で圧縮側になる各フランジについて、両実材端で有効な拘束が成立することを確認してください。",
            )
            .changed()
        {
            *recorded = current.filter(|_| confirmed);
        }
        if recorded.is_some() && !confirmed {
            ui.label("確認時から実材端の条件が変わりました。現在の条件を再確認してください。");
        }
    }

    ui.horizontal(|ui| {
        ui.label("座屈長さ lk_y(強軸)直接入力[mm]:");
        ui.add(
            egui::TextEdit::singleline(&mut app.ui.scoped.steel_attr_draft.lk_y_direct)
                .id(egui::Id::new("steel_attr_lk_y"))
                .desired_width(80.0),
        );
        ui.label("lk_z(弱軸)直接入力[mm]:");
        ui.add(
            egui::TextEdit::singleline(&mut app.ui.scoped.steel_attr_draft.lk_z_direct)
                .id(egui::Id::new("steel_attr_lk_z"))
                .desired_width(80.0),
        );
    })
    .response
    .on_hover_text(STEEL_BUCKLING_GUIDANCE);

    let areas = &mut app.ui.scoped.steel_attr_draft.shear_areas_mm2;
    ui.horizontal(|ui| {
        ui.label("一般断面の検定用せん断面積 [mm²]");
        for (axis, area) in ["Ay", "Az"].into_iter().zip(areas.iter_mut()) {
            ui.label(axis);
            ui.add(egui::TextEdit::singleline(area).desired_width(78.0));
        }
    });
    ui.small(
        "一般断面の局所y・z方向に適用します。空欄は断面表の剛性用Asz・Asyをそれぞれ使用します。",
    );
    let parsed_ay = parse_positive_input(&areas[0], "Ay");
    let parsed_az = parse_positive_input(&areas[1], "Az");
    let (parsed_lb, parsed_brace_count) = if uses_geometry_bracing {
        (Ok(None), Ok(None))
    } else {
        let draft = &app.ui.scoped.steel_attr_draft;
        (
            parse_lb_direct(&draft.lb_start, &draft.lb_mid, &draft.lb_end),
            parse_brace_count(&draft.lateral_brace_count),
        )
    };
    let parsed_lk_y = parse_positive_input(&app.ui.scoped.steel_attr_draft.lk_y_direct, "lk_y");
    let parsed_lk_z = parse_positive_input(&app.ui.scoped.steel_attr_draft.lk_z_direct, "lk_z");

    for (label, r) in [
        ("lb", parsed_lb.as_ref().err()),
        ("横補剛本数", parsed_brace_count.as_ref().err()),
        ("lk_y", parsed_lk_y.as_ref().err()),
        ("lk_z", parsed_lk_z.as_ref().err()),
        ("Ay", parsed_ay.as_ref().err()),
        ("Az", parsed_az.as_ref().err()),
    ] {
        if let Some(e) = r {
            ui.colored_label(crate::theme::ERROR_RED, format!("{label}の入力エラー: {e}"));
        }
    }

    let can_apply = app.ui.scoped.steel_attr_draft.elem.is_some()
        && parsed_lb.is_ok()
        && parsed_brace_count.is_ok()
        && parsed_lk_y.is_ok()
        && parsed_lk_z.is_ok()
        && parsed_ay.is_ok()
        && parsed_az.is_ok();
    ui.horizontal(|ui| {
        if ui
            .add_enabled(can_apply, egui::Button::new("✔ 適用"))
            .on_hover_text(
                "選択した部材にS造検定属性を設定します(すべて既定値の場合は削除します。undo可)",
            )
            .clicked()
        {
            if let (
                Some(elem),
                Ok(lb_direct),
                Ok(lateral_brace_count),
                Ok(lk_y_direct),
                Ok(lk_z_direct),
                Ok(ay),
                Ok(az),
            ) = (
                app.ui.scoped.steel_attr_draft.elem,
                parsed_lb,
                parsed_brace_count,
                parsed_lk_y,
                parsed_lk_z,
                parsed_ay,
                parsed_az,
            ) {
                let attr = SteelDesignAttr {
                    elem,
                    lb_direct,
                    lateral_brace_count,
                    column_lateral_buckling_end_supports: app
                        .ui
                        .scoped
                        .steel_attr_draft
                        .column_lateral_buckling_end_supports
                        .clone(),
                    lk_y_direct,
                    lk_z_direct,
                    shear_areas_mm2: [ay, az],
                };
                if attr.is_empty() {
                    app.apply_model_edit(Box::new(RemoveSteelDesignAttr { elem }));
                } else {
                    app.apply_model_edit(Box::new(SetSteelDesignAttr { attr }));
                }
            }
        }
        if app.ui.scoped.steel_attr_draft.elem.is_some()
            && ui
                .button("🗑 この部材のS造検定属性を削除")
                .on_hover_text("選択した部材のS造検定属性を削除します(undo可)")
                .clicked()
        {
            if let Some(elem) = app.ui.scoped.steel_attr_draft.elem {
                app.apply_model_edit(Box::new(RemoveSteelDesignAttr { elem }));
            }
        }
    });
}
#[cfg(test)]
mod tests {
    use super::*;

    fn draw(ctx: &egui::Context, app: &mut App, events: Vec<egui::Event>) -> egui::FullOutput {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1800.0, 900.0),
                )),
                events,
                ..Default::default()
            },
            |ui| steel_attrs_table(ui, app),
        )
    }

    fn click(ctx: &egui::Context, app: &mut App, pos: egui::Pos2) {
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

    fn click_text(ctx: &egui::Context, app: &mut App, label: &str) {
        let output = draw(ctx, app, vec![]);
        let pos = output
            .shapes
            .iter()
            .rev()
            .find_map(|s| match &s.shape {
                egui::Shape::Text(text) if text.galley.text() == label => {
                    Some(text.visual_bounding_rect().center())
                }
                _ => None,
            })
            .unwrap_or_else(|| panic!("表示なし: {label}"));
        click(ctx, app, pos);
    }

    fn type_field(ctx: &egui::Context, app: &mut App, id: &'static str, text: &str) {
        draw(ctx, app, vec![]);
        click(
            ctx,
            app,
            ctx.read_response(egui::Id::new(id)).unwrap().rect.center(),
        );
        draw(
            ctx,
            app,
            vec![
                egui::Event::Key {
                    key: egui::Key::A,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers {
                        ctrl: true,
                        command: true,
                        ..Default::default()
                    },
                },
                egui::Event::Text(text.into()),
            ],
        );
    }

    #[test]
    fn general_h_column_support_confirmation_is_saved_and_invalidates_prior_design() {
        const CONFIRM: &str = "柱の両実材端で横移動・ねじれを拘束し、中間横補剛なし";
        let kind = ElementKind::Beam;
        let mut model = crate::sample::portal_frame();
        model.elements[0].kind = kind;
        let mut app = App::default();
        assert!(app.load_model(model));
        app.session.core.scoped.results = Some(crate::app::ResultsBundle::default());
        app.session.certify_design_fixture();
        assert!(app.current_design_results().is_some());

        let ctx = egui::Context::default();
        click_text(&ctx, &mut app, "―");
        click_text(&ctx, &mut app, "部材#0");
        click_text(&ctx, &mut app, CONFIRM);
        click_text(&ctx, &mut app, "✔ 適用");
        let [attr] = app.session.core.model.steel_design_attrs.as_slice() else {
            panic!("{:?}", app.session.core.model.steel_design_attrs);
        };
        assert!(attr.column_lateral_buckling_end_supports.is_some());
        assert!(app.session.core.scoped.staleness.design_stale);
        assert!(app.current_design_results().is_none());

        let path =
            std::env::temp_dir().join(format!("sepika-column-lb-{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        assert!(app.session.core.scoped.last_error.is_none());
        let mut app = App::default();
        app.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(app.session.core.scoped.last_error.is_none());
        assert!(app.current_design_results().is_none());
        assert!(app.session.core.model.steel_design_attrs[0]
            .column_lateral_buckling_end_supports
            .is_some());

        let ctx = egui::Context::default();
        click_text(&ctx, &mut app, "✏");
        click_text(&ctx, &mut app, CONFIRM);
        click_text(&ctx, &mut app, "✔ 適用");
        assert!(app.session.core.model.steel_design_attrs.is_empty());
    }

    #[test]
    fn changing_column_end_conditions_requires_a_new_checkbox_action() {
        use sepika_core::model::SupportMemberId;
        use sepika_edit::SetMemberEndOffsets;

        const CONFIRM: &str = "柱の両実材端で横移動・ねじれを拘束し、中間横補剛なし";
        let mut model = crate::sample::portal_frame();
        let id = model.elements[0].id;
        model.elements[0].end_offsets_mm[1][2] = 500.0;
        let mut app = App::default();
        assert!(app.load_model(model));
        let ctx = egui::Context::default();
        click_text(&ctx, &mut app, "―");
        click_text(&ctx, &mut app, "部材#0");
        click_text(&ctx, &mut app, CONFIRM);
        click_text(&ctx, &mut app, "✔ 適用");

        let adopted_length = |app: &App| {
            let model = &app.session.core.model;
            sepika_design_jp::steel::column_lateral_buckling_length(
                model,
                &model.elements[0],
                model.steel_design_attrs.first(),
            )
        };
        let original = adopted_length(&app).unwrap();
        let offset_change = || {
            Box::new(SetMemberEndOffsets {
                member: SupportMemberId::Primary(id),
                value: [[0.0; 3]; 2],
            })
        };
        app.session
            .core
            .scoped
            .undo
            .run(&mut app.session.core.model, offset_change());
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert_eq!(adopted_length(&app), Ok(original));
        app.session
            .core
            .scoped
            .undo
            .redo(&mut app.session.core.model);
        assert!(adopted_length(&app)
            .unwrap_err()
            .contains("確認時から変わりました"));
        assert!(draw(&ctx, &mut app, vec![]).shapes.iter().any(|s| {
            matches!(&s.shape, egui::Shape::Text(text)
                if text.galley.text().contains("現在の条件を再確認"))
        }));

        click_text(&ctx, &mut app, "✔ 適用");
        assert!(adopted_length(&app).is_err());
        click_text(&ctx, &mut app, CONFIRM);
        click_text(&ctx, &mut app, "✔ 適用");
        assert_eq!(adopted_length(&app), Ok(original - 500.0));
    }

    #[test]
    fn test_parse_lb_direct_all_empty_is_none() {
        assert_eq!(parse_lb_direct("", "", "").unwrap(), None);
        assert_eq!(parse_lb_direct("  ", " ", "").unwrap(), None);
    }

    #[test]
    fn test_parse_lb_direct_all_filled() {
        assert_eq!(
            parse_lb_direct("1000", "2000", "3000").unwrap(),
            Some((1000.0, 2000.0, 3000.0))
        );
    }

    #[test]
    fn test_parse_lb_direct_partial_is_error() {
        assert!(parse_lb_direct("1000", "", "").is_err());
        assert!(parse_lb_direct("", "2000", "3000").is_err());
    }

    #[test]
    fn test_parse_lb_direct_rejects_non_numeric() {
        assert!(parse_lb_direct("abc", "2000", "3000").is_err());
    }

    #[test]
    fn changing_only_axial_buckling_preserves_other_lengths() {
        for (lb_direct, lb_label) in [
            (Some((0.4, 0.0, 0.04)), "0.4/0/0.04"),
            (Some((0.0, 0.4, 0.0)), "0/0.4/0"),
            (None, "自動"),
        ] {
            let mut model = crate::sample::portal_frame();
            let attr = SteelDesignAttr {
                elem: model.elements[0].id,
                lb_direct,
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                shear_areas_mm2: [Some(245.25), None],
            };
            model.steel_design_attrs = vec![attr.clone()];
            let mut app = App::default();
            assert!(app.load_model(model));
            let ctx = egui::Context::default();
            click_text(&ctx, &mut app, "✏");
            type_field(&ctx, &mut app, "steel_attr_lk_y", "1375.25");
            click_text(&ctx, &mut app, "✔ 適用");
            assert_eq!(
                app.session.core.model.steel_design_attrs,
                [SteelDesignAttr {
                    lk_y_direct: Some(1375.25),
                    ..attr
                }]
            );
            let expected_label = format!("lb={lb_label} /");
            assert!(
                draw(&ctx, &mut app, vec![]).shapes.iter().any(|s| {
                    matches!(&s.shape, egui::Shape::Text(text)
                    if text.galley.text().contains(&expected_label))
                }),
                "{expected_label}"
            );
        }
    }

    #[test]
    fn test_parse_brace_count_empty_is_none() {
        assert_eq!(parse_brace_count("").unwrap(), None);
    }

    #[test]
    fn test_parse_brace_count_valid() {
        assert_eq!(parse_brace_count("3").unwrap(), Some(3));
        assert_eq!(parse_brace_count("0").unwrap(), Some(0));
    }

    #[test]
    fn test_parse_brace_count_rejects_non_integer() {
        assert!(parse_brace_count("abc").is_err());
        assert!(parse_brace_count("-1").is_err());
        assert!(parse_brace_count("1.5").is_err());
    }

    #[test]
    fn test_parse_lk_direct_empty_is_none() {
        assert_eq!(parse_positive_input("", "lk_y").unwrap(), None);
    }

    #[test]
    fn test_parse_lk_direct_valid() {
        assert_eq!(parse_positive_input("3500", "lk_y").unwrap(), Some(3500.0));
    }

    #[test]
    fn test_parse_lk_direct_rejects_non_positive_or_invalid() {
        assert!(parse_positive_input("0", "lk_y").is_err());
        assert!(parse_positive_input("-100", "lk_y").is_err());
        assert!(parse_positive_input("abc", "lk_y").is_err());
        assert!(parse_positive_input("NaN", "lk_y").is_err());
        assert!(parse_positive_input("inf", "lk_z").is_err());
    }

    #[test]
    fn test_bracing_and_buckling_labels_distinguish_missing_and_explicit_values() {
        assert_eq!(lb_direct_desc(None), "自動");
        assert_eq!(
            lb_direct_desc(Some((1000.0, 2000.0, 3000.0))),
            "1000/2000/3000"
        );
        assert_eq!(opt_len_desc(None), "未指定");
        assert_eq!(opt_len_desc(Some(3500.0)), "3500");
        assert_eq!(opt_count_desc(None), "なし");
        assert_eq!(opt_count_desc(Some(3)), "3");
    }
}
