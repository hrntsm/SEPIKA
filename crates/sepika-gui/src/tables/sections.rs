//! モデルタブ「断面」の一覧表。
//!
//! 断面性能の欄は読み取り専用。断面の作成・形状や符号、階の変更と
//! せん断有効断面積の指定は断面編集画面（[`crate::section_editor`]）が担う。
//!
//! 材料は断面が持つため、割り当てはこの表で行う。主材料に加えて、RC断面では
//! 主筋・せん断補強筋の材料も個別に指定できる。断面形状から使わないと
//! わかる欄（鋼断面の主筋など）は淡色の「—」にして選べないようにしている。
//!
//! 断面性能は cm 系で表示する（内部は mm 系で保持。準備計算の断面性能表と同じ表記）。

#[cfg(test)]
#[path = "section_delete_tests.rs"]
mod section_delete_tests;

#[cfg(test)]
#[path = "section_usage_tests.rs"]
mod section_usage_tests;

use crate::app::App;
use sepika_app::edit::{DeleteSection, SectionMaterialRole, SetSectionMaterial};
use sepika_app::ids::{MaterialId, SectionId};
use sepika_app::model::Model;
use sepika_app::model::SectionShape;

/// 断面性能の表示単位（cm 系）への換算。慣例の情報源は `sepika-core`。
use sepika_app::units::to_display::{area_cm2 as to_cm2, inertia_cm4 as to_cm4};

/// 材料の役割ごとに、その断面形状で使う欄かどうかを返す。
///
/// 形状定義を持たない断面（断面性能の数値直入力）は鉄筋量を持たない
/// ため、主材料の欄だけを有効にする。
fn role_applies(shape: Option<&SectionShape>, role: SectionMaterialRole) -> bool {
    let Some(shape) = shape else {
        return role == SectionMaterialRole::Main;
    };
    match role {
        SectionMaterialRole::Main => true,
        SectionMaterialRole::Rebar | SectionMaterialRole::ShearRebar => matches!(
            shape,
            SectionShape::RcBeamRect { .. }
                | SectionShape::RcColumnRect { .. }
                | SectionShape::RcColumnCircle { .. }
                | SectionShape::RcWall { .. }
        ),
    }
}

#[cfg(test)]
#[allow(clippy::items_after_test_module)]
mod tests {
    use super::role_applies;
    use sepika_core::section_shape::SectionShape;
    use sepika_edit::SectionMaterialRole;

    #[test]
    fn new_rc_shapes_expose_material_roles() {
        use sepika_core::section_shape::{
            BeamStirrup, CircleColumnHoop, RcBeamRebar, RcCircleColumnRebar, RcRectColumnRebar,
            RectColumnHoop,
        };
        let beam_rebar = RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(20.0),
            top: vec![2],
            bottom: vec![2],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        };
        let column_rebar = RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(20.0),
            x: vec![2],
            y: vec![2],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        };
        let circle_rebar = RcCircleColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(20.0),
            count: 8,
            cover: 40.0,
            hoop: CircleColumnHoop {
                kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
            },
        };
        let rc_shapes = [
            SectionShape::RcBeamRect {
                b: 400.0,
                d: 600.0,
                rebar: beam_rebar.clone(),
            },
            SectionShape::RcColumnRect {
                b: 400.0,
                d: 600.0,
                rebar: column_rebar.clone(),
            },
            SectionShape::RcColumnCircle {
                d: 600.0,
                rebar: circle_rebar,
            },
        ];
        for shape in &rc_shapes {
            assert!(role_applies(Some(shape), SectionMaterialRole::Rebar));
            assert!(role_applies(Some(shape), SectionMaterialRole::ShearRebar));
        }
    }
}

/// 断面の役割別材料を返す。
fn role_material(
    sec: &sepika_app::model::Section,
    role: SectionMaterialRole,
) -> Option<MaterialId> {
    match role {
        SectionMaterialRole::Main => sec.material,
        SectionMaterialRole::Rebar => sec.rebar_material,
        SectionMaterialRole::ShearRebar => sec.shear_rebar_material,
    }
}

/// 材料割り当てセル。選択されたら `pending` に積む（描画中はモデルを変えない）。
fn material_cell(
    ui: &mut egui::Ui,
    model: &Model,
    sec: &sepika_app::model::Section,
    role: SectionMaterialRole,
    id_salt: &str,
    pending: &mut Vec<(SectionId, SectionMaterialRole, Option<MaterialId>)>,
) {
    use crate::table_util;

    if !role_applies(sec.shape.as_ref(), role) {
        table_util::muted_cell(ui, "—", "この断面形状では使いません");
        return;
    }
    let current = role_material(sec, role);
    let label = current
        .and_then(|mid| model.materials.get(mid.index()))
        .map(|m| m.name.clone())
        .unwrap_or_else(|| "―".to_string());
    table_util::cell_combo(ui, format!("{id_salt}_{}", sec.id.0), label, |ui| {
        if ui.selectable_label(current.is_none(), "―").clicked() {
            pending.push((sec.id, role, None));
        }
        for mat in &model.materials {
            if ui
                .selectable_label(current == Some(mat.id), &mat.name)
                .clicked()
            {
                pending.push((sec.id, role, Some(mat.id)));
            }
        }
    });
}

pub fn sections_table(ui: &mut egui::Ui, app: &mut App) {
    use crate::table_util::{self, Col};

    let n = app.session.state().model.sections.len();
    let mut pending_delete: Option<SectionId> = None;
    let mut pending_focus: Option<SectionId> = None;
    let mut pending_material: Vec<(SectionId, SectionMaterialRole, Option<MaterialId>)> =
        Vec::new();

    let mut n_elements: Vec<usize> = vec![0; n];
    let count = |sid: Option<SectionId>, n_elements: &mut [usize]| {
        if let Some(sid) = sid {
            if let Some(c) = n_elements.get_mut(sid.index()) {
                *c += 1;
            }
        }
    };
    for e in &app.session.state().model.elements {
        for id in super::members::assigned_sections(&app.session.state().model, e) {
            count(Some(id), &mut n_elements);
        }
    }
    for s in &app.session.state().model.slabs {
        count(s.section(), &mut n_elements);
    }
    for plate in &app.session.state().model.wall_plates {
        count(plate.section, &mut n_elements);
    }
    for sm in app
        .session
        .state()
        .model
        .beams()
        .chain(app.session.state().model.posts())
    {
        count(sm.section, &mut n_elements);
    }

    table_util::standard_table(
        ui,
        "sections_tbl_0",
        &[
            Col::id(),
            Col::name("符号"),
            Col::label("階"),
            Col::text("断面形状"),
            Col::name("材料"),
            Col::name("主筋・壁縦筋"),
            Col::name("せん断補強筋・壁横筋"),
            Col::num("部材数"),
            Col::wide_num("D×B [mm]"),
            Col::num("A [cm²]"),
            Col::num("Iy [cm⁴]"),
            Col::num("Iz [cm⁴]"),
            Col::num("J [cm⁴]"),
            Col::wide_num("Asy/Asz [cm²]").hover(
                "Asy は局所 Qz、Asz は局所 Qy に対応。鋼 H 形・等厚箱形・中実丸鋼は ID を選んで自動・指定を確認、変更できます。",
            ),
            Col::actions(),
        ],
        n,
        |row| {
            let i = row.index();
            let sec = &app.session.state().model.sections[i];
            row.col(|ui| {
                let sid = sec.id;
                let is_sel = app.ui.scoped.nav.focus_section == Some(sid);
                if table_util::id_cell(ui, is_sel, sid.0, "クリックでインスペクタに断面詳細を表示")
                {
                    pending_focus = Some(sid);
                }
            });
            row.col(|ui| {
                table_util::text_cell(ui, &sec.name);
            });
            row.col(|ui| match &sec.floor {
                Some(f) => table_util::text_cell(ui, f),
                None => table_util::muted_cell(ui, "—", "階が設定されていません"),
            });
            row.col(|ui| match &sec.shape {
                Some(shape) => {
                    if let Err(reason) = app.session.state().model.validate_wall_reinforcement(sec)
                    {
                        ui.colored_label(
                            egui::Color32::RED,
                            format!("{} {reason}", shape.dimension_label()),
                        );
                    } else {
                        table_util::text_cell(ui, &shape.dimension_label());
                    }
                }
                None => {
                    table_util::muted_cell(ui, "—", "形状定義がありません（断面性能の数値直入力）")
                }
            });
            row.col(|ui| {
                material_cell(
                    ui,
                    &app.session.state().model,
                    sec,
                    SectionMaterialRole::Main,
                    "sec_mat",
                    &mut pending_material,
                );
            });
            row.col(|ui| {
                material_cell(
                    ui,
                    &app.session.state().model,
                    sec,
                    SectionMaterialRole::Rebar,
                    "sec_rebar_mat",
                    &mut pending_material,
                );
            });
            row.col(|ui| {
                material_cell(
                    ui,
                    &app.session.state().model,
                    sec,
                    SectionMaterialRole::ShearRebar,
                    "sec_shear_mat",
                    &mut pending_material,
                );
            });
            row.col(|ui| {
                if n_elements[i] == 0 {
                    table_util::muted_cell(ui, "0", "どの部材からも参照されていません");
                } else {
                    ui.label(format!("{}", n_elements[i]));
                }
            });
            row.col(|ui| {
                ui.label(format!("{:.0} × {:.0}", sec.depth, sec.width));
            });
            row.col(|ui| {
                ui.label(
                    if sec.property_basis.area == sepika_app::model::PropertyBasis::PendingShape {
                        "未算定".into()
                    } else {
                        table_util::fmt_section_prop(to_cm2(sec.area))
                    },
                );
            });
            row.col(|ui| {
                ui.label(
                    if sec.property_basis.iy == sepika_app::model::PropertyBasis::PendingShape {
                        "未算定".into()
                    } else {
                        table_util::fmt_section_prop(to_cm4(sec.iy))
                    },
                );
            });
            row.col(|ui| {
                ui.label(
                    if sec.property_basis.iz == sepika_app::model::PropertyBasis::PendingShape {
                        "未算定".into()
                    } else {
                        table_util::fmt_section_prop(to_cm4(sec.iz))
                    },
                );
            });
            row.col(|ui| match sec.resolved_j() {
                Ok(j) => {
                    ui.label(table_util::fmt_section_prop(to_cm4(j)));
                }
                Err(reason) => {
                    ui.label("未算定").on_hover_text(reason);
                }
            });
            row.col(|ui| {
                ui.label(format!(
                    "{} / {}",
                    table_util::fmt_section_prop(to_cm2(sec.as_y)),
                    table_util::fmt_section_prop(to_cm2(sec.as_z))
                ));
            });
            row.col(|ui| {
                let sec_id = sec.id;
                let blocked =
                    DeleteSection { id: sec_id }.blocked_reason(&app.session.state().model);
                if table_util::delete_cell(ui, "この断面を削除", blocked) {
                    pending_delete = Some(sec_id);
                }
            });
        },
    );

    for (section, role, material) in pending_material {
        app.apply_model_edit(Box::new(SetSectionMaterial {
            section,
            role,
            material,
        }));
    }
    apply_pending_actions(app, pending_focus, pending_delete);
}

pub(crate) fn apply_pending_actions(
    app: &mut App,
    pending_focus: Option<SectionId>,
    pending_delete: Option<SectionId>,
) {
    if let Some(sid) = pending_focus {
        app.ui.scoped.nav.focus_section = Some(sid);
    }
    if let Some(sid) = pending_delete {
        app.apply_model_edit(Box::new(DeleteSection { id: sid }));
    }
}
