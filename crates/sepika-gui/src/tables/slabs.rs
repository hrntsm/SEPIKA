use crate::app::App;
use sepika_app::edit::{
    AssignSlabToFloorPlateRegion, DeleteSlab, SetFloorPlateRegionNoPlate, SetFloorRegionName,
    SetSlabOneWay, SetSlabUsage, UnsetFloorPlateRegion,
};
use sepika_app::ids::{FloorPlateAssignmentRegionId, FloorRegionId, NodeId, SlabId};
use sepika_app::model::{AreaLoad, DistributionMethod, LoadPurpose, OneWayDir, SlabUsage};
use sepika_app::units::to_display::area_load_kn_per_m2;
use sepika_app::units::to_internal;

/// スラブ追加フォームのドラフト状態（GUI 専用）。
/// `nodes` は境界4節点（頂点0→1→2→3→0 の順で外周を辿る）の選択状態。
#[derive(Clone, Debug)]
pub struct SlabDraft {
    /// 境界節点スロット（外周順。3〜N 個、可変長）。
    pub nodes: Vec<Option<NodeId>>,
    /// 荷重種別（既定 "DL"）
    pub load_kind: String,
    /// 荷重値の入力文字列。**UI 表示は kN/m²**（内部は `to_internal::area_load_kn_per_m2`）。
    pub load_value: String,
    pub method: DistributionMethod,
    /// 一方向スラブの伝達方向。
    pub one_way: Option<OneWayDir>,
    /// スラブ用途（積載荷重プリセット。`None` は積載寄与なし）。
    pub usage: Option<SlabUsage>,
    /// 任意入力の積載荷重 [kN/m²]（床用・小梁用・大梁用・地震用の順）。
    pub custom_live_kn_m2: [String; 4],
    /// スラブ断面（板厚・コンクリート材料を持つ断面。`None` は未割当）。
    pub section: Option<sepika_app::ids::SectionId>,
}

impl Default for SlabDraft {
    fn default() -> Self {
        Self {
            nodes: vec![None; 4],
            load_kind: "DL".to_string(),
            load_value: "0".to_string(),
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
            usage: None,
            custom_live_kn_m2: std::array::from_fn(|_| "0".to_string()),
            section: None,
        }
    }
}

impl SlabDraft {
    pub(crate) fn plate(&self) -> Result<sepika_app::model::SlabPlate, String> {
        let area_value = |text: &str, field: &str| {
            let value = to_internal::area_load_kn_per_m2(crate::load_editor::parse_load_number(
                text, field,
            )?);
            if !value.is_finite() {
                return Err(format!(
                    "{field}: 単位換算後に有限な数値となる値を入力してください"
                ));
            }
            Ok(value)
        };
        let value = area_value(&self.load_value, "荷重 [kN/m²]")?;
        let usage = if matches!(self.usage, Some(SlabUsage::Custom { .. })) {
            let mut values = [0.0; 4];
            for (i, field) in ["床用", "小梁用", "大梁用", "地震用"].iter().enumerate() {
                values[i] = area_value(&self.custom_live_kn_m2[i], field)?;
            }
            Some(custom_usage(values))
        } else {
            self.usage
        };
        let kind = self.load_kind.trim();
        Ok(sepika_app::model::SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section: self.section,
            loads: vec![AreaLoad {
                kind: if kind.is_empty() { "DL" } else { kind }.into(),
                value,
            }],
            usage,
            method: self.method,
            one_way: self.one_way,
        })
    }
}

pub(crate) fn assign_slab_draft(
    app: &mut App,
    region: FloorPlateAssignmentRegionId,
) -> Result<(), String> {
    let plate = app.ui.scoped.slab_draft.plate()?;
    if !app.try_apply_model_edit(Box::new(AssignSlabToFloorPlateRegion { region, plate }))? {
        return Err("床板を割り当てられません".into());
    }
    Ok(())
}

/// 用途選択で提示するプリセット（令85条1項の表・官庁営繕資料）。
/// `None` は「なし（積載寄与なし）」。任意入力（`Custom`）は値を保持するため
/// ここには入れず、コンボ内の特別な項目から初期化する。並びは国交省営繕基準の表に概ね沿う。
const USAGE_PRESETS: &[Option<SlabUsage>] = &[
    None,
    Some(SlabUsage::Residential),
    Some(SlabUsage::Office),
    Some(SlabUsage::ResearchRoom),
    Some(SlabUsage::Classroom),
    Some(SlabUsage::Store),
    Some(SlabUsage::AssemblyFixed),
    Some(SlabUsage::AssemblyOther),
    Some(SlabUsage::Corridor),
    Some(SlabUsage::RegistryArchive),
    Some(SlabUsage::GeneralArchive),
    Some(SlabUsage::MobileArchive),
    Some(SlabUsage::LabChemistry),
    Some(SlabUsage::LabPhysics),
    Some(SlabUsage::ComputerRoom),
    Some(SlabUsage::MachineRoom),
    Some(SlabUsage::Gymnasium),
    Some(SlabUsage::Garage),
    Some(SlabUsage::RoofResidential),
    Some(SlabUsage::RoofStore),
    Some(SlabUsage::RoofUnused),
    Some(SlabUsage::RoofSteelGym),
];

pub(crate) fn usage_label(u: Option<SlabUsage>) -> &'static str {
    match u {
        None => "なし",
        Some(SlabUsage::Residential) => "住宅の居室・寝室・病室",
        Some(SlabUsage::Office) => "事務室",
        Some(SlabUsage::ResearchRoom) => "研究室",
        Some(SlabUsage::Classroom) => "教室",
        Some(SlabUsage::Store) => "百貨店・店舗の売場",
        Some(SlabUsage::AssemblyFixed) => "集会室・客席（固定席）",
        Some(SlabUsage::AssemblyOther) => "集会室・客席（その他）",
        Some(SlabUsage::Corridor) => "廊下・玄関・階段（教室・売場・客席等に連絡）",
        Some(SlabUsage::RegistryArchive) => "法務局登記書庫（W型書架8段6連）",
        Some(SlabUsage::GeneralArchive) => "一般書庫・倉庫等",
        Some(SlabUsage::MobileArchive) => "移動書架書庫・電算室空調機室・用具庫等",
        Some(SlabUsage::LabChemistry) => "一般実験室（化学系）",
        Some(SlabUsage::LabPhysics) => "一般実験室（物理系）",
        Some(SlabUsage::ComputerRoom) => "電算室",
        Some(SlabUsage::MachineRoom) => "機械室",
        Some(SlabUsage::Gymnasium) => "体育館・武道場等",
        Some(SlabUsage::Garage) => "自動車車庫・通路",
        Some(SlabUsage::RoofResidential) => "屋上広場・バルコニー（学校・百貨店以外）",
        Some(SlabUsage::RoofStore) => "屋上広場・バルコニー（学校・百貨店）",
        Some(SlabUsage::RoofUnused) => "屋上（通常人が使用しない）",
        Some(SlabUsage::RoofSteelGym) => "屋上（鉄骨造体育館・武道場等／短期）",
        Some(SlabUsage::Custom { .. }) => "任意入力",
    }
}

/// 用途の実効 4 値 [N/mm²]（床用・小梁用・大梁用・地震用）。`None` はすべて 0。
fn usage_custom_values(u: Option<SlabUsage>) -> [f64; 4] {
    match u {
        Some(SlabUsage::Custom {
            floor,
            beam,
            frame,
            seismic,
        }) => [floor, beam, frame, seismic],
        Some(u) => [
            u.live_load(LoadPurpose::Floor),
            u.live_load(LoadPurpose::Beam),
            u.live_load(LoadPurpose::Frame),
            u.live_load(LoadPurpose::Seismic),
        ],
        None => [0.0; 4],
    }
}

/// 4 値 [N/mm²] を任意入力の積載荷重へまとめる。
fn custom_usage(values: [f64; 4]) -> SlabUsage {
    SlabUsage::Custom {
        floor: values[0],
        beam: values[1],
        frame: values[2],
        seismic: values[3],
    }
}

/// 用途の 4 値を kN/m² で並べた 1 行。
fn usage_values_text(u: SlabUsage) -> String {
    let [floor, beam, frame, seismic] = usage_custom_values(Some(u));
    format!(
        "床 {:.2} / 小梁 {:.2} / 大梁 {:.2} / 地震 {:.2} kN/m²",
        area_load_kn_per_m2(floor),
        area_load_kn_per_m2(beam),
        area_load_kn_per_m2(frame),
        area_load_kn_per_m2(seismic),
    )
}

fn method_label(m: DistributionMethod) -> &'static str {
    match m {
        DistributionMethod::TriTrapezoid => "三角/台形(45°法)",
        DistributionMethod::TwoWayGrid => "二方向（100 mm分割）",
        DistributionMethod::OneWay => "一方向",
        DistributionMethod::TributaryArea => "負担面積",
    }
}

fn one_way_label(o: Option<OneWayDir>) -> &'static str {
    match o {
        None => "なし",
        Some(OneWayDir::X) => "X",
        Some(OneWayDir::Y) => "Y",
        Some(OneWayDir::Short) => "短辺",
    }
}

pub fn slabs_table(ui: &mut egui::Ui, app: &mut App) {
    slab_placements(ui, app);
    fixed_slab_bars(ui, app);
    slab_top_reinforcement(ui, app);
    if let Some(reason) = app.session.state().scoped.undo.last_error() {
        ui.colored_label(crate::theme::ERROR_RED, reason);
    }
    use crate::table_util::{self, Col};

    ui.label(
        "床領域は大梁が囲む1区画です（名前・所属する小梁・所属する床板を持ちます）。床板（スラブ）は、\
         大梁または小梁で囲まれた版、または主架構に取り付く版（片持ち・バルコニー・出隅）です。\
         版の仕様（断面・荷重・用途・分配法）は床板が持ちます。断面が未割当の床板には床荷重・\
         スラブ検定・協力幅は生じません（結果タブ/モデルタブの3Dビューで表示モード「CMQ図」を\
         選ぶと分配結果を確認できます）。",
    );
    ui.separator();

    ui.strong("床領域（大梁の区画）");
    let mut pending_region_name: Vec<(FloorRegionId, String)> = Vec::new();
    table_util::standard_table(
        ui,
        "floor_regions_tbl",
        &[
            Col::id(),
            Col::name("名前"),
            Col::text("境界節点"),
            Col::label("床板"),
            Col::label("小梁"),
        ],
        app.session.state().model.floor_regions.len(),
        |row| {
            let i = row.index();
            let region = &app.session.state().model.floor_regions[i];
            row.col(|ui| {
                table_util::id_label(ui, region.id.0);
            });
            row.col(|ui| {
                let mut name = region.name.clone();
                let resp = table_util::cell_text_edit(ui, &mut name);
                if resp.changed() {
                    pending_region_name.push((region.id, name));
                }
            });
            row.col(|ui| {
                let s = region
                    .boundary
                    .iter()
                    .map(|n| n.0.to_string())
                    .collect::<Vec<_>>()
                    .join("-");
                table_util::text_cell(ui, &s);
            });
            row.col(|ui| {
                let cnt = region.slab_ids.len();
                if cnt == 0 {
                    table_util::muted_cell(ui, "―", "床板が割り当たっていません");
                } else {
                    ui.label(format!("{cnt}枚"));
                }
            });
            row.col(|ui| {
                let cnt = region.secondary_beams.len();
                if cnt == 0 {
                    table_util::muted_cell(ui, "―", "小梁が配置されていません");
                } else {
                    ui.label(format!("{cnt}本"));
                }
            });
        },
    );
    for (id, name) in pending_region_name {
        app.apply_model_edit(Box::new(SetFloorRegionName { id, name }));
    }

    ui.add_space(8.0);
    ui.strong("床板（スラブ）");

    let n = app.session.state().model.slabs.len();
    let mut pending_delete: Option<SlabId> = None;
    let mut pending_one_way: Vec<(SlabId, Option<OneWayDir>)> = Vec::new();
    let mut pending_usage: Vec<(SlabId, Option<SlabUsage>)> = Vec::new();
    let mut pending_section: Vec<(SlabId, Option<sepika_app::ids::SectionId>)> = Vec::new();
    let slab_sections: Vec<(sepika_app::ids::SectionId, String)> = app
        .session
        .state()
        .model
        .sections
        .iter()
        .filter(|sec| sec.slab_section_selectable())
        .map(|sec| (sec.id, sec.display_name()))
        .collect();

    table_util::standard_table(
        ui,
        "slabs_tbl",
        &[
            Col::id(),
            Col::text("所属床領域"),
            Col::text("境界節点"),
            Col::text("荷重"),
            Col::name("分配法"),
            Col::name("一方向"),
            Col::text("用途"),
            Col::text("断面"),
            Col::actions(),
        ],
        n,
        |row| {
            let i = row.index();
            let slab = &app.session.state().model.slabs[i];
            row.col(|ui| {
                table_util::id_label(ui, slab.id.0);
            });
            row.col(|ui| {
                let owner = app
                    .session
                    .state()
                    .model
                    .floor_regions
                    .iter()
                    .find(|r| r.slab_ids.contains(&slab.id));
                match owner {
                    Some(r) if !r.name.is_empty() => table_util::text_cell(ui, &r.name),
                    Some(r) => table_util::text_cell(ui, &format!("#{}", r.id.0)),
                    None => table_util::muted_cell(ui, "―", "どの床領域からも参照されていません"),
                }
            });
            row.col(
                |ui| match app.session.state().model.slab_assignment_region(slab.id) {
                    Some(region) => table_util::text_cell(
                        ui,
                        &format!("R{}（{}辺）", region.id.0, region.boundary.len()),
                    ),
                    None => table_util::muted_cell(ui, "―", "割当領域に属していません"),
                },
            );
            row.col(|ui| {
                let s = slab
                    .plate
                    .loads
                    .iter()
                    .map(|l| format!("{} {:.2}kN/m²", l.kind, area_load_kn_per_m2(l.value)))
                    .collect::<Vec<_>>()
                    .join(", ");
                if s.is_empty() {
                    table_util::muted_cell(ui, "―", "床荷重が登録されていません");
                } else {
                    table_util::text_cell(ui, &s);
                }
            });
            row.col(|ui| {
                table_util::text_cell(ui, method_label(slab.method()));
            });
            row.col(|ui| {
                table_util::cell_combo(
                    ui,
                    ("slab_one_way", slab.id.0),
                    one_way_label(slab.one_way()),
                    |ui| {
                        for ow in [
                            None,
                            Some(OneWayDir::X),
                            Some(OneWayDir::Y),
                            Some(OneWayDir::Short),
                        ] {
                            if ui
                                .selectable_label(slab.one_way() == ow, one_way_label(ow))
                                .clicked()
                                && slab.one_way() != ow
                            {
                                pending_one_way.push((slab.id, ow));
                            }
                        }
                    },
                );
            });
            row.col(|ui| {
                ui.vertical(|ui| {
                    table_util::cell_combo(
                        ui,
                        ("slab_usage", slab.id.0),
                        usage_label(slab.usage()),
                        |ui| {
                            for &u in USAGE_PRESETS {
                                if ui
                                    .selectable_label(slab.usage() == u, usage_label(u))
                                    .clicked()
                                    && slab.usage() != u
                                {
                                    pending_usage.push((slab.id, u));
                                }
                            }
                            ui.separator();
                            let is_custom = matches!(slab.usage(), Some(SlabUsage::Custom { .. }));
                            if ui.selectable_label(is_custom, "任意入力").clicked() && !is_custom
                            {
                                let v = usage_custom_values(slab.usage());
                                pending_usage.push((slab.id, Some(custom_usage(v))));
                            }
                        },
                    );
                    match slab.usage() {
                        Some(SlabUsage::Custom {
                            floor,
                            beam,
                            frame,
                            seismic,
                        }) => {
                            let mut values = [floor, beam, frame, seismic];
                            let mut changed = false;
                            ui.horizontal_wrapped(|ui| {
                                for (label, value) in
                                    ["床", "小梁", "大梁", "地震"].iter().zip(values.iter_mut())
                                {
                                    ui.label(*label);
                                    let mut kn = area_load_kn_per_m2(*value);
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut kn)
                                                .speed(0.01)
                                                .suffix(" kN/m²"),
                                        )
                                        .changed()
                                    {
                                        *value = to_internal::area_load_kn_per_m2(kn);
                                        changed = true;
                                    }
                                }
                            });
                            if changed {
                                pending_usage.push((slab.id, Some(custom_usage(values))));
                            }
                        }
                        Some(u) => {
                            table_util::text_cell(ui, &usage_values_text(u));
                        }
                        None => {}
                    }
                });
            });
            row.col(|ui| {
                let label = app
                    .session
                    .state()
                    .model
                    .slab_section(slab)
                    .map(|sec| sec.display_name())
                    .unwrap_or_else(|| "―".to_string());
                table_util::cell_combo(ui, ("slab_section", slab.id.0), &label, |ui| {
                    if ui.selectable_label(slab.section().is_none(), "―").clicked()
                        && slab.section().is_some()
                    {
                        pending_section.push((slab.id, None));
                    }
                    for (sid, name) in &slab_sections {
                        if ui
                            .selectable_label(slab.section() == Some(*sid), name)
                            .clicked()
                            && slab.section() != Some(*sid)
                        {
                            pending_section.push((slab.id, Some(*sid)));
                        }
                    }
                });
            });
            row.col(|ui| {
                if table_util::delete_cell(ui, "この床板を削除", None) {
                    pending_delete = Some(slab.id);
                }
            });
        },
    );

    for (id, one_way) in pending_one_way {
        app.apply_model_edit(Box::new(SetSlabOneWay { id, one_way }));
    }
    for (id, usage) in pending_usage {
        app.apply_model_edit(Box::new(SetSlabUsage { id, usage }));
    }
    for (id, section) in pending_section {
        app.apply_model_edit(Box::new(sepika_app::edit::SetSlabSection { id, section }));
    }
    if let Some(id) = pending_delete {
        app.apply_model_edit(Box::new(DeleteSlab { id }));
    }

    ui.add_space(8.0);
    ui.strong("小梁（二次部材）");
    ui.label(
        "小梁は解析要素ではなく、床板から受けた荷重を大梁へ伝えます。端部支持条件「自由」は\
         片持ち小梁（基端支持・先端自由）を表し、荷重は基端の鉛直反力として伝達します。",
    );
    crate::tables::secondary::secondary_member_placement_form(
        app,
        ui,
        sepika_app::model::SecondaryMemberKind::Beam,
    );
    ui.add_space(4.0);
    crate::tables::secondary::secondary_member_list(
        app,
        ui,
        sepika_app::model::SecondaryMemberKind::Beam,
    );

    ui.separator();
    ui.strong("床板の割当");
    ui.label(
        "囲まれた床板は、大梁・小梁で分割された床板割当領域へ1枚ずつ割り当てます。\
         任意の節点境界からは作成できません。",
    );

    let region_ids: Vec<FloorPlateAssignmentRegionId> = app
        .session
        .state()
        .model
        .floor_assignment_regions
        .regions
        .iter()
        .map(|r| r.id)
        .collect();
    if region_ids.is_empty() {
        ui.label(
            "床板割当領域がありません。小梁の「配置領域の候補を追加」で、\
             準備計算をせずに候補を追加できます。",
        );
    }
    table_util::standard_table(
        ui,
        "floor_assignment_regions_tbl",
        &[
            Col::id(),
            Col::text("所属床領域"),
            Col::text("状態"),
            Col::text("床板"),
            Col::text("境界支持部材"),
        ],
        region_ids.len(),
        |row| {
            let id = region_ids[row.index()];
            let region = app
                .session
                .state()
                .model
                .floor_assignment_region(id)
                .expect("region_ids は同じモデルから取得");
            row.col(|ui| {
                table_util::id_label(ui, id.0);
            });
            row.col(|ui| {
                let owner = region.assignment.plate().and_then(|sid| {
                    app.session
                        .state()
                        .model
                        .floor_regions
                        .iter()
                        .find(|r| r.slab_ids.contains(&sid))
                });
                match owner {
                    Some(r) if !r.name.is_empty() => table_util::text_cell(ui, &r.name),
                    Some(r) => table_util::text_cell(ui, &format!("#{}", r.id.0)),
                    None => table_util::muted_cell(ui, "―", "未所属"),
                }
            });
            row.col(|ui| {
                let text = match region.assignment {
                    sepika_app::model::PlateAssignment::Unset => "未設定",
                    sepika_app::model::PlateAssignment::NoPlate => "版なし",
                    sepika_app::model::PlateAssignment::Plate(_) => "版あり",
                };
                table_util::text_cell(ui, text);
            });
            row.col(|ui| match region.assignment.plate() {
                Some(sid) => table_util::text_cell(ui, &format!("#{}", sid.0)),
                None => table_util::muted_cell(ui, "―", "床板が割り当てられていません"),
            });
            row.col(|ui| {
                table_util::text_cell(ui, &format!("{}辺", region.boundary.len()));
            });
        },
    );

    ui.label(
        "下の「割り当てる床板の仕様」を設定し、未設定・版なしの領域へ割り当てます。\
         版ありの領域は上の床板一覧で編集してください。",
    );

    ui.horizontal(|ui| {
        ui.label("荷重種別:");
        ui.add(
            egui::TextEdit::singleline(&mut app.ui.scoped.slab_draft.load_kind).desired_width(60.0),
        );
        ui.label("荷重 [kN/m²]:");
        ui.add(
            egui::TextEdit::singleline(&mut app.ui.scoped.slab_draft.load_value)
                .desired_width(80.0),
        );
    });

    ui.horizontal(|ui| {
        ui.horizontal(|ui| {
            ui.label("断面:");
            let resolved = app
                .ui
                .scoped
                .slab_draft
                .section
                .and_then(|sid| app.session.state().model.sections.get(sid.index()))
                .filter(|sec| sec.slab_section_selectable());
            if resolved.is_none() {
                app.ui.scoped.slab_draft.section = None;
            }
            let label = resolved
                .map(|sec| sec.display_name())
                .unwrap_or_else(|| "―".to_string());
            egui::ComboBox::from_id_salt("slab_draft_section")
                .selected_text(label)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut app.ui.scoped.slab_draft.section, None, "―");
                    for sec in &app.session.state().model.sections {
                        if sec.slab_section_selectable() {
                            ui.selectable_value(
                                &mut app.ui.scoped.slab_draft.section,
                                Some(sec.id),
                                sec.display_name(),
                            );
                        }
                    }
                });
        })
        .response
        .on_hover_text(
            "床の板厚と自重は断面から決まります。断面が未割当の床は解析前チェックで止まります",
        );
        ui.label("用途（積載荷重）:")
            .on_hover_text("令別表第1 の積載荷重（大梁用）を「LL(架構用)」ケースへ分配します");
        egui::ComboBox::from_id_salt("slab_draft_usage")
            .selected_text(usage_label(app.ui.scoped.slab_draft.usage))
            .show_ui(ui, |ui| {
                for &u in USAGE_PRESETS {
                    ui.selectable_value(&mut app.ui.scoped.slab_draft.usage, u, usage_label(u));
                }
                ui.separator();
                let is_custom = matches!(
                    app.ui.scoped.slab_draft.usage,
                    Some(SlabUsage::Custom { .. })
                );
                if ui.selectable_label(is_custom, "任意入力").clicked() && !is_custom {
                    let v = usage_custom_values(app.ui.scoped.slab_draft.usage);
                    for (slot, value) in
                        app.ui.scoped.slab_draft.custom_live_kn_m2.iter_mut().zip(v)
                    {
                        *slot = format!("{:.2}", area_load_kn_per_m2(value));
                    }
                    app.ui.scoped.slab_draft.usage = Some(custom_usage(v));
                }
            });
        if let Some(SlabUsage::Custom { .. }) = app.ui.scoped.slab_draft.usage {
            ui.horizontal(|ui| {
                for (label, slot) in ["床用", "小梁用", "大梁用", "地震用"]
                    .iter()
                    .zip(app.ui.scoped.slab_draft.custom_live_kn_m2.iter_mut())
                {
                    ui.label(*label);
                    ui.add(egui::TextEdit::singleline(slot).desired_width(55.0));
                }
            });
        } else if let Some(u) = app.ui.scoped.slab_draft.usage {
            ui.label(usage_values_text(u));
        }
    });

    ui.horizontal(|ui| {
        ui.label("分配法:");
        ui.selectable_value(
            &mut app.ui.scoped.slab_draft.method,
            DistributionMethod::TriTrapezoid,
            "三角/台形(45°法)",
        );
        ui.selectable_value(
            &mut app.ui.scoped.slab_draft.method,
            DistributionMethod::TwoWayGrid,
            "二方向（100 mm分割）",
        );
        ui.selectable_value(
            &mut app.ui.scoped.slab_draft.method,
            DistributionMethod::OneWay,
            "一方向",
        );
        ui.selectable_value(
            &mut app.ui.scoped.slab_draft.method,
            DistributionMethod::TributaryArea,
            "負担面積",
        );
        ui.label("一方向:");
        egui::ComboBox::from_id_salt("slab_draft_one_way")
            .selected_text(one_way_label(app.ui.scoped.slab_draft.one_way))
            .show_ui(ui, |ui| {
                for one_way in [
                    None,
                    Some(OneWayDir::X),
                    Some(OneWayDir::Y),
                    Some(OneWayDir::Short),
                ] {
                    ui.selectable_value(
                        &mut app.ui.scoped.slab_draft.one_way,
                        one_way,
                        one_way_label(one_way),
                    );
                }
            });
    });

    let plate = app.ui.scoped.slab_draft.plate();
    if let Err(reason) = &plate {
        ui.colored_label(crate::theme::ERROR_RED, reason);
    }
    let mut pending_assign: Vec<FloorPlateAssignmentRegionId> = Vec::new();
    let mut pending_no_plate: Vec<FloorPlateAssignmentRegionId> = Vec::new();
    let mut pending_unset: Vec<FloorPlateAssignmentRegionId> = Vec::new();
    ui.horizontal_wrapped(|ui| {
        for &region_id in &region_ids {
            let Some(state) = app
                .session
                .state()
                .model
                .floor_assignment_region(region_id)
                .map(|r| r.assignment)
            else {
                continue;
            };
            ui.group(|ui| {
                ui.label(format!("領域 R{}", region_id.0));
                if let sepika_app::model::PlateAssignment::Plate(sid) = state {
                    ui.label(format!("床板 #{}", sid.0));
                } else if ui
                    .add_enabled(plate.is_ok(), egui::Button::new("この仕様で割当"))
                    .clicked()
                {
                    pending_assign.push(region_id);
                }
                if !state.is_no_plate() && ui.button("版なし").clicked() {
                    pending_no_plate.push(region_id);
                }
                if !state.is_unset() && ui.button("未設定へ戻す").clicked() {
                    pending_unset.push(region_id);
                }
            });
        }
    });
    for &region in &pending_assign {
        if let Err(reason) = assign_slab_draft(app, region) {
            ui.colored_label(crate::theme::ERROR_RED, reason);
        }
    }
    for &region in &pending_no_plate {
        app.apply_model_edit(Box::new(SetFloorPlateRegionNoPlate { region }));
    }
    for &region in &pending_unset {
        app.apply_model_edit(Box::new(UnsetFloorPlateRegion { region }));
    }
}

fn slab_placements(ui: &mut egui::Ui, app: &mut App) {
    let mut pending = Vec::new();
    egui::CollapsingHeader::new("床板の鉛直配置（FL基準・上面）").show(ui, |ui| {
        ui.label(
            "基準階のFLから床上面までをmmで入力します。上向き＋、0はFL一致です。空欄は未入力です。",
        );
        for slab in &app.session.state().model.slabs {
            ui.push_id(("slab_placement", slab.id), |ui| {
                if !slab.plate.datum.is_fl() {
                    ui.label(format!(
                        "床板 ID {}　SL・梁上端基準の高さは新UIで編集してください",
                        slab.id.0
                    ));
                    return;
                }
                let mut reference_story = slab.reference_story;
                let mut eccentricity = slab.vertical_eccentricity_mm;
                ui.horizontal(|ui| {
                    ui.label(format!("床板 ID {}", slab.id.0));
                    let label = reference_story
                        .and_then(|id| {
                            app.session
                                .state()
                                .model
                                .stories
                                .iter()
                                .find(|s| s.id == id)
                        })
                        .map(|s| s.name.as_str())
                        .unwrap_or("未設定・参照切れ");
                    egui::ComboBox::from_id_salt("story")
                        .selected_text(label)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut reference_story, None, "未設定");
                            for story in &app.session.state().model.stories {
                                ui.selectable_value(
                                    &mut reference_story,
                                    Some(story.id),
                                    &story.name,
                                );
                            }
                        });
                    let id = ui.id().with("eccentricity_text");
                    ui.data_mut(|data| {
                        let cells = data.get_temp_mut_or_default::<Vec<egui::Id>>(egui::Id::new(
                            "numeric_input_cells",
                        ));
                        if !cells.contains(&id) {
                            cells.push(id);
                        }
                    });
                    let stored = ui.data(|d| d.get_temp::<(Option<f64>, String)>(id));
                    let mut text = stored
                        .filter(|(value, _)| *value == eccentricity)
                        .map(|(_, text)| text)
                        .unwrap_or_else(|| eccentricity.map(|v| v.to_string()).unwrap_or_default());
                    let response = ui.add(
                        egui::TextEdit::singleline(&mut text)
                            .desired_width(100.0)
                            .hint_text("未入力"),
                    );
                    let parsed = if text.trim().is_empty() {
                        Some(None)
                    } else {
                        text.trim()
                            .parse::<f64>()
                            .ok()
                            .filter(|v| v.is_finite())
                            .map(Some)
                    };
                    if parsed.is_none() {
                        ui.colored_label(crate::theme::ERROR_RED, "有限な数値を入力してください");
                    }
                    if response.lost_focus() {
                        if let Some(value) = parsed {
                            eccentricity = value;
                        }
                    }
                    if ui.button("0を指定").clicked() {
                        eccentricity = Some(0.0);
                    }
                    if ui.button("未入力").clicked() {
                        eccentricity = None;
                    }
                    ui.data_mut(|d| d.insert_temp(id, (slab.vertical_eccentricity_mm, text)));
                });
                if reference_story != slab.reference_story
                    || eccentricity != slab.vertical_eccentricity_mm
                {
                    pending.push(sepika_app::edit::SetSlabPlacement {
                        id: slab.id,
                        reference_story,
                        vertical_eccentricity_mm: eccentricity,
                    });
                }
                match app.session.state().model.resolved_slab_placement(slab.id) {
                    Ok(p) => {
                        ui.label(format!(
                            "上面Z {:.1} / 下面Z {:.1} / 実厚 {:.1} mm",
                            p.top_z_mm, p.bottom_z_mm, p.thickness_mm
                        ));
                    }
                    Err(reason) => {
                        ui.colored_label(crate::theme::ERROR_RED, reason);
                    }
                }
            });
        }
    });
    for command in pending {
        app.apply_model_edit(Box::new(command));
    }
}

fn fixed_slab_bars(ui: &mut egui::Ui, app: &mut App) {
    let mut pending = Vec::new();
    egui::CollapsingHeader::new("床配筋（周辺固定・長期曲げの略算）").show(ui, |ui| {
        ui.label("二方向伝達で等分布荷重の矩形床。固定度不足では中央曲げを過小評価します。");
        ui.label(
            "上端は短手、下端は長手が外側。外側中心30 mm、長期195 N/mm²。交互@100は各径@200。",
        );
        let model = &app.session.state().model;
        for slab in &model.slabs {
            let status = if slab.plate.fixed_reinforcement.is_some() {
                "指定済み"
            } else {
                "未指定"
            };
            egui::CollapsingHeader::new(format!("床板 ID {}　{status}", slab.id.0))
                .id_salt(("fixed_slab", slab.id))
                .show(ui, |ui| {
                    ui.label(sepika_app::check_view::slab_bar_axes(model, slab));
                    pending.extend(slab_bar_form(ui, slab));
                });
        }
    });
    for command in pending {
        if let Err(reason) = app.try_apply_model_edit(Box::new(command)) {
            ui.colored_label(crate::theme::ERROR_RED, reason);
        }
    }
}

fn slab_bar_form(
    ui: &mut egui::Ui,
    slab: &sepika_app::model::Slab,
) -> Option<sepika_app::edit::SetFixedSlabReinforcement> {
    use sepika_app::edit::SetFixedSlabReinforcement;
    use sepika_app::model::{FixedSlabReinforcement, SlabBars, SlabSpanBasis};

    let id = ui.id().with("draft");
    let source = slab.plate.fixed_reinforcement;
    type Draft = (
        Option<FixedSlabReinforcement>,
        SlabSpanBasis,
        [Option<SlabBars>; 6],
    );
    let (_, mut span_basis, mut bars) = ui
        .data(|d| d.get_temp::<Draft>(id))
        .filter(|(old, _, _)| *old == source)
        .or_else(|| source.map(|l| (source, l.span_basis, l.bars.map(Some))))
        .unwrap_or_default();
    ui.horizontal(|ui| {
        ui.label("検定スパン");
        for basis in [SlabSpanBasis::BeamCenter, SlabSpanBasis::Clear] {
            ui.selectable_value(&mut span_basis, basis, basis.label());
        }
    });
    ui.label("採用スパンで短手を決定（同寸法はX）。RC規準は内法、梁芯間は略算です。");
    egui::ComboBox::from_id_salt("all")
        .selected_text("全箇所に指定")
        .show_ui(ui, |ui| {
            for b in SlabBars::choices() {
                if ui.button(b.to_string()).clicked() {
                    bars.fill(Some(b));
                }
            }
        });
    for (name, value) in FixedSlabReinforcement::POSITIONS.into_iter().zip(&mut bars) {
        egui::ComboBox::from_label(name)
            .selected_text(value.map_or_else(|| "未選択".into(), |b| b.to_string()))
            .show_ui(ui, |ui| {
                for b in SlabBars::choices() {
                    ui.selectable_value(value, Some(b), b.to_string());
                }
            });
    }
    if slab.one_way().is_some() {
        ui.label("伝達方向を二方向に設定してください");
    }
    let complete = slab.one_way().is_none() && bars.iter().all(Option::is_some);
    let confirm = egui::Button::new("周辺固定・等分布荷重を確認して確定");
    let edit = if ui.add_enabled(complete, confirm).clicked() {
        Some(SetFixedSlabReinforcement {
            id: slab.id,
            layout: Some(FixedSlabReinforcement {
                span_basis,
                bars: bars.map(Option::unwrap),
            }),
        })
    } else if ui.button("未指定に戻す").clicked() {
        span_basis = SlabSpanBasis::default();
        bars.fill(None);
        Some(SetFixedSlabReinforcement {
            id: slab.id,
            layout: None,
        })
    } else {
        None
    };
    ui.data_mut(|d| d.insert_temp(id, (source, span_basis, bars)));
    edit
}

fn slab_top_reinforcement(ui: &mut egui::Ui, app: &mut App) {
    use sepika_app::model::StandardRebar;
    use sepika_app::model::{SlabStraightBar, SlabTopReinforcement};
    let mut pending = Vec::new();
    egui::CollapsingHeader::new("床板の上端実配筋（RC梁QD1）").show(ui, |ui| {
        ui.label("梁と一体打ちの床板には同じ打設区分を入力します。継手のない直線筋を、始点の床板に1本ずつ全長で登録します。");
        ui.label("配筋・開口・定着が未確認の場合や未対応の配筋詳細がある場合は、この入力を確定しないでください。");
        for slab in &app.session.state().model.slabs {
            egui::CollapsingHeader::new(format!("床板 ID {}", slab.id.0))
                .id_salt(("slab_top_reinforcement", slab.id))
                .show(ui, |ui| {
                    let id = ui.id().with("draft");
                    let source = &slab.plate.top_reinforcement;
                    let mut layout = ui
                        .data(|d| d.get_temp::<(Option<SlabTopReinforcement>, SlabTopReinforcement)>(id))
                        .filter(|(current, _)| current == source)
                        .map(|(_, draft)| draft)
                        .or_else(|| source.clone())
                        .unwrap_or_else(|| SlabTopReinforcement {
                            monolithic_pour: String::new(),
                            straight_bars: Vec::new(),
                        });
                    ui.label(if source.is_some() { "登録済み" } else { "未確認" });
                    ui.horizontal(|ui| {
                        ui.label("一体打ちの打設区分");
                        ui.text_edit_singleline(&mut layout.monolithic_pour);
                    });
                    let mut remove = None;
                    for (index, bar) in layout.straight_bars.iter_mut().enumerate() {
                        ui.push_id(index, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(format!("実筋 {}", index + 1));
                                egui::ComboBox::from_id_salt("size")
                                    .selected_text(bar.size.to_string())
                                    .show_ui(ui, |ui| {
                                        for size in StandardRebar::ALL {
                                            ui.selectable_value(&mut bar.size, size, size.to_string());
                                        }
                                    });
                                ui.label("材種");
                                ui.text_edit_singleline(&mut bar.grade);
                                ui.label("曲げ用降伏点 [N/mm²]");
                                ui.add(egui::DragValue::new(&mut bar.yield_strength_n_mm2));
                                if ui.button("行削除").clicked() {
                                    remove = Some(index);
                                }
                            });
                            ui.horizontal(|ui| {
                                ui.label("付着照査用の確認済み応力度 [N/mm²]");
                                let mut confirmed = bar.bond_yield_strength_n_mm2.is_some();
                                if ui.checkbox(&mut confirmed, "確認済み").changed() {
                                    bar.bond_yield_strength_n_mm2 = confirmed.then_some(0.0);
                                }
                                if let Some(value) = &mut bar.bond_yield_strength_n_mm2 {
                                    ui.add(egui::DragValue::new(value));
                                }
                            });
                            for (label, xyz_mm) in ["始点", "終点"].into_iter().zip(&mut bar.ends_mm) {
                                ui.horizontal(|ui| {
                                    ui.label(format!("{label} [mm]"));
                                    for (axis, coord) in ["X ", "Y ", "Z "].into_iter().zip(xyz_mm) {
                                        ui.add(egui::DragValue::new(coord).prefix(axis));
                                    }
                                });
                            }
                        });
                    }
                    if let Some(index) = remove {
                        layout.straight_bars.remove(index);
                    }
                    ui.horizontal(|ui| {
                        if ui.button("実筋を追加").clicked() {
                            layout.straight_bars.push(SlabStraightBar {
                                ends_mm: [[0.0; 3]; 2],
                                size: StandardRebar::D13,
                                grade: String::new(),
                                yield_strength_n_mm2: 0.0,
                                bond_yield_strength_n_mm2: None,
                            });
                        }
                        if ui.button("配筋一覧を確定").clicked() {
                            pending.push(sepika_app::edit::SetSlabTopReinforcement {
                                id: slab.id,
                                layout: Some(layout.clone()),
                            });
                        }
                        if ui.button("未確認に戻す").clicked() {
                            pending.push(sepika_app::edit::SetSlabTopReinforcement {
                                id: slab.id,
                                layout: None,
                            });
                        }
                    });
                    ui.data_mut(|d| d.insert_temp(id, (source.clone(), layout)));
                });
        }
    });
    for command in pending {
        if let Err(reason) = app.try_apply_model_edit(Box::new(command)) {
            ui.colored_label(crate::theme::ERROR_RED, reason);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roof_and_balcony_presets_identify_the_building_use() {
        for (usage, expected_label) in [
            (
                SlabUsage::RoofResidential,
                "屋上広場・バルコニー（学校・百貨店以外）",
            ),
            (SlabUsage::RoofStore, "屋上広場・バルコニー（学校・百貨店）"),
        ] {
            assert!(USAGE_PRESETS.contains(&Some(usage)));
            assert_eq!(usage_label(Some(usage)), expected_label);
        }
    }
}
