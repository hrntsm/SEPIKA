use super::*;
use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::{FrameSectionUse, Material, MaterialCategory};
use std::collections::{BTreeSet, HashSet};

#[derive(Default)]
struct MaterialUse {
    materials: BTreeSet<MaterialId>,
    sections: Vec<SectionId>,
}

fn material_uses(
    model: &Model,
    materials: &BTreeMap<MaterialId, &Material>,
) -> Vec<(String, MaterialUse)> {
    let assigned: HashSet<_> = model
        .elements
        .iter()
        .map(|e| e.section)
        .chain(model.member_end_sections.iter().flat_map(|e| e.sections))
        .chain(
            model
                .floor_regions
                .iter()
                .flat_map(|r| &r.secondary_beams)
                .map(|b| b.section),
        )
        .chain(
            model
                .wall_regions
                .iter()
                .flat_map(|r| &r.posts)
                .map(|p| p.section),
        )
        .chain(model.wall_plates.iter().map(|w| w.section))
        .chain(model.slabs.iter().map(|s| s.plate.section))
        .flatten()
        .collect();
    let mut rows = Vec::new();
    for part in FrameSectionUse::ALL.map(Some).into_iter().chain([None]) {
        let name = part.map_or("用途未設定", FrameSectionUse::label);
        let mut groups = BTreeMap::<_, MaterialUse>::new();
        for s in model
            .sections
            .iter()
            .filter(|s| s.frame_use == part && assigned.contains(&s.id))
        {
            let mut add = |label: String, id: MaterialId| {
                let group = groups.entry(label).or_default();
                group.materials.insert(id);
                group.sections.push(s.id);
            };
            if let Some(id) = s.material {
                let label = match materials.get(&id).map(|m| m.category) {
                    Some(MaterialCategory::Steel) => format!("鉄骨{name}"),
                    Some(MaterialCategory::Concrete) => format!("{name}コンクリート"),
                    _ => format!("{name}主材料"),
                };
                add(label, id);
            }
            if let Some(id) = s.rebar_material {
                let role = if part == Some(FrameSectionUse::Wall) {
                    "縦筋"
                } else {
                    "主筋"
                };
                add(format!("{name}{role}"), id);
            }
            if let Some(id) = s.shear_rebar_material {
                let role = if part == Some(FrameSectionUse::Wall) {
                    "横筋"
                } else {
                    "補強筋"
                };
                add(format!("{name}{role}"), id);
            }
        }
        rows.extend(groups);
    }
    rows
}

impl Report<'_> {
    pub(in crate::app::report) fn design_input_record(&self) -> Option<(&str, &Model)> {
        let run = self.checks.source_id.as_ref()?;
        let key = &self.sources.iter().find(|s| &s.id == run)?.snapshot_id;
        Some((key, &self.inputs.get(key)?.model))
    }

    pub(super) fn inputs(&self, materials: &mut Chapter, structure: &mut Chapter) {
        materials.note("生成時は計算書を出力した時点の入力、検定時は断面検定に使った入力です。検定結果から当時の材料を確認できるよう、内容が同じ場合も入力版別に掲載します。個別の割当は第4章の断面・配筋に示します。");
        materials.note("増分時の強度倍率は材料ごとの入力条件です。鋼材の F は板厚に応じた基準強度、鉄筋の基準は fy です。倍率は増分解析の実施や個別の部材への適用を示すものではありません。");
        structure
            .note("全体座標系。拘束条件・部材端・配筋の詳細は各入力版のJSONを参照してください。");
        let t = structure.table("計算時入力", &["入力版", "区分", "設定の参照先"]);
        for (id, input) in &self.inputs {
            let kind = match input.settings {
                CalculationSettings::Analysis { .. } => "解析",
                CalculationSettings::Design(_) => "検定",
            };
            let ptr = format!("/calculation_inputs/{id}");
            t.row(cells![id, kind, format!("{ptr}/settings")]).at(
                format!("snapshot-{id}"),
                format!("{kind}入力 {}", short(id)),
                ptr,
            );
        }
        let t = structure.table(
            "階（生成時）",
            &["階ID", "階名", "FL (mm)", "SL−FL (mm)", "地震用重量 (kN)"],
        );
        for s in &self.model.stories {
            t.row(cells![
                s.id.0,
                s.name,
                value(s.elevation),
                value(s.sl_offset_mm),
                value(s.seismic_weight.map(display::force))
            ]);
        }
        let t = structure.table(
            "節点（生成時）",
            &["節点ID", "X (mm)", "Y (mm)", "Z (mm)", "階ID"],
        );
        for n in &self.model.nodes {
            let [x, y, z] = n.coord.map(|v| display::compact(v, 2));
            t.row(cells![n.id.0, x, y, z, value(n.story.map(|s| s.0))]);
        }
        for (id, input) in &self.inputs {
            use sepika_core::dof::Dof::{Rx, Ry, Rz, Ux, Uy, Uz};
            let t = structure.table(
                format!("計算時の拘束・支点ばね　{}", short(id)),
                &[
                    "節点",
                    "固定自由度",
                    "ばね X・Y・Z (N/mm)",
                    "回転ばね X・Y・Z (N·mm/rad)",
                ],
            );
            for (i, n) in input.model.nodes.iter().enumerate() {
                let fixed = [Ux, Uy, Uz, Rx, Ry, Rz]
                    .into_iter()
                    .filter(|&d| n.restraint.is_fixed(d))
                    .map(|d| format!("{d:?}"))
                    .collect::<Vec<_>>();
                if fixed.is_empty() && n.support_spring.is_none() {
                    continue;
                }
                t.row(cells![
                    n.id.0,
                    fixed.join("・"),
                    value(n.support_spring.map(|v| format!("{:?}", &v[..3]))),
                    value(n.support_spring.map(|v| format!("{:?}", &v[3..])))
                ])
                .at(
                    format!("restraint-{id}-{}", n.id.0),
                    format!("拘束 節点 #{}", n.id.0),
                    format!("/calculation_inputs/{id}/model/nodes/{i}"),
                )
                .link(format!("snapshot-{id}"));
            }
        }
        for (key, model) in
            std::iter::once(("current", self.model)).chain(self.design_input_record())
        {
            let (scope, ptr) = if key == "current" {
                ("生成時".to_owned(), "/current".to_owned())
            } else {
                (
                    format!("検定時 {}", short(key)),
                    format!("/calculation_inputs/{key}/model"),
                )
            };
            let t = materials.table(
                &scope,
                &[
                    "ID",
                    "名称",
                    "区分",
                    "E (N/mm²)",
                    "ν",
                    "Fc (N/mm²)",
                    "fy (N/mm²)",
                    "増分時の強度倍率",
                ],
            );
            for (i, m) in model.materials.iter().enumerate() {
                t.row(cells![
                    m.id.0,
                    m.name,
                    m.category.label(),
                    display::compact(m.young, 2),
                    m.poisson,
                    value(m.fc),
                    value(m.fy),
                    material::ReportMaterial::from(m)
                        .incremental_strength_factors
                        .label()
                ])
                .at(
                    format!("material-{key}-{}", m.id.0),
                    format!("{scope} 材料 #{} {}", m.id.0, m.name),
                    format!("{ptr}/materials/{i}"),
                );
            }
            let t = materials.table(
                format!("材料の使用部位（{scope}）"),
                &["使用部位", "材料名"],
            );
            let mut used = HashSet::new();
            let by_id: BTreeMap<_, _> = model.materials.iter().map(|m| (m.id, m)).collect();
            for (i, (label, group)) in material_uses(model, &by_id).into_iter().enumerate() {
                let names = group
                    .materials
                    .iter()
                    .map(|id| {
                        by_id
                            .get(id)
                            .map_or_else(|| format!("未登録 #{}", id.0), |m| m.name.clone())
                    })
                    .collect::<BTreeSet<_>>()
                    .into_iter()
                    .collect::<Vec<_>>()
                    .join("、");
                let row = t.row(cells![label, names]);
                row.at(
                    format!("use-{key}-{i}"),
                    format!("{scope} {label}"),
                    format!("{ptr}/sections"),
                );
                for id in group.materials {
                    if by_id.contains_key(&id) {
                        row.link(format!("material-{key}-{}", id.0));
                        used.insert(id);
                    } else {
                        row.flag(true);
                    }
                }
                for id in group.sections {
                    row.link(format!("section-{key}-{}", id.0));
                }
            }
            for m in &model.materials {
                let found = used.contains(&m.id);
                materials
                    .listing(
                        "C02",
                        None,
                        format!("{scope} 材料 #{} {}", m.id.0, m.name),
                        "部材断面の使用部位",
                        if found { "記録あり" } else { "未確認" },
                        if found {
                            "規格・接合部は別途確認"
                        } else {
                            "部材断面から使用先を特定できません"
                        },
                    )
                    .evidence_id = Some(format!("material-{key}-{}", m.id.0));
            }
            let t = structure.table(
                format!("部材（{scope}）"),
                &["部材ID", "種類", "節点ID", "断面ID"],
            );
            for (i, e) in model.elements.iter().enumerate() {
                let row = t.row(cells![
                    e.id.0,
                    match e.kind {
                        sepika_core::model::ElementKind::Beam => "柱・梁",
                        sepika_core::model::ElementKind::Wall => "壁",
                        sepika_core::model::ElementKind::Brace => "ブレース",
                        sepika_core::model::ElementKind::PanelZone => "仕口パネル",
                        sepika_core::model::ElementKind::NodalSpring => "節点バネ",
                        sepika_core::model::ElementKind::Damper => "制振ダンパー",
                    },
                    format!("{:?}", e.nodes.iter().map(|n| n.0).collect::<Vec<_>>()),
                    value(e.section.map(|s| s.0))
                ]);
                row.at(
                    format!("member-{key}-{}", e.id.0),
                    format!("{scope} 部材 #{}", e.id.0),
                    format!("{ptr}/members/{i}"),
                );
                if let Some(s) = model.element_section(e) {
                    let id = format!("section-{key}-{}", s.id.0);
                    row.jump(3, &id).link(id);
                }
            }
            let t = structure.table(
                format!("断面・配筋（{scope}）"),
                &[
                    "断面ID",
                    "符号",
                    "幅 (mm)",
                    "せい (mm)",
                    "主材料ID",
                    "主筋材料ID",
                    "補強筋材料ID",
                    "断面寸法 (mm)",
                ],
            );
            for (i, s) in model.sections.iter().enumerate() {
                let shape = s
                    .shape
                    .as_ref()
                    .map_or_else(|| "—".to_owned(), |v| v.dimension_label());
                let row = t.row(cells![
                    s.id.0,
                    s.name,
                    s.width,
                    s.depth,
                    value(s.material.map(|m| m.0)),
                    value(s.rebar_material.map(|m| m.0)),
                    value(s.shear_rebar_material.map(|m| m.0)),
                    shape
                ]);
                row.at(
                    format!("section-{key}-{}", s.id.0),
                    format!("{scope} 断面 #{} {}", s.id.0, s.name),
                    format!("{ptr}/sections/{i}"),
                );
                for (column, id) in [
                    (4, s.material),
                    (5, s.rebar_material),
                    (6, s.shear_rebar_material),
                ] {
                    let Some(id) = id else { continue };
                    let target = format!("material-{key}-{}", id.0);
                    if by_id.contains_key(&id) {
                        row.jump(column, &target);
                        if !row.links.contains(&target) {
                            row.link(target);
                        }
                    }
                }
                if key != "current" {
                    row.link(format!("snapshot-{key}"));
                }
            }
            let t = structure.table(
                format!("断面性能（{scope}）"),
                &[
                    "断面ID",
                    "符号",
                    "A (cm²)",
                    "Asy (cm²)",
                    "Asz (cm²)",
                    "Iy (cm⁴)",
                    "Iz (cm⁴)",
                    "J (cm⁴)",
                ],
            );
            for (i, s) in model.sections.iter().enumerate() {
                use sepika_core::model::PropertyBasis;
                use sepika_core::units::to_display::{area_cm2, inertia_cm4};
                if matches!(
                    s.frame_use,
                    Some(FrameSectionUse::Wall | FrameSectionUse::Slab)
                ) {
                    continue;
                }
                let basis = s.property_basis;
                let property = |value: f64, source| {
                    if source == PropertyBasis::PendingShape || value <= 0. {
                        "—".into()
                    } else {
                        display::property(value)
                    }
                };
                let target = format!("section-{key}-{}", s.id.0);
                t.row(cells![
                    s.id.0,
                    s.name,
                    property(area_cm2(s.area), basis.area),
                    property(area_cm2(s.as_y), basis.as_y),
                    property(area_cm2(s.as_z), basis.as_z),
                    property(inertia_cm4(s.iy), basis.iy),
                    property(inertia_cm4(s.iz), basis.iz),
                    property(inertia_cm4(s.j), basis.j)
                ])
                .at(
                    format!("properties-{key}-{}", s.id.0),
                    format!("{scope} 断面性能 #{} {}", s.id.0, s.name),
                    format!("{ptr}/sections/{i}"),
                )
                .jump(1, &target)
                .link(target);
            }
        }
    }

    pub(super) fn report_loads(&self) -> Vec<ReportLoad<'_>> {
        use sepika_core::model::LoadCaseKind;
        self.model
            .load_cases
            .iter()
            .map(|case| {
                let basis = self
                    .info
                    .load_bases
                    .get(&case.id.0)
                    .filter(|b| b.matches(case));
                let (requirement, distribution) = match case.kind {
                    LoadCaseKind::Dead => (Some("C17"), None),
                    LoadCaseKind::Live | LoadCaseKind::LiveSeismic => (Some("C18"), Some("C18")),
                    LoadCaseKind::Snow => (Some("C20"), Some("C20")),
                    LoadCaseKind::Wind => (Some("C21"), Some("C21")),
                    LoadCaseKind::Seismic => (Some("C22"), None),
                    LoadCaseKind::Other => match basis.map(|b| b.category.as_str()) {
                        Some("特殊荷重") => (Some("C19"), Some("C24")),
                        Some("土圧・水圧等") => (Some("C23"), Some("C23")),
                        _ => (None, None),
                    },
                };
                ReportLoad {
                    case,
                    basis,
                    requirement,
                    distribution,
                }
            })
            .collect()
    }

    pub(super) fn load_cases(&self, c: &mut Chapter, cases: &[ReportLoad<'_>]) {
        use sepika_core::model::MemberLoadKind;
        c.note("生成時の入力係数と計算時の実効係数を分けて示します。Manual は手入力、Auto は準備計算、WallSelfWeight は壁版自重、SeismicAi は載荷階を記録した自動地震力です。");
        let t = c.table(
            "荷重ケース（生成時）",
            &["ケースID", "名称", "種類", "節点荷重数", "部材荷重数"],
        );
        for (i, entry) in cases.iter().enumerate() {
            let l = entry.case;
            t.row(cells![
                l.id.0,
                l.name,
                format!("{:?}", l.kind),
                l.nodal.len(),
                l.member.len()
            ])
            .at(
                format!("load-case-{i}"),
                format!("荷重 #{} {}", l.id.0, l.name),
                format!("/current/load_cases/{i}"),
            );
        }
        for (i, entry) in cases.iter().enumerate() {
            let l = entry.case;
            let basis = entry.basis;
            let case = format!("load-case-{i}");
            let label = format!("荷重 #{} {}", l.id.0, l.name);
            if let Some(id) = entry.requirement {
                let d = c.listing(
                    id,
                    SeismicDir::from_standard_case(l),
                    &label,
                    "ケース別の採用根拠",
                    if basis.is_some_and(LoadBasis::complete) {
                        "記録あり"
                    } else {
                        "要確認"
                    },
                    basis.map_or_else(
                        || "記述なし・荷重変更。算出方法と出典を確認".into(),
                        |b| format!("{}　{}　{}", b.origin, b.condition, b.source),
                    ),
                );
                d.evidence_id = basis.map(|_| format!("load-basis-{}", l.id.0));
                let empty = l.nodal.is_empty() && l.member.is_empty();
                c.listing(
                    id,
                    SeismicDir::from_standard_case(l),
                    &label,
                    "生成時の荷重",
                    if empty {
                        "明細なし"
                    } else {
                        "記録あり"
                    },
                    "採用条件・計算時の入力を要確認",
                )
                .evidence_id = Some(case.clone());
            }
            if !l.nodal.is_empty() {
                let t = c.table(
                    format!("{label}　節点荷重（全体座標系）"),
                    &[
                        "節点",
                        "名称",
                        "生成元",
                        "Fx / Fy / Fz (kN)",
                        "Mx / My / Mz (kNm)",
                    ],
                );
                for (j, n) in l.nodal.iter().enumerate() {
                    t.row(cells![
                        n.node.0,
                        n.name,
                        format!("{:?}", n.source),
                        display::vector(&n.values[..3], display::force),
                        display::vector(&n.values[3..], display::moment)
                    ])
                    .at(
                        format!("{case}-node-{j}"),
                        format!("{label} 節点 #{}", n.node.0),
                        format!("/current/load_cases/{i}/nodal/{j}"),
                    )
                    .link(&case);
                }
            }
            if !l.member.is_empty() {
                let t = c.table(
                    format!("{label}　部材荷重"),
                    &["部材", "名称", "生成元", "全体軸方向", "範囲", "位置・強度"],
                );
                for (j, m) in l.member.iter().enumerate() {
                    let force = match m.kind {
                        MemberLoadKind::Point { a, p } => {
                            format!("i端から{a:.2} mm　{} kN", display::force(p))
                        }
                        MemberLoadKind::Distributed { a, b, w1, w2 } => {
                            format!("{a:.2}～{b:.2} mm　{w1:.3}→{w2:.3} kN/m")
                        }
                    };
                    t.row(cells![
                        m.elem.0,
                        m.name,
                        format!("{:?}", m.source),
                        format!("{:?}", m.dir),
                        format!("{:?}", m.extent),
                        force
                    ])
                    .at(
                        format!("{case}-member-{j}"),
                        format!("{label} 部材 #{}", m.elem.0),
                        format!("/current/load_cases/{i}/member/{j}"),
                    )
                    .link(&case);
                }
            }
        }
    }

    pub(super) fn floor_loads(&self, c: &mut Chapter) {
        if !self.model.slabs.is_empty() {
            let t = c.table(
                "床板の用途・荷重分配（生成時）",
                &[
                    "床板",
                    "基準階ID",
                    "断面ID",
                    "室用途",
                    "分配方法",
                    "伝達方向",
                    "仕上げ等 (N/mm²)",
                ],
            );
            for (i, slab) in self.model.slabs.iter().enumerate() {
                let p = &slab.plate;
                t.row(cells![
                    slab.id.0,
                    value(slab.reference_story.map(|s| s.0)),
                    value(p.section.map(|s| s.0)),
                    value(p.usage.map(|u| format!("{u:?}"))),
                    format!("{:?}", p.method),
                    value(p.one_way.map(|v| format!("{v:?}"))),
                    p.loads
                        .iter()
                        .map(|l| format!("{} {}", l.kind, l.value))
                        .collect::<Vec<_>>()
                        .join("、")
                ])
                .at(
                    format!("slab-input-{}", slab.id.0),
                    format!("床板 #{} 入力", slab.id.0),
                    format!("/current/slabs/{i}"),
                );
            }
        }
        if self
            .model
            .stories
            .iter()
            .any(|s| s.standard_floor_load.is_some())
        {
            let t = c.table(
                "外周スラブの標準床荷重（生成時、N/mm²）",
                &["階", "固定", "床用", "小梁用", "架構用", "地震用"],
            );
            for (i, s) in self.model.stories.iter().enumerate() {
                if let Some(w) = s.standard_floor_load {
                    t.row(cells![s.name, w.dead, w.floor, w.beam, w.frame, w.seismic])
                        .at(
                            format!("perimeter-load-{i}"),
                            format!("{} 標準床荷重", s.name),
                            format!("/current/stories/{i}/standard_floor_load"),
                        );
                }
            }
        }
        self.prepared_loads(c);
        let t = c.table(
            "荷重組合せ（生成時）",
            &["組合せID", "名称", "ケースID × 入力係数", "用途"],
        );
        for l in &self.model.combinations {
            let terms = l
                .terms
                .iter()
                .map(|(id, k)| format!("{} × {k}", id.0))
                .collect::<Vec<_>>()
                .join("、");
            t.row(cells![
                l.id.0,
                l.name,
                terms,
                if l.display_only {
                    "表示専用"
                } else {
                    "検定対象"
                }
            ]);
        }
        let t = c.table(
            "計算時の組合せ",
            &["組合せ", "ケース × 実効係数", "応力源の実行ID"],
        );
        for s in &self.sources {
            for term in &s.terms {
                t.row(cells![
                    source_label(s),
                    format!("{} × {}", case_label(&term.case), term.factor),
                    term.source_id
                ])
                .source(Some(&s.id))
                .source(Some(&term.source_id));
            }
        }
    }

    fn prepared_loads(&self, c: &mut Chapter) {
        let Some(p) = self.preparation else {
            c.note("現在の入力に対応する準備計算記録がありません。");
            return;
        };
        c.note(
            "準備計算の記録です。方向別に解析で採用した値は各実行の計算時入力を参照してください。",
        );
        if !p.stories.is_empty() {
            c.note("地震用重量の未設定は準備計算で 0 と記録されます。自動算定欄の — は算定記録がないことを示します。");
            let t = c.table(
                "階別の地震用重量（準備計算）",
                &[
                    "階",
                    "床レベル (mm)",
                    "階高 (mm)",
                    "自動算定 (kN)",
                    "地震用重量 (kN)",
                    "累積重量 (kN)",
                ],
            );
            for (j, w) in p.stories.iter().enumerate() {
                t.row(cells![
                    w.name,
                    w.elevation,
                    w.height,
                    value(w.calculated_weight.map(display::force)),
                    display::force(w.weight),
                    display::force(w.cumulative_weight)
                ])
                .at(
                    format!("prep-weight-{j}"),
                    format!("{} 地震用重量", w.name),
                    format!("/preparation/stories/{j}"),
                );
            }
            for (j, w) in p.stories.iter().enumerate() {
                c.listing(
                    "C22",
                    None,
                    &w.name,
                    "階別の地震用重量",
                    "記録あり",
                    "準備計算。未設定と直接指定の有無は入力を確認",
                )
                .evidence_id = Some(format!("prep-weight-{j}"));
                if w.wall_weights.is_empty() {
                    continue;
                }
                let t = c.table(
                    "壁版の設計用重量と階への配分",
                    &[
                        "階",
                        "壁版",
                        "総重量 (kN)",
                        "階帯内 (kN)",
                        "重心 X / Y (mm)",
                    ],
                );
                for (k, wall) in w.wall_weights.iter().enumerate() {
                    t.row(cells![
                        w.name,
                        wall.plate.0,
                        display::force(wall.total.design_n),
                        display::force(wall.band.design_n),
                        format!("{:.2} / {:.2}", wall.center_xy_mm[0], wall.center_xy_mm[1])
                    ])
                    .at(
                        format!("prep-wall-{j}-{k}"),
                        format!("{} 壁版 #{} 重量", w.name, wall.plate.0),
                        format!("/preparation/stories/{j}/wall_weights/{k}"),
                    )
                    .link(format!("prep-weight-{j}"));
                }
                for (k, wall) in w.wall_weights.iter().enumerate() {
                    c.listing(
                        "C17",
                        None,
                        format!("{} 壁版 #{}", w.name, wall.plate.0),
                        "壁版重量",
                        "記録あり",
                        "準備計算",
                    )
                    .evidence_id = Some(format!("prep-wall-{j}-{k}"));
                }
            }
        }
        if !p.beam_upstands.is_empty() {
            let t = c.table(
                "梁の嵩上げ重量",
                &[
                    "支持部材",
                    "床板",
                    "区間 (mm)",
                    "幅 (mm)",
                    "体積 (mm³)",
                    "単位重量 (N/mm³)",
                    "設計用重量 (kN)",
                ],
            );
            for (j, w) in p.beam_upstands.iter().enumerate() {
                t.row(cells![
                    format!("{:?}", w.beam),
                    w.slab.0,
                    format!("{} ～ {}", w.interval_mm[0], w.interval_mm[1]),
                    w.width_mm,
                    w.volume_mm3,
                    w.design_unit_weight_n_per_mm3,
                    display::force(w.design_weight_n)
                ])
                .at(
                    format!("prep-upstand-{j}"),
                    format!("嵩上げ {:?} 床板 #{}", w.beam, w.slab.0),
                    format!("/preparation/beam_upstands/{j}"),
                );
            }
            for (j, w) in p.beam_upstands.iter().enumerate() {
                c.listing(
                    "C17",
                    None,
                    format!("{:?} 床板 #{}", w.beam, w.slab.0),
                    "嵩上げ重量",
                    "記録あり",
                    "準備計算",
                )
                .evidence_id = Some(format!("prep-upstand-{j}"));
            }
        }
        if !p.load_cases.is_empty() {
            let t = c.table(
                "荷重ケース別の外力合計（準備計算・全体座標系）",
                &[
                    "名称",
                    "種類",
                    "節点荷重数 / 部材荷重数",
                    "X (kN)",
                    "Y (kN)",
                    "Z (kN)",
                ],
            );
            for (j, w) in p.load_cases.iter().enumerate() {
                let [x, y, z] = w.sum_force.map(display::force);
                t.row(cells![
                    w.name,
                    format!("{:?}", w.kind),
                    format!("{} / {}", w.n_nodal, w.n_member),
                    x,
                    y,
                    z
                ])
                .at(
                    format!("prep-load-{j}"),
                    format!("{} 外力合計", w.name),
                    format!("/preparation/load_cases/{j}"),
                );
            }
        }
        if !p.slab_loads.is_empty() {
            let t = c.table(
                "床板の面荷重（準備計算、kN/m²）",
                &[
                    "床板",
                    "版自重",
                    "仕上げ等",
                    "床用",
                    "小梁用",
                    "架構用",
                    "地震用",
                ],
            );
            for (j, w) in p.slab_loads.iter().enumerate() {
                let load =
                    |v| display::fixed(sepika_core::units::to_display::area_load_kn_per_m2(v), 3);
                let live = |i: usize| value(w.live_n_per_mm2.map(|v| load(v[i])));
                t.row(cells![
                    w.slab.0,
                    value(w.self_weight_n_per_mm2.map(load)),
                    load(w.finish_n_per_mm2),
                    live(0),
                    live(1),
                    live(2),
                    live(3)
                ])
                .at(
                    format!("slab-load-{j}"),
                    format!("床板 #{} 荷重", w.slab.0),
                    format!("/preparation/slab_loads/{j}"),
                )
                .link(format!("slab-input-{}", w.slab.0));
            }
            for (j, w) in p.slab_loads.iter().enumerate() {
                for (id, kind, present) in [
                    ("C17", "版自重・仕上げ等", w.self_weight_n_per_mm2.is_some()),
                    ("C18", "用途別積載荷重", w.live_n_per_mm2.is_some()),
                ] {
                    c.listing(
                        id,
                        None,
                        format!("床板 #{}", w.slab.0),
                        kind,
                        if present { "記録あり" } else { "未確認" },
                        if present {
                            "準備計算"
                        } else {
                            "版の断面・材料または室用途を要確認"
                        },
                    )
                    .evidence_id = Some(format!("slab-load-{j}"));
                }
            }
        }
        if !p.girder_self_weights.is_empty() {
            let t = c.table(
                "矩形RC大梁の自重（仕上げ・付加重量・嵩上げを除く）",
                &["部材", "梁本体 (kN)", "床板重複控除 (kN)"],
            );
            for (j, w) in p.girder_self_weights.iter().enumerate() {
                t.row(cells![
                    w.element.0,
                    display::force(w.body_weight_n),
                    display::force(w.slab_overlap_weight_n)
                ])
                .at(
                    format!("weight-{j}"),
                    format!("梁 #{} 自重", w.element.0),
                    format!("/preparation/girder_self_weights/{j}"),
                );
            }
            for (j, w) in p.girder_self_weights.iter().enumerate() {
                c.listing(
                    "C17",
                    None,
                    format!("部材 #{}", w.element.0),
                    "梁自重・重複控除",
                    "記録あり",
                    "準備計算",
                )
                .evidence_id = Some(format!("weight-{j}"));
            }
        }
        let Some(s) = &p.seismic else {
            c.note(
                p.seismic_note
                    .as_deref()
                    .unwrap_or("準備計算の地震力が未記録です。"),
            );
            return;
        };
        c.table(
            "地震力の算定条件（準備計算）",
            &[
                "周期算定法",
                "T (s)",
                "地盤種別",
                "Tc (s)",
                "Rt",
                "Z",
                "C0",
                "基部せん断力 (kN)",
            ],
        )
        .row(cells![
            format!("{:?}", s.t_mode),
            s.t,
            format!("{:?}", s.soil),
            s.tc,
            s.rt,
            s.z,
            s.c0,
            display::force(s.base_shear)
        ])
        .at("prep-seismic", "準備計算 地震力", "/preparation/seismic");
        if s.clamped_negative_pi {
            c.note("準備計算で負の Pi を 0 に制限した階があります。重量分布を確認してください。");
        }
        let t = c.table(
            "地震力分布（準備計算、塔屋・地下は震度）",
            &[
                "階",
                "区分",
                "Wi (kN)",
                "ΣWj (kN)",
                "αi",
                "Ai",
                "Ci・震度",
                "Qi (kN)",
                "Pi (kN)",
            ],
        );
        for (i, v) in s.rows.iter().enumerate() {
            t.row(cells![
                v.name,
                format!("{:?}", v.level_kind),
                display::force(v.weight),
                display::force(v.cumulative_weight),
                display::fixed(v.alpha, 4),
                display::fixed(v.ai, 4),
                display::fixed(v.ci, 4),
                display::force(v.qi),
                display::force(v.pi)
            ])
            .at(
                format!("prep-ai-{i}"),
                format!("{} 地震力", v.name),
                format!("/preparation/seismic/rows/{i}"),
            )
            .link("prep-seismic");
        }
        for (i, v) in s.rows.iter().enumerate() {
            c.listing(
                "C22",
                None,
                &v.name,
                "地震力分布",
                "記録あり",
                "準備計算。方向別の採用は要確認",
            )
            .evidence_id = Some(format!("prep-ai-{i}"));
        }
    }

    pub(super) fn diagnoses(&self, c: &mut Chapter) {
        for (label, sections) in [
            ("現在の記録", self.diagnostics.as_slice()),
            ("プロジェクト保存時の記録（履歴）", self.saved_diagnostics),
        ] {
            c.note(label);
            if sections.is_empty() {
                c.note("記録なし");
            }
            for s in sections {
                let t = c.table(
                    format!("{} {}　{}", s.stage.label(), s.label, s.status.label()),
                    &[
                        "程度",
                        "コード",
                        "対象",
                        "位置",
                        "内容",
                        "件数",
                        "step",
                        "最大比",
                    ],
                );
                for g in &s.rows {
                    let d = &g.diagnostic;
                    t.row(cells![
                        g.level(),
                        d.code,
                        g.target_label(),
                        d.position.as_deref().unwrap_or(""),
                        d.message,
                        g.occurrences,
                        g.step_list(),
                        value(g.peak_ratio)
                    ]);
                }
            }
        }
    }
}

pub(super) fn short(id: &str) -> &str {
    id.get(..10).unwrap_or(id)
}

pub(super) fn source_label(s: &Source) -> String {
    format!(
        "{} {} ({})",
        load_label(&s.kind),
        s.name.as_deref().unwrap_or(""),
        short(&s.id)
    )
}

pub(super) fn case_label(case: &StaticCaseKey) -> String {
    match case {
        StaticCaseKey::Seismic(dir) => format!("地震 {dir:?}"),
        StaticCaseKey::User(id) => format!("ケース #{}", id.0),
    }
}

pub(in crate::app::report) fn load_label(key: &ResultInputKey) -> String {
    match key {
        ResultInputKey::Static(case) => case_label(case),
        ResultInputKey::Combo(id) => format!("組合せ #{}", id.0),
        ResultInputKey::Pushover(dir) => format!("静的増分解析 {dir:?}"),
        ResultInputKey::Design => "検定".into(),
        ResultInputKey::Modal => "固有値解析".into(),
        ResultInputKey::TimeHistory(id) => format!("時刻歴応答解析 #{}", id.0),
        ResultInputKey::LumpedTimeHistory(id) => format!("質点系時刻歴応答解析 #{}", id.0),
    }
}
