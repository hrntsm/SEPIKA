//! 使い方ガイドの鉄骨造2階建て事務所と電子計算書を生成する。
use sepika_app::{
    app::{App, LoadBasis, ReportInfo, ReportOptions},
    geometry::{frame_model, BaseSupport, FrameSpec},
    ids::{MaterialId, SectionId, StoryId},
    model::{
        material_presets, FrameSectionUse, LoadCaseKind, Material, Model, PlateAssignment,
        SectionShape, SlabUsage,
    },
};
use std::{error::Error, fs, path::PathBuf};

fn office() -> Result<Model, String> {
    let mut model = frame_model(&FrameSpec {
        x_spans: vec![6000.],
        y_spans: vec![4500.],
        story_heights: vec![3500., 3200.],
        story_names: vec!["1F".into(), "2F".into(), "RF".into()],
        sl_offsets_mm: vec![Some(0.); 3],
        base_support: BaseSupport::Fixed,
        slab_usage: Some(SlabUsage::Office),
        slab_concrete: "Fc21".into(),
        slab_thickness: 150.,
        ..Default::default()
    })?;
    for slab in &mut model.slabs {
        if slab.reference_story == Some(StoryId(2)) {
            slab.plate.usage = Some(SlabUsage::RoofUnused);
        }
    }
    let column = SectionId(1);
    let girder = SectionId(2);
    let presets = material_presets();
    for (id, name, usage, grade, shape) in [
        (
            column,
            "C1",
            FrameSectionUse::Column,
            "BCR295",
            SectionShape::SteelBox {
                height: 300.,
                width: 300.,
                thick: 12.,
                horizontal_thick: 12.,
                corner_r: Some(30.),
            },
        ),
        (
            girder,
            "G1",
            FrameSectionUse::Girder,
            "SN400",
            SectionShape::SteelH {
                height: 400.,
                width: 200.,
                web_thick: 8.,
                flange_thick: 13.,
                root_r: Some(13.),
            },
        ),
    ] {
        let preset = presets
            .iter()
            .find(|m| m.name == grade)
            .ok_or_else(|| format!("材料がありません　{grade}"))?;
        let material = MaterialId(model.materials.len() as u32);
        model.materials.push(Material {
            id: material,
            name: grade.into(),
            category: preset.category,
            young: preset.young,
            poisson: preset.poisson,
            density: preset.density,
            shear: None,
            fc: preset.fc,
            fy: preset.fy,
            concrete_class: Default::default(),
            strength_factor: None,
        });
        let mut section = shape.to_section(id, name.into());
        section.frame_use = Some(usage);
        section.material = Some(material);
        model.sections.push(section);
    }
    for e in &mut model.elements {
        let [a, b] = [e.nodes[0], e.nodes[1]].map(|id| model.nodes[id.0 as usize].coord[2]);
        e.section = Some(if a == b { girder } else { column });
    }
    model.rebuild_wall_assignment_regions();
    for region in &mut model.wall_assignment_regions.regions {
        region.assignment = PlateAssignment::NoPlate;
    }
    Ok(model)
}

fn report_info(model: &Model) -> ReportInfo {
    let mut info = ReportInfo {
        project: "青葉事務所　電子計算書の閲覧例".into(),
        building: "青葉事務所（架空）".into(),
        scope: "鉄骨造2階建ての架構。入力・静的解析・断面検定の記録を読むための例。".into(),
        outline: [
            ("usage", "1階・2階は事務室、屋上は非歩行用。"),
            (
                "structure",
                "鉄骨造ラーメン架構。X方向6.0 m、Y方向4.5 mの各1スパン。",
            ),
            ("above", "2"),
            ("below", "0"),
            ("penthouse", "0"),
            ("area", "27"),
            ("floor_area", "54"),
            (
                "policy",
                "固定荷重・積載荷重とX・Y方向の地震力による静的解析と断面検定。",
            ),
            (
                "assumptions",
                "柱脚固定、柱梁剛接、壁版なし。階高は1階3.5 m、2階3.2 m。",
            ),
            (
                "specifications",
                "柱C1はBCR295、梁G1はSN400。床板S15は厚さ150 mm、Fc21。",
            ),
            (
                "limits",
                "閲覧用に設定した架空の建物。敷地条件・外装・設備・基礎などの検討は含まない。",
            ),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_owned(), v.to_owned()))
        .collect(),
        ..Default::default()
    };
    for case in &model.load_cases {
        let condition = match case.kind {
            LoadCaseKind::Dead => "柱・梁と床板の自重",
            LoadCaseKind::Live => "床の室用途に応じた架構用積載荷重",
            LoadCaseKind::LiveSeismic => "床の室用途に応じた地震用積載荷重",
            LoadCaseKind::Seismic => "各階の重量と地震荷重の設定による水平力",
            _ => continue,
        };
        let mut basis = LoadBasis {
            origin: "自動生成".into(),
            condition: condition.into(),
            source: "例題モデルの準備計算".into(),
            ..Default::default()
        };
        basis.confirm(case);
        info.load_bases.insert(case.id.0, basis);
    }
    info
}

fn check(app: &App) -> Result<(), String> {
    match &app.state().scoped.last_error {
        Some(error) => Err(error.clone()),
        None => Ok(()),
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let dir = PathBuf::from(
        std::env::args_os()
            .nth(1)
            .ok_or("出力先を指定してください")?,
    );
    let mut app = App::default();
    app.load_model(office()?);
    check(&app)?;
    app.run_preparation();
    check(&app)?;
    app.run_static_all();
    check(&app)?;
    app.set_calculation_report_info(report_info(&app.state().model))?;
    fs::create_dir_all(&dir)?;
    let project = dir.join("office.ovika");
    app.save_project_to(project.clone());
    check(&app)?;

    let mut app = App::default();
    app.open_project_from(project);
    check(&app)?;
    if app.state().scoped.results.is_none() {
        return Err("例題の解析結果を復元できません".into());
    }
    let zip = dir.join("office.zip");
    app.save_calculation_report_with_options(
        &zip,
        ReportOptions {
            holding: false,
            ..Default::default()
        },
    )?;
    zip::ZipArchive::new(fs::File::open(zip)?)?.extract(dir.join("report"))?;
    Ok(())
}
