use crate::manifest::Manifest;
use sepika_core::model::Model;
use sha2::{Digest, Sha256};
use std::io::{Read, Write};
use std::path::Path;

pub const CURRENT_SCHEMA_VERSION: u32 = 1;

/// manifest への記載が必須な zip エントリ。
const REQUIRED_ENTRIES: [&str; 1] = ["model.msgpack"];

/// zip エントリ 1 個あたりの最大展開サイズ [byte]。
const MAX_ENTRY_UNCOMPRESSED: u64 = 4 * 1024 * 1024 * 1024;

#[derive(Debug, thiserror::Error)]
pub enum IoError {
    #[error("io: {0}")]
    Io(#[from] std::io::Error),
    #[error("zip: {0}")]
    Zip(String),
    #[error("decode: {0}")]
    Decode(String),
    #[error("hash mismatch for entry {0}")]
    HashMismatch(String),
    #[error("manifest missing required entry {0}")]
    MissingEntry(String),
    #[error("unsupported schema version: {0}")]
    UnsupportedVersion(u32),
    #[error("entry {0} exceeds max uncompressed size")]
    EntryTooLarge(String),
}

fn sha256_of(data: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(data);
    format!("{:x}", hasher.finalize())
}

/// zip エントリを展開サイズ上限付きで読み込む（zip 爆弾対策）。
/// ヘッダ申告サイズで早期に弾き、申告が嘘でも `take` で実バイトを上限に縛る
/// （メモリを使い切る前に止まる）。
fn read_entry_capped(
    archive: &mut zip::ZipArchive<impl Read + std::io::Seek>,
    name: &str,
    max_uncompressed_bytes: u64,
) -> Result<Vec<u8>, IoError> {
    let mut zf = archive
        .by_name(name)
        .map_err(|e| IoError::Zip(format!("missing entry {}: {}", name, e)))?;
    if zf.size() > max_uncompressed_bytes {
        return Err(IoError::EntryTooLarge(name.to_string()));
    }
    read_entry_bytes_capped(&mut zf, name, max_uncompressed_bytes)
}

fn read_entry_bytes_capped(
    reader: impl Read,
    name: &str,
    max_uncompressed_bytes: u64,
) -> Result<Vec<u8>, IoError> {
    let mut data = Vec::new();
    let read = reader
        .take(max_uncompressed_bytes + 1)
        .read_to_end(&mut data)?;
    if read as u64 > max_uncompressed_bytes {
        return Err(IoError::EntryTooLarge(name.to_string()));
    }
    Ok(data)
}

/// 準備計算の結果を格納する zip エントリ名（任意エントリ）。
pub const PREPARATION_ENTRY: &str = "preparation.msgpack";

/// 解析結果を格納する zip エントリ名（任意エントリ）。
pub const RESULTS_ENTRY: &str = "results.msgpack";

/// 解析タブの設定値（`AnalysisSettings`）を格納する zip エントリ名（任意エントリ）。
pub const ANALYSIS_SETTINGS_ENTRY: &str = "analysis_settings.msgpack";

/// モデル以外に .ovika へ同梱する付随データ。
///
/// - `preparation`・`results` はモデルから再計算できるが、再計算が高価なため
///   保存して復元するもの。
/// - `analysis_settings` はモデルから導出できない独立した設定値（時刻歴の
///   波形パラメータ・減衰モデル、固有値解析のモード数など）。同梱しないと
///   `results` を生成した条件が失われ、結果の再現性が保てない。
///
/// 中身は呼び出し側（アプリ）が msgpack へ直列化したバイト列であり、io 層は
/// 内容を解釈しない（各データの型はアプリ層にあるため）。`None` の項目は
/// エントリを書かない。書く項目は manifest に列挙してハッシュ検証の対象にする。
#[derive(Default, Clone, Copy)]
pub struct OvikaExtras<'a> {
    /// 準備計算の結果。
    pub preparation: Option<&'a [u8]>,
    /// 解析結果。
    pub results: Option<&'a [u8]>,
    /// 解析タブの設定値（`results` を生成した条件。`sepika_job::AnalysisSettings`）。
    pub analysis_settings: Option<&'a [u8]>,
}

/// [`load_ovika`] の返り値。モデルと、同梱されていれば付随データ。
pub struct OvikaContents {
    pub model: Model,
    /// 準備計算の結果（同梱がなければ `None`）。
    pub preparation: Option<Vec<u8>>,
    /// 解析結果（同梱がなければ `None`）。
    pub results: Option<Vec<u8>>,
    /// 解析タブの設定値（同梱がなければ `None`）。
    pub analysis_settings: Option<Vec<u8>>,
    pub diagnostics: Option<Vec<u8>>,
    pub report_info: Option<Vec<u8>>,
}

fn validate_wall_inputs(model: &Model) -> Result<(), IoError> {
    for section in &model.sections {
        if let Some(shape) = &section.shape {
            shape.validate_wall_bars().map_err(|reason| {
                IoError::Decode(format!("断面 {} {reason}", section.display_name()))
            })?;
        }
    }
    for plate in &model.wall_plates {
        if let Some(section) = model.wall_plate_section(plate) {
            model
                .validate_wall_reinforcement(section)
                .map_err(|reason| {
                    IoError::Decode(format!(
                        "壁版 ID {} 断面 {} {reason}",
                        plate.id.0,
                        section.display_name()
                    ))
                })?;
        }
    }
    Ok(())
}

/// モデルと派生データを .ovika へ保存する。
/// 不正な参照 ID・壁の主材料・断面性能は書込前に拒否する。
pub fn save_ovika(path: &Path, model: &Model, extras: OvikaExtras<'_>) -> Result<(), IoError> {
    save_ovika_with_records(path, model, extras, None, None)
}

pub const DIAGNOSTICS_ENTRY: &str = "diagnostics.msgpack";

const REPORT_INFO_ENTRY: &str = "report_info.msgpack";

/// 診断と計算書の記述も同じマニフェストで検証する。
pub fn save_ovika_with_records(
    path: &Path,
    model: &Model,
    extras: OvikaExtras<'_>,
    diagnostics: Option<&[u8]>,
    report_info: Option<&[u8]>,
) -> Result<(), IoError> {
    let tmp_path = path.with_extension("ovika.tmp");
    write_ovika(
        || Ok(std::fs::File::create(&tmp_path)?),
        model,
        extras,
        diagnostics,
        report_info,
    )?
    .sync_all()?;
    std::fs::rename(&tmp_path, path)?;
    sync_parent_dir(path)?;
    Ok(())
}

pub fn write_ovika<W: Write + std::io::Seek>(
    writer: impl FnOnce() -> Result<W, IoError>,
    model: &Model,
    extras: OvikaExtras<'_>,
    diagnostics: Option<&[u8]>,
    report_info: Option<&[u8]>,
) -> Result<W, IoError> {
    model
        .validate_wall_plate_openings()
        .map_err(IoError::Decode)?;
    model
        .validate_reference_ids()
        .map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_standard_seismic_cases()
        .map_err(IoError::Decode)?;
    model
        .validate_wall_primary_materials()
        .map_err(IoError::Decode)?;
    model
        .validate_frame_connections()
        .map_err(IoError::Decode)?;
    validate_wall_inputs(model)?;
    model
        .validate_frame_node_counts()
        .map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_section_properties()
        .map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_section_uses()
        .map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_member_load_extents()
        .map_err(IoError::Decode)?;

    let model_bytes = rmp_serde::to_vec_named(model).map_err(|e| IoError::Decode(e.to_string()))?;
    let model_hash = sha256_of(&model_bytes);

    let mut entries = vec![crate::manifest::EntryHash {
        name: "model.msgpack".to_string(),
        sha256: model_hash,
    }];
    let extra_entries = [
        (PREPARATION_ENTRY, extras.preparation),
        (RESULTS_ENTRY, extras.results),
        (ANALYSIS_SETTINGS_ENTRY, extras.analysis_settings),
        (DIAGNOSTICS_ENTRY, diagnostics),
        (REPORT_INFO_ENTRY, report_info),
    ];
    for (name, data) in extra_entries {
        if let Some(data) = data {
            entries.push(crate::manifest::EntryHash {
                name: name.to_string(),
                sha256: sha256_of(data),
            });
        }
    }

    let manifest = Manifest {
        schema_version: CURRENT_SCHEMA_VERSION,
        units: "internal: N-mm-s".to_string(),
        created_by: "SEPIKA".to_string(),
        entries,
    };

    let manifest_bytes =
        serde_json::to_vec_pretty(&manifest).map_err(|e| IoError::Decode(e.to_string()))?;

    {
        let f = writer()?;
        let mut zip = zip::ZipWriter::new(f);
        let opts = zip::write::FileOptions::<()>::default()
            .compression_method(zip::CompressionMethod::Deflated);

        zip.start_file("manifest.json", opts)
            .map_err(|e| IoError::Zip(e.to_string()))?;
        zip.write_all(&manifest_bytes)?;

        zip.start_file("model.msgpack", opts)
            .map_err(|e| IoError::Zip(e.to_string()))?;
        zip.write_all(&model_bytes)?;

        for (name, data) in extra_entries {
            if let Some(data) = data {
                zip.start_file(name, opts)
                    .map_err(|e| IoError::Zip(e.to_string()))?;
                zip.write_all(data)?;
            }
        }

        zip.finish().map_err(|e| IoError::Zip(e.to_string()))
    }
}

/// rename というディレクトリエントリ変更自体を永続化する（Unix のみ。
/// Windows はディレクトリを fsync できないため no-op）。
#[cfg(unix)]
fn sync_parent_dir(path: &Path) -> std::io::Result<()> {
    let parent = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    std::fs::File::open(parent)?.sync_all()
}

#[cfg(not(unix))]
fn sync_parent_dir(_path: &Path) -> std::io::Result<()> {
    Ok(())
}

/// モデルと、同梱されていれば付随データ（準備計算の結果・解析結果・解析タブの
/// 設定値）を読み込む。該当エントリを持たないファイル（それらが最新でない状態で
/// 保存したプロジェクト）では [`OvikaContents`] の該当項目が `None` になる。
/// 参照 ID や壁の主材料に不備があれば付随データを返す前に拒否する。
pub fn load_ovika(path: &Path) -> Result<OvikaContents, IoError> {
    read_ovika(std::fs::File::open(path)?)
}
pub fn read_ovika(f: impl Read + std::io::Seek) -> Result<OvikaContents, IoError> {
    let mut archive = zip::ZipArchive::new(f).map_err(|e| IoError::Zip(e.to_string()))?;

    let manifest_bytes = read_entry_capped(&mut archive, "manifest.json", MAX_ENTRY_UNCOMPRESSED)?;
    let manifest: Manifest =
        serde_json::from_slice(&manifest_bytes).map_err(|e| IoError::Decode(e.to_string()))?;

    if manifest.schema_version != CURRENT_SCHEMA_VERSION {
        return Err(IoError::UnsupportedVersion(manifest.schema_version));
    }

    for required in REQUIRED_ENTRIES {
        if !manifest.entries.iter().any(|e| e.name == required) {
            return Err(IoError::MissingEntry(required.to_string()));
        }
    }

    let mut model_data = None;
    let mut preparation = None;
    let mut results = None;
    let mut analysis_settings = None;
    let mut diagnostics = None;
    let mut report_info = None;
    for entry in &manifest.entries {
        let data = read_entry_capped(&mut archive, &entry.name, MAX_ENTRY_UNCOMPRESSED)?;
        let actual_hash = sha256_of(&data);
        if actual_hash != entry.sha256 {
            return Err(IoError::HashMismatch(entry.name.clone()));
        }
        match entry.name.as_str() {
            "model.msgpack" => model_data = Some(data),
            PREPARATION_ENTRY => preparation = Some(data),
            RESULTS_ENTRY => results = Some(data),
            ANALYSIS_SETTINGS_ENTRY => analysis_settings = Some(data),
            DIAGNOSTICS_ENTRY => diagnostics = Some(data),
            REPORT_INFO_ENTRY => report_info = Some(data),
            _ => {}
        }
    }

    let model_data = model_data.ok_or_else(|| IoError::MissingEntry("model.msgpack".into()))?;

    let model: Model =
        rmp_serde::from_slice(&model_data).map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_wall_plate_openings()
        .map_err(IoError::Decode)?;
    model
        .validate_reference_ids()
        .map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_standard_seismic_cases()
        .map_err(IoError::Decode)?;
    model
        .validate_wall_primary_materials()
        .map_err(IoError::Decode)?;
    model
        .validate_frame_connections()
        .map_err(IoError::Decode)?;
    validate_wall_inputs(&model)?;
    model
        .validate_frame_node_counts()
        .map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_section_properties()
        .map_err(|e| IoError::Decode(e.to_string()))?;

    model
        .validate_section_uses()
        .map_err(|e| IoError::Decode(e.to_string()))?;
    model
        .validate_member_load_extents()
        .map_err(IoError::Decode)?;

    Ok(OvikaContents {
        model,
        preparation,
        results,
        analysis_settings,
        diagnostics,
        report_info,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::*;
    use sepika_core::model::*;
    use sepika_core::section_shape::*;

    #[test]
    fn member_end_sections_roundtrip_rc_cutoff_lengths() {
        let path = crate::test_util::test_tmp().join("rc-member-cutoffs.ovika");
        for (shape, usage, ..) in rc_purpose_shapes() {
            let mut model = make_rich_model();
            model.elements[0].kind = ElementKind::Beam;
            model.elements[0].section = Some(SectionId(0));
            model.sections[0] = shape.to_section(SectionId(0), "中央".into());
            model.sections[0].frame_use = Some(usage);
            let mut end = shape.to_section(SectionId(1), "端部".into());
            end.frame_use = Some(usage);
            model.sections.push(end);
            model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), None]);
            if usage == FrameSectionUse::Girder {
                model.set_rc_girder_cutoff_lengths(
                    ElemId(0),
                    [
                        [Some(1800.), None],
                        [Some(1750.), Some(1700.)],
                        [None, Some(2150.)],
                    ],
                );
            } else {
                model.set_rc_column_cutoff_lengths(ElemId(0), [Some(1100.), Some(800.)]);
            }
            save_ovika(&path, &model, OvikaExtras::default()).unwrap();
            let loaded = load_ovika(&path).unwrap().model;
            assert_eq!(
                loaded.rc_member_cutoff(ElemId(0)),
                model.rc_member_cutoff(ElemId(0))
            );
            assert!(loaded.eq_ignoring_dofmap(&model));
        }
    }

    #[test]
    fn member_end_sections_roundtrip_and_reject_dangling_references() {
        let mut model = make_rich_model();
        model.elements[0].kind = ElementKind::Beam;
        model.elements[0].section = Some(SectionId(0));
        model.sections[0].frame_use = Some(FrameSectionUse::Girder);
        for (id, height) in [(1, 450.), (2, 500.)] {
            let mut section = SectionShape::SteelH {
                root_r: Some(13.),
                height,
                width: 200.,
                web_thick: 9.,
                flange_thick: 12.,
            }
            .to_section(SectionId(id), format!("G{id}"));
            section.frame_use = Some(FrameSectionUse::Girder);
            model.sections.push(section);
        }
        let path = crate::test_util::test_tmp().join("member-end-sections.ovika");
        for ends in [
            [Some(SectionId(1)), None],
            [Some(SectionId(1)), Some(SectionId(2))],
        ] {
            model.set_member_end_sections(ElemId(0), ends);
            save_ovika(&path, &model, OvikaExtras::default()).unwrap();
            let loaded = load_ovika(&path).unwrap().model;
            assert_eq!(loaded.member_end_sections(ElemId(0)), ends);
            assert!(loaded.eq_ignoring_dofmap(&model));
        }
        let before = std::fs::read(&path).unwrap();
        model.set_member_end_sections(ElemId(0), [None, Some(SectionId(94))]);
        assert!(
            matches!(save_ovika(&path,&model,OvikaExtras::default()),Err(IoError::Decode(reason)) if reason.contains("SectionId(94)"))
        );
        assert_eq!(std::fs::read(&path).unwrap(), before);
        let bytes = rmp_serde::to_vec_named(&model).unwrap();
        let mut manifest = read_manifest(&path);
        manifest.entries[0].sha256 = sha256_of(&bytes);
        write_zip_with_manifest(&path, &manifest, &bytes);
        assert!(
            matches!(load_ovika(&path),Err(IoError::Decode(reason)) if reason.contains("SectionId(94)"))
        );
    }

    #[test]
    fn ovika_rejects_duplicate_load_case_numbers_without_overwriting() {
        let mut model = make_3node_model();
        model.load_cases = default_load_cases().into_iter().take(2).collect();
        model.load_cases[0].id = LoadCaseId(7);
        model.load_cases[1].id = LoadCaseId(0);
        let dir = crate::test_util::test_tmp();
        let path = dir.join("unique-load-case-numbers.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        assert_eq!(
            load_ovika(&path).unwrap().model.load_cases,
            model.load_cases
        );
        let original = std::fs::read(&path).unwrap();

        model.load_cases[1].id = LoadCaseId(7);
        let duplicate = "荷重ケース番号 7 が重複";
        assert!(matches!(
            save_ovika(&path, &model, OvikaExtras::default()),
            Err(IoError::Decode(reason)) if reason.contains(duplicate)
        ));
        assert_eq!(std::fs::read(&path).unwrap(), original);

        let invalid_path = dir.join("duplicate-load-case-numbers.ovika");
        let bytes = rmp_serde::to_vec_named(&model).unwrap();
        let mut manifest = read_manifest(&path);
        manifest.entries[0].sha256 = sha256_of(&bytes);
        write_zip_with_manifest(&invalid_path, &manifest, &bytes);
        assert!(matches!(
            load_ovika(&invalid_path),
            Err(IoError::Decode(reason)) if reason.contains(duplicate)
        ));
    }

    #[test]
    fn ovika_rejects_invalid_standard_seismic_cases_on_save_and_load() {
        let mut model = make_3node_model();
        model.load_cases = default_load_cases();
        let dir = crate::test_util::test_tmp();
        let path = dir.join("standard-seismic-valid.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let original = std::fs::read(&path).unwrap();

        for (duplicate, expected) in [
            (false, "Ai 地震力の自動生成専用"),
            (true, "標準地震荷重ケース「EX」が重複"),
        ] {
            let mut invalid = model.clone();
            if duplicate {
                invalid.load_cases[4].name = EX_CASE_NAME.into();
            } else {
                invalid.load_cases[3].nodal.push(NodalLoad::manual(
                    NodeId(1),
                    [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                ));
            }
            assert!(matches!(
                save_ovika(&path, &invalid, OvikaExtras::default()),
                Err(IoError::Decode(reason)) if reason.contains(expected)
            ));
            assert_eq!(std::fs::read(&path).unwrap(), original);

            let invalid_path = dir.join(format!("standard-seismic-invalid-{duplicate}.ovika"));
            let bytes = rmp_serde::to_vec_named(&invalid).unwrap();
            let mut manifest = read_manifest(&path);
            manifest.entries[0].sha256 = sha256_of(&bytes);
            write_zip_with_manifest(&invalid_path, &manifest, &bytes);
            assert!(matches!(
                load_ovika(&invalid_path),
                Err(IoError::Decode(reason)) if reason.contains(expected)
            ));
        }
    }

    #[test]
    fn steel_wall_plate_is_rejected_by_project_save_and_load() {
        let mut model = make_rich_model();
        model.materials.push(Material {
            id: MaterialId(0),
            name: "SN400B".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
            concrete_class: Default::default(),
            approved_rebar: Default::default(),
            strength_factor: None,
        });
        model.sections[0].material = Some(MaterialId(0));
        let path = crate::test_util::test_tmp().join("steel-wall-primary.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let original = std::fs::read(&path).unwrap();

        model.wall_plates[0].section = Some(SectionId(0));
        assert!(matches!(
            save_ovika(&path, &model, OvikaExtras::default()),
            Err(IoError::Decode(reason))
                if reason.contains("鋼板壁版 ID 0") && reason.contains("重量は荷重として入力")
        ));
        assert_eq!(std::fs::read(&path).unwrap(), original);

        let bytes = rmp_serde::to_vec_named(&model).unwrap();
        let manifest = Manifest {
            schema_version: CURRENT_SCHEMA_VERSION,
            units: "internal: N-mm-s".into(),
            created_by: "test".into(),
            entries: vec![crate::manifest::EntryHash {
                name: "model.msgpack".into(),
                sha256: sha256_of(&bytes),
            }],
        };
        write_zip_with_manifest(&path, &manifest, &bytes);
        assert!(matches!(
            load_ovika(&path),
            Err(IoError::Decode(reason))
                if reason.contains("鋼板壁版 ID 0") && reason.contains("重量は荷重として入力")
        ));
    }

    #[test]
    fn legacy_plate_inputs_and_generated_tip_loads_are_rejected_on_project_load() {
        use serde_json::json;
        let mut normal = serde_json::to_value(make_rich_model()).unwrap();
        normal["slabs"] = json!([{
            "id": 0, "plate": {"method": "TriTrapezoid"},
            "reference_story": null, "vertical_eccentricity_mm": null
        }]);
        normal["load_cases"] = json!([{
            "id": 0, "name": "設備", "kind": "Other", "nodal": [], "member": []
        }]);
        let line = json!({"Line": {"nodes": [0, 1], "span": [0.0, 1.0], "transfer": "Anchor"}});
        for (label, path, field, value, reason) in [
            (
                "point-slab",
                "/slabs/0",
                "shape",
                json!({"Attached": {
                    "anchor": {"Point": 0}, "extent": [1000.0, 1000.0]
                }}),
                "shape",
            ),
            (
                "line-slab",
                "/slabs/0",
                "shape",
                json!({"Attached": {
                    "anchor": line.clone(), "extent": [1000.0, 1000.0]
                }}),
                "shape",
            ),
            (
                "line-wall",
                "/wall_plates/0",
                "shape",
                json!({"Attached": {
                    "anchor": line, "extent": [1000.0, 1000.0]
                }}),
                "shape",
            ),
            (
                "floor-wall",
                "/wall_plates/0",
                "shape",
                json!({"Attached": {
                    "anchor": {"FloorRegion": {"nodes": [0, 1]}}, "extent": null
                }}),
                "shape",
            ),
            (
                "enclosed-slab",
                "/slabs/0",
                "shape",
                json!("Enclosed"),
                "shape",
            ),
            (
                "enclosed-wall",
                "/wall_plates/0",
                "shape",
                json!("Enclosed"),
                "shape",
            ),
            ("empty-tip", "/slabs/0", "tip_loads", json!([]), "tip_loads"),
            (
                "tip",
                "/slabs/0",
                "tip_loads",
                json!([
                    {"case": 0, "intensity": 2.0, "direction": "NegZ"}
                ]),
                "tip_loads",
            ),
            (
                "misc-wall",
                "/stress_cfg",
                "misc_wall_n",
                json!(1.0),
                "misc_wall_n",
            ),
            (
                "generated-tip",
                "/load_cases/0",
                "member",
                json!([{
                    "elem": 0, "name": "", "dir": [0.0, 0.0, -1.0], "source": "SlabTip",
                    "kind": {"Point": {"a": 100.0, "p": 2.0}}
                }]),
                "SlabTip",
            ),
        ] {
            let mut legacy = normal.clone();
            legacy.pointer_mut(path).unwrap()[field] = value;
            let model_bytes = rmp_serde::to_vec_named(&legacy).unwrap();
            let file = crate::test_util::test_tmp().join(format!("old-plates-{label}.ovika"));
            let manifest = Manifest {
                schema_version: CURRENT_SCHEMA_VERSION,
                units: "internal: N-mm-s".into(),
                created_by: "legacy-plate-test".into(),
                entries: vec![crate::manifest::EntryHash {
                    name: "model.msgpack".into(),
                    sha256: sha256_of(&model_bytes),
                }],
            };
            write_zip_with_manifest(&file, &manifest, &model_bytes);
            let error = load_ovika(&file).err().unwrap();
            assert!(
                matches!(&error, IoError::Decode(message) if message.contains(reason)),
                "{label}: {error}"
            );
        }
    }

    #[test]
    fn removed_member_attributes_are_rejected_on_project_load() {
        let model = make_rich_model();
        for (field, label, attrs) in [
            ("brb_attrs", "empty", serde_json::json!([])),
            (
                "brb_attrs",
                "assigned",
                serde_json::json!([{
                    "elem": 0,
                    "allowable_axial_short": 1_000_000.0,
                    "critical_length": 4400.0,
                    "length_reduction": 300.0
                }]),
            ),
            ("pca_attrs", "empty", serde_json::json!([])),
            (
                "pca_attrs",
                "assigned",
                serde_json::json!([{
                    "elem": 0,
                    "mu": 0.6,
                    "pw_joint": 0.002,
                    "sigma_y_joint": 345.0,
                    "joint_depth_from_top": 150.0
                }]),
            ),
        ] {
            let path = crate::test_util::test_tmp().join(format!("removed-{field}-{label}.ovika"));
            let mut value = serde_json::to_value(&model).unwrap();
            value[field] = attrs;
            let bytes = rmp_serde::to_vec_named(&value).unwrap();
            let manifest = Manifest {
                schema_version: CURRENT_SCHEMA_VERSION,
                units: "internal: N-mm-s".into(),
                created_by: "legacy-member-attributes-fixture".into(),
                entries: vec![crate::manifest::EntryHash {
                    name: "model.msgpack".into(),
                    sha256: sha256_of(&bytes),
                }],
            };
            write_zip_with_manifest(&path, &manifest, &bytes);
            let error = load_ovika(&path).err().unwrap();
            assert!(
                matches!(&error, IoError::Decode(reason) if reason.contains("unknown field") && reason.contains(field)),
                "{field} {label}: {error}"
            );
        }
    }

    #[test]
    fn ovika_rejects_removed_quantity_settings_without_losing_structural_input() {
        let model = make_rich_model();
        let path = crate::test_util::test_tmp().join("removed-quantity-settings.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        assert!(load_ovika(&path).unwrap().model.eq_ignoring_dofmap(&model));

        let mut legacy = serde_json::to_value(&model).unwrap();
        assert!(legacy.get("quantity_cfg").is_none());
        for anchorage_dia_factor in [35.0, 42.0] {
            legacy["quantity_cfg"] = serde_json::json!({
                "anchorage_dia_factor": anchorage_dia_factor,
                "assumed_wall_bar_dia": 10.0,
                "beam_main_ratio": 0.008,
                "beam_stirrup_ratio": 0.001,
                "slab_rebar_ratio": 0.01,
            });
            let bytes = rmp_serde::to_vec_named(&legacy).unwrap();
            let manifest = Manifest {
                schema_version: CURRENT_SCHEMA_VERSION,
                units: "internal: N-mm-s".into(),
                created_by: "legacy-quantity-settings-fixture".into(),
                entries: vec![crate::manifest::EntryHash {
                    name: "model.msgpack".into(),
                    sha256: sha256_of(&bytes),
                }],
            };
            write_zip_with_manifest(&path, &manifest, &bytes);
            assert!(
                matches!(load_ovika(&path), Err(IoError::Decode(reason)) if reason.contains("unknown field") && reason.contains("quantity_cfg"))
            );
        }
    }

    #[test]
    fn removed_bearing_element_is_rejected_on_project_load() {
        let path = crate::test_util::test_tmp().join("removed-bearing.ovika");
        let mut value = serde_json::to_value(make_rich_model()).unwrap();
        value["elements"][0]["kind"] = serde_json::json!("Isolator");
        let bytes = rmp_serde::to_vec_named(&value).unwrap();
        let manifest = Manifest {
            schema_version: CURRENT_SCHEMA_VERSION,
            units: "internal: N-mm-s".into(),
            created_by: "legacy-bearing-fixture".into(),
            entries: vec![crate::manifest::EntryHash {
                name: "model.msgpack".into(),
                sha256: sha256_of(&bytes),
            }],
        };
        write_zip_with_manifest(&path, &manifest, &bytes);
        let error = load_ovika(&path).err().unwrap();
        assert!(
            matches!(&error, IoError::Decode(reason) if reason.contains("Isolator") && reason.contains("unknown variant")),
            "{error}"
        );
    }

    #[test]
    fn supported_dampers_keep_their_kind_and_properties_on_project_roundtrip() {
        for kind in [DamperKind::Maxwell, DamperKind::HystereticBilinear] {
            let mut model = make_rich_model();
            model.elements[0].kind = ElementKind::Damper;
            let props = DamperProps {
                kind,
                kd: 150_000.0,
                c0: 1750.0,
                alpha: 0.7,
                qy: 60_000.0,
                k2_ratio: 0.08,
                ..Default::default()
            };
            model.damper_attrs.push(DamperAttr {
                elem: ElemId(0),
                props,
            });
            let path = crate::test_util::test_tmp().join(format!("damper-{kind:?}.ovika"));
            save_ovika(&path, &model, OvikaExtras::default()).unwrap();
            let loaded = load_ovika(&path).unwrap().model;
            assert_eq!(loaded.elements[0].kind, ElementKind::Damper);
            assert_eq!(loaded.damper_props(ElemId(0)), Some(props));
        }
    }

    #[test]
    fn removed_member_hysteresis_is_rejected_in_both_saved_slots() {
        for removed in ["KarsanJirsa", "TsujiYamada"] {
            for slot in ["rule", "rule_th"] {
                let path = crate::test_util::test_tmp()
                    .join(format!("removed-hysteresis-{removed}-{slot}.ovika"));
                let mut model = Model::default();
                model.set_member_hysteresis(ElemId(0), HysteresisModel::OriginOriented);
                let mut value = serde_json::to_value(&model).unwrap();
                value["member_hysteresis_attrs"][0][slot] = serde_json::json!(removed);
                let bytes = rmp_serde::to_vec_named(&value).unwrap();
                let manifest = Manifest {
                    schema_version: CURRENT_SCHEMA_VERSION,
                    units: "internal: N-mm-s".into(),
                    created_by: "legacy-hysteresis-fixture".into(),
                    entries: vec![crate::manifest::EntryHash {
                        name: "model.msgpack".into(),
                        sha256: sha256_of(&bytes),
                    }],
                };
                write_zip_with_manifest(&path, &manifest, &bytes);
                let error = load_ovika(&path).err().unwrap();
                assert!(
                    matches!(&error, IoError::Decode(reason) if reason.contains(removed) && reason.contains("unknown variant")),
                    "{slot}: {error}"
                );
            }
        }
    }

    #[test]
    fn seven_registered_uses_round_trip_and_missing_use_does_not_overwrite() {
        use sepika_core::ids::SectionId;
        use sepika_core::model::Section;
        let mut model = Model::default();
        for (id, usage) in FrameSectionUse::ALL.into_iter().enumerate() {
            let mut sec = Section::zero(SectionId(id as u32), usage.label().into());
            sec.frame_use = Some(usage);
            model.sections.push(sec);
        }
        let path = crate::test_util::test_tmp().join("seven-section-uses.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let original = std::fs::read(&path).unwrap();
        let loaded = load_ovika(&path).unwrap().model;
        assert_eq!(loaded.sections, model.sections);

        model.sections[0].frame_use = None;
        let error = save_ovika(&path, &model, OvikaExtras::default()).unwrap_err();
        assert!(error.to_string().contains("SectionId(0)") && error.to_string().contains("用途"));
        assert_eq!(std::fs::read(&path).unwrap(), original);
        let bytes = rmp_serde::to_vec_named(&model).unwrap();
        let manifest = Manifest {
            schema_version: CURRENT_SCHEMA_VERSION,
            created_by: "test".into(),
            units: "internal: N-mm-s".into(),
            entries: vec![crate::manifest::EntryHash {
                name: "model.msgpack".into(),
                sha256: sha256_of(&bytes),
            }],
        };
        write_zip_with_manifest(&path, &manifest, &bytes);
        assert!(load_ovika(&path)
            .err()
            .unwrap()
            .to_string()
            .contains("用途"));
    }

    #[test]
    fn ovika_rejects_secondary_kind_in_the_wrong_collection() {
        let path = crate::test_util::test_tmp().join("secondary-wrong-collection.ovika");
        save_ovika(&path, &Model::default(), OvikaExtras::default()).unwrap();
        let original = std::fs::read(&path).unwrap();
        for assigned in [false, true] {
            let mut model = Model::default();
            let kind = if assigned {
                SecondaryMemberKind::Post
            } else {
                SecondaryMemberKind::Beam
            };
            model.sections.push(Section {
                frame_use: Some(kind.section_use()),
                ..Section::zero(SectionId(0), "二次材".into())
            });
            let member = SecondaryMember {
                id: SecondaryMemberId(42),
                kind,
                section: Some(SectionId(0)),
                ends: SecondaryMemberEnds::Detached([[0.0; 3], [1000.0, 0.0, 0.0]]),
                ..Default::default()
            };
            if assigned {
                let mut region = FloorRegion::new(FloorRegionId(0), vec![]);
                region.secondary_beams.push(member);
                model.floor_regions.push(region);
            } else {
                model.unassigned_posts.push(member);
            }
            let invalid = |reason: &str| {
                reason.contains("SecondaryMemberId(42)") && reason.contains("格納先")
            };
            assert!(
                matches!(save_ovika(&path, &model, OvikaExtras::default()), Err(IoError::Decode(reason)) if invalid(&reason))
            );
            assert_eq!(std::fs::read(&path).unwrap(), original);
            let bytes = rmp_serde::to_vec_named(&model).unwrap();
            let manifest = Manifest {
                schema_version: CURRENT_SCHEMA_VERSION,
                created_by: "test".into(),
                units: "internal: N-mm-s".into(),
                entries: vec![crate::manifest::EntryHash {
                    name: "model.msgpack".into(),
                    sha256: sha256_of(&bytes),
                }],
            };
            let invalid_path = path.with_file_name("secondary-wrong-collection-input.ovika");
            write_zip_with_manifest(&invalid_path, &manifest, &bytes);
            assert!(
                matches!(load_ovika(&invalid_path), Err(IoError::Decode(reason)) if invalid(&reason))
            );
        }
    }

    fn rc_purpose_shapes() -> Vec<(
        SectionShape,
        FrameSectionUse,
        SecondaryMemberKind,
        &'static str,
    )> {
        vec![
            (
                SectionShape::RcBeamRect {
                    b: 300.0,
                    d: 500.0,
                    rebar: RcBeamRebar {
                        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                        top: vec![3],
                        bottom: vec![4],
                        cover: 40.0,
                        stirrup: BeamStirrup {
                            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                            pitch: 150.0,
                            legs: 2,
                        },
                    },
                },
                FrameSectionUse::Girder,
                SecondaryMemberKind::Post,
                "RC 梁用断面は大梁・小梁専用",
            ),
            (
                SectionShape::RcColumnRect {
                    b: 600.0,
                    d: 600.0,
                    rebar: RcRectColumnRebar {
                        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(19.0),
                        x: vec![4],
                        y: vec![4],
                        cover: 40.0,
                        hoop: RectColumnHoop {
                            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                            pitch: 150.0,
                            legs_x: 2,
                            legs_y: 2,
                        },
                    },
                },
                FrameSectionUse::Column,
                SecondaryMemberKind::Beam,
                "RC 柱用断面は柱・間柱専用",
            ),
            (
                SectionShape::RcColumnCircle {
                    d: 600.0,
                    rebar: RcCircleColumnRebar {
                        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(19.0),
                        count: 12,
                        cover: 40.0,
                        hoop: CircleColumnHoop {
                            kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                            pitch: 150.0,
                        },
                    },
                },
                FrameSectionUse::Column,
                SecondaryMemberKind::Beam,
                "RC 柱用断面は柱・間柱専用",
            ),
        ]
    }

    #[test]
    fn ovika_records_circle_hoop_kind_and_keeps_unknown_input_distinct() {
        let dir = crate::test_util::test_tmp();
        let path = dir.join("circle-hoop-kinds.ovika");
        let mut model = Model::default();
        for (index, kind) in [
            CircleColumnHoopKind::SingleSpiral,
            CircleColumnHoopKind::WeldedClosed,
            CircleColumnHoopKind::Other,
        ]
        .into_iter()
        .enumerate()
        {
            let shape = SectionShape::RcColumnCircle {
                d: 600.0,
                rebar: RcCircleColumnRebar {
                    main_dia: RebarSize::Standard(StandardRebar::D19),
                    count: 12,
                    cover: 40.0,
                    hoop: CircleColumnHoop {
                        dia: RebarSize::Standard(StandardRebar::D10),
                        pitch: 100.0,
                        kind,
                    },
                },
            };
            let mut section = shape.to_section(SectionId(index as u32), format!("C{}", index + 1));
            section.frame_use = Some(FrameSectionUse::Column);
            model.sections.push(section);
        }
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let saved_kinds = |model: &Model| -> Vec<_> {
            model
                .sections
                .iter()
                .map(|section| {
                    section
                        .shape
                        .as_ref()
                        .unwrap()
                        .circle_column_rebar()
                        .unwrap()
                        .hoop
                        .kind
                })
                .collect()
        };
        assert_eq!(
            saved_kinds(&load_ovika(&path).unwrap().model),
            vec![
                CircleColumnHoopKind::SingleSpiral,
                CircleColumnHoopKind::WeldedClosed,
                CircleColumnHoopKind::Other,
            ]
        );

        let mut value = serde_json::to_value(&model).unwrap();
        let hoop = &mut value["sections"][0]["shape"]["RcColumnCircle"]["rebar"]["hoop"];
        hoop.as_object_mut().unwrap().remove("kind").unwrap();
        let bytes = rmp_serde::to_vec_named(&value).unwrap();
        let mut manifest = read_manifest(&path);
        manifest.entries[0].sha256 = sha256_of(&bytes);
        let unspecified_path = dir.join("circle-hoop-kind-unspecified.ovika");
        write_zip_with_manifest(&unspecified_path, &manifest, &bytes);
        assert_eq!(
            saved_kinds(&load_ovika(&unspecified_path).unwrap().model)[0],
            CircleColumnHoopKind::Other
        );
    }

    #[test]
    fn rc_purpose_rejects_save_and_correctly_hashed_load_without_overwriting_existing_file() {
        let path = crate::test_util::test_tmp().join("rc-purpose-preserved.ovika");
        save_ovika(&path, &make_3node_model(), OvikaExtras::default()).unwrap();
        let original = std::fs::read(&path).unwrap();
        for (index, (shape, correct, wrong_kind, reason)) in
            rc_purpose_shapes().into_iter().enumerate()
        {
            shape.validate_rebar().unwrap();
            for mode in 0..9 {
                let mut model = make_3node_model();
                let mut section = shape.clone().to_section(SectionId(0), "RC用途検証".into());
                section.frame_use = if mode == 0 {
                    Some(if correct == FrameSectionUse::Girder {
                        FrameSectionUse::Column
                    } else {
                        FrameSectionUse::Girder
                    })
                } else if mode % 2 == 0 {
                    Some(correct)
                } else {
                    None
                };
                model.sections.push(section);
                if mode >= 5 {
                    if mode <= 6 {
                        model.slabs.push(Slab {
                            id: SlabId(0),
                            plate: SlabPlate {
                                section: Some(SectionId(0)),
                                ..Default::default()
                            },
                            reference_story: None,
                            vertical_eccentricity_mm: None,
                        });
                    } else {
                        model.wall_plates.push(WallPlate {
                            opening_height_uses_beam_tops: false,
                            id: WallPlateId(0),
                            section: Some(SectionId(0)),
                            self_weight_shares: Vec::new(),
                            opening_weight: 0.0,
                            openings: Vec::new(),
                            loads: Vec::new(),
                            slit: Default::default(),
                            dl_support: None,
                        });
                    }
                } else if mode != 0 {
                    let sm = SecondaryMember {
                        display_local_axis: None,
                        id: SecondaryMemberId(674),
                        kind: wrong_kind,
                        ends: SecondaryMemberEnds::Detached([[0.0; 3], [1000.0, 0.0, 0.0]]),
                        section: Some(SectionId(0)),
                        name: "逆用途".into(),
                        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                        gravity_end_shares: None,
                        post_distances: None,
                        lateral_bracing_exclusions: None,
                    };
                    match (wrong_kind, mode <= 2) {
                        (SecondaryMemberKind::Beam, true) => model.unassigned_beams.push(sm),
                        (SecondaryMemberKind::Post, true) => model.unassigned_posts.push(sm),
                        (SecondaryMemberKind::Beam, false) => {
                            let mut region = FloorRegion::new(FloorRegionId(0), vec![]);
                            region.secondary_beams.push(sm);
                            model.floor_regions.push(region);
                        }
                        (SecondaryMemberKind::Post, false) => {
                            let mut region = WallRegion::new(WallRegionId(0), vec![]);
                            region.posts.push(sm);
                            model.wall_regions.push(region);
                        }
                    }
                }
                let expected = |message: &str| {
                    if mode % 2 != 0 {
                        return message.contains("SectionId(0)")
                            && message.contains("用途が未指定");
                    }
                    message.contains(reason)
                        && (mode < 5
                            || (message.contains("SectionId(0)")
                                && message.contains(if mode <= 6 {
                                    "SlabId(0)"
                                } else {
                                    "WallPlateId(0)"
                                })))
                };
                let before = model.clone();
                assert!(
                    matches!(save_ovika(&path, &model, OvikaExtras::default()), Err(IoError::Decode(message)) if expected(&message)),
                    "shape={index} mode={mode}"
                );
                assert_eq!(std::fs::read(&path).unwrap(), original);
                assert!(model.eq_ignoring_dofmap(&before));
                let bytes = rmp_serde::to_vec_named(&model).unwrap();
                let manifest = Manifest {
                    schema_version: CURRENT_SCHEMA_VERSION,
                    units: "internal: N-mm-s".into(),
                    created_by: "rc-purpose-fixture".into(),
                    entries: vec![crate::manifest::EntryHash {
                        name: "model.msgpack".into(),
                        sha256: sha256_of(&bytes),
                    }],
                };
                let invalid_path =
                    path.with_file_name(format!("rc-purpose-invalid-{index}-{mode}.ovika"));
                write_zip_with_manifest(&invalid_path, &manifest, &bytes);
                assert!(
                    matches!(load_ovika(&invalid_path), Err(IoError::Decode(message)) if expected(&message)),
                    "shape={index} mode={mode}"
                );
            }
        }
    }

    #[test]
    fn noncanonical_secondary_ids_reject_persistence_while_rc_purpose_is_inspectable() {
        let path = crate::test_util::test_tmp().join("rc-purpose-noncanonical-preserved.ovika");
        save_ovika(&path, &Model::default(), OvikaExtras::default()).unwrap();
        let original = std::fs::read(&path).unwrap();
        for (index, (shape, usage, wrong_kind, reason)) in
            rc_purpose_shapes().into_iter().enumerate()
        {
            shape.validate_rebar().unwrap();
            for id in [SectionId(7), SectionId(1)] {
                for assigned in [false, true] {
                    let mut section = shape.clone().to_section(id, "RC用途".into());
                    section.frame_use = Some(usage);
                    let mut model = Model {
                        sections: vec![section],
                        ..Default::default()
                    };
                    if id == SectionId(1) {
                        model.sections.push(Section {
                            frame_use: Some(FrameSectionUse::Girder),
                            ..Section::zero(SectionId(9), "別ID".into())
                        });
                    }
                    let sm = SecondaryMember {
                        display_local_axis: None,
                        id: SecondaryMemberId(674),
                        kind: wrong_kind,
                        ends: SecondaryMemberEnds::Detached([[0.0; 3], [1000.0, 0.0, 0.0]]),
                        section: Some(id),
                        name: "逆用途".into(),
                        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                        gravity_end_shares: None,
                        post_distances: None,
                        lateral_bracing_exclusions: None,
                    };
                    match (wrong_kind, assigned) {
                        (SecondaryMemberKind::Beam, false) => model.unassigned_beams.push(sm),
                        (SecondaryMemberKind::Post, false) => model.unassigned_posts.push(sm),
                        (SecondaryMemberKind::Beam, true) => {
                            let mut region = FloorRegion::new(FloorRegionId(0), vec![]);
                            region.secondary_beams.push(sm);
                            model.floor_regions.push(region);
                        }
                        (SecondaryMemberKind::Post, true) => {
                            let mut region = WallRegion::new(WallRegionId(0), vec![]);
                            region.posts.push(sm);
                            model.wall_regions.push(region);
                        }
                    }
                    let before = model.clone();
                    let expected = |message: &str| {
                        message.contains(reason)
                            && message.contains("SecondaryMemberId(674)")
                            && message.contains(&format!("SectionId({})", id.0))
                    };
                    assert!(expected(
                        &model.validate_section_uses().unwrap_err().to_string()
                    ));
                    let expected = |message: &str| {
                        message.contains("sections[0]")
                            && message.contains(&format!("SectionId({})", id.0))
                    };
                    assert!(
                        matches!(save_ovika(&path, &model, OvikaExtras::default()), Err(IoError::Decode(message)) if expected(&message))
                    );
                    assert_eq!(std::fs::read(&path).unwrap(), original);
                    assert!(model.eq_ignoring_dofmap(&before));
                    let bytes = rmp_serde::to_vec_named(&model).unwrap();
                    let manifest = Manifest {
                        schema_version: CURRENT_SCHEMA_VERSION,
                        units: "internal: N-mm-s".into(),
                        created_by: "rc-purpose-noncanonical-fixture".into(),
                        entries: vec![crate::manifest::EntryHash {
                            name: "model.msgpack".into(),
                            sha256: sha256_of(&bytes),
                        }],
                    };
                    let invalid_path = path.with_file_name(format!(
                        "rc-purpose-noncanonical-{index}-{}-{assigned}.ovika",
                        id.0
                    ));
                    write_zip_with_manifest(&invalid_path, &manifest, &bytes);
                    let container = std::fs::read(&invalid_path).unwrap();
                    assert!(
                        matches!(load_ovika(&invalid_path), Err(IoError::Decode(message)) if expected(&message))
                    );
                    assert_eq!(std::fs::read(&invalid_path).unwrap(), container);
                }
            }
        }
        let general = Model {
            sections: vec![Section {
                frame_use: Some(FrameSectionUse::Post),
                ..Section::zero(SectionId(0), "直接入力".into())
            }],
            unassigned_posts: vec![SecondaryMember {
                id: SecondaryMemberId(674),
                kind: SecondaryMemberKind::Post,
                section: Some(SectionId(0)),
                ..SecondaryMember::default()
            }],
            ..Default::default()
        };
        save_ovika(&path, &general, OvikaExtras::default()).unwrap();
        let loaded = load_ovika(&path).unwrap().model;
        assert!(loaded.eq_ignoring_dofmap(&general));
    }

    #[test]
    fn issue635_save_and_correctly_hashed_load_reject_invalid_fixed_distance() {
        let mut model = make_3node_model();
        model.nodes[1].coord = [6000.0, 0.0, 0.0];
        model.elements.push(ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: vec![NodeId(0), NodeId(1)].into(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
        model.load_cases = default_load_cases();
        let path = crate::test_util::test_tmp().join("issue635-invalid-fixed.ovika");
        model.load_cases[0].member = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 1000.0,
                b: 3000.0,
                w1: 1.0,
                w2: -1.0,
            },
        )];
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let original = std::fs::read(&path).unwrap();
        for (a, b) in [
            (7000.0, 8000.0),
            (-1000.0, 1000.0),
            (0.0, 6000.5),
            (0.0, 6001.5),
        ] {
            model.load_cases[0].member[0].kind = MemberLoadKind::Distributed {
                a,
                b,
                w1: 1.0,
                w2: -1.0,
            };
            let reason = model.validate_member_load_extents().unwrap_err();
            assert!(
                matches!(save_ovika(&path,&model,OvikaExtras::default()),Err(IoError::Decode(message)) if message==reason)
            );
            assert_eq!(std::fs::read(&path).unwrap(), original);
            let bytes = rmp_serde::to_vec_named(&model).unwrap();
            let manifest = Manifest {
                schema_version: CURRENT_SCHEMA_VERSION,
                units: "internal: N-mm-s".into(),
                created_by: "independent-635-fixture".into(),
                entries: vec![crate::manifest::EntryHash {
                    name: "model.msgpack".into(),
                    sha256: sha256_of(&bytes),
                }],
            };
            let invalid_path = path.with_file_name(format!("issue635-invalid-{b}.ovika"));
            write_zip_with_manifest(&invalid_path, &manifest, &bytes);
            assert!(
                matches!(load_ovika(&invalid_path),Err(IoError::Decode(message)) if message==reason)
            );
        }
    }

    #[test]
    fn full_length_and_fixed_extent_roundtrip_without_numeric_inference() {
        let mut model = make_3node_model();
        model.nodes[1].coord = [8000.0, 0.0, 0.0];
        model.elements.push(ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: vec![NodeId(0), NodeId(1)].into(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
        model.load_cases = default_load_cases();
        let mut full = MemberLoad::full_length_uniform(ElemId(0), [0.0, 0.0, -1.0], 8000.0, 10.0);
        full.name = "機器".into();
        let fixed = MemberLoad::manual(ElemId(0), [0.0, 0.0, -1.0], full.kind.clone());
        model.load_cases[0].member = vec![full, fixed];
        let path = crate::test_util::test_tmp().join("member-load-extents.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let loaded = load_ovika(&path).unwrap().model;
        assert_eq!(loaded.nodes, model.nodes);
        assert_eq!(loaded.load_cases, model.load_cases);
        assert_eq!(
            loaded.load_cases[0].member[0].extent,
            MemberLoadExtent::FullLengthUniform
        );
        assert_eq!(
            loaded.load_cases[0].member[1].extent,
            MemberLoadExtent::FixedDistance
        );
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn surface_radii_ovika_roundtrip() {
        let mut model = Model::default();
        for radius in [None, Some(0.0), Some(13.0)] {
            for shape in [
                SectionShape::SteelH {
                    height: 400.0,
                    width: 200.0,
                    web_thick: 8.0,
                    flange_thick: 13.0,
                    root_r: radius,
                },
                SectionShape::SteelBox {
                    height: 400.0,
                    width: 300.0,
                    thick: 12.0,
                    horizontal_thick: 12.0,
                    corner_r: radius,
                },
            ] {
                let id = SectionId(model.sections.len() as u32);
                model.sections.push(
                    shape
                        .input_section(id, format!("フィレット半径・角R{}", id.0))
                        .unwrap(),
                );
                model.sections[id.index()].frame_use = Some(FrameSectionUse::Column);
            }
        }
        let path = crate::test_util::test_tmp().join("surface_radii.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let loaded = load_ovika(&path).unwrap().model;
        assert!(model.eq_ignoring_dofmap(&loaded));
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn frame_method_input_requires_names_and_defaults_only_when_omitted() {
        use serde_json::json;

        let mut model = make_rich_model();
        model.elements[0].kind = ElementKind::Beam;
        let path = crate::test_util::test_tmp().join("frame-method.ovika");
        for (kind, method, expected) in [
            (json!("Beam"), None, Some(ForceRegime::ByRole)),
            (
                json!("Beam"),
                Some(json!("Fiber")),
                Some(ForceRegime::Fiber),
            ),
            (
                json!("Beam"),
                Some(json!("ConcentratedSpring")),
                Some(ForceRegime::ConcentratedSpring),
            ),
            (json!("Beam"), Some(json!(0)), None),
            (json!("Beam"), Some(json!(1)), None),
            (json!("Beam"), Some(json!(null)), None),
            (json!("Beam"), Some(json!("Unknown")), None),
            (json!("Beam"), Some(json!("ByRole")), None),
            (json!(1), None, None),
            (json!({"Brace": {"tension_only": true}}), None, None),
        ] {
            let mut input = serde_json::to_value(&model).unwrap();
            let elem = input["elements"][0].as_object_mut().unwrap();
            elem.insert("kind".into(), kind);
            elem.remove("force_regime");
            if let Some(method) = method {
                elem.insert("force_regime".into(), method);
            }
            let bytes = rmp_serde::to_vec_named(&input).unwrap();
            let manifest = Manifest {
                schema_version: CURRENT_SCHEMA_VERSION,
                units: "internal: N-mm-s".into(),
                created_by: "test".into(),
                entries: vec![crate::manifest::EntryHash {
                    name: "model.msgpack".into(),
                    sha256: sha256_of(&bytes),
                }],
            };
            write_zip_with_manifest(&path, &manifest, &bytes);
            let decoded = rmp_serde::from_slice::<Model>(&bytes);
            match expected {
                Some(method) => {
                    let loaded = load_ovika(&path).unwrap().model;
                    for model in [decoded.unwrap(), loaded] {
                        assert_eq!(model.elements[0].kind, ElementKind::Beam);
                        assert_eq!(model.elements[0].force_regime, method);
                        let encoded = serde_json::to_value(&model.elements[0]).unwrap();
                        assert_eq!(
                            encoded.get("force_regime").is_none(),
                            method == ForceRegime::ByRole
                        );
                    }
                }
                None => {
                    assert!(decoded.is_err(), "{:?}", input["elements"][0]);
                    assert!(matches!(load_ovika(&path), Err(IoError::Decode(_))));
                }
            }
        }
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn frame_node_counts_reject_save_without_overwrite_and_correct_hash_load() {
        for (kind_index, kind) in [ElementKind::Beam, ElementKind::Brace]
            .into_iter()
            .enumerate()
        {
            let mut model = make_3node_model();
            model.elements.push(ElementData {
                id: ElemId(0),
                kind,
                nodes: vec![NodeId(0), NodeId(1)].into(),
                section: None,
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed; 2],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            });
            let path = crate::test_util::test_tmp().join(format!("issue562-{kind_index}.ovika"));
            save_ovika(&path, &model, OvikaExtras::default()).unwrap();
            let original = std::fs::read(&path).unwrap();
            load_ovika(&path).unwrap();
            for nodes in [
                vec![],
                vec![NodeId(0)],
                vec![NodeId(0), NodeId(2), NodeId(1)],
                vec![NodeId(0), NodeId(1), NodeId(2), NodeId(0)],
                vec![NodeId(0), NodeId(0)],
            ] {
                model.elements[0].nodes = nodes.into();
                let reason = model.validate_frame_node_counts().unwrap_err().to_string();
                assert!(
                    matches!(save_ovika(&path, &model, OvikaExtras::default()), Err(IoError::Decode(message)) if message == reason)
                );
                assert_eq!(std::fs::read(&path).unwrap(), original);
                let bytes = rmp_serde::to_vec_named(&model).unwrap();
                let manifest = Manifest {
                    schema_version: CURRENT_SCHEMA_VERSION,
                    units: "internal: N-mm-s".into(),
                    created_by: "independent-562-fixture".into(),
                    entries: vec![crate::manifest::EntryHash {
                        name: "model.msgpack".into(),
                        sha256: sha256_of(&bytes),
                    }],
                };
                let invalid_path = path.with_extension("invalid.ovika");
                write_zip_with_manifest(&invalid_path, &manifest, &bytes);
                assert!(
                    matches!(load_ovika(&invalid_path), Err(IoError::Decode(message)) if message == reason)
                );
            }
        }
    }

    fn make_3node_model() -> Model {
        Model {
            nodes: vec![
                Node {
                    id: NodeId(0),
                    coord: [0.0, 0.0, 0.0],
                    restraint: Dof6Mask::FREE,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(1),
                    coord: [1000.0, 0.0, 0.0],
                    restraint: Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(2),
                    coord: [2000.0, 0.0, 0.0],
                    restraint: Dof6Mask::PINNED,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
            ],
            ..Default::default()
        }
    }

    /// 特徴あるフィールドを一通り持つモデル。`save_ovika` / `load_ovika` を共有する
    /// 個別の往復テストを 1 本へ統合するための fixture。
    ///
    /// - 断面 shape（`SectionShape::SteelH`）
    /// - 一般ブレース要素（`ElementKind::Brace`）
    /// - スラブ厚・二次部材の次安定 ID・壁版・未割当二次部材
    fn make_rich_model() -> Model {
        let mut model = make_3node_model();
        model.slab_thickness = 150.0;
        model.next_secondary_member_id = 7;
        model.wall_plates.push(sepika_core::model::WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: vec![0.75, 0.25, 0.0],
            id: sepika_core::ids::WallPlateId(0),
            section: None,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        });
        model
            .unassigned_posts
            .push(sepika_core::model::SecondaryMember {
                display_local_axis: None,
                id: sepika_core::ids::SecondaryMemberId(0),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                gravity_end_shares: Some([0.75, 0.25]),
                post_distances: None,
                lateral_bracing_exclusions: None,
                kind: sepika_core::model::SecondaryMemberKind::Post,
                ends: sepika_core::model::SecondaryMemberEnds::Detached([
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                ]),
                section: None,
                name: "P1".into(),
            });

        let shape = SectionShape::SteelH {
            root_r: Some(13.0),
            height: 400.0,
            width: 200.0,
            web_thick: 9.0,
            flange_thick: 12.0,
        };
        model
            .sections
            .push(shape.to_section(SectionId(0), "H-400x200x9x12".to_string()));
        model.sections[0].frame_use = Some(FrameSectionUse::Brace);

        model.elements.push(ElementData {
            id: ElemId(0),
            kind: ElementKind::Brace,
            nodes: smallvec::smallvec![NodeId(0), NodeId(2)],
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Pinned, EndCondition::Pinned],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });

        model
    }

    /// テスト用: manifest.json を読み出して復元する。
    fn read_manifest(path: &Path) -> Manifest {
        let f = std::fs::File::open(path).unwrap();
        let mut ar = zip::ZipArchive::new(f).unwrap();
        let mut mb = Vec::new();
        ar.by_name("manifest.json")
            .unwrap()
            .read_to_end(&mut mb)
            .unwrap();
        serde_json::from_slice(&mb).unwrap()
    }

    #[test]
    fn saved_model_fields_are_named_and_order_independent() {
        #[derive(serde::Deserialize)]
        struct ReorderedModel {
            slab_thickness: f64,
            #[serde(default)]
            added_field: bool,
            nodes: Vec<ReorderedNode>,
        }
        #[derive(serde::Deserialize)]
        struct ReorderedNode {
            coord: [f64; 3],
            id: NodeId,
        }
        let mut model = make_3node_model();
        model.slab_thickness = 123.0;
        let path = crate::test_util::test_tmp().join("named_model.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let mut archive = zip::ZipArchive::new(std::fs::File::open(&path).unwrap()).unwrap();
        let mut bytes = Vec::new();
        archive
            .by_name("model.msgpack")
            .unwrap()
            .read_to_end(&mut bytes)
            .unwrap();
        let fields: ReorderedModel = rmp_serde::from_slice(&bytes).unwrap();
        assert_eq!(fields.slab_thickness, model.slab_thickness);
        assert!(!fields.added_field);
        assert_eq!(fields.nodes[1].id, model.nodes[1].id);
        assert_eq!(fields.nodes[1].coord, model.nodes[1].coord);
        let loaded = load_ovika(&path).unwrap().model;
        loaded.validate().unwrap();
        assert!(model.eq_ignoring_dofmap(&loaded));
    }

    #[test]
    fn named_node_reads_added_default_field() {
        #[derive(serde::Serialize)]
        struct NodeWithoutSupportSpring {
            story: Option<StoryId>,
            mass: Option<[f64; 6]>,
            restraint: Dof6Mask,
            coord: [f64; 3],
            id: NodeId,
        }
        let bytes = rmp_serde::to_vec_named(&NodeWithoutSupportSpring {
            story: None,
            mass: None,
            restraint: Dof6Mask::FIXED,
            coord: [100.0, 200.0, 300.0],
            id: NodeId(7),
        })
        .unwrap();
        let node: Node = rmp_serde::from_slice(&bytes).unwrap();
        assert_eq!(node.id, NodeId(7));
        assert_eq!(node.coord, [100.0, 200.0, 300.0]);
        assert_eq!(node.restraint, Dof6Mask::FIXED);
        assert!(node.support_spring.is_none());
    }

    #[test]
    fn corrupt_model_with_matching_hash_returns_decode_error() {
        let path = crate::test_util::test_tmp().join("corrupt_model.ovika");
        save_ovika(&path, &make_3node_model(), OvikaExtras::default()).unwrap();
        let mut manifest = read_manifest(&path);
        let corrupt = [0xc1];
        manifest
            .entries
            .iter_mut()
            .find(|e| e.name == "model.msgpack")
            .unwrap()
            .sha256 = sha256_of(&corrupt);
        write_zip_with_manifest(&path, &manifest, &corrupt);
        assert!(matches!(load_ovika(&path), Err(IoError::Decode(_))));
    }

    #[test]
    fn ovika_rejects_unknown_model_and_story_fields_after_hash_validation() {
        let dir = crate::test_util::test_tmp();
        let path = dir.join("unknown-model-fields.ovika");
        let model = Model {
            stories: vec![sepika_core::model::Story::new(
                sepika_core::ids::StoryId(0),
                "1F".into(),
                Some(0.0),
                Some(0.0),
            )],
            ..Default::default()
        };
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        assert!(load_ovika(&path).unwrap().model.eq_ignoring_dofmap(&model));
        let clean = read_manifest(&path);
        for (field, story) in [("stb_strengths", false), ("source_story", true)] {
            let mut input = serde_json::to_value(&model).unwrap();
            let object = if story {
                &mut input["stories"][0]
            } else {
                &mut input
            };
            object[field] = serde_json::Value::Null;
            let bytes = rmp_serde::to_vec_named(&input).unwrap();
            let mut manifest = clean.clone();
            manifest
                .entries
                .iter_mut()
                .find(|e| e.name == "model.msgpack")
                .unwrap()
                .sha256 = sha256_of(&bytes);
            write_zip_with_manifest(&path, &manifest, &bytes);
            assert!(matches!(
                load_ovika(&path),
                Err(IoError::Decode(reason)) if reason.contains("unknown field") && reason.contains(field)
            ));
        }
    }

    #[test]
    #[ignore = "実モデルの codec 比較計測。release・単独で実行する"]
    fn measure_real_model_msgpack() {
        use std::hint::black_box;
        use std::time::Instant;
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../sepika-app/tests/fixtures/full_model.ovika");
        let model = load_ovika(&path).unwrap().model;
        model.validate().unwrap();
        println!(
            "nodes={} elements={} secondary={} floor_regions={} sections={}",
            model.nodes.len(),
            model.elements.len(),
            model.beams().count(),
            model.floor_regions.len(),
            model.sections.len()
        );
        let dir = crate::test_util::test_tmp();
        let named_path = dir.join("measure_named.ovika");
        let positional_path = dir.join("measure_positional.ovika");
        save_ovika(&named_path, &model, OvikaExtras::default()).unwrap();
        let mut manifest = read_manifest(&named_path);
        for named in [false, true] {
            let encode = || {
                if named {
                    rmp_serde::to_vec_named(black_box(&model))
                } else {
                    rmp_serde::to_vec(black_box(&model))
                }
                .unwrap()
            };
            let bytes = encode();
            let path = if named { &named_path } else { &positional_path };
            if !named {
                manifest
                    .entries
                    .iter_mut()
                    .find(|e| e.name == "model.msgpack")
                    .unwrap()
                    .sha256 = sha256_of(&bytes);
                write_zip_with_manifest(path, &manifest, &bytes);
            }
            let loaded = load_ovika(path).unwrap().model;
            loaded.validate().unwrap();
            assert!(model.eq_ignoring_dofmap(&loaded));
            for _ in 0..10 {
                black_box(encode());
                black_box(rmp_serde::from_slice::<Model>(&bytes).unwrap());
            }
            let mut enc = Vec::new();
            let mut dec = Vec::new();
            for _ in 0..7 {
                let start = Instant::now();
                for _ in 0..1000 {
                    black_box(encode());
                }
                enc.push(start.elapsed().as_secs_f64() * 1e6 / 1000.0);
                let start = Instant::now();
                for _ in 0..1000 {
                    black_box(rmp_serde::from_slice::<Model>(black_box(&bytes)).unwrap());
                }
                dec.push(start.elapsed().as_secs_f64() * 1e6 / 1000.0);
            }
            enc.sort_by(f64::total_cmp);
            dec.sort_by(f64::total_cmp);
            println!("named={named} msgpack_bytes={} ovika_bytes={} encode_us median={:.3} range={:.3}..{:.3} decode_us median={:.3} range={:.3}..{:.3}",
                bytes.len(), std::fs::metadata(path).unwrap().len(), enc[3], enc[0], enc[6], dec[3], dec[0], dec[6]);
        }
    }

    #[test]
    fn test_roundtrip_preserves_rich_model() {
        let mut model = make_rich_model();
        model.multi_opening_mode = sepika_core::model::MultiOpeningMode::Auto;
        model.load_cfg = Some(sepika_core::model::LoadCfg {
            dampers: vec![sepika_core::model::DamperSpec {
                elem: ElemId(0),
                total_weight: 19613.3,
            }],
            ..Default::default()
        });
        model.stories = [0.0, 3000.0]
            .into_iter()
            .enumerate()
            .map(|(i, elevation)| sepika_core::model::Story {
                wall_weights: Vec::new(),
                id: sepika_core::ids::StoryId(i as u32),
                name: format!("{}F", i + 1),
                elevation: Some(elevation),
                sl_offset_mm: Some(0.0),
                node_ids: vec![],
                seismic_weight: None,
                weight_override: None,
                structure: Default::default(),
                level_kind: Default::default(),
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.001 * (i + 1) as f64,
                fireproof: StoryFireproof {
                    steel_kind: FireproofKind::Spray,
                    steel_column_area_weight: 0.001 * (i + 1) as f64,
                    steel_beam_area_weight: 0.002,
                },
            })
            .collect();
        let dir = crate::test_util::test_tmp();
        let path = dir.join("p_rich_roundtrip.ovika");
        model.stories[1].dynamic_mass = Some(sepika_core::model::StoryDynamicMass {
            horizontal_inertia_t_mm2: [0.0; 3],
            mass_equiv_weight_n: 19613.3,
            center_xy_mm: [0.0, 0.0],
            inertia_t_mm2: 8000000.0,
            lumped_mass: Some(sepika_core::model::StoryLumpedMass {
                master: NodeId(0),
                mass_method: sepika_core::model::MassMethod::CorrectedLumped,
                mass: Some([2.0, 2.0, 0.0, 0.0, 0.0, 8000000.0]),
                damper_weight_n: 19613.3,
            }),
        });
        model.damper_mass_generation = Some(
            model
                .capture_damper_mass_generation(
                    &[model.nodes[0].clone()],
                    &[sepika_core::model::Constraint::rigid_diaphragm(
                        sepika_core::ids::StoryId(1),
                        NodeId(0),
                        vec![NodeId(1)],
                    )],
                    &vec![Some(sepika_core::ids::StoryId(1)); model.nodes.len()],
                    &model.stories,
                )
                .unwrap(),
        );
        assert_eq!(
            model.damper_mass_generation.as_ref().unwrap().inputs.len(),
            1
        );
        assert_eq!(
            model
                .damper_mass_generation
                .as_ref()
                .unwrap()
                .placements
                .len(),
            1
        );
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let back = load_ovika(&path).unwrap().model;
        let manifest = read_manifest(&path);
        assert_eq!(back.load_cfg, model.load_cfg);
        assert_eq!(back.damper_mass_generation, model.damper_mass_generation);
        assert_eq!(
            back.damper_mass_generation.as_ref().unwrap().dynamic_masses,
            vec![
                (model.stories[0].id, model.stories[0].dynamic_mass),
                (model.stories[1].id, model.stories[1].dynamic_mass)
            ]
        );
        assert_eq!(manifest.schema_version, 1);
        assert_eq!(manifest.created_by, "SEPIKA");
        assert_eq!(manifest.entries.len(), 1);
        assert_eq!(manifest.entries[0].name, "model.msgpack");
        let file = std::fs::File::open(&path).unwrap();
        let archive = zip::ZipArchive::new(file).unwrap();
        assert_eq!(
            archive.file_names().collect::<Result<Vec<_>, _>>().unwrap(),
            ["manifest.json", "model.msgpack"]
        );

        assert_eq!(back.nodes.len(), model.nodes.len());
        assert_eq!(
            back.stories, model.stories,
            "階共通柱仕上げ面重量を保存読込で保持する"
        );
        assert_eq!(
            back.slab_thickness, model.slab_thickness,
            "床スラブ厚は往復で保持される"
        );
        assert_eq!(
            back.next_secondary_member_id, model.next_secondary_member_id,
            "二次部材の次安定 ID は往復で保持される"
        );
        assert_eq!(back.sections.len(), 1);
        assert!(
            matches!(back.sections[0].shape, Some(SectionShape::SteelH { .. })),
            "断面 shape の種別が往復で保持される"
        );
        assert_eq!(back.sections[0].shape, model.sections[0].shape);
        assert_eq!(back.elements.len(), 1);
        assert_eq!(
            back.elements[0].kind,
            ElementKind::Brace,
            "一般ブレースの構造体バリアントが往復で保持される"
        );
        assert_eq!(back.wall_plates, model.wall_plates);
        assert_eq!(back.unassigned_posts, model.unassigned_posts);
        assert!(model.eq_ignoring_dofmap(&back));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn 指定なし生成記録の保存往復は未生成と区別する() {
        let mut model = make_rich_model();
        assert!(model.damper_mass_generation.is_none());
        model.damper_mass_generation = Some(Default::default());
        let dir = crate::test_util::test_tmp();
        let path = dir.join("empty_damper_generation.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let back = load_ovika(&path).unwrap().model;
        assert_eq!(back.damper_mass_generation, Some(Default::default()));
    }

    #[test]
    fn property_basis_roundtrip_keeps_individual_inputs_and_radius_updates() {
        use sepika_core::ids::SectionId;
        use sepika_core::model::{PropertyBasis, SectionPropertyBasis};
        use sepika_core::section_shape::SectionShape;
        let shape = SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 9.0,
            flange_thick: 12.0,
            root_r: Some(13.0),
        };
        let mut section = shape.to_section(SectionId(0), "G1".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        section.area = 123.0;
        section.property_basis.area = PropertyBasis::Supplied;
        let mut supplied = section.clone();
        supplied.id = SectionId(1);
        supplied.name = "入力値".into();
        supplied.property_basis = SectionPropertyBasis::default();
        let mut model = make_rich_model();
        model.sections = vec![section.clone(), supplied.clone()];
        let dir = crate::test_util::test_tmp();
        let path = dir.join("individual_property_basis.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let loaded = load_ovika(&path).unwrap().model;
        assert_eq!(loaded.sections, model.sections);
        let updated = loaded.sections[0].with_surface_radius(Some(20.0)).unwrap();
        assert_eq!(updated.area, 123.0);
        assert_ne!(updated.iy, section.iy);
        assert_ne!(updated.iz, section.iz);
        let updated = loaded.sections[1].with_surface_radius(None).unwrap();
        assert_eq!(updated.area, supplied.area);
        assert_eq!(updated.iy, supplied.iy);
        assert_eq!(updated.iz, supplied.iz);
    }

    #[test]
    fn malformed_zip_is_rejected_without_changing_input() {
        let path = crate::test_util::test_tmp().join("malformed_archive.ovika");
        let bytes = b"this is not a ZIP archive";
        std::fs::write(&path, bytes).unwrap();

        assert!(matches!(load_ovika(&path), Err(IoError::Zip(_))));
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn entry_size_limit_accepts_boundary_and_rejects_larger_header() {
        let path = crate::test_util::test_tmp().join("entry_header_limit.ovika");
        let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
        writer
            .start_file("payload", zip::write::SimpleFileOptions::default())
            .unwrap();
        writer.write_all(b"12345678").unwrap();
        writer.finish().unwrap();
        let mut archive = zip::ZipArchive::new(std::fs::File::open(&path).unwrap()).unwrap();

        assert_eq!(
            read_entry_capped(&mut archive, "payload", 8).unwrap(),
            b"12345678"
        );
        assert!(matches!(
            read_entry_capped(&mut archive, "payload", 7),
            Err(IoError::EntryTooLarge(name)) if name == "payload"
        ));
        drop(archive);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn false_entry_size_is_rejected_by_zip_reader() {
        let path = crate::test_util::test_tmp().join("entry_actual_limit.ovika");
        let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
        writer
            .start_file(
                "payload",
                zip::write::SimpleFileOptions::default()
                    .compression_method(zip::CompressionMethod::Deflated),
            )
            .unwrap();
        writer.write_all(&[b'x'; 64]).unwrap();
        writer.finish().unwrap();
        let mut bytes = std::fs::read(&path).unwrap();
        let central = bytes
            .windows(4)
            .position(|signature| signature == b"PK\x01\x02")
            .unwrap();
        // ZIP の中央ディレクトリの展開サイズは先頭から24 byte目の4 byte。
        // 正しい申告値のままではヘッダー検査で拒否され、ZIP reader の虚偽申告検査に到達しない。
        bytes[central + 24..central + 28].copy_from_slice(&1u32.to_le_bytes());
        std::fs::write(&path, bytes).unwrap();
        let mut archive = zip::ZipArchive::new(std::fs::File::open(&path).unwrap()).unwrap();
        assert_eq!(archive.by_name("payload").unwrap().size(), 1);

        let result = read_entry_capped(&mut archive, "payload", 8);
        assert!(
            matches!(&result, Err(IoError::Io(error)) if error.kind() == std::io::ErrorKind::InvalidData),
            "{result:?}"
        );
        drop(archive);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn actual_entry_bytes_stop_at_one_byte_above_limit() {
        let mut reader = std::io::repeat(b'x').take(64);

        assert!(matches!(
            read_entry_bytes_capped(&mut reader, "payload", 8),
            Err(IoError::EntryTooLarge(name)) if name == "payload"
        ));
        assert_eq!(reader.limit(), 55);
        assert_eq!(
            read_entry_bytes_capped(&b"12345678"[..], "payload", 8).unwrap(),
            b"12345678"
        );
    }

    #[test]
    fn test_hash_mismatch() {
        let model = make_3node_model();
        let dir = crate::test_util::test_tmp();
        let path = dir.join("p_hash.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();

        let bad_manifest = Manifest {
            schema_version: CURRENT_SCHEMA_VERSION,
            units: "internal: N-mm-s".to_string(),
            created_by: "test".to_string(),
            entries: vec![crate::manifest::EntryHash {
                name: "model.msgpack".to_string(),
                sha256: "badhash".to_string(),
            }],
        };
        write_zip_with_manifest(&path, &bad_manifest, &[0u8; 4]);

        let result = load_ovika(&path);
        assert!(matches!(result, Err(IoError::HashMismatch(ref name)) if name == "model.msgpack"));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn test_rejects_unsupported_versions() {
        let dir = crate::test_util::test_tmp();
        for version in [2u32, 999] {
            let path = dir.join(format!("p_unsupported_ver_{version}.ovika"));
            let manifest = Manifest {
                schema_version: version,
                units: "internal: N-mm-s".to_string(),
                created_by: "test".to_string(),
                entries: vec![],
            };
            write_zip_with_manifest(&path, &manifest, &[]);

            let result = load_ovika(&path);
            assert!(
                matches!(result, Err(IoError::UnsupportedVersion(v)) if v == version),
                "schema_version {version} は拒否されるべき"
            );
            let _ = std::fs::remove_file(&path);
        }
    }

    #[test]
    fn test_manifest_missing_required_entry_rejected() {
        let model = make_3node_model();
        let dir = crate::test_util::test_tmp();
        let path = dir.join("p_missing_entry.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let model_bytes = rmp_serde::to_vec_named(&model).unwrap();

        let manifest = Manifest {
            schema_version: CURRENT_SCHEMA_VERSION,
            units: "internal: N-mm-s".to_string(),
            created_by: "test".to_string(),
            entries: vec![],
        };
        write_zip_with_manifest(&path, &manifest, &model_bytes);

        let result = load_ovika(&path);
        assert!(matches!(result, Err(IoError::MissingEntry(ref name)) if name == "model.msgpack"));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn listed_payloads_reject_missing_or_tampered_bytes() {
        let model = make_3node_model();
        let model_bytes = rmp_serde::to_vec_named(&model).unwrap();
        for name in [
            "model.msgpack",
            PREPARATION_ENTRY,
            RESULTS_ENTRY,
            ANALYSIS_SETTINGS_ENTRY,
            DIAGNOSTICS_ENTRY,
        ] {
            for missing in [false, true] {
                let path = crate::test_util::test_tmp()
                    .join(format!("listed_payload_{name}_{missing}.ovika"));
                let mut manifest = Manifest {
                    schema_version: CURRENT_SCHEMA_VERSION,
                    units: "internal: N-mm-s".into(),
                    created_by: "payload-boundary-fixture".into(),
                    entries: vec![crate::manifest::EntryHash {
                        name: "model.msgpack".into(),
                        sha256: sha256_of(&model_bytes),
                    }],
                };
                if name != "model.msgpack" {
                    manifest.entries.push(crate::manifest::EntryHash {
                        name: name.into(),
                        sha256: sha256_of(b"payload"),
                    });
                }
                let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
                let options = zip::write::SimpleFileOptions::default();
                writer.start_file("manifest.json", options).unwrap();
                writer
                    .write_all(&serde_json::to_vec(&manifest).unwrap())
                    .unwrap();
                if name != "model.msgpack" {
                    writer.start_file("model.msgpack", options).unwrap();
                    writer.write_all(&model_bytes).unwrap();
                }
                if !missing {
                    writer.start_file(name, options).unwrap();
                    writer.write_all(b"tampered").unwrap();
                }
                writer.finish().unwrap();
                let result = load_ovika(&path);
                if missing {
                    assert!(matches!(result, Err(IoError::Zip(message)) if message.contains(name)));
                } else {
                    assert!(matches!(result, Err(IoError::HashMismatch(entry)) if entry == name));
                }
            }
        }
    }

    #[test]
    fn extra_settings_is_ignored_but_listed_entries_are_verified() {
        let model = make_3node_model();
        let bytes = rmp_serde::to_vec_named(&model).unwrap();
        let settings = br#"{"code":"JIS B 0001","created_at":""}"#;
        for (listed, tampered) in [(false, false), (true, false), (true, true)] {
            let path = crate::test_util::test_tmp()
                .join(format!("extra_settings_{listed}_{tampered}.ovika"));
            let mut manifest = Manifest {
                schema_version: CURRENT_SCHEMA_VERSION,
                units: "internal: N-mm-s".into(),
                created_by: "extra-entry-fixture".into(),
                entries: vec![crate::manifest::EntryHash {
                    name: "model.msgpack".into(),
                    sha256: sha256_of(&bytes),
                }],
            };
            if listed {
                manifest.entries.push(crate::manifest::EntryHash {
                    name: "settings.json".into(),
                    sha256: sha256_of(settings),
                });
            }
            let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
            let options = zip::write::SimpleFileOptions::default();
            for (name, data) in [
                ("manifest.json", serde_json::to_vec(&manifest).unwrap()),
                ("model.msgpack", bytes.clone()),
                (
                    "settings.json",
                    if tampered {
                        b"changed".to_vec()
                    } else {
                        settings.to_vec()
                    },
                ),
            ] {
                writer.start_file(name, options).unwrap();
                writer.write_all(&data).unwrap();
            }
            writer.finish().unwrap();
            if tampered {
                assert!(
                    matches!(load_ovika(&path), Err(IoError::HashMismatch(name)) if name == "settings.json")
                );
            } else {
                let loaded = load_ovika(&path).unwrap();
                assert!(model.eq_ignoring_dofmap(&loaded.model));
                assert!(loaded.analysis_settings.is_none());
            }
        }
    }

    /// テスト用: 指定 manifest と実バイトで .ovika を書き直す。
    fn write_zip_with_manifest(path: &Path, manifest: &Manifest, model_bytes: &[u8]) {
        let manifest_bytes = serde_json::to_vec_pretty(manifest).unwrap();
        let tmp_path = path.with_extension("ovika.tmp");
        {
            let f = std::fs::File::create(&tmp_path).unwrap();
            let mut zip = zip::ZipWriter::new(f);
            let opts = zip::write::FileOptions::<()>::default()
                .compression_method(zip::CompressionMethod::Deflated);
            zip.start_file("manifest.json", opts).unwrap();
            zip.write_all(&manifest_bytes).unwrap();
            zip.start_file("model.msgpack", opts).unwrap();
            zip.write_all(model_bytes).unwrap();
            zip.finish().unwrap();
        }
        std::fs::rename(&tmp_path, path).unwrap();
    }

    #[test]
    fn test_roundtrip_preserves_optional_entries() {
        let model = make_3node_model();
        let dir = crate::test_util::test_tmp();
        let path = dir.join("p_optional_roundtrip.ovika");
        let prep = b"preparation payload".to_vec();
        let results = b"results payload".to_vec();
        let cfg = b"analysis settings payload".to_vec();
        let diag = b"diagnostic payload".to_vec();
        save_ovika_with_records(
            &path,
            &model,
            OvikaExtras {
                preparation: Some(&prep),
                results: Some(&results),
                analysis_settings: Some(&cfg),
            },
            Some(&diag),
            Some(b"report"),
        )
        .unwrap();

        let loaded = load_ovika(&path).unwrap();
        assert!(model.eq_ignoring_dofmap(&loaded.model));
        assert_eq!(loaded.preparation.as_deref(), Some(prep.as_slice()));
        assert_eq!(loaded.results.as_deref(), Some(results.as_slice()));
        assert_eq!(loaded.analysis_settings.as_deref(), Some(cfg.as_slice()));
        assert_eq!(loaded.report_info.as_deref(), Some(b"report".as_slice()));
        assert_eq!(loaded.diagnostics.as_deref(), Some(diag.as_slice()));

        let manifest = read_manifest(&path);
        assert_eq!(manifest.schema_version, 1);
        for (name, data) in [
            (PREPARATION_ENTRY, &prep),
            (RESULTS_ENTRY, &results),
            (ANALYSIS_SETTINGS_ENTRY, &cfg),
            (DIAGNOSTICS_ENTRY, &diag),
        ] {
            let entry = manifest
                .entries
                .iter()
                .find(|e| e.name == name)
                .unwrap_or_else(|| panic!("{name} エントリが manifest にあるはず"));
            assert_eq!(entry.sha256, sha256_of(data));
        }

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn test_load_without_optional_entries() {
        let model = make_3node_model();
        let dir = crate::test_util::test_tmp();
        let path = dir.join("p_optional_absent.ovika");
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();

        let loaded = load_ovika(&path).unwrap();
        assert!(model.eq_ignoring_dofmap(&loaded.model));
        assert!(loaded.preparation.is_none());
        assert!(loaded.analysis_settings.is_none());
        let _ = std::fs::remove_file(&path);
    }
}

#[cfg(test)]
#[path = "ovika_reference_tests.rs"]
mod reference_tests;
