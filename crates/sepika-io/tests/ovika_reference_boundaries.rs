#[path = "../../sepika-core/tests/support/reference_model.rs"]
mod reference_model;

use reference_model::{baseline, record, NODE_REFERENCES, STORY_REFERENCES};
use sepika_core::{dof::Dof6Mask, ids::*, model::*};
use sepika_io::ovika::{load_ovika, save_ovika, OvikaExtras};
use sha2::{Digest, Sha256};
use std::{io::Write, path::Path};

fn independent_file(path: &Path, m: &Model) {
    independent_encoded_file(path, &rmp_serde::to_vec_named(m).unwrap(), None);
}

fn independent_encoded_file(path: &Path, model: &[u8], results: Option<&[u8]>) {
    let mut entries = vec![("model.msgpack", model)];
    if let Some(results) = results {
        entries.push(("results.msgpack", results));
    }
    let hashes: Vec<_> = entries
        .iter()
        .map(|(name, bytes)| serde_json::json!({"name":name,"sha256":format!("{:x}",Sha256::digest(bytes))}))
        .collect();
    let manifest = serde_json::json!({"schema_version":1,"units":"internal: N-mm-s","created_by":"independent probe681","entries":hashes});
    let mut z = zip::ZipWriter::new(std::fs::File::create(path).unwrap());
    let opts = zip::write::FileOptions::<()>::default();
    z.start_file("manifest.json", opts).unwrap();
    z.write_all(&serde_json::to_vec(&manifest).unwrap())
        .unwrap();
    for (name, bytes) in entries {
        z.start_file(name, opts).unwrap();
        z.write_all(bytes).unwrap();
    }
    z.finish().unwrap();
}

#[test]
fn ovika_rejects_removed_member_inputs_before_exposing_saved_results() {
    let current = serde_json::to_value(baseline()).unwrap();
    let path = std::env::temp_dir().join(format!("sepika-2065-{}.ovika", std::process::id()));
    let cases = [
        (
            "member_detail_attrs",
            serde_json::json!([{"elem":0,"haunch_i":{"length":600.0,"depth_increase":100.0}}]),
        ),
        (
            "member_detail_attrs",
            serde_json::json!([{"elem":0,"joints":[{"distance":800.0,"kind":"Site"}]}]),
        ),
        ("member_detail_attrs", serde_json::json!([])),
        ("girder_groups", serde_json::json!([[0, 1]])),
        ("joint_flange_loss", serde_json::json!(5.0)),
        ("joint_web_loss", serde_json::json!(5.0)),
        ("scallop_web_loss", serde_json::json!(0.0)),
    ];
    for (key, value) in cases {
        let mut old = current.clone();
        if key.ends_with("_loss") {
            let mut attrs = serde_json::json!({"elem":0,"lb_direct":[1000.0,1000.0,1000.0]});
            attrs[key] = value;
            old["steel_design_attrs"] = serde_json::json!([attrs]);
        } else {
            old[key] = value;
        }
        assert!(serde_json::from_value::<Model>(old.clone())
            .unwrap_err()
            .to_string()
            .contains(key));
        independent_encoded_file(
            &path,
            &rmp_serde::to_vec_named(&old).unwrap(),
            Some(b"old result"),
        );
        let error = load_ovika(&path).err().expect("廃止入力は読み込めない");
        assert!(error.to_string().contains(key), "{error}");
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ovika_rejects_steel_design_attr_without_a_member() {
    let mut model = baseline();
    model.steel_design_attrs = vec![serde_json::from_value(serde_json::json!({
        "elem": 0,
        "lk_y_direct": 1000.0
    }))
    .unwrap()];
    let path = std::env::temp_dir().join(format!("sepika1751-{}.ovika", std::process::id()));
    independent_file(&path, &model);
    let original = std::fs::read(&path).unwrap();

    let load = load_ovika(&path).err().unwrap();
    let save = save_ovika(&path, &model, OvikaExtras::default()).unwrap_err();
    for error in [load, save] {
        assert!(
            error.to_string().contains("鉄骨部材の検定属性 -> 部材 0"),
            "{error}"
        );
    }
    assert_eq!(std::fs::read(&path).unwrap(), original);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ovika_rejects_wall_attributes_without_a_wall() {
    let mut model = baseline();
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0; 3]; 2],
        plastic_zone: None,
        spring: None,
    });
    let path =
        std::env::temp_dir().join(format!("sepika1764-invalid-{}.ovika", std::process::id()));
    for (id, reason) in [(0, "壁要素ではありません"), (7, "dangling reference")] {
        model.wall_attrs = vec![WallAttr {
            elem: ElemId(id),
            opening_area: 100_000.0,
            opening_weight: 20.0,
            openings: vec![],
            slit: WallSlit {
                column_face: [true, false],
                ..Default::default()
            },
            finish_intensity: 0.001,
        }];
        independent_file(&path, &model);
        let original = std::fs::read(&path).unwrap();
        let load = load_ovika(&path).err().unwrap();
        let save = save_ovika(&path, &model, OvikaExtras::default()).unwrap_err();
        for error in [load, save] {
            let message = error.to_string();
            assert!(message.contains("壁属性（開口・耐震スリット・仕上げ）"));
            assert!(message.contains(&format!("部材 {id}")), "{message}");
            assert!(message.contains(reason), "{message}");
        }
        assert_eq!(std::fs::read(&path).unwrap(), original);
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ovika_rejects_each_hysteresis_attribute_without_a_member() {
    use HysteresisModel::{Auto, Retrograde, Takeda};

    let path =
        std::env::temp_dir().join(format!("sepika1755-invalid-{}.ovika", std::process::id()));
    for (rule, rule_th, rc_beam_reference) in [
        (Takeda, None, None),
        (Auto, Some(Retrograde), None),
        (
            Auto,
            None,
            Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
        ),
    ] {
        let mut model = baseline();
        model.member_hysteresis_attrs.push(MemberHysteresisAttr {
            elem: ElemId(0),
            rule,
            rule_th,
            rc_beam_reference,
        });
        independent_file(&path, &model);
        let original = std::fs::read(&path).unwrap();
        let load = load_ovika(&path).err().unwrap();
        let save = save_ovika(&path, &model, OvikaExtras::default()).unwrap_err();
        for error in [load, save] {
            assert!(
                error.to_string().contains("部材の履歴則指定 -> 部材 0"),
                "{error}"
            );
        }
        assert_eq!(std::fs::read(&path).unwrap(), original);
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ovika_rejects_a_damper_attr_without_a_member() {
    let mut model = baseline();
    model.set_damper_props(ElemId(7), Some(Default::default()));
    let path =
        std::env::temp_dir().join(format!("sepika1763-invalid-{}.ovika", std::process::id()));
    independent_file(&path, &model);
    let original = std::fs::read(&path).unwrap();
    let load = load_ovika(&path).err().unwrap();
    let save = save_ovika(&path, &model, OvikaExtras::default()).unwrap_err();
    for error in [load, save] {
        assert!(
            error.to_string().contains("制振ダンパー属性 -> 部材 7"),
            "{error}"
        );
    }
    assert_eq!(std::fs::read(&path).unwrap(), original);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ovika_preserves_hysteresis_selection_and_rc_beam_reference_for_both_analyses() {
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, SectionShape};
    use sepika_element::factory::{ensure_nonlinear_input_for_kind, resolve_member_hysteresis};

    let mut model = baseline();
    model.nodes[1].coord[0] = 6000.0;
    model.materials.push(Material {
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 20_000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    model.materials.push(Material {
        id: MaterialId(1),
        name: "SD345".into(),
        category: MaterialCategory::Rebar,
        young: 200_000.0,
        poisson: 0.3,
        fc: None,
        fy: Some(345.0),
        ..model.materials[0].clone()
    });
    let mut section = SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: RebarSize::Standard(sepika_core::section_shape::StandardRebar::D29),
            top: vec![3],
            bottom: vec![3],
            cover: 35.0,
            stirrup: BeamStirrup {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    }
    .to_section(SectionId(0), "G1".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.sections.push(section);
    let id = ElemId(0);
    model.elements.push(ElementData {
        id,
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::ConcentratedSpring,
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0; 3]; 2],
        plastic_zone: None,
        spring: None,
    });
    let reference = Some(RcBeamReference::DirectionalHalfSpan {
        slab_tension_area_mm2: [None, Some(0)],
    });
    model.member_hysteresis_attrs = vec![
        MemberHysteresisAttr {
            elem: id,
            rule: HysteresisModel::Retrograde,
            rule_th: Some(HysteresisModel::MaxPointOriented),
            rc_beam_reference: reference,
        },
        MemberHysteresisAttr {
            elem: id,
            rule: HysteresisModel::Takeda,
            rule_th: Some(HysteresisModel::OriginOriented),
            rc_beam_reference: None,
        },
    ];
    let path = std::env::temp_dir().join(format!("sepika1755-valid-{}.ovika", std::process::id()));
    save_ovika(&path, &model, OvikaExtras::default()).unwrap();
    let saved = load_ovika(&path).unwrap().model;
    std::fs::remove_file(path).unwrap();

    assert_eq!(saved.member_hysteresis_attrs, model.member_hysteresis_attrs);
    assert_eq!(saved.member_rc_beam_reference(id), reference);
    model = saved.clone();
    model.set_member_rc_beam_reference(id, None);
    for (kind, expected) in [
        (AnalysisKind::Incremental, HysteresisModel::Retrograde),
        (AnalysisKind::TimeHistory, HysteresisModel::MaxPointOriented),
    ] {
        assert_eq!(
            resolve_member_hysteresis(&saved.elements[0], &saved, kind),
            expected
        );
        ensure_nonlinear_input_for_kind(&saved, kind).unwrap();
        let error = ensure_nonlinear_input_for_kind(&model, kind).unwrap_err();
        assert!(error.contains("基準分布が未指定"), "{error}");
    }
}

#[test]
fn save_and_independent_load_reject_missing_targets_and_preserve_input() {
    let dir = std::env::temp_dir().join(format!("sepika681-reference-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("references.ovika");
    for &(target, attach) in NODE_REFERENCES.iter().chain(STORY_REFERENCES) {
        for id in [0, 3, u32::MAX] {
            let mut model = baseline();
            attach(&mut model, id);
            let before = rmp_serde::to_vec_named(&model).unwrap();
            std::fs::write(&path, b"existing project").unwrap();
            let saved = save_ovika(&path, &model, OvikaExtras::default());
            assert_eq!(saved.is_ok(), id == 0, "{target}: {saved:?}");
            if id != 0 {
                assert_eq!(std::fs::read(&path).unwrap(), b"existing project");
            }
            independent_file(&path, &model);
            let bytes = std::fs::read(&path).unwrap();
            let loaded = load_ovika(&path);
            assert_eq!(loaded.is_ok(), id == 0, "{target}");
            match loaded {
                Ok(loaded) => assert_eq!(rmp_serde::to_vec_named(&loaded.model).unwrap(), before),
                Err(error) => {
                    let error = error.to_string();
                    assert!(error.contains(&id.to_string()), "{target}: {error}");
                    assert!(error.contains("dangling"), "{target}: {error}");
                }
            }
            assert_eq!(std::fs::read(&path).unwrap(), bytes);
            assert_eq!(rmp_serde::to_vec_named(&model).unwrap(), before);
        }
    }
    let model = Model::default();
    save_ovika(&path, &model, OvikaExtras::default()).unwrap();
    assert_eq!(
        rmp_serde::to_vec_named(&load_ovika(&path).unwrap().model).unwrap(),
        rmp_serde::to_vec_named(&model).unwrap()
    );
    let mut stale = baseline();
    stale.generated_masters = vec![NodeId(2)];
    let record = record(&mut stale);
    record.input_key = vec![255];
    record.output_key = vec![];
    record.calculated_weights = vec![(StoryId(0), 999.)];
    record.automatic_diaphragms = vec![Constraint::rigid_diaphragm(
        StoryId(0),
        NodeId(2),
        vec![NodeId(1)],
    )];
    record.automatic_master_restraints = vec![(NodeId(2), Dof6Mask::FIXED)];
    save_ovika(&path, &stale, OvikaExtras::default()).unwrap();
    assert_eq!(
        rmp_serde::to_vec_named(&load_ovika(&path).unwrap().model).unwrap(),
        rmp_serde::to_vec_named(&stale).unwrap()
    );
    std::fs::remove_dir_all(dir).unwrap();
}
