use super::*;
use sepika_core::ids::{WallPlateId, WallRegionId};
use sepika_core::model::{MaterialCategory, Model, PropertyBasis, WallPlate, WallRegion};
use sepika_core::section_shape::{
    BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
};

include!("../../tests/support/wall_material_fixtures.rs");

#[test]
fn 鋼板壁のモデルを読み込んでも現在のモデルを差し替えない() {
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let before = app.core.model.nodes.clone();
    assert!(!app.load_model(portal_with_wall_plate()));
    assert_eq!(app.core.model.nodes, before);
    assert!(app.core.model.wall_plates.is_empty());
    let error = app.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("鋼板壁版 ID 0") && error.contains("重量は荷重として入力"),
        "{error}"
    );
}

#[test]
fn 時刻歴と増分解析では鋼板壁を理由に停止する() {
    for background in [false, true] {
        for time_history_nonlinear in [None, Some(false), Some(true)] {
            let mut app = App::default();
            app.core.model = portal_with_wall_plate();
            for node in &mut app.core.model.nodes {
                node.mass = Some([1.0; 6]);
            }
            if let Some(nonlinear) = time_history_nonlinear {
                app.core.analysis_cfg.th_nonlinear = nonlinear;
                app.core.analysis_cfg.th_duration = 0.05;
                let wave = App::sample_wave(&app.core.analysis_cfg).unwrap();
                if background {
                    app.start_time_history_job(wave);
                } else {
                    app.run_time_history(wave);
                }
            } else if background {
                app.start_pushover_job();
            } else {
                app.run_pushover();
            }
            assert!(app.core.scoped.job.is_none());
            let error = app.core.scoped.last_error.as_deref().unwrap();
            assert!(
                error.contains("鋼板壁版 ID 0") && error.contains("重量は荷重として入力"),
                "{error}"
            );
            if let Some(results) = &app.core.scoped.results {
                assert!(results.time_history.is_none());
                assert!(results.pushover_x.is_none());
            }
        }
    }
}

pub(super) fn rc_wall_model() -> Model {
    let mut model = portal_with_wall_plate();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.materials.truncate(1);
    let concrete = &mut model.materials[0];
    concrete.name = "Fc24".into();
    concrete.category = MaterialCategory::Concrete;
    concrete.fc = Some(24.0);
    concrete.fy = None;
    concrete.young = 23000.0;
    concrete.poisson = 0.2;
    concrete.density = 2.4e-9;
    concrete.shear = None;
    let mut vertical = concrete.clone();
    vertical.id = MaterialId(1);
    vertical.name = "SD345".into();
    vertical.category = MaterialCategory::Rebar;
    vertical.fc = None;
    vertical.fy = Some(345.0);
    vertical.young = 205000.0;
    vertical.strength_factor = Some(1.0);
    let mut horizontal = vertical.clone();
    horizontal.id = MaterialId(2);
    horizontal.name = "SD295A".into();
    horizontal.fy = Some(295.0);
    model.materials.extend([vertical, horizontal]);
    let column = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![8],
            y: vec![8],
            cover: 50.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let beam = SectionShape::RcBeamRect {
        b: 600.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![8],
            bottom: vec![8],
            cover: 50.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    for (index, old) in model.sections.iter_mut().enumerate().take(3) {
        let shape = match index {
            0 => column.clone(),
            1 => beam.clone(),
            _ => {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                let vertical = WallBar {
                    dia: StandardRebar::D10,
                    pitch_mm: 180.,
                    double: false,
                };
                let horizontal = WallBar {
                    pitch_mm: 120.,
                    double: true,
                    ..vertical
                };
                SectionShape::rc_wall(
                    200.,
                    WallBars {
                        vertical,
                        horizontal,
                    },
                )
            }
        };
        let mut section = shape.to_section(old.id, old.name.clone());
        section.frame_use = old.frame_use;
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(2));
        *old = section;
    }
    for element in &mut model.elements {
        element.force_regime = sepika_core::model::ForceRegime::Fiber;
    }
    model
}

#[test]
fn 壁版の断面候補は鋼材主材料を除外する() {
    let steel = portal_with_wall_plate();
    assert!(!steel.wall_section_selectable(&steel.sections[2]));
    let mut rc = rc_wall_model();
    assert!(rc.wall_section_selectable(&rc.sections[2]));
    let embedded = steel.materials[0].clone();
    let id = MaterialId(rc.materials.len() as u32);
    rc.materials
        .push(sepika_core::model::Material { id, ..embedded });
    assert!(rc.wall_section_selectable(&rc.sections[2]));
}

#[test]
fn 壁の配置と保存前に縦横両方の配筋を確認する() {
    let mut model = rc_wall_model();
    let path = std::env::temp_dir().join(format!("invalid-wall-{}.ovika", std::process::id()));
    for (vertical, role) in [(true, "縦筋"), (false, "横筋")] {
        let old = model.sections[2].clone();
        let reject = |model: &Model| {
            assert!(!model.wall_section_selectable(&model.sections[2]));
            let reason = sepika_io::ovika::save_ovika(&path, model, Default::default())
                .unwrap_err()
                .to_string();
            assert!(
                reason.contains(role) && reason.contains(&old.name),
                "{reason}"
            );
        };
        if vertical {
            model.sections[2].rebar_material = None;
        } else {
            model.sections[2].shear_rebar_material = None;
        }
        reject(&model);
        model.sections[2] = old.clone();
        let Some(SectionShape::RcWall { bars, .. }) = &mut model.sections[2].shape else {
            panic!()
        };
        if vertical {
            bars.vertical.pitch_mm = 0.;
        } else {
            bars.horizontal.pitch_mm = f64::NAN;
        }
        reject(&model);
        model.sections[2] = old;
    }
}
