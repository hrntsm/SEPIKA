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
