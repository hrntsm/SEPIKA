#[path = "../../sepika-core/tests/support/frame_support_model.rs"]
mod fixture;
use sepika_core::model::ElementKind;
use sepika_io::ovika::{load_ovika, save_ovika, OvikaExtras};

#[test]
fn 床壁版の支持境界は実ovika保存読込再構築で保持する() {
    for wall in [false, true] {
        let model = fixture::with_plate(wall, [ElementKind::Beam; 4]);
        let path =
            std::env::temp_dir().join(format!("sepika-597-{}-{wall}.ovika", std::process::id()));
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        let mut loaded = load_ovika(&path).unwrap().model;
        std::fs::remove_file(path).unwrap();
        assert!(loaded.eq_ignoring_dofmap(&model));
        loaded.rebuild_assignment_regions().unwrap();
        fixture::assert_geometry(&loaded, wall);
        assert_eq!(
            loaded.floor_assignment_regions,
            model.floor_assignment_regions
        );
        assert_eq!(
            loaded.wall_assignment_regions,
            model.wall_assignment_regions
        );
    }
}
