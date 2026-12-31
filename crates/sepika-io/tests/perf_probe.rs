//! 実モデルの入力検証と、OVIKA で使う名前付き MessagePack の処理時間を計測する。
//! `cargo test --locked --release -p sepika-io --test perf_probe -- --ignored --nocapture --test-threads=1`

use sepika_core::model::Model;
use sepika_io::ovika::{load_ovika, save_ovika, OvikaExtras};
use std::hint::black_box;
use std::path::Path;
use std::time::Instant;

fn measure_us<T>(name: &str, run: impl Fn() -> T) {
    for _ in 0..10 {
        black_box(run());
    }
    let mut samples_us: [f64; 7] = std::array::from_fn(|_| {
        let start = Instant::now();
        for _ in 0..1000 {
            black_box(run());
        }
        start.elapsed().as_secs_f64() * 1e6 / 1000.0
    });
    samples_us.sort_by(f64::total_cmp);
    println!(
        "{name} [µs] 中央値 {:.3} 範囲 {:.3}～{:.3}",
        samples_us[3], samples_us[0], samples_us[6]
    );
}

#[test]
#[ignore = "実モデルの入力検証と名前付き MessagePack の処理時間を release で単独計測する"]
fn measure_real_model_msgpack() {
    let fixture =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../sepika-app/tests/fixtures/full_model.ovika");
    let model = load_ovika(&fixture).unwrap().model;
    model.validate().unwrap();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("model.ovika");
    save_ovika(&path, &model, OvikaExtras::default()).unwrap();
    let loaded = load_ovika(&path).unwrap().model;
    loaded.validate().unwrap();
    assert!(model.eq_ignoring_dofmap(&loaded));

    let encode = || rmp_serde::to_vec_named(black_box(&model)).unwrap();
    let bytes = encode();
    let decode = || rmp_serde::from_slice::<Model>(black_box(&bytes)).unwrap();
    assert!(model.eq_ignoring_dofmap(&decode()));
    println!(
        "節点 {} 要素 {} 小梁 {} 床領域 {} 断面 {} MessagePack {} B OVIKA {} B",
        model.nodes.len(),
        model.elements.len(),
        model.beams().count(),
        model.floor_regions.len(),
        model.sections.len(),
        bytes.len(),
        path.metadata().unwrap().len()
    );
    measure_us("参照 ID 検査", || {
        black_box(&model).validate_reference_ids().unwrap()
    });
    measure_us("モデル全体の検証", || {
        black_box(&model).validate().unwrap()
    });
    measure_us("符号化", encode);
    measure_us("復号", decode);
}
