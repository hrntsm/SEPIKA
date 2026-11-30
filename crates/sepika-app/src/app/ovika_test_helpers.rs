// 正規保存入口を迂回し、ハッシュ整合のある不正モデルを読込入口へ渡す必要がある。
pub(super) fn write_invalid_container(path: &std::path::Path, model: &impl serde::Serialize) {
    use sha2::{Digest, Sha256};
    use std::io::Write;
    let model_bytes = rmp_serde::to_vec_named(model).unwrap();
    let settings = b"{}";
    let manifest = serde_json::json!({
        "schema_version": sepika_io::ovika::CURRENT_SCHEMA_VERSION,
        "units": "internal: N-mm-s", "created_by": "入力検証試験",
        "entries": [
            {"name": "model.msgpack", "sha256": format!("{:x}", Sha256::digest(&model_bytes))},
            {"name": "settings.json", "sha256": format!("{:x}", Sha256::digest(settings))}
        ]
    });
    let mut archive = zip::ZipWriter::new(std::fs::File::create(path).unwrap());
    let options = zip::write::FileOptions::<()>::default();
    for (name, bytes) in [
        ("manifest.json", serde_json::to_vec(&manifest).unwrap()),
        ("model.msgpack", model_bytes),
        ("settings.json", settings.to_vec()),
    ] {
        archive.start_file(name, options).unwrap();
        archive.write_all(&bytes).unwrap();
    }
    archive.finish().unwrap();
}
