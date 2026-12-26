use std::io::{self, Write};
use std::path::Path;

/// UTF-8 の文書を ZIP に格納する。全ファイルを書き終えるまで既存の保存先を変更しない。
pub fn save_report_zip(path: &Path, files: &[(impl AsRef<str>, String)]) -> io::Result<()> {
    let mut temp = tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))?;
    let mut archive = zip::ZipWriter::new(temp.as_file_mut());
    let options = zip::write::FileOptions::<()>::default()
        .compression_method(zip::CompressionMethod::Deflated);
    for (name, body) in files {
        let name = name.as_ref();
        if name.contains(['\\', ':']) || name.split('/').any(|s| matches!(s, "" | "." | "..")) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "計算書内の相対パスが不正です",
            ));
        }
        archive.start_file(name, options)?;
        archive.write_all(body.as_bytes())?;
    }
    archive.finish()?.sync_all()?;
    temp.persist(path)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    #[test]
    fn 途中で失敗しても既存ファイルを壊さず成功時だけ置換する() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("計算書.zip");
        std::fs::write(&path, "元の内容").unwrap();
        let doc = ("markdown/概要.md", "概要\n".into());
        assert!(save_report_zip(&path, &[doc.clone(), ("../bad", String::new())]).is_err());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "元の内容");
        assert_eq!(dir.path().read_dir().unwrap().count(), 1);
        save_report_zip(&path, &[doc]).unwrap();
        let mut archive = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
        let mut text = String::new();
        archive
            .by_name("markdown/概要.md")
            .unwrap()
            .read_to_string(&mut text)
            .unwrap();
        assert_eq!(text, "概要\n");
    }
}
