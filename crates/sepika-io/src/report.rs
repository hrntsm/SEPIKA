use std::io::{self, Write};
use std::path::Path;

fn save(path: &Path, write: impl FnOnce(&mut std::fs::File) -> io::Result<()>) -> io::Result<()> {
    let mut temp = tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))?;
    write(temp.as_file_mut())?;
    temp.as_file().sync_all()?;
    temp.persist(path)?;
    Ok(())
}

/// 組版済み PDF の全バイトを書き終えてから保存先を置き換える。
pub fn save_report_pdf(path: &Path, bytes: &[u8]) -> io::Result<()> {
    save(path, |file| file.write_all(bytes))
}

/// 文書と PDFを ZIP に格納する。全ファイルを書き終えるまで既存の保存先を変更しない。
pub fn save_report_zip(
    path: &Path,
    files: &[(impl AsRef<str>, impl AsRef<[u8]>)],
) -> io::Result<()> {
    save(path, |file| write_report_zip(file, files))
}

pub fn report_archive(files: &[(impl AsRef<str>, impl AsRef<[u8]>)]) -> io::Result<Vec<u8>> {
    let mut output = io::Cursor::new(Vec::new());
    write_report_zip(&mut output, files)?;
    Ok(output.into_inner())
}

fn write_report_zip(
    file: impl Write + io::Seek,
    files: &[(impl AsRef<str>, impl AsRef<[u8]>)],
) -> io::Result<()> {
    let mut archive = zip::ZipWriter::new(file);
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
        archive.write_all(body.as_ref())?;
    }
    archive.finish()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    #[test]
    fn バイナリを変換せず途中の書込失敗では既存の計算書を残す() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("計算書.pdf");
        let bytes = b"%PDF-1.7\n%\xFF\xFE\n%%EOF";
        save_report_pdf(&path, bytes).unwrap();
        let error = save(&path, |file| {
            file.write_all(b"%PDF-")?;
            Err(io::Error::other("書き込み中断"))
        });
        assert!(error.is_err());
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
        assert_eq!(dir.path().read_dir().unwrap().count(), 1);
    }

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
