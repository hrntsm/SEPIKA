//! 手動保存した物件とは別の、編集中の復元用コピー。
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

pub struct Recovery {
    path: PathBuf,
    lock: File,
}

fn directory() -> io::Result<PathBuf> {
    let dir = std::env::var_os("LOCALAPPDATA")
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "復元用フォルダーがありません"))?;
    Ok(PathBuf::from(dir).join("SEPIKA").join("Recovery"))
}

impl Recovery {
    pub fn create(title: &str) -> io::Result<Self> {
        Self::create_in(&directory()?, title)
    }

    fn create_in(dir: &Path, title: &str) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let name: String = title
            .trim_end_matches(".ovika")
            .chars()
            .filter(|c| c.is_alphanumeric() || " _-".contains(*c))
            .take(40)
            .collect();
        let file = tempfile::Builder::new()
            .prefix("recovery-")
            .rand_bytes(16)
            .suffix(&format!("-{name}.lock"))
            .tempfile_in(dir)?;
        let (lock, path) = file.keep()?;
        lock.try_lock()?;
        Ok(Self {
            path: path.with_extension("ovika"),
            lock,
        })
    }

    pub fn latest() -> io::Result<Option<Self>> {
        Self::latest_in(&directory()?)
    }

    fn latest_in(dir: &Path) -> io::Result<Option<Self>> {
        let entries = match fs::read_dir(dir) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            other => other?,
        };
        let mut candidates = Vec::new();
        for entry in entries {
            let entry = entry?;
            let path = entry.path();
            if entry.file_type()?.is_file()
                && entry.file_name().to_string_lossy().starts_with("recovery-")
                && path.extension().is_some_and(|ext| ext == "ovika")
            {
                candidates.push((entry.metadata()?.modified()?, path));
            }
        }
        candidates.sort_unstable();
        for (_, path) in candidates.into_iter().rev() {
            let lock = match File::options()
                .read(true)
                .write(true)
                .open(path.with_extension("lock"))
            {
                Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
                other => other?,
            };
            match lock.try_lock() {
                Ok(()) if path.is_file() => return Ok(Some(Self { path, lock })),
                Ok(()) | Err(fs::TryLockError::WouldBlock) => continue,
                Err(fs::TryLockError::Error(e)) => return Err(e),
            }
        }
        Ok(None)
    }

    pub fn title(&self) -> &str {
        self.path
            .file_stem()
            .and_then(|s| s.to_str())
            .and_then(|s| s.splitn(3, '-').nth(2))
            .unwrap_or("復元物件")
    }

    pub fn write(&self, data: &[u8]) -> io::Result<()> {
        let mut tmp = tempfile::NamedTempFile::new_in(self.path.parent().unwrap())?;
        tmp.write_all(data)?;
        tmp.as_file().sync_all()?;
        tmp.persist(&self.path)?;
        Ok(())
    }

    pub fn read(&self) -> io::Result<Vec<u8>> {
        fs::read(&self.path)
    }

    /// 正式保存または明示的な破棄の後だけ呼ぶ。異常終了時はファイルを残す。
    pub fn discard(self) -> io::Result<()> {
        match fs::remove_file(&self.path) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            other => other?,
        }
        drop(self.lock);
        fs::remove_file(self.path.with_extension("lock"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 復元用の更新は正式保存と別で使用中の他物件を開かない() {
        let root = tempfile::tempdir().unwrap();
        let dir = root.path();
        let original = dir.join("青葉.ovika");
        fs::write(&original, b"original").unwrap();
        let first = Recovery::create_in(dir, "青葉.ovika").unwrap();
        let second = Recovery::create_in(dir, "青葉.ovika").unwrap();
        first.write(b"old").unwrap();
        first.write(b"first").unwrap();
        second.write(b"second").unwrap();
        assert!(Recovery::latest_in(dir).unwrap().is_none());
        drop(first);
        let resumed = Recovery::latest_in(dir).unwrap().unwrap();
        assert_eq!(resumed.title(), "青葉");
        assert_eq!(resumed.read().unwrap(), b"first");
        resumed.discard().unwrap();
        assert_eq!(second.read().unwrap(), b"second");
        second.discard().unwrap();
        assert!(Recovery::latest_in(dir).unwrap().is_none());
        assert_eq!(fs::read(original).unwrap(), b"original");
    }
}
