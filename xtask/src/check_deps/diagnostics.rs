use anyhow::{ensure, Context};
use proc_macro2::{TokenStream, TokenTree};
use serde::Deserialize;
use std::{collections::HashSet, path::Path, process::Command};

const FILE: &str = "dev_docs/diagnostics.json";

#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub(super) struct Ledger {
    bands: Vec<String>,
    entries: Vec<Entry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    code: String,
    key: String,
    issued_by: String,
    owner: String,
    #[serde(default)]
    owner_only: bool,
    retired: bool,
}

pub(super) fn load(root: &Path) -> anyhow::Result<Ledger> {
    let base = std::env::var("SEPIKA_DIAGNOSTIC_BASE").unwrap_or_else(|_| "HEAD".to_owned());
    ensure!(
        base == "HEAD" || base.len() == 40 && base.bytes().all(|b| b.is_ascii_hexdigit()),
        "診断台帳の比較元が不正です"
    );
    let git = |args: &[&str]| -> anyhow::Result<Vec<u8>> {
        let result = Command::new("git").current_dir(root).args(args).output()?;
        ensure!(
            result.status.success(),
            "診断台帳の比較元 {base} を取得できません。{}",
            String::from_utf8_lossy(&result.stderr)
        );
        Ok(result.stdout)
    };
    let previous = if git(&["ls-tree", "--name-only", &base, "--", FILE])?.is_empty() {
        Ledger::default()
    } else {
        serde_json::from_slice(&git(&["show", &format!("{base}:{FILE}")])?)?
    };
    let ledger: Ledger = serde_json::from_slice(&std::fs::read(root.join(FILE))?)?;
    ledger.validate(&previous)?;
    Ok(ledger)
}

impl Ledger {
    pub(super) fn required_emitter(&self, code: &str) -> Option<&str> {
        self.entries
            .iter()
            .find(|entry| entry.owner_only && entry.code == code)
            .map(|entry| entry.owner.as_str())
    }
    fn validate(&self, previous: &Self) -> anyhow::Result<()> {
        ensure!(
            self.bands.starts_with(&previous.bands),
            "発番元の番号帯は変更できません"
        );
        let mut bands = HashSet::new();
        for band in &self.bands {
            ensure!(
                bands.insert(band)
                    && !matches!(band.as_str(), "gui" | "desktop" | "xtask")
                    && super::allowed(band).is_ok(),
                "発番元の重複または不正なクレート {band}"
            );
        }
        let mut keys = HashSet::new();
        let mut codes = HashSet::new();
        for e in &self.entries {
            let code = &e.code;
            ensure!(
                codes.insert(code) && !e.key.trim().is_empty() && keys.insert(&e.key),
                "診断コードまたは意味の識別子が重複・空欄です {code}"
            );
            let n = number(code).with_context(|| format!("診断コードが不正です {code}"))?;
            ensure!(
                n != 0 && self.bands.get(n / 1000) == Some(&e.issued_by),
                "発番元の番号帯外です {code}"
            );
            ensure!(bands.contains(&e.owner), "担当クレートが未登録です {code}");
        }
        for old in &previous.entries {
            let current = self
                .entries
                .iter()
                .find(|e| e.code == old.code)
                .with_context(|| format!("診断コードは削除・改番できません {}", old.code))?;
            ensure!(
                !old.owner_only || current.owner_only,
                "診断の発生元検査を解除できません {}",
                old.code
            );
            ensure!(
                current.key == old.key
                    && current.issued_by == old.issued_by
                    && (!old.retired || current.retired),
                "診断の意味・発番元の変更または廃止番号の再利用です {}",
                old.code
            );
        }
        Ok(())
    }

    pub(super) fn check_source(&self, source: &str) -> anyhow::Result<()> {
        fn scan(tokens: TokenStream, ledger: &Ledger) -> anyhow::Result<()> {
            for token in tokens {
                let value = match token {
                    TokenTree::Group(g) => {
                        scan(g.stream(), ledger)?;
                        continue;
                    }
                    TokenTree::Ident(id) => id.to_string(),
                    TokenTree::Literal(lit) => {
                        match syn::parse2::<syn::LitStr>(TokenStream::from(TokenTree::Literal(lit)))
                        {
                            Ok(s) => s.value(),
                            Err(_) => continue,
                        }
                    }
                    _ => continue,
                };
                for code in value.split(|c: char| !c.is_ascii_alphanumeric()) {
                    if number(code).is_some() {
                        ensure!(
                            ledger.entries.iter().any(|e| e.code == code && !e.retired),
                            "未登録または廃止済みの診断コード {code}"
                        );
                    }
                }
            }
            Ok(())
        }
        if source
            .as_bytes()
            .windows(2)
            .any(|w| w[0] == b'D' && w[1].is_ascii_digit())
            || source.contains("\\x")
            || source.contains("\\u")
        {
            scan(
                source
                    .parse()
                    .map_err(|e| anyhow::anyhow!("トークンの解析に失敗しました {e}"))?,
                self,
            )?;
        }
        Ok(())
    }
}

fn number(code: &str) -> Option<usize> {
    let digits = code.strip_prefix('D')?;
    (digits.len() == 5 && digits.bytes().all(|b| b.is_ascii_digit()))
        .then(|| digits.parse().unwrap())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ledger() -> Ledger {
        Ledger {
            bands: vec!["core".into(), "material".into()],
            entries: vec![Entry {
                code: "D00001".into(),
                key: "input".into(),
                issued_by: "core".into(),
                owner: "core".into(),
                owner_only: false,
                retired: false,
            }],
        }
    }

    #[test]
    fn 担当移動後も発番元と意味と廃止番号を保持する() {
        let mut old = ledger();
        let mut now = ledger();
        now.entries[0].owner = "material".into();
        now.validate(&old).unwrap();
        now.entries[0].retired = true;
        now.validate(&old).unwrap();
        old.entries[0].retired = true;
        assert!(ledger().validate(&old).is_err());
        assert!(old.check_source(r#"report!("D00001")"#).is_err());
        for update in [
            |e: &mut Entry| e.key = "different".into(),
            |e: &mut Entry| e.code = "D00002".into(),
            |e: &mut Entry| e.issued_by = "material".into(),
        ] {
            let mut changed = ledger();
            update(&mut changed.entries[0]);
            assert!(changed.validate(&ledger()).is_err());
        }
    }
    #[test]
    fn 担当の移動は発生元の検査を無効にしない() {
        let mut old = ledger();
        old.entries[0].owner_only = true;
        assert!(ledger().validate(&old).is_err());
        let mut moved = ledger();
        moved.entries[0].owner = "material".into();
        moved.entries[0].owner_only = true;
        moved.validate(&old).unwrap();
        assert_eq!(moved.required_emitter("D00001"), Some("material"));
    }

    #[test]
    fn 重複と番号帯外と未登録の使用を拒否する() {
        let mut now = ledger();
        now.check_source(r#"notice!("D00001")"#).unwrap();
        assert!(now.check_source(r#"notice!("注意 D01000")"#).is_err());
        assert!(now.check_source("codes::D01000").is_err());
        for code in ["D00000", "D01000", "D100000", "D+0001"] {
            now.entries[0].code = code.into();
            assert!(now.validate(&Ledger::default()).is_err());
        }
        let mut dup = ledger();
        dup.entries.extend(ledger().entries);
        dup.entries[1].key = "other".into();
        assert!(dup.validate(&Ledger::default()).is_err());
    }
}
