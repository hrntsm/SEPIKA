use percent_encoding::{NON_ALPHANUMERIC, utf8_percent_encode};

pub(super) const KINDS: [&str; 6] = [
    "計算結果の相違",
    "計算方法・仕様",
    "入力・操作性",
    "機能要望",
    "不具合",
    "その他",
];
pub(super) const FIELDS: [(&str, &str); 8] = [
    ("件名", "例　短期の梁の検定で採用した応力を確認したい"),
    (
        "現象・困っていること",
        "何をしようとして、どんな結果やメッセージが出ましたか？",
    ),
    (
        "操作・再現手順",
        "開いた画面、選んだ部材、押したボタンなどを順番に",
    ),
    (
        "期待する動作・結果",
        "どんな結果や表示があれば作業を進められますか？",
    ),
    (
        "入力・比較条件",
        "架空の入力例、寸法と単位、荷重組合せ、照査位置など",
    ),
    (
        "根拠・参考情報",
        "規準の書名・版・条項・ページ、発行元の公開 URL など",
    ),
    (
        "発生頻度・影響",
        "毎回か特定の条件だけか、作業への影響、試した回避策など",
    ),
    (
        "利用環境の補足",
        "OS・ブラウザの種類とバージョン、端末、表示倍率など",
    ),
];

pub(super) struct Evidence {
    pub label: &'static str,
    pub text: String,
    pub included: bool,
}

#[derive(Default)]
pub(super) struct Draft {
    pub kind: usize,
    pub fields: [String; FIELDS.len()],
    pub evidence: Vec<Evidence>,
}

pub(super) struct Issue {
    pub title: String,
    pub body: String,
}

impl Draft {
    pub fn add(&mut self, label: &'static str, text: impl Into<String>, included: bool) {
        let text = text.into();
        if !text.is_empty() {
            self.evidence.push(Evidence {
                label,
                text,
                included,
            });
        }
    }

    pub fn issue(&self) -> Issue {
        let [title, description, rest @ ..] = &self.fields;
        let kind = KINDS[self.kind];
        let mut body = format!("【{kind}】\n{}", description.trim());
        for ((label, _), value) in FIELDS[2..].iter().zip(rest) {
            if !value.trim().is_empty() {
                body.push_str(&format!("\n\n### {label}\n{}", value.trim()));
            }
        }
        for item in self.evidence.iter().filter(|e| e.included) {
            body.push_str(&format!("\n\n### {}\n", item.label));
            // 診断文やユーザー定義の符号を Markdown のリンク・メンションとして扱わせない。
            for line in item.text.lines() {
                body.push_str("\n    ");
                body.extend(line.chars().filter(|c| !c.is_control()));
            }
        }
        Issue {
            title: title.trim().to_owned(),
            body,
        }
    }
}

impl Issue {
    pub fn text(&self) -> String {
        format!("{}\n\n{}", self.title, self.body)
    }

    /// 日本語の符号化とログイン時の再符号化に備え、長文は URL に載せず貼り付ける。
    pub fn link(&self) -> (String, bool) {
        const BASE: &str = "https://github.com/hrntsm/SEPIKA/issues/new?template=contact.yml";
        let encode = |text: &str| utf8_percent_encode(text, NON_ALPHANUMERIC).to_string();
        let title = format!("{BASE}&title={}", encode(&self.title));
        let full = format!("{title}&report={}", encode(&self.body));
        if full.len() > 1800 || encode(&full).len() > 3000 {
            (title, true)
        } else {
            (full, false)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 未選択の情報は表示用の本文にもリンクにも含めない() {
        let mut d = Draft::default();
        d.fields[0] = "梁 & 寸法".into();
        d.fields[1] = "a=1#b+2".into();
        d.add("診断", "private", false);
        d.add("環境", "OS", true);
        let issue = d.issue();
        assert_eq!(issue.title, "梁 & 寸法");
        assert!(issue.body.starts_with("【計算結果の相違】"));
        let (url, copy) = issue.link();
        assert!(!copy);
        assert!(url.contains("template=contact.yml&title="));
        assert!(url.contains("%26") && url.contains("a%3D1%23b%2B2"));
        assert!(!url.contains("private") && !issue.text().contains("private"));
        assert!(issue.body.contains("    OS"));
        d.evidence[0].included = true;
        assert!(d.issue().text().contains("private"));
    }
    #[test]
    fn 記入した補足だけを見出し付きで順に渡す() {
        let mut d = Draft::default();
        d.fields[1] = "結果が消える".into();
        d.fields[2] = "梁を選択\n検定を開く".into();
        d.fields[3] = " 選択を保持 ".into();
        d.fields[4] = "  \n".into();
        d.fields[6] = "毎回".into();
        d.fields[7] = "表示倍率 150%".into();
        assert_eq!(
            d.issue().body,
            "【計算結果の相違】\n結果が消える\n\n### 操作・再現手順\n梁を選択\n検定を開く\n\n### 期待する動作・結果\n選択を保持\n\n### 発生頻度・影響\n毎回\n\n### 利用環境の補足\n表示倍率 150%"
        );
    }
    #[test]
    fn 長い日本語の本文を切らずにコピーへ回す() {
        let mut d = Draft::default();
        d.fields[1] = "あ".repeat(300);
        let issue = d.issue();
        let (url, copy) = issue.link();
        assert!(copy && !url.contains("&report="));
        assert!(issue.body.ends_with(&d.fields[1]));
    }
}
