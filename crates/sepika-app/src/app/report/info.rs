use super::*;
use serde::Deserialize;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReportInfo {
    pub project: String,
    pub building: String,
    pub site: String,
    pub designer: String,
    pub office: String,
    pub date: String,
    pub revision: u32,
    pub scope: String,
    #[serde(default)]
    pub outline: BTreeMap<String, String>,
    #[serde(default)]
    pub load_bases: BTreeMap<u32, LoadBasis>,
    pub notes: BTreeMap<String, String>,
    pub materials: Vec<ReportMaterial>,
    /// 記載事項 ID ごとの適用条件の確認記録。X、Y の順。
    #[serde(default)]
    pub reviews: BTreeMap<String, [RequirementReview; 2]>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RequirementReview {
    pub reviewer: String,
    pub date: String,
    pub reason: String,
    pub outside: bool,
    pub revision: Option<u32>,
}

impl RequirementReview {
    pub fn complete(&self) -> bool {
        [&self.reviewer, &self.date, &self.reason]
            .iter()
            .all(|s| !s.trim().is_empty())
    }

    pub(super) fn label(&self, revision: u32) -> &'static str {
        match self.revision {
            None => "未確認",
            Some(n) if n != revision || !self.complete() => "再確認",
            Some(_) if self.outside => "設計者判断で該当なし",
            Some(_) => "適用条件確認済み",
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReportMaterial {
    pub requirement: String,
    pub title: String,
    pub edition: String,
    pub author: String,
    pub location: String,
    #[serde(default)]
    pub target: String,
    #[serde(default)]
    pub reviewer: String,
    #[serde(default)]
    pub reviewed_on: String,
    pub reviewed: bool,
}

/// 設計者が入力したケース別の根拠。荷重明細を変更すると再確認が必要。
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LoadBasis {
    pub origin: String,
    pub category: String,
    pub condition: String,
    pub source: String,
    pub case_digest: String,
}

impl LoadBasis {
    pub const ORIGINS: &[&str] = &["", "自動生成", "直接入力", "外部資料", "混在"];
    pub const CATEGORIES: &[&str] = &["", "特殊荷重", "土圧・水圧等"];

    fn digest(case: &sepika_core::model::LoadCase) -> String {
        use sha2::{Digest, Sha256};
        format!(
            "{:x}",
            Sha256::digest(serde_json::to_vec(case).expect("荷重ケースの直列化"))
        )
    }

    pub fn confirm(&mut self, case: &sepika_core::model::LoadCase) {
        self.case_digest = Self::digest(case);
    }

    pub fn matches(&self, case: &sepika_core::model::LoadCase) -> bool {
        self.case_digest == Self::digest(case)
    }

    pub(super) fn complete(&self) -> bool {
        !self.origin.is_empty()
            && !self.condition.trim().is_empty()
            && !self.source.trim().is_empty()
    }
}

impl Default for ReportInfo {
    fn default() -> Self {
        Self {
            project: String::new(),
            building: String::new(),
            site: String::new(),
            designer: String::new(),
            office: String::new(),
            date: String::new(),
            revision: 1,
            scope: String::new(),
            outline: BTreeMap::new(),
            load_bases: BTreeMap::new(),
            notes: BTreeMap::new(),
            materials: Vec::new(),
            reviews: BTreeMap::new(),
        }
    }
}

impl ReportInfo {
    /// 記載事項 ID、保存キー、表示名の順。値は設計者記述としてのみ扱う。
    pub const FIELDS: &[(&str, &str, &str)] = &[
        ("C01", "part", "棟・独立部分と対象範囲"),
        ("C01", "usage", "主要用途・各階の用途"),
        ("C01", "structure", "構造種別・架構の特徴"),
        ("C01", "above", "地上階数"),
        ("C01", "below", "地下階数"),
        ("C01", "penthouse", "塔屋階数"),
        ("C01", "area", "建築面積 (m²)"),
        ("C01", "floor_area", "延べ面積 (m²)"),
        ("C01", "height", "最高高さ (m)"),
        ("C01", "eaves", "軒高 (m)"),
        ("C01", "policy", "構造計算方針"),
        ("C01", "standards", "適用規準・版"),
        ("C01", "route_x", "X方向のルート採用根拠"),
        ("C01", "route_y", "Y方向のルート採用根拠"),
        ("C01", "limits", "プログラムの使用条件・制限"),
        ("C01", "comparison", "当該建物との対照・別途検討先・判断者"),
        (
            "C02",
            "specifications",
            "材料ID別の規格・適用部位・接合材料",
        ),
        ("C03", "strength", "材料ID別の許容値・強度と算出方法"),
        (
            "C04",
            "approval",
            "認定材料の有無・番号・部位・形状寸法・許容値・強度",
        ),
        ("C05", "method", "特殊工法の有無・認定番号・適用条件・内容"),
        ("C06", "research", "特別な調査・研究の有無と検討内容"),
        ("C07", "assumptions", "計算の仮定と適用根拠"),
        ("C07", "validity", "結果の妥当性の検討"),
        ("C17", "dead", "固定荷重の部位・寸法・仕上げ・伝達先と根拠"),
        (
            "C18",
            "live",
            "階・用途別の積載荷重（床・架構・地震用）と低減根拠",
        ),
        (
            "C19",
            "special",
            "特殊荷重ID・用途・位置・重量・支持・影響範囲・出典",
        ),
        (
            "C20",
            "snow",
            "積雪区域・積雪量・単位荷重・形状・割増低減・組合せ",
        ),
        (
            "C21",
            "wind",
            "主架構の風向・風速・粗度・高さ・速度圧・係数・受圧面・配分",
        ),
        (
            "C22",
            "seismic",
            "方向別の地震力の採用根拠と解析入力との対応",
        ),
        (
            "C23",
            "pressure",
            "土圧・水圧等の範囲・条件・分布・値・根拠",
        ),
        ("C24", "layout", "特殊荷重IDと略伏図の対応・掲載先"),
        ("C26", "share", "地震時の水平力分担に関する補足（任意）"),
        ("C27", "signs", "応力図の対象架構・省略範囲と理由"),
        ("C32", "ratios", "断面検定比図の対象・省略範囲と理由"),
        ("C33", "other", "床板・小梁等の支持・荷重・仕様と別途検討先"),
        (
            "C34",
            "service",
            "使用上の支障の対象・スパン・荷重・たわみ・増大係数・制限と根拠",
        ),
        ("D05", "damage", "緩和の採用条件・損傷の検証内容と資料"),
        ("R05", "criteria", "方向別の採用基準・適用条件・計算根拠"),
        ("R07", "decision", "方向別の確認結果・判断者と資料"),
        (
            "U06",
            "local",
            "局部座屈・せん断破壊等の対象と検証内容・資料",
        ),
        ("U08", "collapse", "方向・符号別の崩壊形と判断根拠"),
    ];

    pub(super) fn review(&self, id: &str) -> &'static str {
        if !ReportRequirement::in_scope(id) {
            return "SEPIKA対象外";
        }
        let mut records = self
            .materials
            .iter()
            .filter(|m| m.requirement == id)
            .peekable();
        if records.peek().is_none() {
            "別途資料未登録"
        } else if records.all(|m| {
            m.reviewed
                && [
                    &m.title,
                    &m.edition,
                    &m.location,
                    &m.reviewer,
                    &m.reviewed_on,
                    &m.target,
                ]
                .iter()
                .all(|s| !s.trim().is_empty())
        }) {
            "登録資料確認済み"
        } else {
            "登録資料要確認"
        }
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.revision == 0 {
            return Err("改訂番号は 1 以上で指定してください".into());
        }
        for b in self.load_bases.values() {
            if !LoadBasis::ORIGINS.contains(&b.origin.as_str())
                || !LoadBasis::CATEGORIES.contains(&b.category.as_str())
            {
                return Err("荷重根拠の区分が不正です".into());
            }
        }
        for key in self.outline.keys() {
            if !Self::FIELDS.iter().any(|(_, k, _)| k == key) {
                return Err(format!("不明な設計者記述欄　{key}"));
            }
        }
        for id in self.reviews.keys() {
            if !ReportRequirement::in_scope(id) {
                return Err(format!("対象外の記載事項 ID　{id}"));
            }
        }
        for id in self.notes.keys().chain(self.reviews.keys()).chain(
            self.materials
                .iter()
                .map(|m| &m.requirement)
                .filter(|id| !id.is_empty()),
        ) {
            if !ReportRequirement::catalog().any(|(key, _)| key == id) {
                return Err(format!("不明な記載事項 ID　{id}"));
            }
        }
        Ok(())
    }

    pub(super) fn cover(&self) -> [(&'static str, &str); 7] {
        [
            ("工事名称", &self.project),
            ("建物・棟名称", &self.building),
            ("建設地", &self.site),
            ("構造設計者", &self.designer),
            ("設計事務所", &self.office),
            ("作成年月日", &self.date),
            ("対象範囲", &self.scope),
        ]
    }
}

impl App {
    pub fn calculation_report_info(&self) -> &ReportInfo {
        &self.core.scoped.report_info
    }

    /// 計算書の記述だけを更新する。未登録の記載事項 ID は受け付けない。
    pub fn set_calculation_report_info(&mut self, info: ReportInfo) -> Result<(), String> {
        info.validate()?;
        if self.core.scoped.report_info != info {
            self.core.scoped.report_info = info;
            self.core.scoped.staleness.unsaved_changes = true;
        }
        Ok(())
    }
}
