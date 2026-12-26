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
    pub notes: BTreeMap<String, String>,
    pub materials: Vec<ReportMaterial>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReportMaterial {
    pub requirement: String,
    pub title: String,
    pub edition: String,
    pub author: String,
    pub location: String,
    pub reviewed: bool,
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
            notes: BTreeMap::new(),
            materials: Vec::new(),
        }
    }
}

impl ReportInfo {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.revision == 0 {
            return Err("改訂番号は 1 以上で指定してください".into());
        }
        for id in self.notes.keys().chain(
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
