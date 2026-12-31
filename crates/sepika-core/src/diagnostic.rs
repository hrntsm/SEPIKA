//! 計算の判定に付随する診断。処理の続行・停止は発生元が決める。
use crate::ids::{ElemId, NodeId};

/// 診断の重要度。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DiagSeverity {
    Error,
    Warning,
    Info,
}

/// 診断が指す対象（モデルの節点・部材ID）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DiagTarget {
    Node(NodeId),
    Member(ElemId),
}

/// 一つの対象・位置・ステップでの発生記録。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Diagnostic {
    pub code: String,
    pub severity: DiagSeverity,
    pub message: String,
    pub target: Option<DiagTarget>,
    pub position: Option<String>,
    pub step: Option<u32>,
}

impl Diagnostic {
    pub fn new(code: &'static str, severity: DiagSeverity, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            severity,
            message: message.into(),
            target: None,
            position: None,
            step: None,
        }
    }
    pub fn warning(code: &'static str, message: impl Into<String>) -> Self {
        Self::new(code, DiagSeverity::Warning, message)
    }
    pub fn member(mut self, id: ElemId) -> Self {
        self.target = Some(DiagTarget::Member(id));
        self
    }
    pub fn at(mut self, position: impl Into<String>) -> Self {
        self.position = Some(position.into());
        self
    }
    pub fn as_str(&self) -> &str {
        &self.message
    }
}

impl std::ops::Deref for Diagnostic {
    type Target = str;
    fn deref(&self) -> &str {
        &self.message
    }
}
impl std::borrow::Borrow<str> for Diagnostic {
    fn borrow(&self) -> &str {
        &self.message
    }
}
impl std::fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

/// 昇順のステップ番号を連続区間ごとにまとめる。
pub fn step_list(steps: &[u32]) -> String {
    use std::fmt::Write;
    let mut text = String::new();
    let mut steps = steps.iter().copied().peekable();
    while let Some(first) = steps.next() {
        let mut end = first;
        while steps.peek().is_some_and(|s| end.checked_add(1) == Some(*s)) {
            end = steps.next().unwrap();
        }
        if !text.is_empty() {
            text.push('、');
        }
        write!(text, "{first}").unwrap();
        if end != first {
            write!(text, "～{end}").unwrap();
        }
    }
    text
}
