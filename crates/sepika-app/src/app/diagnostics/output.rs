//! 診断一覧・CSV・計算書で共有する見出しと出力内容。
use super::*;
use std::fmt::Write;

impl DiagnosticGroup {
    pub fn category(&self) -> &'static str {
        match self.diagnostic.code.as_str() {
            "D07003" => "実験資料の範囲",
            "D03007" | "D07006" | "D07033" => "規準解説の注意",
            "D07022" | "D07023" => "規準の推奨事項",
            "D07016" | "D07017" | "D07018" | "D07019" => "構造規定",
            "D03008" | "D03009" | "D03010" | "D03011" => "モデル化・履歴則",
            "D03006" | "D06059" | "D06061" | "D06062" | "D07020" | "D07021" | "D07034"
            | "D07035" | "D07036" | "D07037" | "D07038" | "D07044" | "D07045" | "D07046" => {
                "計算上の仮定・簡略化"
            }
            "D07004" | "D07005" | "D07007" | "D07008" | "D07009" | "D07010" | "D07011"
            | "D07012" | "D07013" | "D07014" | "D07015" | "D07043" | "D06051" | "D06058"
            | "D08012" => "適用・採用条件",
            "D06040" | "D06041" | "D06042" | "D06043" | "D06044" | "D06045" | "D06046"
            | "D06047" | "D06048" | "D06052" | "D06053" | "D06054" | "D06055" | "D06056"
            | "D06057" | "D06060" => "解析の終了・収束",
            "D07026" | "D07028" | "D07030" | "D07032" | "D07040" | "D07042" => "検定・判定結果",
            "D07024" | "D07027" | "D07029" | "D07031" | "D07039" | "D07041" | "D08010" => {
                "未算定・未検定"
            }
            _ if self.diagnostic.severity == DiagSeverity::Error => "入力不備・計算失敗",
            _ => "入力・計算条件",
        }
    }
    pub fn target_label(&self) -> String {
        match self.diagnostic.target {
            Some(DiagTarget::Member(id)) => format!("部材 #{}", id.0),
            Some(DiagTarget::Node(id)) => format!("節点 #{}", id.0),
            None => String::new(),
        }
    }
    pub fn level(&self) -> &'static str {
        match self.diagnostic.severity {
            DiagSeverity::Error => "ERROR",
            DiagSeverity::Warning => "WARN",
            DiagSeverity::Info => "INFO",
        }
    }
    pub fn step_list(&self) -> String {
        let mut text = String::new();
        let mut steps = self.steps.iter().copied().peekable();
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
}

fn csv(value: &str) -> String {
    let prefix = if value.trim_start().starts_with(['=', '+', '-', '@'])
        || value.starts_with(['\t', '\r', '\n'])
    {
        "'"
    } else {
        ""
    };
    format!("\"{}{}\"", prefix, value.replace('"', "\"\""))
}

pub fn diagnostic_csv(sections: &[DiagnosticSection]) -> String {
    let mut text = String::from("工程,対象範囲,状態,重要度,コード,区分,対象,位置,内容,発生回数,発生ステップ,最大比,最大比ステップ\n");
    for s in sections {
        let head = format!("{},{},{}", s.stage.label(), csv(&s.label), s.status.label());
        if s.rows.is_empty() {
            writeln!(text, "{head},,,,,,,,,,").unwrap();
        }
        for row in &s.rows {
            let d = &row.diagnostic;
            writeln!(
                text,
                "{head},{},{},{},{},{},{},{},{},{},{}",
                row.level(),
                csv(&d.code),
                row.category(),
                csv(&row.target_label()),
                csv(d.position.as_deref().unwrap_or("")),
                csv(&d.message),
                row.occurrences,
                csv(&row.step_list()),
                row.peak_ratio.map(|v| v.to_string()).unwrap_or_default(),
                row.peak_ratio
                    .and(d.step)
                    .map(|v| v.to_string())
                    .unwrap_or_default()
            )
            .unwrap();
        }
    }
    text
}

fn escape(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

/// ブラウザーで印刷可能な計算書の診断章。外部資源は読み込まない。
pub fn diagnostic_chapter(sections: &[DiagnosticSection]) -> String {
    chapter(sections, &[])
}

fn chapter(current: &[DiagnosticSection], saved: &[DiagnosticSection]) -> String {
    let mut text = String::from(
        r#"<!doctype html><html lang="ja"><meta charset="utf-8"><title>SEPIKA 構造計算書　計算診断</title>
<style>
@page{size:A4;margin:16mm}body{margin:auto;padding:1em;max-width:66em;font:10pt/1.6 sans-serif;color:#193245}h1{border-bottom:3px solid}h3{font-size:12pt;background:#edf3f6;border-left:4px solid #396381;padding:.3em;break-after:avoid}table{width:100%;border-collapse:collapse;table-layout:fixed}td,th{vertical-align:top;border-bottom:1px solid #bccad3;padding:.4em;text-align:left;overflow-wrap:anywhere;white-space:pre-wrap}tr{break-inside:avoid}.ERROR{color:#941c19}.WARN{color:#854700}small{font-size:9pt}
</style><body><header>SEPIKA　構造計算書</header><h1>計算診断</h1>
<p>実行済みは合格を意味しません。今回失敗と前回結果を区別し、未算定・採用制限を各工程の結果と照合してください。</p>"#,
    );
    for (heading, sections) in [
        ("現在の記録", current),
        ("プロジェクト保存時の記録（履歴）", saved),
    ] {
        write!(text, "<h2>{heading}</h2>").unwrap();
        if sections.is_empty() {
            text.push_str("<p>記録なし</p>");
        }
        section_tables(&mut text, sections);
    }
    text.push_str("</body></html>");
    text
}

fn section_tables(text: &mut String, sections: &[DiagnosticSection]) {
    for section in sections {
        write!(
            text,
            "<h3>{} {}　{}　{}件</h3>",
            section.stage.label(),
            escape(&section.label),
            section.status.label(),
            section.rows.len()
        )
        .unwrap();
        if section.rows.is_empty() {
            continue;
        }
        text.push_str(r#"<table><thead><tr><th style="width:19%">重要度・区分</th><th style="width:19%">対象・位置</th><th>内容・発生状況</th></tr></thead><tbody>"#);
        for row in &section.rows {
            let d = &row.diagnostic;
            write!(text,r#"<tr><td><b class="{}">{} {}</b><br>{}</td><td>{}<br>{}</td><td>{}<br><small>発生{}回"#,row.level(),row.level(),escape(&d.code),row.category(),row.target_label(),escape(d.position.as_deref().unwrap_or("")),escape(&d.message),row.occurrences).unwrap();
            if !row.steps.is_empty() {
                write!(text, "　ステップ {}", row.step_list()).unwrap();
            }
            if let (Some(ratio), Some(step)) = (row.peak_ratio, d.step) {
                write!(text, "　最大比 {ratio:.4}（ステップ {step}）").unwrap();
            }
            text.push_str("</small></td></tr>");
        }
        text.push_str("</tbody></table>");
    }
}

impl App {
    pub fn diagnostic_csv(&self) -> String {
        diagnostic_csv(&self.diagnostic_report())
    }
    pub fn diagnostic_chapter(&self) -> String {
        chapter(
            &self.recorded_diagnostics(),
            &self.core.scoped.saved_diagnostics,
        )
    }
}
