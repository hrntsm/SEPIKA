use super::*;
use markup::escape;
use sepika_core::model::{ElementKind, MemberPosition};
use std::fmt::Write;

/// 現在の入力だけを保持し、検定時の配筋・解析結果を重ねない。
pub struct DrawingSnapshot {
    model: Model,
    input: InputReference,
    title: String,
}

impl App {
    pub fn drawing_snapshot(&self) -> DrawingSnapshot {
        DrawingSnapshot {
            model: self.state().model.clone(),
            input: self.input_reference(),
            title: self.calculation_report_info().project.clone(),
        }
    }
}

fn schedule(model: &Model, html: &mut String) -> Result<(), String> {
    let stories = model.node_stories();
    let profiles = model.resolve_girder_profiles()?;
    html.push_str("<h2>断面リスト</h2><p>長さは mm。端部の直接指定を優先します。各端の長さは節点からの起点・端部断面長・ハンチ長の順です。</p><table><tr><th>階<th>部材<th>符号<th>i端<th>中央<th>j端<th>i端の長さ<th>j端の長さ</tr>");
    for e in &model.elements {
        if !matches!(e.kind, ElementKind::Beam | ElementKind::Brace) {
            continue;
        }
        let run = model.girder_run(e.id);
        if run.is_some_and(|r| r.members[0] != e.id) {
            continue;
        }
        let span = model.girder_profile_span(e.id, &profiles);
        let ends = span.ends;
        let story = model
            .input_member_story(e, &stories)
            .and_then(|id| model.stories.get(id.index()))
            .map_or("—", |v| &v.name);
        let section = model.element_section(e);
        let label = |s: Option<&sepika_core::model::Section>| {
            s.map_or_else(
                || "未割当".to_owned(),
                |s| {
                    s.shape.as_ref().map_or_else(
                        || format!("{}（寸法未登録）", s.name),
                        |v| v.dimension_label(),
                    )
                },
            )
        };
        let end = |i: usize| {
            ends[i]
                .and_then(|v| model.girder_profiles[v.rule].shape.as_ref())
                .map_or_else(
                    || {
                        label(model.member_section_at(
                            &model.elements[span.outer[i].index()],
                            MemberPosition::end(i),
                        ))
                    },
                    |v| v.dimension_label(),
                )
        };
        let lengths = |i: usize| {
            ends[i].map_or_else(
                || "—".into(),
                |v| {
                    format!(
                        "{:.2} / {:.2} / {:.2}",
                        v.origin_mm, v.constant_mm, v.haunch_mm
                    )
                },
            )
        };
        html.push_str("<tr>");
        for v in [
            story.to_string(),
            run.map_or_else(
                || format!("#{}", e.id.0),
                |r| {
                    format!(
                        "一本材 {}",
                        r.members
                            .iter()
                            .map(|id| format!("#{}", id.0))
                            .collect::<Vec<_>>()
                            .join("・")
                    )
                },
            ),
            section.map_or("—", |s| &s.name).to_string(),
            end(0),
            label(section),
            end(1),
            lengths(0),
            lengths(1),
        ] {
            write!(html, "<td>{}</td>", escape(&v)).unwrap();
        }
        html.push_str("</tr>");
    }
    html.push_str("</table>");
    Ok(())
}

impl DrawingSnapshot {
    /// 索引と略図の ZIP を組み立てる。部材と断面の対応を確定できなければ停止する。
    pub fn generate(self) -> Result<ReportOutput, String> {
        let Self {
            model,
            input,
            title,
        } = self;
        model.validate_reference_ids().map_err(|e| e.to_string())?;
        let chapter = figures::model_sheets(&model);
        let source = format!("物件 {}　入力版 {}", input.project, input.generation);
        let mut html = format!(
            r#"<!doctype html><html lang="ja"><meta charset="utf-8"><title>SEPIKA 構造図</title>
<style>body{{font:15px/1.6 sans-serif;margin:3em;color:#17364d}} h1,a{{color:#006961}}th,td{{text-align:left;padding:.5em;border-bottom:1px solid #dae5ea}}th{{background:#e4f1ef}}li{{margin:.35em}}</style>
<h1>構造図　{}</h1><p>{}<br>入力識別子 {}</p><p>入力時の略図・縮尺任意。解析結果と検定時の配筋は含みません。断面図は登録断面ごとに示します。大梁の端部寸法は断面リストで確認してください。</p><ul>"#,
            escape(&title),
            escape(&source),
            escape(&input.input)
        );
        let mut files = vec![];
        let mut notes = vec![];
        for f in chapter.figures() {
            write!(
                html,
                r#"<li><a href="{}">{}</a></li>"#,
                escape(&f.file),
                escape(&f.title)
            )
            .unwrap();
            notes.extend(f.gaps.iter().map(|gap| format!("{}　{gap}", f.title)));
            files.push((f.file.clone(), svg::sheet(f, &source, None)));
        }
        if files.is_empty() {
            return Err("作図できる階・通り・断面がありません".into());
        }
        html.push_str("</ul>");
        notes.extend(
            chapter
                .listings
                .iter()
                .filter(|(_, _, d)| d.figure.is_none())
                .map(|(_, _, d)| format!("{}　{}　{}", d.target, d.status, d.reason)),
        );
        if !notes.is_empty() {
            html.push_str("<h2>作図上の注意</h2>");
            for note in &notes {
                write!(html, "<p>{}</p>", escape(note)).unwrap();
            }
        }
        schedule(&model, &mut html)?;
        html.push_str("</html>");
        notes.insert(
            0,
            format!(
                "構造図 {} 枚　展開後に index.html を開いてください",
                files.len()
            ),
        );
        files.push(("index.html".into(), html));
        Ok(ReportOutput::drawings(input, notes, files))
    }
}
