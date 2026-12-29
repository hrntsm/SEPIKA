//! 保存した増分解析に対する個別確認票の書き出しと、根拠の登録・再照査。
use sepika_app::app::App;
use sepika_design_jp::secondary::adoption::MemberReview;
use sepika_solver::{nonlinear::pushover::PushoverSign, statics::analysis::SeismicDir};
use std::{error::Error, fs, path::PathBuf};

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<PathBuf> = std::env::args_os().skip(1).map(Into::into).collect();
    let (project, sheet, save) = match args.as_slice() {
        [project, sheet] => (project, sheet, None),
        [project, sheet, save] => (project, sheet, Some(save)),
        _ => return Err("入力.ovika 確認票.json [登録先.ovika] を指定してください".into()),
    };
    if save.unwrap_or(sheet).try_exists()? {
        return Err("出力先には新しいファイル名を指定してください".into());
    }
    let mut app = App::default();
    app.open_project_from(project.clone());
    if let Some(reason) = &app.state().scoped.last_error {
        return Err(reason.clone().into());
    }
    if app.state().scoped.results.is_none() {
        return Err("保存された解析結果がありません".into());
    }
    let mut rows: Vec<MemberReview> = if save.is_some() {
        serde_json::from_slice(&fs::read(sheet)?)?
    } else {
        Vec::new()
    };
    let mut count = 0;
    for dir in [SeismicDir::X, SeismicDir::Y] {
        app.set_pushover_view_dir(dir);
        app.core.analysis_cfg.push_dir = dir;
        for sign in [PushoverSign::Negative, PushoverSign::Positive] {
            app.core.analysis_cfg.push_sign = sign;
            let current = app.holding_review().member_reviews;
            if save.is_none() {
                rows.extend(current);
                continue;
            }
            let submitted: Vec<_> = rows
                .iter()
                .filter(|r| r.target.direction == dir && r.target.sign == sign)
                .cloned()
                .collect();
            if current.len() != submitted.len() {
                return Err(format!(
                    "{dir:?}{sign:?} の確認項目が一致しません。全行を残してください"
                )
                .into());
            }
            if submitted.is_empty() {
                continue;
            }
            count += submitted.len();
            app.set_holding_member_reviews(submitted)?;
            match app.run_holding_review().calculation {
                Ok(_) => println!("{dir:?}{sign:?} の採用条件成立"),
                Err(reason) => println!("{dir:?}{sign:?} の採用保留\n{reason}"),
            }
        }
    }
    if let Some(dest) = save {
        if count == 0 || count != rows.len() {
            return Err("登録対象を確認できません".into());
        }
        app.save_project_to(dest.clone());
        if let Some(reason) = &app.state().scoped.last_error {
            return Err(reason.clone().into());
        }
    } else {
        println!("個別確認 {} 件", rows.len());
        serde_json::to_writer_pretty(fs::File::create_new(sheet)?, &rows)?;
    }
    Ok(())
}
