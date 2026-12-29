//! report_officeと同じ条件で青葉事務所の非崩壊階の感度をJSONで出力する。
#[allow(dead_code)]
#[path = "report_office.rs"]
mod report_office;
use sepika_app::app::App;
use sepika_job::holding::separate::SeparateDsSettings;
use sepika_solver::{nonlinear::pushover::PushoverSign, statics::analysis::SeismicDir};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let dir = std::path::PathBuf::from(args.next().ok_or("出力先を指定してください")?);
    std::fs::create_dir_all(&dir)?;
    let filter = args.next();
    let mut ran = false;
    let mut errors = Vec::new();
    for axis in [SeismicDir::Y, SeismicDir::X] {
        for sign in [PushoverSign::Positive, PushoverSign::Negative] {
            let case = format!("{axis:?}-{sign:?}");
            if filter
                .as_ref()
                .is_some_and(|v| v.to_str() != Some(case.as_str()))
            {
                continue;
            }
            ran = true;
            let mut app = App::default();
            report_office::prepare_office(&mut app)?;
            report_office::run_direction(&mut app, axis, sign)?;
            app.set_pushover_view_dir(axis);
            for factor in [1.05, 2.] {
                let name = format!("{axis:?}-{sign:?}-{factor}");
                eprintln!("{name} 開始");
                let settings = SeparateDsSettings {
                    layer: 1,
                    factor,
                    drift_denom: 100.,
                    load_factor_limit: 17,
                    step: None,
                };
                match app.separate_steel_ds(settings) {
                    Err(reason) => {
                        eprintln!("{name} {reason}");
                        errors.push(reason);
                    }
                    Ok(trial) => {
                        let f = trial.response.forces[trial.layer]
                            .as_ref()
                            .map_err(Clone::clone)?;
                        eprintln!(
                            "{name} step={} δ={} Q={} B={} βu={} {:?} {:?}",
                            trial.point.step,
                            trial.drift_mm,
                            f.qu_n,
                            f.brace_n,
                            f.beta_u,
                            trial.assessment.demand,
                            trial.assessment.holds
                        );
                        serde_json::to_writer(
                            std::fs::File::create(dir.join(format!("{name}.json")))?,
                            &trial,
                        )?;
                    }
                }
            }
        }
    }
    if !ran {
        return Err("加力方向はX-Positive、X-Negative、Y-Positive、Y-Negativeから選びます".into());
    }
    if !errors.is_empty() {
        return Err(errors.join("\n").into());
    }
    Ok(())
}
