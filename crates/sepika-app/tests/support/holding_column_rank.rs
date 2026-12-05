use super::App;
use sepika_solver::statics::analysis::SeismicDir;

pub fn give_wall_candidate_fixture_independent_column_ranks(app: &mut App) {
    let bundle = app.core.scoped.results.as_mut().unwrap();
    let run = match app.core.scoped.pushover_view_dir {
        SeismicDir::X => &mut bundle.pushover_x,
        SeismicDir::Y => &mut bundle.pushover_y,
    }
    .as_mut()
    .unwrap();
    let step = run.ds_evaluation.as_ref().unwrap().step;
    let record = run
        .confirmed_history
        .as_mut()
        .unwrap()
        .iter_mut()
        .find(|record| record.step == step)
        .unwrap();
    // 壁側柱のせん断力一定を仮定せず、壁の数値条件を独立に照合する。
    for member in &mut record.members {
        if let Some(compression_n) = &mut member.rc_column_table_compression_n {
            *compression_n = 20_000_000.0;
        }
    }
}
