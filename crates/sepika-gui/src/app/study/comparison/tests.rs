use super::super::tests::{app, assign, wait};
use super::*;

pub(in crate::app::study) fn computed() -> App {
    compute(app())
}

fn compute(mut app: App) -> App {
    app.session
        .core
        .model
        .combinations
        .push(sepika_core::model::LoadCombination {
            name: "長期＋地震X".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
        });
    app.create_study("比較回帰".into(), vec![ElemId(2)])
        .unwrap();
    app.session.create_comparison(0, "案A".into()).unwrap();
    app.session.create_comparison(0, "案B".into()).unwrap();
    app.switch_study(Location::Proposal(0, 1)).unwrap();
    assert!(assign(&mut app, 2));
    for p in 0..3 {
        app.session.start_study_calculation(0, p).unwrap();
        wait(&mut app);
    }
    app
}
