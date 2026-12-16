fn combined(
    batch: &sepika_job::static_analysis::StaticAllComputed,
) -> sepika_solver::statics::linear::StaticOnce {
    let sources: Vec<_> = batch.combos[0]
        .1
        .iter()
        .map(|(id, k)| (&batch.cases.iter().find(|row| row.0 == *id).unwrap().1, *k))
        .collect();
    sepika_solver::statics::linear::superpose_static(&sources).unwrap()
}
