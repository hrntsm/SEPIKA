fn assert_steel_column_lengths(app: &mut App, expected: &[(ElemId, &str)]) {
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let results = app.current_design_results().unwrap();
    for &(id, lengths) in expected {
        let column = results
            .member_checks
            .iter()
            .find(|member| member.elem == id)
            .unwrap();
        assert_eq!(column.positions.len(), 3);
        for position in &column.positions {
            match &position.outcome {
                CheckOutcome::Checked(result) => {
                    assert!(result.detail.contains(lengths), "{:?}", result.detail)
                }
                CheckOutcome::Skipped { reason } => assert!(reason.contains(lengths), "{reason}"),
            }
        }
    }
}
