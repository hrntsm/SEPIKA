use super::*;
use sepika_core as core_fixture_api;
#[path = "../../../sepika-core/tests/support/assignment_identity_model.rs"]
mod fixture;

#[test]
fn 準備計算は孤立版を表示し領域と入力荷重を未更新にする() {
    for wall in [false, true] {
        let mut app = App::default();
        app.core.model = fixture::with_plate_metadata(wall);
        super::tests::assign_zero_density_test_frame_sections(&mut app.core.model);
        if wall {
            app.core.model.unassigned_posts.push(fixture::divider(true));
        } else {
            app.core
                .model
                .unassigned_beams
                .push(fixture::divider(false));
        }
        let before = app.core.model.clone();
        app.sync_auto_load_cases_action();
        let reason = app.core.scoped.last_error.as_ref().unwrap();
        assert!(reason.contains("孤立版"));
        assert!(reason.contains("未更新"));
        assert!(reason.contains("0.0025"));
        fixture::assert_inputs_eq(&app.core.model, &before);
    }
}

#[test]
fn 一般準備の候補拒否は支持再推定もauto_ex生成記録強度入力も確定しない() {
    use sepika_core::model::SecondaryMemberEnds;
    for wall in [false, true] {
        let mut app = App::default();
        app.core.model = fixture::with_plate_metadata(wall);
        super::tests::assign_zero_density_test_frame_sections(&mut app.core.model);
        let mut member = fixture::divider(wall);
        member.ends = SecondaryMemberEnds::Detached(if wall {
            [[2000., 0., 0.], [2000., 0., 3000.]]
        } else {
            [[2000., 0., 0.], [2000., 3000., 0.]]
        });
        if wall {
            app.core.model.unassigned_posts.push(member);
        } else {
            app.core.model.unassigned_beams.push(member);
        }
        let before = app.core.model.clone();
        app.ensure_preparation();
        assert!(app
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("孤立版"));
        fixture::assert_inputs_eq(&app.core.model, &before);
        assert_eq!(
            app.core.model.seismic_weight_generation,
            before.seismic_weight_generation
        );
        assert_eq!(app.core.scoped.undo.revision(), 0);
        assert!(!app.core.scoped.undo.can_undo());
    }
}
