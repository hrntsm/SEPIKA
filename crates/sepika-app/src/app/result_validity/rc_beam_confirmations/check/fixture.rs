use super::*;
#[path = "../../../../../../sepika-design-jp/tests/fixtures/rc_beam_asymmetric_model.rs"]
pub mod input;
use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::{MaterialCategory, MemberLoad, MemberLoadKind};
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
use sepika_element::behavior::RcBeamEndState::{BeforeYield, BottomYield, TopYield};
use sepika_solver::nonlinear::pushover::RcBeamFaceState;

pub const BEAM: ElemId = ElemId(2);

pub fn frame() -> App {
    let mut model = crate::sample::portal_frame();
    model.elements[BEAM.index()].force_regime = sepika_core::model::ForceRegime::Fiber;
    for node in [1, 3] {
        model.nodes[node].coord[0] = 4300.0;
    }
    model.load_cases[0].member = vec![MemberLoad::manual(
        BEAM,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Point {
            a: 3150.0,
            p: 120_000.0,
        },
    )];
    for (index, name, category) in [
        (1, "Fc30", MaterialCategory::Concrete),
        (2, "SD345", MaterialCategory::Rebar),
    ] {
        let mut material = input::material(name, category);
        material.id = MaterialId(index);
        model.materials.push(material);
    }
    let mut section = input::section(400., 600., 19., &[3], &[2]);
    section.id = SectionId(1);
    section.material = Some(MaterialId(1));
    section.rebar_material = Some(MaterialId(2));
    section.shear_rebar_material = Some(MaterialId(2));
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    model.sections[1] = section;
    let mut app = App::default();
    assert!(
        app.load_model(crate::app::test_support::with_explicit_pushover_gravity(
            model
        ))
    );
    app.core.analysis_cfg.threads = 1;
    app.core.analysis_cfg.push_steps = 3;
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    for sign in [PushoverSign::Positive, PushoverSign::Negative] {
        app.core.analysis_cfg.push_sign = sign;
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let history = run
            .member_history
            .iter_mut()
            .find(|h| h.elem == BEAM)
            .unwrap();
        let (mi, mj, si, sj) = if sign == PushoverSign::Positive {
            (-200e6, 180e6, TopYield, BottomYield)
        } else {
            (170e6, -190e6, BottomYield, TopYield)
        };
        for step in [0, 1] {
            let face = |position_mm, mz, state| {
                Ok(RcBeamFaceState {
                    step,
                    position_mm,
                    mz: if step == 0 { 0. } else { mz },
                    my: 0.,
                    n: 0.,
                    state: if step == 0 { BeforeYield } else { state },
                })
            };
            history.records[step as usize].rc_beam_faces =
                [face(150., mi, si), face(4150., mj, sj)];
        }
    }
    app
}

pub fn positive_run(app: &mut App) -> &mut PushoverResult {
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_opposite_runs[0]
        .as_deref_mut()
        .unwrap()
}

pub fn confirmed() -> App {
    let mut app = frame();
    let mut beam = RcBeamConfirmation {
        q0_kn: ["30".into(), "-90".into()],
        envelope: true,
        ..Default::default()
    };
    for (side, sign, bounds_kn_m) in [
        (0, PushoverSign::Positive, ["250", "190"]),
        (1, PushoverSign::Negative, ["190", "210"]),
    ] {
        let input = DirectionInput {
            step: 1,
            i_top: Some(side == 0),
            bounds_kn_m: bounds_kn_m.map(str::to_string),
            bars_and_anchorage: true,
            support_transfer: true,
            mechanism: true,
            reference: "設計資料 G1 第3版".into(),
        };
        let evidence = app.beam_evidence(BEAM, SeismicDir::X, sign, 1).unwrap();
        let (_, digest) = evidence.evaluate(&app.core.model, &beam, &input).unwrap();
        beam.by_axis[0][side] = Direction {
            input,
            confirmed: Some(digest),
        };
    }
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_confirmations
        .insert(BEAM, beam);
    app
}

pub fn set_shear(beam: &mut RcBeamConfirmation, value: String) {
    beam.q0_kn[1] = value;
}
