use super::*;
use crate::design_load::{DesignLoad, MemberDesignLoad};
use crate::steel::column_beam::{evaluate, ColumnBeamRatio};
use sepika_core::ids::{LoadCaseId, LoadCombinationId, StoryId};
use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, NodalLoad, Story};
use sepika_element::frame::beam::MemberForces;

fn joint(grade: &str) -> Model {
    let mut model = panel_758_model(0.);
    let mut steel = model.materials[2].clone();
    steel.id = MaterialId(3);
    steel.name = grade.into();
    model.materials.push(steel);
    model.sections[0].material = Some(MaterialId(3));
    model.stories = (0..3)
        .map(|i| {
            Story::new(
                StoryId(i),
                format!("{}F", i + 1),
                Some(3000. * f64::from(i)),
                Some(0.),
            )
        })
        .collect();
    for (id, kind, name) in [
        (0, LoadCaseKind::Dead, "G"),
        (1, LoadCaseKind::Live, "P"),
        (2, LoadCaseKind::Seismic, "EX"),
    ] {
        model.load_cases.push(LoadCase {
            id: LoadCaseId(id),
            kind,
            name: name.into(),
            origin: Default::default(),
            member: vec![],
            nodal: vec![],
        });
    }
    model.load_cases[2].nodal.push(NodalLoad::seismic_ai(
        StoryId(1),
        NodeId(0),
        [1., 0., 0., 0., 0., 0.],
    ));
    model.combinations.push(LoadCombination {
        id: LoadCombinationId(0),
        name: "G+P+EX".into(),
        display_only: false,
        terms: vec![
            (LoadCaseId(0), 1.),
            (LoadCaseId(1), 1.),
            (LoadCaseId(2), 1.),
        ],
    });
    model
}

fn response(n: f64) -> Vec<(ElemId, MemberForces)> {
    let force = [n, 0., 0., 0., 0., 0.];
    vec![
        (
            ElemId(0),
            MemberForces {
                at: vec![(0., [0.; 6]), (1., force)],
            },
        ),
        (
            ElemId(1),
            MemberForces {
                at: vec![(0., [0.; 6]), (1., force)],
            },
        ),
    ]
}

fn rows(model: &Model) -> Vec<ColumnBeamRatio> {
    let load = MemberDesignLoad::resolve(
        model,
        Ok(DesignLoad::Combination(LoadCombinationId(0))),
        LoadTerm::Short,
    );
    let zero = response(0.);
    evaluate(&load, &zero, Some(&zero), |_| Some(&zero))
}

#[test]
fn bcp325の柱梁は実板厚の基準強度と全断面を使い階では接合部側が決まる() {
    let result = rows(&joint("BCP325"));
    assert_eq!(result.len(), 2);
    let node = result[0].result.as_ref().unwrap();
    assert_eq!(node.columns_nmm, 2_301_644_800.);
    assert_eq!(node.denominator_nmm, 1_495_728_000.);
    assert!((node.ratio() - 1.5388124044).abs() < 1e-10);
    let floor = result[1].result.as_ref().unwrap();
    assert!((floor.denominator_nmm - 1_738_502_350.417).abs() < 0.01);
}

#[test]
fn 板厚六ミリを含み強度が異なる梁の全断面には単一の基準強度を適用しない() {
    let mut model = joint("STKR490");
    for t_mm in [5.9, 6.] {
        let Some(SectionShape::SteelBox {
            thick,
            horizontal_thick,
            ..
        }) = &mut model.sections[0].shape
        else {
            unreachable!()
        };
        *thick = t_mm;
        *horizontal_thick = t_mm;
        assert_eq!(rows(&model).len(), usize::from(t_mm == 6.));
    }
    let mut model = joint("BCP325");
    let Some(SectionShape::SteelH { flange_thick, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    *flange_thick = 41.;
    let result = rows(&model);
    assert!(result[0]
        .result
        .as_ref()
        .unwrap_err()
        .contains("基準強度Fが一致しません"));
    assert!(result[1].result.is_err());
}

#[test]
fn 負加力で下柱の接合端だけが軸降伏し上柱は純曲げ耐力を保つ() {
    let mut model = joint("BCP325");
    model.combinations[0].terms[2].1 = -1.;
    let load = MemberDesignLoad::resolve(
        &model,
        Ok(DesignLoad::Combination(LoadCombinationId(0))),
        LoadTerm::Long,
    );
    let earthquake = response(4_000_000.);
    let result = evaluate(
        &load,
        &response(-5_987_200.),
        Some(&response(-1_987_200.)),
        |_| Some(&earthquake),
    );
    assert_eq!(result[0].direction, "X－");
    assert_eq!(
        result[0].result.as_ref().unwrap().columns_nmm,
        1_150_822_400.
    );
    assert_eq!(result[0].result.as_ref().unwrap().comparison(), "下限未満");
    for bad in [None, Some(&earthquake[..1]), Some(&earthquake[..])] {
        let missing = evaluate(&load, &response(0.), Some(&response(0.)), |_| bad);
        assert!(missing.iter().all(|r| r.result.is_err()));
    }
}

#[test]
fn ピンは当該端だけを除き鋼管種別と加力方向を区別する() {
    let mut model = joint("STKR400");
    model.elements[2].end_cond[1] = EndCondition::Pinned;
    model.elements[3].end_cond[1] = EndCondition::Pinned;
    let result = rows(&model);
    assert_eq!(result.len(), 1);
    assert_eq!(result[0].scope, "ルート2・3");
    assert_eq!(
        result[0].result.as_ref().unwrap().denominator_nmm,
        747_864_000.
    );
    model.elements[3].end_cond[0] = EndCondition::Pinned;
    assert!(rows(&model)[0].result.is_err());
    model.load_cases[2].name = "EY".into();
    model.load_cases[2].nodal[0].values.swap(0, 1);
    assert!(rows(&model).is_empty());
    for node in &mut model.nodes {
        node.coord.swap(0, 1);
    }
    model.elements[3].end_cond[0] = EndCondition::Fixed;
    let result = rows(&model);
    assert_eq!(result[0].direction, "Y＋");
    assert_eq!(
        result[0].result.as_ref().unwrap().denominator_nmm,
        747_864_000.
    );
}

#[test]
fn 接合部パネルの式が適用外でも節点比は残し階だけを未算定にする() {
    for grade in ["BCR295", "JBCR295", "BCP235"] {
        let mut model = joint(grade);
        model.sections[0].panel_thickness = Some(21.);
        let result = rows(&model);
        assert!(result[0].result.is_ok());
        assert!(result[1].result.is_err());
    }
    assert!(rows(&joint("BCP325X")).is_empty());
    let mut model = joint("BCP325");
    model.elements.remove(1);
    let result = rows(&model);
    assert_eq!(result.len(), 1);
    assert!(result[0].node.is_none() && result[0].result.is_err());
}
