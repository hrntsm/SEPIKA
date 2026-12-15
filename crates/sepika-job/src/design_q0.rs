//! 全長単純梁の端せん断と、検定用・地震用の重力ケース選択。

use std::collections::HashMap;

use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::model::{ElementData, LoadCaseKind, Model, LL_FRAME_CASE_NAME};
use sepika_element::frame::beam::MemberForces;
use sepika_load::simple_beam::{rc_beam_q0_by_terms, simple_beam_q0_by_terms};

/// 地震用重量に使う重力ケース ID 列。検定用QL・QD1用Q0とは区別する。
/// 骨組用積載ケースは除外し、種別未設定なら先頭ケースのみを用いる。
pub fn gravity_case_ids_for_seismic_weight(model: &Model) -> Vec<LoadCaseId> {
    let any_kind_set = model
        .load_cases
        .iter()
        .any(|lc| lc.kind != LoadCaseKind::Other);
    if !any_kind_set {
        return model.load_cases.first().map(|c| c.id).into_iter().collect();
    }

    let mut result: Vec<LoadCaseId> = model
        .load_cases
        .iter()
        .filter(|lc| lc.kind == LoadCaseKind::Dead)
        .map(|lc| lc.id)
        .collect();

    let live_seismic: Vec<LoadCaseId> = model
        .load_cases
        .iter()
        .filter(|lc| lc.kind == LoadCaseKind::LiveSeismic)
        .map(|lc| lc.id)
        .collect();
    if !live_seismic.is_empty() {
        result.extend(live_seismic);
    } else {
        result.extend(
            model
                .load_cases
                .iter()
                .filter(|lc| lc.kind == LoadCaseKind::Live && lc.name != LL_FRAME_CASE_NAME)
                .map(|lc| lc.id),
        );
    }

    result
}

/// 断面検定用G+Pのケース。固定と架構用積載を種別で選び、地震重量用を除く。
pub fn gravity_case_ids_for_design(model: &Model) -> Vec<LoadCaseId> {
    model
        .load_cases
        .iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Dead | LoadCaseKind::Live))
        .map(|c| c.id)
        .collect()
}

/// 全指定ケースの解析済み内力を加算する。1件でも欠落すれば不足ケースを返す。
pub fn complete_gravity_member_forces<F>(
    ids: &[LoadCaseId],
    mut force_of: F,
) -> Result<Vec<(ElemId, MemberForces)>, Vec<LoadCaseId>>
where
    F: FnMut(LoadCaseId) -> Option<Vec<(ElemId, MemberForces)>>,
{
    let mut lists = Vec::new();
    let mut missing = Vec::new();
    for id in ids {
        match force_of(*id) {
            Some(forces) => lists.push(forces),
            None => missing.push(*id),
        }
    }
    if ids.is_empty() || !missing.is_empty() {
        return Err(missing);
    }
    let complete = |list: &Vec<(ElemId, MemberForces)>| {
        !list.is_empty()
            && list.iter().all(|(_, mf)| {
                !mf.at.is_empty()
                    && mf
                        .at
                        .iter()
                        .all(|(p, f)| p.is_finite() && f.iter().all(|v| v.is_finite()))
            })
    };
    let signature_matches = |list: &Vec<(ElemId, MemberForces)>| {
        list.len() == lists[0].len()
            && lists[0].iter().all(|(id, mf)| {
                list.iter()
                    .find(|(candidate, _)| candidate == id)
                    .is_some_and(|(_, other)| {
                        mf.at.len() == other.at.len()
                            && mf
                                .at
                                .iter()
                                .all(|(p, _)| other.at.iter().any(|(q, _)| (p - q).abs() <= 1e-9))
                    })
            })
    };
    let incomplete: Vec<_> = lists
        .iter()
        .zip(ids)
        .filter_map(|(list, id)| (!complete(list) || !signature_matches(list)).then_some(*id))
        .collect();
    if incomplete.is_empty() {
        Ok(sum_member_forces_lists(&lists))
    } else {
        Err(incomplete)
    }
}

/// 選択組合せの有効係数から非ゼロのG/P/S項を返す。地震・風は対象外。
pub fn design_gravity_terms(model: &Model, terms: &[(LoadCaseId, f64)]) -> Vec<(LoadCaseId, f64)> {
    terms
        .iter()
        .copied()
        .filter(|(id, factor)| {
            *factor != 0.0
                && model.load_cases.iter().any(|c| {
                    c.id == *id
                        && matches!(
                            c.kind,
                            LoadCaseKind::Dead | LoadCaseKind::Live | LoadCaseKind::Snow
                        )
                })
        })
        .collect()
}

/// 全有効荷重項に一意に記録された同じ部材・断面の重力内力を合成する。
/// 欠落ケースはエラー。断面の欠落・重複はその断面を除き、非有限の成分はNaNで示す。
pub fn complete_design_gravity_forces<F>(
    terms: &[(LoadCaseId, f64)],
    mut force_of: F,
) -> Result<Vec<(ElemId, MemberForces)>, String>
where
    F: FnMut(LoadCaseId) -> Option<Vec<(ElemId, MemberForces)>>,
{
    type Cuts = HashMap<u64, [f64; 6]>;
    let mut combined: Option<HashMap<ElemId, Cuts>> = None;
    let mut missing = Vec::new();
    for &(id, factor) in terms.iter().filter(|(_, factor)| *factor != 0.0) {
        if !factor.is_finite() {
            return Err(format!("荷重ケース {} の検定用重力係数が非有限です", id.0));
        }
        let Some(forces) = force_of(id).filter(|forces| !forces.is_empty()) else {
            missing.push(id);
            continue;
        };
        let mut members: HashMap<ElemId, Option<Cuts>> = HashMap::new();
        for (elem, forces) in forces {
            members
                .entry(elem)
                .and_modify(|cuts| *cuts = None)
                .or_insert_with(|| {
                    let mut cuts = Cuts::new();
                    for (xi, components) in forces.at {
                        if xi.is_finite() {
                            let position = if xi == 0.0 { 0.0 } else { xi }.to_bits();
                            cuts.entry(position)
                                .and_modify(|values| *values = [f64::NAN; 6])
                                .or_insert_with(|| components.map(|value| value * factor));
                        }
                    }
                    Some(cuts)
                });
        }
        if let Some(combined) = &mut combined {
            combined.retain(|elem, cuts| {
                let Some(Some(next)) = members.get(elem) else {
                    return false;
                };
                cuts.retain(|position, sum| {
                    let Some(components) = next.get(position) else {
                        return false;
                    };
                    for (sum, component) in sum.iter_mut().zip(components) {
                        *sum += component;
                    }
                    true
                });
                !cuts.is_empty()
            });
        } else {
            combined = Some(
                members
                    .into_iter()
                    .filter_map(|(elem, cuts)| Some((elem, cuts?)))
                    .collect(),
            );
        }
    }
    let combined = combined
        .filter(|_| missing.is_empty())
        .ok_or_else(|| format!("検定用重力応力が不足しています: {missing:?}"))?;
    let mut result: Vec<_> = combined
        .into_iter()
        .filter_map(|(elem, cuts)| {
            let mut at: Vec<_> = cuts
                .into_iter()
                .filter_map(|(position, values)| {
                    let values =
                        values.map(|value| if value.is_finite() { value } else { f64::NAN });
                    values
                        .iter()
                        .any(|value| value.is_finite())
                        .then_some((f64::from_bits(position), values))
                })
                .collect();
            at.sort_by(|(a, _), (b, _)| a.total_cmp(b));
            (!at.is_empty()).then_some((elem, MemberForces { at }))
        })
        .collect();
    result.sort_by_key(|(elem, _)| *elem);
    Ok(result)
}

/// 検定用G+Pの全長単純梁端せん断 `[N]`。RC 梁は端別合成後に最大絶対値、他はケース別の和。
/// 算定対象の RC 梁で局所基底を解決できなければ、部材 ID と理由を含む `Err` を返す。
pub fn simple_beam_q0_by_gravity_cases(model: &Model) -> Result<HashMap<ElemId, f64>, String> {
    simple_beam_q0_by_terms(model, &design_gravity_unit_terms(model))
}

/// モデル内の指定RC梁について、検定用G+Pの全長単純梁端せん断 `[N]` を返す。
/// 入力不足の場合は `None`。対象梁の局所基底が不明なら理由付き `Err` を返す。
pub fn rc_beam_q0_for_gravity_cases(
    model: &Model,
    elem: &ElementData,
) -> Result<Option<f64>, String> {
    Ok(rc_beam_q0_by_terms(
        model,
        &design_gravity_unit_terms(model),
        std::slice::from_ref(elem),
    )?
    .remove(&elem.id))
}

fn design_gravity_unit_terms(model: &Model) -> Vec<(LoadCaseId, f64)> {
    gravity_case_ids_for_design(model)
        .into_iter()
        .map(|id| (id, 1.0))
        .collect()
}

/// 複数ケースの部材内力を位置ごとに加算する（線形重ね合わせ）。
/// 近傍位置（絶対差 1e-9 以内）は足し合わせ、欠ける側は 0 とみなす。
pub fn sum_member_forces_lists(
    lists: &[Vec<(ElemId, MemberForces)>],
) -> Vec<(ElemId, MemberForces)> {
    let mut by_elem: HashMap<ElemId, Vec<(f64, [f64; 6])>> = HashMap::new();
    const POS_EPS: f64 = 1e-9;
    for list in lists {
        for (id, mf) in list {
            let entry = by_elem.entry(*id).or_default();
            for (p, f) in &mf.at {
                if let Some((_, acc)) = entry.iter_mut().find(|(q, _)| (*q - *p).abs() <= POS_EPS) {
                    for i in 0..6 {
                        acc[i] += f[i];
                    }
                } else {
                    entry.push((*p, *f));
                }
            }
        }
    }
    let mut out: Vec<(ElemId, MemberForces)> = by_elem
        .into_iter()
        .map(|(id, mut at)| {
            at.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            (id, MemberForces { at })
        })
        .collect();
    out.sort_by_key(|(id, _)| id.0);
    out
}

/// [`gravity_case_ids_for_seismic_weight`] と同じ集合の解析済み内力を加算する。
///
/// `force_of` が `None` を返すケースは飛ばす。1 件も取れなければ `None`。
pub fn sum_analyzed_gravity_member_forces<F>(
    model: &Model,
    mut force_of: F,
) -> Option<Vec<(ElemId, MemberForces)>>
where
    F: FnMut(LoadCaseId) -> Option<Vec<(ElemId, MemberForces)>>,
{
    let lists: Vec<_> = gravity_case_ids_for_seismic_weight(model)
        .into_iter()
        .filter_map(&mut force_of)
        .collect();
    if lists.is_empty() {
        None
    } else {
        Some(sum_member_forces_lists(&lists))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sum_member_forces_merges_near_positions() {
        let a = vec![(
            ElemId(1),
            MemberForces {
                at: vec![(0.0, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        )];
        let b = vec![(
            ElemId(1),
            MemberForces {
                at: vec![(1e-12, [2.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        )];
        let sum = sum_member_forces_lists(&[a, b]);
        assert_eq!(sum.len(), 1);
        assert_eq!(sum[0].1.at.len(), 1);
        assert!((sum[0].1.at[0].1[0] - 3.0).abs() < 1e-12);
    }

    /// 地震用重量に使う重力ケースの選択が、並び順ではなく
    /// `LoadCaseKind` に基づくこと。Dead+LiveSeismic 優先、LiveSeismic がなければ
    /// Dead+Live、種別が一つも設定されていなければ後方互換で先頭ケースのみ。
    /// 骨組用積載ケースは除外する。
    #[test]
    fn test_gravity_case_ids_for_seismic_weight_selection() {
        use sepika_core::model::LoadCase;

        let mk_lc = |i: u32, name: &str, kind: LoadCaseKind| LoadCase {
            origin: Default::default(),
            id: LoadCaseId(i),
            name: name.to_string(),
            nodal: Vec::new(),
            member: Vec::new(),
            kind,
        };

        let model_no_kind = Model {
            load_cases: vec![
                mk_lc(0, "LC0", LoadCaseKind::Other),
                mk_lc(1, "LC1", LoadCaseKind::Other),
            ],
            ..Default::default()
        };
        assert_eq!(
            gravity_case_ids_for_seismic_weight(&model_no_kind),
            vec![LoadCaseId(0)],
            "種別未設定モデルは従来互換で先頭ケースのみ"
        );

        let model_dead_live = Model {
            load_cases: vec![
                mk_lc(0, "固定", LoadCaseKind::Dead),
                mk_lc(1, LL_FRAME_CASE_NAME, LoadCaseKind::Live),
                mk_lc(2, "追加固定", LoadCaseKind::Dead),
                mk_lc(3, "積載(長期)", LoadCaseKind::Live),
                mk_lc(4, "積雪", LoadCaseKind::Snow),
            ],
            ..Default::default()
        };
        assert_eq!(
            gravity_case_ids_for_seismic_weight(&model_dead_live),
            vec![LoadCaseId(0), LoadCaseId(2), LoadCaseId(3)],
            "LiveSeismic がなければ Dead+Live（骨組用積載・積雪は除外）"
        );

        let model_dead_live_seismic = Model {
            load_cases: vec![
                mk_lc(0, "固定", LoadCaseKind::Dead),
                mk_lc(1, "積載(長期)", LoadCaseKind::Live),
                mk_lc(2, "積載(地震用)", LoadCaseKind::LiveSeismic),
            ],
            ..Default::default()
        };
        assert_eq!(
            gravity_case_ids_for_seismic_weight(&model_dead_live_seismic),
            vec![LoadCaseId(0), LoadCaseId(2)],
            "LiveSeismic があれば Live ではなく LiveSeismic を採用"
        );

        let model_multi_dead = Model {
            load_cases: vec![
                mk_lc(0, "固定1", LoadCaseKind::Dead),
                mk_lc(1, "固定2", LoadCaseKind::Dead),
                mk_lc(2, "地震荷重", LoadCaseKind::Seismic),
            ],
            ..Default::default()
        };
        assert_eq!(
            gravity_case_ids_for_seismic_weight(&model_multi_dead),
            vec![LoadCaseId(0), LoadCaseId(1)],
            "複数の Dead ケースは全て対象、Seismic は対象外"
        );
    }
}

#[cfg(test)]
mod load_contract_tests {
    use super::*;
    use sepika_core::model::{LoadCase, LoadCombination};

    #[test]
    fn design_gravity_preserves_selected_snow_and_rejects_partial_or_total_missing_results() {
        let model = Model {
            load_cases: [
                LoadCaseKind::Dead,
                LoadCaseKind::Live,
                LoadCaseKind::LiveSeismic,
                LoadCaseKind::Snow,
                LoadCaseKind::Seismic,
                LoadCaseKind::Dead,
            ]
            .into_iter()
            .enumerate()
            .map(|(i, kind)| LoadCase {
                origin: Default::default(),
                id: LoadCaseId(i as u32),
                name: "改名".into(),
                kind,
                nodal: vec![],
                member: vec![],
            })
            .collect(),
            ..Default::default()
        };
        let combo = LoadCombination {
            name: "常時という名前".into(),
            terms: vec![
                (LoadCaseId(0), 1.0),
                (LoadCaseId(1), 1.0),
                (LoadCaseId(3), 0.35),
                (LoadCaseId(4), -1.0),
            ],
        };
        let terms = design_gravity_terms(&model, &combo.terms);
        assert_eq!(
            terms,
            vec![
                (LoadCaseId(0), 1.0),
                (LoadCaseId(1), 1.0),
                (LoadCaseId(3), 0.35)
            ]
        );
        let force = |id: LoadCaseId| {
            let n = [100_000.0, 20_000.0, 8_000.0, 40_000.0, 30_000.0, 900_000.0][id.index()];
            Some(vec![(
                ElemId(0),
                MemberForces {
                    at: vec![(0.5, [n, n, n, n * 1000.0, n * 1000.0, n * 1000.0])],
                },
            )])
        };
        let reference = complete_design_gravity_forces(&terms, force).unwrap();
        assert_eq!(reference[0].1.at[0].1[0] / 1000.0, 134.0);
        assert_eq!(reference[0].1.at[0].1[5] / 1_000_000.0, 134.0);
        assert_eq!(
            complete_design_gravity_forces(&terms, |id| if id == LoadCaseId(1) {
                None
            } else {
                force(id)
            })
            .unwrap_err(),
            "検定用重力応力が不足しています: [LoadCaseId(1)]"
        );
        assert_eq!(
            complete_design_gravity_forces(&terms, |_| None).unwrap_err(),
            "検定用重力応力が不足しています: [LoadCaseId(0), LoadCaseId(1), LoadCaseId(3)]"
        );
        let frame =
            complete_design_gravity_forces(&[(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)], force)
                .unwrap();
        assert_eq!(frame[0].1.at[0].1[0] / 1000.0, 120.0);
        let weight =
            complete_design_gravity_forces(&[(LoadCaseId(0), 1.0), (LoadCaseId(2), 1.0)], force)
                .unwrap();
        assert_eq!(weight[0].1.at[0].1[0] / 1000.0, 108.0);
    }

    #[test]
    fn design_gravity_uses_only_exact_unique_cuts_and_keeps_finite_components() {
        use sepika_core::ids::LoadCaseId;

        let shear = [10.0, 20.0, 30.0, 0.0, 0.0, 0.0];
        let mut partial = shear;
        partial[0] = f64::NAN;
        partial[1] = f64::NAN;
        let end = vec![(0.0, shear)];
        let cases = [
            vec![
                (ElemId(1), MemberForces { at: end.clone() }),
                (ElemId(2), MemberForces { at: end.clone() }),
                (
                    ElemId(3),
                    MemberForces {
                        at: vec![(0.0, shear), (0.5, shear), (1.0, shear)],
                    },
                ),
            ],
            vec![
                (ElemId(1), MemberForces { at: end.clone() }),
                (ElemId(1), MemberForces { at: end.clone() }),
                (
                    ElemId(2),
                    MemberForces {
                        at: vec![(5e-10, shear)],
                    },
                ),
                (
                    ElemId(3),
                    MemberForces {
                        at: vec![(-0.0, partial), (0.5, shear), (0.5, shear), (1.0, shear)],
                    },
                ),
            ],
        ];
        let terms = [
            (LoadCaseId(0), 1.0),
            (LoadCaseId(7), 0.0),
            (LoadCaseId(1), -0.5),
        ];
        let combined =
            complete_design_gravity_forces(&terms, |id| Some(cases[id.index()].clone())).unwrap();
        let [(ElemId(3), forces)] = combined.as_slice() else {
            panic!("{combined:?}")
        };
        let [(0.0, first), (1.0, last)] = forces.at.as_slice() else {
            panic!("{forces:?}")
        };
        assert!(first[0].is_nan() && first[1].is_nan());
        assert_eq!(first[2], 15.0);
        assert_eq!(last[..3], [5.0, 10.0, 15.0]);
    }
}

#[cfg(test)]
mod q0_contract_tests {
    use super::*;
    use sepika_core::ids::NodeId;
    use sepika_core::model::{
        ElementData, ElementKind, LoadCase, MemberLoad, MemberLoadKind, Node,
    };

    #[test]
    fn q0_uses_selected_member_loads_and_frame_live_separately_from_weight_and_fem_ql() {
        let mut model = Model {
            nodes: [0.0, 2000.0]
                .into_iter()
                .enumerate()
                .map(|(i, x)| Node {
                    id: NodeId(i as u32),
                    coord: [x, 0.0, 0.0],
                    restraint: Default::default(),
                    mass: None,
                    story: None,
                    support_spring: None,
                })
                .collect(),
            ..Default::default()
        };
        model.elements.push(ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
            section: None,
            local_axis: sepika_core::model::LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [sepika_core::model::EndCondition::Fixed; 2],
            force_regime: sepika_core::model::ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
        model.load_cases = [
            (LoadCaseKind::Dead, 100.0),
            (LoadCaseKind::Live, 20.0),
            (LoadCaseKind::LiveSeismic, 8.0),
            (LoadCaseKind::Snow, 40.0),
        ]
        .into_iter()
        .enumerate()
        .map(|(i, (kind, w))| LoadCase {
            origin: Default::default(),
            id: LoadCaseId(i as u32),
            name: "任意名称".into(),
            kind,
            nodal: vec![],
            member: vec![MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 2000.0,
                    w1: w,
                    w2: w,
                },
            )],
        })
        .collect();
        assert_eq!(
            simple_beam_q0_by_gravity_cases(&model).unwrap()[&ElemId(0)],
            120_000.0
        );
        assert_eq!(
            simple_beam_q0_by_terms(&model, &[(LoadCaseId(0), 1.0), (LoadCaseId(2), 1.0)]).unwrap()
                [&ElemId(0)],
            108_000.0
        );
        assert_eq!(
            simple_beam_q0_by_terms(
                &model,
                &[
                    (LoadCaseId(0), 1.0),
                    (LoadCaseId(1), 1.0),
                    (LoadCaseId(3), 0.35)
                ]
            )
            .unwrap()[&ElemId(0)],
            134_000.0
        );
        let fem = |_| {
            Some(vec![(
                ElemId(0),
                MemberForces {
                    at: vec![(0.0, [0.0, 7000.0, 0.0, 0.0, 0.0, 0.0])],
                },
            )])
        };
        assert_eq!(
            complete_design_gravity_forces(&[(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)], fem)
                .unwrap()[0]
                .1
                .at[0]
                .1[1],
            14_000.0
        );
        assert!(
            complete_gravity_member_forces(&[LoadCaseId(0), LoadCaseId(1)], |id| {
                if id == LoadCaseId(0) {
                    fem(id)
                } else {
                    Some(vec![])
                }
            })
            .is_err()
        );
    }
}
