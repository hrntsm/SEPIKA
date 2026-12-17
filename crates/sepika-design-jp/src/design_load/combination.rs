use sepika_core::{
    ids::LoadCaseId,
    load_combo::{combination, effective_combination_terms},
    model::LoadCombination,
};
/// 許容応力度に用いる荷重継続時間。名称とは独立に判定する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoadDuration {
    Long,
    Short,
}

/// 検定対象の作用。地震用重量の積載ケースは検定用重力荷重に含めない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoadAction {
    Gravity,
    Snow,
    Wind,
    Seismic,
}

/// 荷重状態の継続時間と作用。単独ケースは法令の組合せ検定を表さない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct DesignLoadState {
    pub duration: LoadDuration,
    pub action: LoadAction,
    pub combination: bool,
}

/// 保存種別から単独ケースの荷重状態を判定する。不明種別・地震重量用は未判定。
pub fn case_design_state(
    kind: sepika_core::model::LoadCaseKind,
) -> Result<DesignLoadState, String> {
    use sepika_core::model::LoadCaseKind as K;
    let (duration, action) = match kind {
        K::Dead | K::Live => (LoadDuration::Long, LoadAction::Gravity),
        K::Snow => (LoadDuration::Short, LoadAction::Snow),
        K::Wind => (LoadDuration::Short, LoadAction::Wind),
        K::Seismic => (LoadDuration::Short, LoadAction::Seismic),
        K::LiveSeismic => return Err("地震重量用積載は検定用の重力荷重ではありません".into()),
        K::Other => return Err("荷重種別が未指定のため継続時間を判定できません".into()),
    };
    Ok(DesignLoadState {
        duration,
        action,
        combination: false,
    })
}

/// 保存係数・荷重種別から検定状態を判定する。標準外係数・不足・混合作用は理由付き未判定。
/// 状態の判定は、多雪区域指定や風時の実況等の法的適用条件の確認を代替しない。
pub fn combination_design_state(
    combo: &LoadCombination,
    cases: &[sepika_core::model::LoadCase],
) -> Result<DesignLoadState, String> {
    let terms = effective_combination_terms(combo, cases)
        .map_err(|reason| format!("荷重組合せ「{}」: {reason}", combo.name))?;
    effective_design_state(&terms, cases)
}

/// 集約済みの実効係数を荷重ケース ID 順に照合し、検定状態を判定する。
pub fn effective_design_state(
    terms: &[(LoadCaseId, f64)],
    cases: &[sepika_core::model::LoadCase],
) -> Result<DesignLoadState, String> {
    use sepika_core::model::LoadCaseKind as K;
    let mut sorted;
    let terms = if terms.is_sorted_by_key(|(id, _)| *id) {
        terms
    } else {
        sorted = terms.to_vec();
        sorted.sort_unstable_by_key(|(id, _)| *id);
        &sorted
    };
    let mut dead = false;
    let mut live = false;
    let mut snow = 0.0;
    let mut snow_cases = 0;
    let mut lateral = None;
    for &(id, factor) in terms {
        if factor == 0.0 {
            continue;
        }
        let case = cases
            .iter()
            .find(|c| c.id == id)
            .ok_or_else(|| format!("荷重ケース {} がありません", id.0))?;
        match case.kind {
            K::Dead | K::Live if factor == 1.0 => {
                dead |= case.kind == K::Dead;
                live |= case.kind == K::Live;
            }
            K::Snow if factor > 0.0 => {
                snow = factor;
                snow_cases += 1;
            }
            K::Wind | K::Seismic if factor.abs() == 1.0 && lateral.is_none() => {
                lateral = Some(if case.kind == K::Wind {
                    LoadAction::Wind
                } else {
                    LoadAction::Seismic
                });
            }
            _ => {
                return Err(format!(
                    "荷重ケース {} の種別・係数から検定状態を一意に判定できません",
                    id.0
                ))
            }
        }
    }
    if !dead || !live {
        return Err("固定荷重Gと架構用積載Pを含む組合せが必要です（P=0もケースで明示）".into());
    }
    if snow_cases > 1 {
        return Err("複数の積雪ケースの適用条件が未判定です".into());
    }
    let factors = super::SnowFactors::default();
    let (duration, action) = match lateral {
        Some(action) if snow == 0.0 || snow == factors.delta3 => (LoadDuration::Short, action),
        Some(_) => return Err("水平作用時の積雪係数が標準0.35と異なり適用条件が未判定です".into()),
        None if snow == 0.0 => (LoadDuration::Long, LoadAction::Gravity),
        None if snow == factors.delta1 => (LoadDuration::Long, LoadAction::Snow),
        None if snow == 1.0 => (LoadDuration::Short, LoadAction::Snow),
        None => return Err("積雪係数が標準0.7/1.0と異なり継続時間が未判定です".into()),
    };
    Ok(DesignLoadState {
        duration,
        action,
        combination: true,
    })
}

/// 保存組合せの常時G+Pを判定する。
pub fn is_gravity_combination(
    id: sepika_core::ids::LoadCombinationId,
    model: &sepika_core::model::Model,
) -> bool {
    combination(model, id).is_ok_and(|combo| {
        combination_design_state(combo, &model.load_cases)
            .is_ok_and(|s| s.duration == LoadDuration::Long && s.action == LoadAction::Gravity)
    })
}

/// 保存した長期架構用組合せを検証し、ケース別の非ゼロ係数へ正規化する。
pub fn ultimate_gravity_terms(
    model: &sepika_core::model::Model,
) -> Result<Vec<(LoadCaseId, f64)>, String> {
    let index = model
        .ultimate_gravity_combination
        .ok_or("gravity_combination_missing: 長期架構用組合せが未指定です")?;
    let combo = model
        .combinations
        .get(index)
        .ok_or("gravity_combination_missing: 選択組合せがありません")?;
    let mut terms = effective_combination_terms(combo, &model.load_cases).map_err(|reason| {
        format!(
            "gravity_combination_unsupported: 荷重組合せ「{}」: {reason}",
            combo.name
        )
    })?;
    terms.sort_unstable_by_key(|(id, _)| *id);
    let state = effective_design_state(&terms, &model.load_cases)
        .map_err(|reason| format!("gravity_combination_unsupported: {reason}"))?;
    if state.duration != LoadDuration::Long
        || !matches!(state.action, LoadAction::Gravity | LoadAction::Snow)
    {
        return Err("gravity_combination_unsupported: 長期架構用G+P（明示した長期Sを含む）を選択してください".into());
    }
    terms.retain(|(_, factor)| *factor != 0.0);
    Ok(terms)
}

#[cfg(test)]
mod state_tests {
    use super::*;
    use sepika_core::model::{LoadCase, LoadCaseKind as K};

    fn cases() -> Vec<LoadCase> {
        [
            K::Dead,
            K::Live,
            K::Snow,
            K::Seismic,
            K::Wind,
            K::LiveSeismic,
            K::Other,
        ]
        .into_iter()
        .enumerate()
        .map(|(i, kind)| LoadCase {
            origin: Default::default(),
            id: LoadCaseId(i as u32),
            name: "任意名称".into(),
            nodal: vec![],
            member: vec![],
            kind,
        })
        .collect()
    }
    #[test]
    fn ultimate_gravity_keeps_residual_coefficient_in_any_saved_order() {
        let dead = LoadCaseId(0);
        let live = LoadCaseId(1);
        let max = f64::MAX;
        let mut model = sepika_core::model::Model {
            load_cases: cases(),
            ultimate_gravity_combination: Some(0),
            ..Default::default()
        };
        for factors in [
            [max, 1.0, -max],
            [max, -max, 1.0],
            [1.0, max, -max],
            [1.0, -max, max],
            [-max, 1.0, max],
            [-max, max, 1.0],
        ] {
            model.combinations = vec![LoadCombination {
                id: sepika_core::ids::LoadCombinationId(0),
                display_only: false,
                name: "長期架構用".into(),
                terms: factors
                    .map(|factor| (dead, factor))
                    .into_iter()
                    .chain([(live, 1.0)])
                    .collect(),
            }];
            assert_eq!(
                ultimate_gravity_terms(&model).unwrap(),
                [(dead, 1.0), (live, 1.0)]
            );
        }
    }

    #[test]
    fn load_state_uses_saved_terms_and_kind_after_named_roundtrip() {
        let cases = cases();
        for (extra, duration, action) in [
            (vec![], LoadDuration::Long, LoadAction::Gravity),
            (
                vec![(LoadCaseId(2), 0.7)],
                LoadDuration::Long,
                LoadAction::Snow,
            ),
            (
                vec![(LoadCaseId(2), 1.0)],
                LoadDuration::Short,
                LoadAction::Snow,
            ),
            (
                vec![(LoadCaseId(4), -1.0)],
                LoadDuration::Short,
                LoadAction::Wind,
            ),
            (
                vec![(LoadCaseId(2), 0.35), (LoadCaseId(4), 1.0)],
                LoadDuration::Short,
                LoadAction::Wind,
            ),
            (
                vec![(LoadCaseId(2), 0.35), (LoadCaseId(3), -1.0)],
                LoadDuration::Short,
                LoadAction::Seismic,
            ),
        ] {
            for name in ["常時", "LOADCASE", "DL + LL", "任意に改名したケース"] {
                let mut terms = vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)];
                terms.extend(extra.clone());
                let combo = LoadCombination {
                    id: sepika_core::ids::LoadCombinationId(0),
                    display_only: false,
                    name: name.into(),
                    terms,
                };
                let bytes = rmp_serde::to_vec_named(&combo).unwrap();
                let saved: LoadCombination = rmp_serde::from_slice(&bytes).unwrap();
                assert_eq!(
                    combination_design_state(&saved, &cases).unwrap(),
                    DesignLoadState {
                        duration,
                        action,
                        combination: true
                    }
                );
            }
        }
        for extra in [
            vec![(LoadCaseId(2), 0.65)],
            vec![(LoadCaseId(5), 1.0)],
            vec![(LoadCaseId(6), 1.0)],
            vec![(LoadCaseId(3), 1.0), (LoadCaseId(4), 1.0)],
            vec![(LoadCaseId(99), 1.0)],
        ] {
            let mut terms = vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)];
            terms.extend(extra);
            assert!(combination_design_state(
                &LoadCombination {
                    id: sepika_core::ids::LoadCombinationId(1),
                    display_only: false,
                    name: "DL + LL".into(),
                    terms
                },
                &cases
            )
            .is_err());
        }
        for (kind, duration) in [
            (K::Dead, LoadDuration::Long),
            (K::Snow, LoadDuration::Short),
            (K::Wind, LoadDuration::Short),
            (K::Seismic, LoadDuration::Short),
        ] {
            let state = case_design_state(kind).unwrap();
            assert_eq!(state.duration, duration);
            assert!(!state.combination);
        }
        assert!(case_design_state(K::Other).is_err());
        assert!(case_design_state(K::LiveSeismic).is_err());
    }
}
