use sepika_core::ids::{LoadCaseId, LoadCombinationId};
use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, EX_CASE_NAME, EY_CASE_NAME};

/// 多雪区域での長期積雪と地震時積雪の係数。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnowFactors {
    pub delta1: f64,
    pub delta3: f64,
}

impl Default for SnowFactors {
    fn default() -> Self {
        SnowFactors {
            delta1: 0.7,
            delta3: 0.35,
        }
    }
}

/// [`standard_combinations`] への入力ケース指定。
pub struct ComboInput {
    pub dl: LoadCaseId,
    pub ll: LoadCaseId,
    pub seismic_x: Option<LoadCaseId>,
    pub seismic_y: Option<LoadCaseId>,
    pub snow: Option<LoadCaseId>,
    /// 多雪区域でのみ長期・地震時の積雪係数を指定する。
    pub heavy_snow: Option<SnowFactors>,
}

impl ComboInput {
    /// 各種別の先頭を採用する。地震は標準名のケースだけを使う。
    pub fn from_cases(cases: &[LoadCase]) -> Result<Self, &'static str> {
        let first = |kind| cases.iter().find(|c| c.kind == kind).map(|c| c.id);
        let seismic = |name: &str| {
            cases
                .iter()
                .find(|c| c.name == name && c.kind == LoadCaseKind::Seismic)
                .map(|c| c.id)
        };
        Ok(Self {
            dl: first(LoadCaseKind::Dead).ok_or("種別「固定荷重」の荷重ケースが見つかりません")?,
            ll: first(LoadCaseKind::Live)
                .ok_or("種別「積載荷重(架構用)」の荷重ケースが見つかりません")?,
            seismic_x: seismic(EX_CASE_NAME),
            seismic_y: seismic(EY_CASE_NAME),
            snow: first(LoadCaseKind::Snow),
            heavy_snow: None,
        })
    }
}

/// 常時、積雪、各方向の正負地震の順に標準組合せを返す。風は生成しない。
pub fn standard_combinations(input: &ComboInput) -> Vec<LoadCombination> {
    let gravity = LoadCombination::frame_gravity(input.dl, input.ll);
    let mut combos = vec![gravity.clone()];
    let heavy = input.snow.zip(input.heavy_snow);
    let snow_case = |snow, id, k: f64, label: &str| {
        let mut row = gravity.clone();
        row.id = LoadCombinationId(id);
        row.name.push_str(&format!(" + {label}SL"));
        row.terms.push((snow, k));
        row
    };
    if let Some(snow) = input.snow {
        if let Some(sf) = input.heavy_snow {
            combos.push(snow_case(snow, 1, sf.delta1, &trim_f64(sf.delta1)));
        }
        combos.push(snow_case(snow, combos.len() as u32, 1.0, ""));
    }
    for (case, label) in [(input.seismic_x, "EX"), (input.seismic_y, "EY")] {
        let Some(id) = case else { continue };
        gravity.append_signed_pair(&mut combos, id, label);
        if let Some((snow, sf)) = heavy {
            snow_case(snow, 0, sf.delta3, &trim_f64(sf.delta3)).append_signed_pair(
                &mut combos,
                id,
                label,
            );
        }
    }
    combos
}

fn trim_f64(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_auto_combos() {
        let input = ComboInput::from_cases(&sepika_core::model::default_load_cases()).unwrap();
        let combos = standard_combinations(&input);
        assert_eq!(combos, sepika_core::model::default_combinations());
        assert_eq!(combos.len(), 5);
        assert_eq!(combos[0].name, "DL + LL");
        assert_eq!(combos[1].name, "DL + LL + EX");
        assert_eq!(combos[2].name, "DL + LL - EX");
        assert_eq!(combos[3].name, "DL + LL + EY");
        assert_eq!(combos[4].name, "DL + LL - EY");
        assert_eq!(combos[2].terms[2].1, -1.0);
        assert_eq!(combos[4].terms[2].1, -1.0);
    }

    #[test]
    fn test_standard_combinations_all_cases_heavy_snow() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: Some(LoadCaseId(3)),
            seismic_y: Some(LoadCaseId(4)),
            snow: Some(LoadCaseId(7)),
            heavy_snow: Some(SnowFactors::default()),
        };
        let combos = standard_combinations(&input);
        // DL+LL(1) + DL+LL+0.7SL(1) + DL+LL+SL(1) + EX系4 + EY系4 = 3 + 8 = 11
        assert_eq!(combos.len(), 11);

        let by_name = |n: &str| {
            combos
                .iter()
                .find(|c| c.name == n)
                .unwrap_or_else(|| panic!("missing combo {n}"))
        };

        assert_eq!(
            by_name("DL + LL").terms,
            vec![(LoadCaseId(1), 1.0), (LoadCaseId(2), 1.0)]
        );
        assert_eq!(
            by_name("DL + LL + 0.7SL").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 0.7)
            ]
        );
        assert_eq!(
            by_name("DL + LL + SL").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL + EX").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(3), 1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL - EX").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(3), -1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL + 0.35SL + EX").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 0.35),
                (LoadCaseId(3), 1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL + 0.35SL - EY").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 0.35),
                (LoadCaseId(4), -1.0)
            ]
        );
        assert!(combos.iter().all(|c| !c.name.contains('W')));
    }

    #[test]
    fn test_snow_factors_direct_input() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: Some(LoadCaseId(3)),
            seismic_y: None,
            snow: Some(LoadCaseId(7)),
            heavy_snow: Some(SnowFactors {
                delta1: 0.65,
                delta3: 0.4,
            }),
        };
        let combos = standard_combinations(&input);
        let by_name = |n: &str| {
            combos
                .iter()
                .find(|c| c.name == n)
                .unwrap_or_else(|| panic!("missing combo {n}"))
        };
        assert_eq!(by_name("DL + LL + 0.65SL").terms[2], (LoadCaseId(7), 0.65));
        assert_eq!(
            by_name("DL + LL + 0.4SL + EX").terms[2],
            (LoadCaseId(7), 0.4)
        );
    }

    #[test]
    fn test_standard_combinations_no_heavy_snow() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: Some(LoadCaseId(3)),
            seismic_y: Some(LoadCaseId(4)),
            snow: Some(LoadCaseId(5)),
            heavy_snow: None,
        };
        let combos = standard_combinations(&input);
        // DL+LL(1) + DL+LL+SL(1) + EX系2 + EY系2 = 6（多雪でないので 0.7SL・0.35SL 系は無し）
        assert_eq!(combos.len(), 6);
        assert!(combos.iter().all(|c| !c.name.contains("0.35SL")));
        assert!(combos.iter().all(|c| !c.name.contains("0.7SL")));
        assert!(combos.iter().all(|c| !c.name.contains('W')));
    }

    #[test]
    fn test_standard_combinations_empty_optional_cases() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: None,
            seismic_y: None,
            snow: None,
            heavy_snow: None,
        };
        let combos = standard_combinations(&input);
        assert_eq!(combos.len(), 1);
        assert_eq!(combos[0].name, "DL + LL");
    }
}
