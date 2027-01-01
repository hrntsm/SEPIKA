use crate::LoadTerm;
use sepika_core::model::{HighStrengthBolt, SecondaryBoltConnection};

/// 支持端の面内せん断伝達。軸力・せん断力は始端、終端の順 \[N\]。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamBoltResult {
    pub symbol: String,
    pub input: SecondaryBoltConnection,
    pub axial_n: [f64; 2],
    pub q_n: [f64; 2],
    pub supported: [bool; 2],
    pub qa_per_bolt_n: Option<f64>,
    pub qa_n: Option<f64>,
    pub ratios: [Option<f64>; 2],
    pub reasons: Vec<String>,
}

impl BeamBoltResult {
    pub fn complete(&self) -> bool {
        self.reasons.is_empty()
            && self.supported.contains(&true)
            && (0..2).all(|k| !self.supported[k] || self.ratios[k].is_some())
    }
    /// 両端の検定に必要な条件が揃った場合の指定端のせん断伝達判定。
    pub fn end_verdict(&self, end: usize) -> Option<bool> {
        let ratio = self.ratios.get(end).copied().flatten()?;
        crate::ratio_verdict(ratio).filter(|_| self.complete())
    }

    pub fn resultant_n(&self, end: usize) -> Option<f64> {
        if !*self.supported.get(end)? {
            return None;
        }
        let force_n = self.axial_n[end].hypot(self.q_n[end]);
        force_n.is_finite().then_some(force_n)
    }

    pub fn max_ratio(&self) -> Option<f64> {
        self.ratios.iter().flatten().copied().reduce(f64::max)
    }
}

fn required_connection<'a>(
    symbol: &str,
    input: Option<&'a SecondaryBoltConnection>,
) -> Result<&'a SecondaryBoltConnection, String> {
    input.filter(|i| i.count > 0).ok_or_else(|| format!(
        "断面符号「{symbol}」の小梁端部の高力ボルトが未設定です。接合条件と片端本数（1本以上）を設定してください"
    ))
}

/// 使用中の鋼小梁の断面符号に接合条件がない場合、または片端0本の場合は入力エラー。
pub fn validate_beam_bolt_inputs(model: &sepika_core::model::Model) -> Result<(), String> {
    use sepika_core::structure_kind::{shape_default_kind, StructureKind};
    for beam in model.beams() {
        let Some(sec) = beam.section.and_then(|id| model.section(id)) else {
            continue;
        };
        let steel = match &sec.shape {
            Some(shape) => shape_default_kind(shape) == StructureKind::S,
            None => model
                .secondary_material(beam)
                .is_some_and(|mat| mat.category == sepika_core::model::MaterialCategory::Steel),
        };
        if steel {
            required_connection(&sec.name, model.secondary_beam_bolts.get(&sec.name))
                .map_err(|reason| format!("小梁 {}: {reason}", beam.id.0))?;
        }
    }
    Ok(())
}

/// 長期許容せん断力 [N/本]。径・面数・必要な接合条件の不備は理由を返す。
pub fn allowable_bolt_shear(input: &SecondaryBoltConnection) -> Result<f64, String> {
    allowable_shear_per_bolt_n(input, LoadTerm::Long)
}

fn allowable_shear_per_bolt_n(
    input: &SecondaryBoltConnection,
    term: LoadTerm,
) -> Result<f64, String> {
    if ![1, 2].contains(&input.friction_surfaces) {
        return Err("摩擦面数は1面または2面が必要です".into());
    }
    if input.nonstandard_friction_surface {
        return Err("標準外の摩擦面です。接合部の許容せん断力を別途検討してください".into());
    }
    let d = input.diameter_mm;
    match input.bolt {
        HighStrengthBolt::F10T => {
            if ![12, 16, 20, 22, 24, 27, 30].contains(&d) {
                return Err("F10Tの対応径はM12・16・20・22・24・27・30です".into());
            }
            let fs_mpa = match term {
                LoadTerm::Long => 150.,
                LoadTerm::Short => 225.,
            };
            Ok(fs_mpa * std::f64::consts::PI * f64::from(d).powi(2) / 4.0
                * f64::from(input.friction_surfaces))
        }
        HighStrengthBolt::F8TGalvanized => {
            let values = match d {
                16 => [[22_700., 45_400.], [34_000., 68_000.]],
                20 => [[35_400., 70_800.], [53_200., 106_000.]],
                22 => [[44_000., 88_000.], [66_000., 132_000.]],
                24 => [[51_200., 102_000.], [76_800., 154_000.]],
                27 => [[66_600., 133_000.], [100_000., 200_000.]],
                30 => [[81_300., 163_000.], [122_000., 244_000.]],
                _ => {
                    return Err("F8T（溶融亜鉛めっき）の対応径はM16・20・22・24・27・30です".into())
                }
            };
            let index = match term {
                LoadTerm::Long => 0,
                LoadTerm::Short => 1,
            };
            Ok(values[index][(input.friction_surfaces - 1) as usize])
        }
    }
}

/// 各端の反力 `[N]` と支持端フラグから検定する。設定なし・片端0本はエラー。片持ち支持端は曲げ伝達が対象外。
pub fn design_beam_bolts(
    symbol: &str,
    input: Option<&SecondaryBoltConnection>,
    q_n: [f64; 2],
    supported: [bool; 2],
    cantilever: bool,
) -> Result<BeamBoltResult, String> {
    let input = required_connection(symbol, input)?;
    let mut result = check_bolt_group(symbol, input, [0.; 2], q_n, supported, LoadTerm::Long);
    if cantilever {
        result
            .reasons
            .push("片持ち支持端の曲げ伝達は対象外です。せん断比は参考値です".into());
    }
    Ok(result)
}

/// 各端で同時に作用する部材軸方向力と直交力 [N] を接合面内で合成する。
pub(crate) fn check_bolt_group(
    symbol: &str,
    input: &SecondaryBoltConnection,
    axial_n: [f64; 2],
    q_n: [f64; 2],
    supported: [bool; 2],
    term: LoadTerm,
) -> BeamBoltResult {
    let mut result = BeamBoltResult {
        symbol: symbol.into(),
        input: input.clone(),
        axial_n,
        q_n,
        supported,
        qa_per_bolt_n: None,
        qa_n: None,
        ratios: [None; 2],
        reasons: Vec::new(),
    };
    if !supported.contains(&true) {
        result.reasons.push("支持端がありません".into());
    }
    if input.count == 0 {
        result
            .reasons
            .push("高力ボルトは片端1本以上が必要です".into());
        return result;
    }
    match allowable_shear_per_bolt_n(input, term) {
        Ok(qa_n) => {
            let capacity_n = qa_n * f64::from(input.count);
            result.qa_per_bolt_n = Some(qa_n);
            result.qa_n = Some(capacity_n);
            for (end, enabled) in supported.into_iter().enumerate() {
                if enabled {
                    if let Some(force_n) = result.resultant_n(end) {
                        result.ratios[end] = Some(force_n / capacity_n);
                    } else {
                        result
                            .reasons
                            .push("端部の軸力・せん断力の合力を有限値で算定できません".into());
                    }
                }
            }
        }
        Err(reason) => result.reasons.push(reason),
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    fn input(bolt: HighStrengthBolt, surfaces: u32) -> SecondaryBoltConnection {
        SecondaryBoltConnection {
            bolt,
            diameter_mm: 20,
            friction_surfaces: surfaces,
            count: 2,
            ..Default::default()
        }
    }
    #[test]
    fn published_long_term_values_cover_both_grades_and_surfaces() {
        for (bolt, surfaces, expected, tolerance) in [
            (HighStrengthBolt::F10T, 1, 47_100.0, 30.0),
            (HighStrengthBolt::F10T, 2, 94_200.0, 60.0),
            (HighStrengthBolt::F8TGalvanized, 1, 35_400.0, 0.001),
            (HighStrengthBolt::F8TGalvanized, 2, 70_800.0, 0.001),
        ] {
            assert!(
                (allowable_bolt_shear(&input(bolt, surfaces)).unwrap() - expected).abs()
                    < tolerance
            );
        }
        let mut i = input(HighStrengthBolt::F8TGalvanized, 2);
        i.diameter_mm = 24;
        assert_eq!(allowable_bolt_shear(&i).unwrap(), 102_000.0);
    }
    #[test]
    fn in_plane_group_uses_coincident_axial_and_transverse_forces_at_each_end() {
        let i = input(HighStrengthBolt::F8TGalvanized, 1);
        let check = |term| {
            check_bolt_group(
                "b",
                &i,
                [-60_000., 30_000.],
                [45_000., -40_000.],
                [true; 2],
                term,
            )
        };
        let long = check(LoadTerm::Long);
        assert_eq!(long.resultant_n(0), Some(75_000.));
        assert_eq!(long.resultant_n(1), Some(50_000.));
        assert_eq!(long.end_verdict(0), Some(false));
        assert_eq!(long.end_verdict(1), Some(true));
        let short = check(LoadTerm::Short);
        assert_eq!(short.qa_n, Some(106_400.));
        assert_eq!(short.end_verdict(0), Some(true));
    }
    #[test]
    fn each_end_uses_its_own_force_and_exact_boundary() {
        let i = input(HighStrengthBolt::F8TGalvanized, 1);
        let r = design_beam_bolts("b1", Some(&i), [70_800.0, -70_801.0], [true; 2], false).unwrap();
        assert_eq!(r.ratios[0], Some(1.0));
        assert!(r.ratios[1].unwrap() > 1.0);
        assert!(r.complete());
        assert!(r.max_ratio().unwrap() > 1.0);
        let r = design_beam_bolts("b1", Some(&i), [70_800.0, 0.0], [true, false], true).unwrap();
        assert_eq!(r.ratios, [Some(1.0), None]);
        assert!(!r.complete());
    }
    #[test]
    fn standard_surface_follows_grade_and_excludes_special_treatment() {
        let mut i = SecondaryBoltConnection {
            count: 2,
            ..Default::default()
        };
        for (grade, expected_n) in [
            (HighStrengthBolt::F10T, 94247.78),
            (HighStrengthBolt::F8TGalvanized, 70800.),
        ] {
            i.bolt = grade;
            let check = |b: &SecondaryBoltConnection| {
                design_beam_bolts("b", Some(b), [80000., 0.], [true; 2], false).unwrap()
            };
            let result = check(&i);
            assert!((result.qa_n.unwrap() - expected_n).abs() < 0.01);
            assert_eq!(result.end_verdict(0), Some(grade == HighStrengthBolt::F10T));
            i.nonstandard_friction_surface = true;
            let special = check(&i);
            assert!(special.reasons[0].contains("標準外"));
            assert_eq!(special.max_ratio(), None);
            assert!(!special.complete());
            i.nonstandard_friction_surface = false;
        }
    }
    #[test]
    fn missing_and_invalid_conditions_never_become_a_zero_ratio() {
        let mut cases = Vec::new();
        let valid = input(HighStrengthBolt::F10T, 1);
        for input in [None, Some(&SecondaryBoltConnection::default())] {
            assert!(design_beam_bolts("b", input, [1.0, 2.0], [true; 2], false).is_err());
        }
        let mut i = valid.clone();
        i.diameter_mm = 18;
        cases.push(i);
        let mut i = valid.clone();
        i.friction_surfaces = 3;
        cases.push(i);
        for i in cases.iter().map(Some) {
            let r = design_beam_bolts("b", i, [1.0, 2.0], [true; 2], false).unwrap();
            assert!(!r.complete());
            assert!(!r.reasons.is_empty());
            assert_eq!(r.max_ratio(), None);
        }
        assert!(
            !design_beam_bolts("b", Some(&valid), [f64::NAN, 0.0], [true; 2], false)
                .unwrap()
                .complete()
        );
    }
}
