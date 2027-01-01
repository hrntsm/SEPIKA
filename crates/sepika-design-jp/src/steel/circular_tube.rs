use crate::material_strength::section_steel_f;
use crate::{CheckComponent, CheckKind, CheckOutcome, CheckResult, LoadTerm, MemberForcesAt};
use sepika_core::model::{Material, Section};
use sepika_core::section_shape::SectionShape;

mod shear_buckling_spans;
pub(crate) use shear_buckling_spans::ShearBucklingSpans;

const MPA_PER_TON_FORCE_PER_CM2: f64 = 98.0665;
pub(crate) const DIAMETER_THICKNESS_BASIS: &str =
    "円形鋼管の部材共通の径厚比（鋼構造許容応力度設計規準2019年 式(9.6)）";
const INTERACTION_ADVISORY: &str =
    "局部座屈の相互作用は別途照査（鋼管構造設計施工指針・同解説1980年 解説4.1 式(4.1.7)・(4.1.8)）";

#[derive(Clone, Copy)]
struct Tube {
    diameter_mm: f64,
    thickness_mm: f64,
    young_mpa: f64,
    f_mpa: f64,
}

impl Tube {
    fn resolve(sec: &Section, mat: Option<&Material>) -> Result<Self, String> {
        let Some(SectionShape::SteelPipe { outer_dia, thick }) = sec.shape else {
            return Err("実形状の外径 D と管厚 t を特定できません".into());
        };
        if ![outer_dia, thick].into_iter().all(positive_finite) || outer_dia <= 2.0 * thick {
            return Err("円形鋼管の外径または管厚が不正です".into());
        }
        let young_mpa = mat.map_or(0.0, |steel| steel.young);
        if !positive_finite(young_mpa) {
            return Err("鋼材のヤング係数 E を確認できません".into());
        }
        let f_mpa = section_steel_f(sec, mat)?;
        if !positive_finite(f_mpa) {
            return Err("鋼材の基準強度 F を確認できません".into());
        }
        let tube = Self {
            diameter_mm: outer_dia,
            thickness_mm: thick,
            young_mpa,
            f_mpa,
        };
        if !positive_finite(tube.diameter_thickness()) || !positive_finite(tube.limit()) {
            return Err("径厚比またはその限度を有限値として算定できません".into());
        }
        Ok(tube)
    }

    fn diameter_thickness(self) -> f64 {
        self.diameter_mm / self.thickness_mm
    }

    fn limit(self) -> f64 {
        0.114 * self.young_mpa / self.f_mpa
    }

    fn legacy_limit(self) -> f64 {
        240.0 * MPA_PER_TON_FORCE_PER_CM2 / self.f_mpa
    }

    fn above_both_limits(self) -> bool {
        self.diameter_thickness() > self.limit().max(self.legacy_limit())
    }

    fn long_compression_allowable_mpa(self) -> f64 {
        let f_times_ratio = self.f_mpa / MPA_PER_TON_FORCE_PER_CM2 * self.diameter_thickness();
        if f_times_ratio < 1400.0 {
            self.f_mpa * (1.08 - 0.00034 * f_times_ratio) / (1.34 + 0.00065 * f_times_ratio)
        } else {
            373.0 * MPA_PER_TON_FORCE_PER_CM2 / self.diameter_thickness()
        }
    }

    fn long_shear_allowable_mpa(self, length_mm: f64) -> Option<f64> {
        let radius_mm = self.diameter_mm / 2.0;
        let shell_term = length_mm / (self.thickness_mm * radius_mm).sqrt();
        let elastic_buckling_mpa = self.young_mpa / 2.25
            * (self.thickness_mm / length_mm).powi(2)
            * (1.8 + (1.2 + 0.201 * shell_term.powi(3)).sqrt());
        positive_finite(elastic_buckling_mpa)
            .then(|| elastic_buckling_mpa.min(self.f_mpa / (1.5 * 3.0_f64.sqrt())))
    }
}

fn positive_finite(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

pub(crate) fn diameter_thickness(sec: &Section, mat: Option<&Material>) -> Option<CheckOutcome> {
    if super::shape_of(sec).0 != super::ShapeCategory::Pipe {
        return None;
    }
    Some(match Tube::resolve(sec, mat) {
        Ok(tube) => {
            let actual = tube.diameter_thickness();
            let limit = tube.limit();
            let basis = format!("{DIAMETER_THICKNESS_BASIS}、D/t={actual:.4}、限度={limit:.4}");
            checked(
                basis,
                CheckKind::Provision,
                actual / limit,
                String::new(),
                None,
            )
        }
        Err(reason) => skipped(format!("{DIAMETER_THICKNESS_BASIS} 未算定（{reason}）")),
    })
}

pub(crate) fn is_candidate(sec: &Section, mat: &Material) -> bool {
    matches!(sec.shape, Some(SectionShape::SteelPipe { .. }))
        && Tube::resolve(sec, Some(mat)).is_ok_and(|tube| tube.diameter_thickness() > tube.limit())
}

pub(crate) fn local_buckling_checks(
    sec: &Section,
    mat: &Material,
    forces: &MemberForcesAt,
    term: LoadTerm,
    short_wind_or_seismic: bool,
    shear_buckling_length: Result<f64, &'static str>,
) -> Vec<CheckOutcome> {
    let Ok(tube) = Tube::resolve(sec, Some(mat)) else {
        return Vec::new();
    };
    if tube.diameter_thickness() <= tube.limit() {
        return Vec::new();
    }
    if !tube.above_both_limits() {
        return vec![skipped(format!(
            "円形鋼管の局部座屈の補足照査は未算定（1980年指針の式(4.1)の限度 {:.4} 以下で、補足式の適用範囲外）",
            tube.legacy_limit()
        ))];
    }
    let Some(shape) = sec.shape.as_ref() else {
        return Vec::new();
    };
    let area_mm2 = shape.calc_area();
    let z_mm3 = shape.calc_iy() / (tube.diameter_mm / 2.0);
    if !positive_finite(area_mm2) || !positive_finite(z_mm3) {
        return vec![skipped(
            "円形鋼管の局部座屈は未算定（全断面の面積または断面係数が不正です）",
        )];
    }

    let compression_mpa = forces
        .n
        .zip(forces.my.zip(forces.mz))
        .map(|(n, (my, mz))| -n / area_mm2 + my.hypot(mz) / z_mm3)
        .filter(|v| v.is_finite());
    let shear_mpa = forces
        .qy
        .zip(forces.qz)
        .map(|(qy, qz)| 2.0 * qy.hypot(qz) / area_mm2)
        .filter(|v| v.is_finite());
    let compression_confirmed = forces.n.is_some_and(|n| {
        let known_bending = forces.my.unwrap_or(0.0).hypot(forces.mz.unwrap_or(0.0));
        -n / area_mm2 + known_bending / z_mm3 > 0.0
    });
    let interaction = compression_confirmed
        && [forces.qy, forces.qz]
            .into_iter()
            .flatten()
            .any(|q| q != 0.0);

    let mut outcomes = Vec::new();
    if forces.mx == Some(0.0) {
        let compression = if term == LoadTerm::Short && !short_wind_or_seismic {
            skipped("円形鋼管の短期局部座屈の圧縮・曲げ照査は未算定（同じ荷重状態の風・地震荷重を確認できません）")
        } else {
            compression_check(forces, tube, term, compression_mpa)
        };
        outcomes.push(compression);
        match shear_mpa {
            Some(tau) if tau > 0.0 => {
                outcomes.push(shear_check(forces, tube, term, tau, shear_buckling_length));
            }
            None => outcomes.push(skipped(
                "円形鋼管の局部座屈のせん断照査は未算定（横せん断力の成分を確認できません）",
            )),
            Some(_) => {}
        }
    } else {
        outcomes.push(skipped(
            "円形鋼管の局部座屈は未算定（材軸ねじりが作用しないことを確認できません）",
        ));
    }
    if interaction {
        outcomes.push(skipped(INTERACTION_ADVISORY));
    }
    outcomes
}

fn compression_check(
    forces: &MemberForcesAt,
    tube: Tube,
    term: LoadTerm,
    compression_mpa: Option<f64>,
) -> CheckOutcome {
    let Some(stress_mpa) = compression_mpa else {
        return skipped("円形鋼管の局部座屈の圧縮・曲げ照査は未算定（軸力・曲げを確認できません）");
    };
    let (term_label, multiplier) = match term {
        LoadTerm::Long => ("長期", 1.0),
        LoadTerm::Short => ("短期・長期許容値の1.5倍", 1.5),
    };
    let allowable_mpa = tube.long_compression_allowable_mpa() * multiplier;
    checked(
        format!("円形鋼管の局部座屈 圧縮・曲げ（{term_label}、鋼管指針1980年 式(4.1.2)〜(4.1.4)）"),
        CheckKind::AxialBending,
        stress_mpa.max(0.0) / allowable_mpa,
        format!("圧縮縁応力度={stress_mpa:.4}、許容値={allowable_mpa:.4} N/mm²"),
        crate::SectionCheck::at(
            forces,
            crate::SectionComparison::SteelStress {
                demand_mpa: stress_mpa.max(0.0),
                allowable_mpa,
            },
        ),
    )
}

fn shear_check(
    forces: &MemberForcesAt,
    tube: Tube,
    term: LoadTerm,
    shear_mpa: f64,
    length_mm: Result<f64, &'static str>,
) -> CheckOutcome {
    let length_mm = match length_mm {
        Ok(value) if positive_finite(value) => value,
        error => {
            let reason = error.err().unwrap_or("せん断座屈長さが不正です");
            let suffix = match term {
                LoadTerm::Long => "",
                LoadTerm::Short => "。短期のせん断局部座屈は別途照査",
            };
            return skipped(format!(
                "円形鋼管の局部座屈のせん断照査は未算定（{reason}）{suffix}"
            ));
        }
    };
    let Some(allowable_mpa) = tube.long_shear_allowable_mpa(length_mm) else {
        return skipped("円形鋼管の局部座屈の許容せん断応力度を有限な正値として算定できません");
    };
    let ratio = shear_mpa / allowable_mpa;
    let basis = "鋼管指針1980年 式(4.1.5)・(4.1.6)";
    let detail = format!(
        "最大せん断応力度={shear_mpa:.4}、長期許容値={allowable_mpa:.4} N/mm²、せん断座屈長さ={length_mm:.3} mm"
    );
    if !ratio.is_finite() {
        return skipped("円形鋼管の局部座屈のせん断検定比を有限値として算定できません");
    }
    match term {
        LoadTerm::Long => checked(
            format!("円形鋼管の局部座屈 長期せん断（{basis}）"),
            CheckKind::Shear,
            ratio,
            detail,
            crate::SectionCheck::at(forces,crate::SectionComparison::SteelStress { demand_mpa: shear_mpa, allowable_mpa }),
        ),
        LoadTerm::Short => skipped(format!(
            "円形鋼管の短期せん断の参考比={ratio:.4}（{basis}、{detail}）。短期のせん断局部座屈は別途照査"
        )),
    }
}

fn checked(
    basis: String,
    kind: CheckKind,
    ratio: f64,
    detail: String,
    section: Option<Box<crate::SectionCheck>>,
) -> CheckOutcome {
    if !ratio.is_finite() {
        return skipped(format!(
            "{basis} 未算定（検定比を有限値として算定できません）"
        ));
    }
    CheckOutcome::Checked(CheckResult {
        basis,
        detail: String::new(),
        components: vec![CheckComponent {
            section,
            kind,
            ratio,
            detail,
        }],
    })
}

fn skipped(reason: impl Into<String>) -> CheckOutcome {
    CheckOutcome::Skipped {
        reason: reason.into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::steel::test_support::{mat, rect_section};
    use crate::steel::SteelDesign;
    use crate::{DesignCheck, DesignCtx, MemberKind};

    #[test]
    fn 名称から判別した鋼管の梁と柱で合成曲げが同じなら検定比が一致する() {
        let mut section = rect_section(300.0, 300.0, "PIPE-300x12");
        section.thickness = Some(12.0);
        let material = mat("SN400");
        let diagonal_nmm = 30e6 / std::f64::consts::SQRT_2;
        for (kind, pos, axial_n) in [
            (MemberKind::Girder, 0.5, -50_000.0),
            (MemberKind::Column, 0.0, -100_000.0),
        ] {
            let ctx = DesignCtx {
                term: LoadTerm::Long,
                kind,
                length: 3000.0,
                lk_y: Some(3000.0),
                lk_z: Some(3000.0),
                ..Default::default()
            };
            let ratio = |my_nmm, mz_nmm| {
                let forces =
                    MemberForcesAt::from_local(pos, [axial_n, 0.0, 0.0, 0.0, my_nmm, mz_nmm])
                        .unwrap();
                SteelDesign
                    .check(&forces, &section, &material, &ctx)
                    .unwrap_checked()
                    .ratio()
            };
            let single = ratio(0.0, 30e6);
            let biaxial = ratio(diagonal_nmm, diagonal_nmm);
            assert!(
                (single - biaxial).abs() < 1e-6,
                "{kind:?} 単軸={single}、二軸={biaxial}"
            );
        }
    }

    fn pipe(thick: f64) -> Section {
        let mut sec = rect_section(500.0, 500.0, "PIPE");
        sec.shape = Some(SectionShape::SteelPipe {
            outer_dia: 500.0,
            thick,
        });
        sec
    }

    fn forces() -> MemberForcesAt {
        MemberForcesAt::from_local(0.5, [-50_000.0, 30_000.0, 40_000.0, 0.0, 3e6, 4e6]).unwrap()
    }

    fn ratio(outcome: &CheckOutcome) -> f64 {
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        result.ratio()
    }

    #[test]
    fn circular_tube_2019_and_1980_limits_use_their_own_units() {
        let material = mat("SN400B");
        let masked_by_legacy = pipe(5.0);
        assert!(is_candidate(&masked_by_legacy, &material));
        assert!(
            (ratio(&diameter_thickness(&masked_by_legacy, Some(&material)).unwrap())
                - 1.0055626872058194)
                .abs()
                < 1e-9
        );
        let local = local_buckling_checks(
            &masked_by_legacy,
            &material,
            &forces(),
            LoadTerm::Long,
            false,
            Ok(3000.0),
        );
        assert!(
            matches!(local.as_slice(), [CheckOutcome::Skipped { reason }] if reason.contains("適用範囲外"))
        );
        let mut no_shape = masked_by_legacy;
        no_shape.shape = None;
        assert!(
            matches!(diameter_thickness(&no_shape, Some(&material)), Some(CheckOutcome::Skipped { reason }) if reason.contains("外径"))
        );
    }

    #[test]
    fn circular_tube_long_term_combines_two_bending_and_two_shear_components() {
        let material = mat("SN400B");
        let checks = local_buckling_checks(
            &pipe(2.0),
            &material,
            &forces(),
            LoadTerm::Long,
            false,
            Ok(3000.0),
        );
        assert!((ratio(&checks[0]) - 0.2424102045655178).abs() < 1e-9);
        assert!((ratio(&checks[1]) - 1.129869897574252).abs() < 1e-9);
        assert!(
            matches!(&checks[2], CheckOutcome::Skipped { reason } if reason.contains("局部座屈の相互作用は別途照査"))
        );
        let checks = local_buckling_checks(
            &pipe(0.5),
            &material,
            &forces(),
            LoadTerm::Long,
            false,
            Ok(6000.0),
        );
        assert!((ratio(&checks[0]) - 3.138657207265481).abs() < 1e-9);
    }

    #[test]
    fn circular_tube_short_term_shear_ratio_is_reference_even_above_unity() {
        let checks = local_buckling_checks(
            &pipe(2.0),
            &mat("SN400B"),
            &forces(),
            LoadTerm::Short,
            true,
            Ok(3000.0),
        );
        assert!((ratio(&checks[0]) - 0.1616068030436785).abs() < 1e-9);
        assert!(
            matches!(&checks[1], CheckOutcome::Skipped { reason } if reason.contains("参考比=1.1299"))
        );
    }

    #[test]
    fn circular_tube_no_shear_span_preserves_compression_and_interaction() {
        let mut f = forces();
        f.n = Some(1000.0);
        let checks = local_buckling_checks(
            &pipe(2.0),
            &mat("SN400B"),
            &f,
            LoadTerm::Long,
            false,
            Err("荷重点が不明"),
        );
        assert!(ratio(&checks[0]) > 0.0);
        assert!(
            matches!(&checks[1], CheckOutcome::Skipped { reason } if reason.contains("荷重点が不明"))
        );
        assert!(
            matches!(&checks[2], CheckOutcome::Skipped { reason } if reason.contains("相互作用"))
        );
    }

    #[test]
    fn circular_tube_shear_uses_the_allowable_cap_and_rejects_nonfinite_buckling() {
        let section = pipe(2.0);
        let material = mat("SN400B");
        let checks = local_buckling_checks(
            &section,
            &material,
            &forces(),
            LoadTerm::Long,
            false,
            Ok(10.0),
        );
        assert!((ratio(&checks[1]) - 0.3533253623569547).abs() < 1e-9);
        let checks = local_buckling_checks(
            &section,
            &material,
            &forces(),
            LoadTerm::Long,
            false,
            Ok(f64::MAX),
        );
        assert!(
            matches!(&checks[1], CheckOutcome::Skipped { reason } if reason.contains("許容せん断応力度"))
        );
    }
}
