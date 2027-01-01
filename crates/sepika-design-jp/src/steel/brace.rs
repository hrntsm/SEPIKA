//! 鉄骨ブレースの断面検定（鋼構造許容応力度設計規準の
//! 鉄骨ブレースの許容応力度検定）。

use crate::material_strength::steel_ft;
use crate::{CheckComponent, CheckKind, CheckResult, DesignCtx, LoadTerm};
use sepika_core::model::Section;

use super::{nonzero, safe_denom};

/// 鉄骨ブレースの断面検定（鋼構造許容応力度設計規準）。
///
/// 軸力のみ（曲げ・せん断は考慮しない）: 引張 `σt/ft`、圧縮 `σc/fc`（座屈考慮）。
pub(crate) fn check_brace(
    forces: &crate::MemberForcesAt,
    n: f64,
    sec: &Section,
    ctx: &DesignCtx,
    f: f64,
    lambda: f64,
    fc_val: f64,
) -> CheckResult {
    let term = ctx.term;
    let area = nonzero(sec.area);
    let lk_y_resolved = ctx.lk_y.unwrap_or(ctx.length);
    let lk_z_resolved = ctx.lk_z.unwrap_or(ctx.length);
    let buckling_note = if lk_y_resolved == 0.0 && lk_z_resolved == 0.0 {
        "（座屈長さ0のため座屈無視 λ=0）"
    } else {
        ""
    };

    let term_label = match term {
        LoadTerm::Long => "長期",
        LoadTerm::Short => "短期",
    };

    if n < 0.0 {
        let sigma_c = n.abs() / area;
        let ratio = sigma_c / safe_denom(fc_val);
        CheckResult {
            basis: format!(
                "{} {} ブレース: 圧縮 σc/fc(座屈考慮){}",
                ctx.steel_compression_method.label(),
                term_label,
                buckling_note
            ),
            detail: String::new(),
            components: vec![CheckComponent {
                section: crate::SectionCheck::at(
                    forces,
                    crate::SectionComparison::SteelStress {
                        demand_mpa: sigma_c,
                        allowable_mpa: fc_val,
                    },
                ),
                kind: CheckKind::Axial,
                ratio,
                detail: format!(
                    "σc={:.4} N/mm², fc={:.4} N/mm², λ={:.3}　座屈長さ 強軸 {lk_y_resolved:.1} mm・弱軸 {lk_z_resolved:.1} mm",
                    sigma_c, fc_val, lambda
                ),
            }],
        }
    } else {
        let sigma_t = n / area;
        let ft_val = steel_ft(f, term);
        let ratio = sigma_t / safe_denom(ft_val);
        CheckResult {
            basis: format!(
                "鋼構造許容応力度設計規準 {} ブレース: 引張 σt/ft",
                term_label
            ),
            detail: String::new(),
            components: vec![CheckComponent {
                section: crate::SectionCheck::at(
                    forces,
                    crate::SectionComparison::SteelStress {
                        demand_mpa: sigma_t,
                        allowable_mpa: ft_val,
                    },
                ),
                kind: CheckKind::Axial,
                ratio,
                detail: format!("σt={:.4} N/mm², ft={:.4} N/mm²", sigma_t, ft_val),
            }],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::steel::test_support::{mat, rect_section};
    use crate::steel::SteelDesign;
    use crate::MemberForcesAt;
    use crate::{DesignCheck, MemberKind};

    #[test]
    fn test_brace_tension_ok() {
        let mut sec = rect_section(100.0, 100.0, "一般断面");
        sec.thickness = Some(10.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt::from_local(0.5, [200_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Brace,
            length: 4000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        // 断面積 10,000 mm² で引張応力度 20 N/mm²、長期許容応力度 235/1.5 N/mm²。
        let expected = 0.127_659_574_468_085_1;
        assert!((result.ratio() - expected).abs() < 1e-9);
        assert!(result.ok());
    }

    #[test]
    fn 圧縮ブレースの細長い断面は不合格で短い大断面は合格する() {
        let material = mat("SN400");
        for (name, side_mm, thickness_mm, length_mm, axial_n, expected_ok) in [
            ("一般断面", 20.0, 3.0, 6000.0, -50_000.0, false),
            ("BOX-300x300x16", 300.0, 16.0, 1000.0, -100_000.0, true),
        ] {
            let mut section = rect_section(side_mm, side_mm, name);
            section.thickness = Some(thickness_mm);
            let forces =
                MemberForcesAt::from_local(0.5, [axial_n, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();
            let ctx = DesignCtx {
                term: LoadTerm::Long,
                kind: MemberKind::Brace,
                length: length_mm,
                lk_y: Some(length_mm),
                lk_z: Some(length_mm),
                ..Default::default()
            };
            let result = SteelDesign
                .check(&forces, &section, &material, &ctx)
                .unwrap_checked();
            assert_eq!(result.ok(), expected_ok, "{name} 検定比={}", result.ratio());
            assert_eq!(
                result.ratio() > 1.0,
                !expected_ok,
                "{name} 検定比={}",
                result.ratio()
            );
        }
    }
}
