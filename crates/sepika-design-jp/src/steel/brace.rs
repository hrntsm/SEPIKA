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
        let mut sec = rect_section(100.0, 100.0, "L-100x100x10");
        sec.thickness = Some(10.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(200_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Brace,
            length: 4000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let expected = (200_000.0 / sec.area) / (235.0 / 1.5);
        assert!((result.ratio() - expected).abs() < 1e-9);
        assert!(result.ok());
    }

    #[test]
    fn test_brace_compression_slender_fails() {
        let mut sec = rect_section(20.0, 20.0, "L-20x20x3");
        sec.thickness = Some(3.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(-50_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Brace,
            length: 6000.0,
            lk_y: Some(6000.0),
            lk_z: Some(6000.0),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(
            !result.ok(),
            "slender brace should fail: ratio={}",
            result.ratio()
        );
        assert!(result.ratio() > 1.0);
    }

    #[test]
    fn test_brace_compression_stocky_passes() {
        let mut sec = rect_section(300.0, 300.0, "BOX-300x300x16");
        sec.thickness = Some(16.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(-100_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Brace,
            length: 1000.0,
            lk_y: Some(1000.0),
            lk_z: Some(1000.0),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(
            result.ok(),
            "stocky brace should pass: ratio={}",
            result.ratio()
        );
    }
}
