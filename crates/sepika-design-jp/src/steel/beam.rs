//! 鉄骨造梁の許容応力度検定。
//!
//! 検定比には含まれない参考情報として、大梁の必要横補剛数とたわみ
//! （長期のみ）も併せて算定する。

use crate::material_strength::{steel_fc, steel_fs, steel_ft};
use crate::{CheckComponent, CheckKind, CheckResult, DesignCtx, LoadTerm, MemberForcesAt};
use sepika_core::model::{Material, Section};

use super::section::{
    resolve_lb, steel_beam_lateral_parameters, steel_c_factor, steel_fb_h_asd2019,
    steel_warping_constant,
};
use super::{
    nonzero, safe_denom, section_modulus, shape_of, shear_component, strong_axis_h_tension,
    strong_axis_tension_bending_ratios, ShapeCategory,
};

pub(crate) fn beam_lateral_buckling_length(ctx: &DesignCtx, pos: f64) -> (f64, bool) {
    let specified = ctx.lb.or_else(|| {
        let attr = ctx.steel_attr.as_ref()?;
        let brace_count = attr.lateral_brace_count.filter(|&n| n > 0);
        (attr.lb_direct.is_some() || brace_count.is_some())
            .then(|| resolve_lb(pos, ctx.length, attr.lb_direct, brace_count))
    });
    let lb = specified.unwrap_or_else(|| ctx.node_span_mm.unwrap_or(ctx.length));
    let partial = specified.is_some_and(|lb| lb < ctx.length - 1e-9);
    (lb, partial)
}

/// 鉄骨造梁の軸力・曲げと適用範囲内の独立せん断の検定比を返す。
pub(crate) fn check_beam(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
    f: f64,
    lambda: f64,
    incomplete: &mut Option<String>,
) -> Result<CheckResult, String> {
    let n = forces.n.ok_or("断面力Nが欠落しています")?;
    let my = forces.my.ok_or("断面力MYが欠落しています")?;
    let mz = forces.mz.ok_or("断面力MZが欠落しています")?;
    let term = ctx.term;
    let h = sec.depth;
    let b = sec.width;
    let area = nonzero(sec.area);
    let (shape, tf, _) = shape_of(sec);

    let z_strong = nonzero(section_modulus(sec.iy, h / 2.0));
    let z_weak = nonzero(section_modulus(sec.iz, b / 2.0));

    let sigma_ax = n.abs() / area;
    let sigma_by = mz.abs() / z_strong;
    let sigma_bz = my.abs() / z_weak;
    let sigma_b_pipe = (mz.powi(2) + my.powi(2)).sqrt() / z_strong;

    let ft_val = steel_ft(f, term);
    let fs_val = steel_fs(f, term);

    let fc_val = steel_fc(f, mat.young, lambda, term);

    let fb_weak = ft_val;
    let mut fb_label = "fb";
    let mut moment_parameters = None;
    let (fb_strong, lateral_length_mm) = match shape {
        ShapeCategory::H => {
            let (lb, partial) = beam_lateral_buckling_length(ctx, forces.pos);
            let length_is_direct_or_braced = ctx.lb.is_some()
                || ctx.steel_attr.as_ref().is_some_and(|attr| {
                    attr.lb_direct.is_some() || attr.lateral_brace_count.is_some_and(|n| n > 0)
                });
            if !length_is_direct_or_braced && ctx.node_span_mm.is_some() && lb <= 0.0 {
                return Err("節点間距離が正でないため横座屈長さを確定できません".into());
            }
            if !lb.is_finite() || lb < 0.0 {
                return Err("横座屈長さが負または非有限です".into());
            }
            let unverified_bracing =
                ctx.steel_beam_moment_diagram == super::SteelBeamMomentDiagram::UnverifiedBracing;
            let stress = if lb == 0.0 || !unverified_bracing && lb <= 1e-9 {
                ft_val
            } else if let Some((c, p_lambda_b)) = match ctx.steel_beam_moment_diagram {
                super::SteelBeamMomentDiagram::UnverifiedBracing => None,
                super::SteelBeamMomentDiagram::Unverified if partial => {
                    Some((steel_c_factor(ctx, true), 0.3))
                }
                _ => steel_beam_lateral_parameters(ctx),
            } {
                moment_parameters = Some((c, p_lambda_b));
                let iz = sec.iz;
                let iw = steel_warping_constant(sec, tf);
                let j = sec.resolved_j()?;
                let e = mat.young;
                let g = mat.shear.unwrap_or(e / (2.0 * (1.0 + mat.poisson)));
                steel_fb_h_asd2019(f, term, lb, iz, iw, j, e, g, z_strong, c, p_lambda_b)
            } else {
                if mz != 0.0 {
                    let reason = if unverified_bracing {
                        "各補剛区間の強軸曲げ分布を確認できず、横座屈を考慮した強軸曲げは未算定です"
                    } else {
                        "単一補剛区間の強軸曲げ分布を確認できず、横座屈を考慮した強軸曲げは未算定です"
                    };
                    *incomplete = crate::member_design_check::combine_incomplete_reasons(
                        incomplete.take(),
                        Some(reason),
                    );
                    fb_label = "fb上限";
                }
                ft_val
            };
            (
                stress,
                (!unverified_bracing || fb_label != "fb上限").then_some(lb),
            )
        }
        _ => (ft_val, None),
    };

    let tension_with_strong_bending = strong_axis_h_tension(forces, sec);
    let (ratio_comb, axial_basis) = if n < 0.0 {
        let ratio = match shape {
            ShapeCategory::Pipe => {
                sigma_ax / safe_denom(fc_val) + sigma_b_pipe / safe_denom(fb_strong)
            }
            _ => {
                sigma_ax / safe_denom(fc_val)
                    + sigma_by / safe_denom(fb_strong)
                    + sigma_bz / safe_denom(fb_weak)
            }
        };
        (ratio, "圧縮+曲げ: σc/fc(座屈考慮)+ΣσB/fb")
    } else if tension_with_strong_bending {
        (
            strong_axis_tension_bending_ratios(sigma_ax, sigma_by, ft_val, fb_strong).governing(),
            "引張+強軸曲げ: 式(6.3)・(6.4)",
        )
    } else {
        let ratio = match shape {
            ShapeCategory::Pipe => (sigma_ax + sigma_b_pipe) / safe_denom(ft_val),
            _ => (sigma_ax + sigma_by + sigma_bz) / safe_denom(ft_val),
        };
        (ratio, "引張+曲げ: (σt+ΣσB)/ft")
    };

    let (ratio_my, ratio_mz) = match shape {
        ShapeCategory::Pipe => (sigma_b_pipe / safe_denom(fb_strong), 0.0),
        _ => (
            sigma_by / safe_denom(fb_strong),
            sigma_bz / safe_denom(fb_weak),
        ),
    };

    let term_label = match term {
        LoadTerm::Long => "長期",
        LoadTerm::Short => "短期",
    };
    let basis = format!(
        "鋼構造 梁: 軸力+二軸曲げ ({}, {}, fb=鋼構造許容応力度設計規準2019年版)",
        term_label, axial_basis
    );
    let mut bending_detail = format!(
        "σax={:.4} N/mm², σby={:.4} N/mm², σbz={:.4} N/mm², fc={:.4} N/mm², {fb_label}={:.4} N/mm², \
組合せ比={:.4}",
        sigma_ax, sigma_by, sigma_bz, fc_val, fb_strong, ratio_comb
    );
    if let Some(lb) = lateral_length_mm {
        bending_detail.push_str(&format!(", 採用横座屈長さ lb={lb} mm"));
    }
    if let Some((c, p_lambda_b)) = moment_parameters {
        bending_detail.push_str(&format!(", C={c:.4}, 塑性限界細長比={p_lambda_b:.4}"));
    }
    let ratio = if tension_with_strong_bending {
        ratio_comb
    } else {
        bending_detail.push_str(&format!(", My比={ratio_my:.4}, Mz比={ratio_mz:.4}"));
        ratio_comb.max(ratio_my).max(ratio_mz)
    };
    let mut components = vec![CheckComponent {
        kind: CheckKind::Bending,
        ratio,
        detail: bending_detail,
    }];
    components.extend(shear_component(forces, sec, ctx, fs_val));

    Ok(CheckResult {
        basis,
        detail: super::lateral_bracing::UNCONFIRMED_DETAIL.to_string(),
        components,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::steel::section::steel_p_lambda_b;
    use crate::steel::test_support::{h_section, mat, rect_section};
    use crate::steel::{SteelBeamMomentDiagram, SteelDesign};
    use crate::{CheckOutcome, DesignCheck, MemberKind};

    #[test]
    fn beam_uses_node_span_for_unspecified_lateral_buckling_and_keeps_explicit_input() {
        use sepika_core::ids::ElemId;
        use sepika_core::model::SteelDesignAttr;

        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let forces = MemberForcesAt::from_local(0.5, [0.0, 0.0, 0.0, 0.0, 0.0, 100e6]).unwrap();
        let mut ctx = DesignCtx {
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 3500.0,
            node_span_mm: Some(3000.0),
            ..Default::default()
        };
        let material = mat("SN400B");
        let default_check = SteelDesign
            .check(&forces, &sec, &material, &ctx)
            .unwrap_checked();
        assert!(crate::full_detail(&default_check).contains("lb=3000 mm"));
        for (lateral_brace_count, lb_direct, adopted_mm) in [
            (Some(0), None, 3000),
            (Some(1), None, 1750),
            (Some(1), Some((1500.0, 2800.0, 1500.0)), 2800),
        ] {
            ctx.steel_attr = Some(SteelDesignAttr {
                elem: ElemId(1),
                lb_direct,
                lateral_brace_count,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: None,
                column_lateral_buckling_end_supports: None,
            });
            let check = SteelDesign
                .check(&forces, &sec, &material, &ctx)
                .unwrap_checked();
            assert!(crate::full_detail(&check).contains(&format!("lb={adopted_mm} mm")));
        }
        ctx.lb = Some(3500.0);
        let specified = SteelDesign
            .check(&forces, &sec, &material, &ctx)
            .unwrap_checked();
        assert!(specified.ratio() > default_check.ratio());
        ctx.lb = Some(-1.0);
        assert!(
            matches!(SteelDesign.check(&forces, &sec, &material, &ctx), CheckOutcome::Skipped { reason } if reason.contains("横座屈長さが負"))
        );
    }

    #[test]
    fn strong_axis_bending_with_tension_uses_both_edges_without_a_pure_bending_failure() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(163_840.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(223_907_465.6),
        };
        let ctx = DesignCtx {
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            term: LoadTerm::Short,
            length: 3000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat("SN400B"), &ctx)
            .unwrap_checked();
        assert!(result.ok(), "{result:?}");
        assert!(
            (result.ratio() - 0.914_893_617_021_276_6).abs() < 1e-12,
            "{result:?}"
        );
        let pure_bending = SteelDesign
            .check(
                &MemberForcesAt {
                    n: Some(0.0),
                    ..forces
                },
                &sec,
                &mat("SN400B"),
                &ctx,
            )
            .unwrap_checked();
        assert!(!pure_bending.ok(), "{pure_bending:?}");
    }

    /// Bending の detail に "組合せ比=" が含まれ、Shear の detail には
    /// 含まれない。逆に Shear 固有の "せん断比=" は Bending に含まれない。
    #[test]
    fn test_check_beam_detail_fragments_assigned_to_intended_components() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let m = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(10_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1.0e8),
        };
        let ctx = DesignCtx {
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 4000.0,
            ..Default::default()
        };
        let result = SteelDesign.check(&forces, &sec, &m, &ctx).unwrap_checked();
        let bending = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .expect("Bending component が存在するはず");
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Shear)
            .expect("Shear component が存在するはず");
        assert!(bending.detail.contains("組合せ比="));
        assert!(!shear.detail.contains("組合せ比="));
        assert!(shear.detail.contains("せん断比="));
        assert!(!bending.detail.contains("せん断比="));
    }

    #[test]
    fn test_check_beam_lb_from_attr_brace_count() {
        use sepika_core::ids::ElemId;
        use sepika_core::model::SteelDesignAttr;
        let sec = h_section(600.0, 150.0, 8.0, 10.0);
        let m = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1.0e8),
        };
        let ctx_no_brace = DesignCtx {
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 12_000.0,
            ..Default::default()
        };
        let base = SteelDesign
            .check(&forces, &sec, &m, &ctx_no_brace)
            .unwrap_checked();
        let ctx_braced = DesignCtx {
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 12_000.0,
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: Some(5),
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: None,
            }),
            ..Default::default()
        };
        let braced = SteelDesign
            .check(&forces, &sec, &m, &ctx_braced)
            .unwrap_checked();
        assert!(
            braced.ratio() < base.ratio(),
            "braced ratio={} >= base ratio={}",
            braced.ratio(),
            base.ratio()
        );
    }

    /// c_direct=1.5 を与えると、端部モーメント（異符号・自動算定なら
    /// C=2.3）に関わらず fb1 の C=1.5 が採用され、fb・検定比が自動算定時と
    /// 異なることを確認する。
    #[test]
    fn test_check_beam_c_direct_overrides_auto() {
        use sepika_core::ids::ElemId;
        use sepika_core::model::SteelDesignAttr;
        let mut sec = h_section(400.0, 200.0, 8.0, 13.0);
        sec.j = 356_762.666_666_666_7;
        sec.property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        let m = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx_auto = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 6000.0,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::Monotonic([100e6, -100e6]),
            ..Default::default()
        };
        let auto = SteelDesign
            .check(&forces, &sec, &m, &ctx_auto)
            .unwrap_checked();

        let ctx_direct = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 6000.0,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::Monotonic([100e6, -100e6]),
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: Some(1.5),
            }),
            ..Default::default()
        };
        let direct = SteelDesign
            .check(&forces, &sec, &m, &ctx_direct)
            .unwrap_checked();

        assert!(
            direct.ratio() > auto.ratio(),
            "direct ratio={} <= auto ratio={}",
            direct.ratio(),
            auto.ratio()
        );

        assert!(
            crate::full_detail(&direct).contains("fb=131.5331"),
            "detail={}",
            crate::full_detail(&direct)
        );
    }

    /// 横補剛により lb が部材の部分区間となる場合（自動算定なら安全側 C=1.0
    /// に落ちる）でも、c_direct の直接入力があればそちらが優先され C=1.0 に
    /// 落ちないことを確認する。
    #[test]
    fn test_check_beam_c_direct_prevents_partial_lb_fallback_to_1_0() {
        use sepika_core::ids::ElemId;
        use sepika_core::model::SteelDesignAttr;
        let mut sec = h_section(400.0, 200.0, 8.0, 13.0);
        sec.j = 356_762.666_666_666_7;
        sec.property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        let m = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx_no_direct = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 6000.0,
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: Some(1),
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: None,
            }),
            ..Default::default()
        };
        let no_direct = SteelDesign
            .check(&forces, &sec, &m, &ctx_no_direct)
            .unwrap_checked();
        assert!(
            crate::full_detail(&no_direct).contains("fb=128.2569"),
            "部分区間では C=1.0 が採用されるはず: detail={}",
            crate::full_detail(&no_direct)
        );

        let ctx_direct = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 6000.0,
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: Some(1),
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: Some(2.0),
            }),
            ..Default::default()
        };
        let direct = SteelDesign
            .check(&forces, &sec, &m, &ctx_direct)
            .unwrap_checked();
        assert!(
            crate::full_detail(&direct).contains("fb=143.7760"),
            "直接入力の C=2.0 が採用され C=1.0 に落ちないはず: detail={}",
            crate::full_detail(&direct)
        );
    }

    /// c_direct ≤ 0 は無効な入力として無視し、内点最大の自動算定に戻す。
    #[test]
    fn test_check_beam_c_direct_non_positive_falls_back_to_auto() {
        use sepika_core::ids::ElemId;
        use sepika_core::model::SteelDesignAttr;
        let mut sec = h_section(400.0, 200.0, 8.0, 13.0);
        sec.j = 356_762.666_666_666_7;
        sec.property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        let m = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 6000.0,
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: Some(-2.0),
            }),
            ..Default::default()
        };
        let result = SteelDesign.check(&forces, &sec, &m, &ctx).unwrap_checked();

        assert!(
            crate::full_detail(&result).contains("fb=85.5557"),
            "c_direct<=0 は無視され C=1.0（自動算定）になるはず: detail={}",
            crate::full_detail(&result)
        );
    }

    /// 矩形断面の検算例（手計算照合）。
    /// 矩形 B=200, D=400 ⇒ Z=B·D²/6=5.3333e6 mm³, M=1e8 N·mm
    /// σ=18.75 N/mm², fb=F/1.5=156.6667 N/mm²（矩形は横座屈対象外＝fb=ft）,
    /// 検定比=0.1197（相対 1e-9）。
    #[test]
    fn test_beam_check_bending_rect_section_hand_calc() {
        let mut sec = rect_section(200.0, 400.0, "矩形200x400");
        sec.thickness = Some(20.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1e8),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 0.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let expected_sigma = 18.75;
        let expected_fb = 235.0 / 1.5;
        let expected_ratio = expected_sigma / expected_fb;
        assert!(
            (result.ratio() - expected_ratio).abs() < 1e-9,
            "ratio {} != {}",
            result.ratio(),
            expected_ratio
        );
        assert!(result.ok());
        assert!(crate::full_detail(&result).contains("18.7500"));
        assert_eq!(result.components.len(), 1);
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::Bending));
    }

    /// `Section.shape` がある場合は実寸の tw でウェブせん断面積を計算する
    /// （名前推定＋単一板厚近似ではなく、tw=10 が使われること）。
    #[test]
    fn test_beam_check_uses_shape_tw_for_web_shear() {
        let sec = h_section(400.0, 200.0, 10.0, 15.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(100_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 0.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let ay = 10.0 * 400.0;
        let tau = 100_000.0 / ay;
        let fs = 235.0 / (1.5 * 3.0_f64.sqrt());
        let expected = tau / fs;
        assert!(
            (result.ratio() - expected).abs() < 1e-9,
            "ratio={} expected={}",
            result.ratio(),
            expected
        );
    }

    /// F 値の板厚区分は shape の最大板厚で判定する（tf=45 → 40mm 超区分）。
    #[test]
    fn test_f_value_bucket_uses_shape_max_thickness() {
        let sec = h_section(900.0, 400.0, 20.0, 45.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1e6),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 0.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        // F=215（40mm 超）→ fb=ft=215/1.5=143.33...
        assert!(
            crate::full_detail(&result).contains("fb=143.3"),
            "detail should show fb from F=215: {}",
            crate::full_detail(&result)
        );
    }

    /// 圧縮軸力+二軸曲げ（H形）: σc/fc+σby/fb+σbz/ft を手計算照合する。
    #[test]
    fn test_beam_check_compression_biaxial_bending_hand_calc() {
        let mut sec = h_section(400.0, 200.0, 8.0, 13.0);
        sec.j = 356_762.666_666_666_7;
        sec.property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(-200_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(5e6),
            mz: Some(8e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 4000.0,
            lk_y: Some(4000.0),
            lk_z: Some(4000.0),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let area = sec.area;
        let z_strong = sec.iy / (sec.depth / 2.0);
        let z_weak = sec.iz / (sec.width / 2.0);
        let sigma_c = 200_000.0 / area;
        let sigma_by = 8e7_f64 / z_strong;
        let sigma_bz = 5e6_f64 / z_weak;

        let i_min = (sec.iy.min(sec.iz) / area).sqrt();
        let lambda = 4000.0 / i_min;
        let fc = steel_fc(f, mat_v.young, lambda, LoadTerm::Long);
        let ft = steel_ft(f, LoadTerm::Long);
        // この圧縮・二軸曲げ入力では、座屈を反映したfc・fbにより組合せ式が支配する。
        let fb_strong = 112.36201317432739;
        let expected_comb = sigma_c / fc + sigma_by / fb_strong + sigma_bz / ft;
        assert!(
            (result.ratio() - expected_comb).abs() < 1e-9,
            "ratio={} expected_comb={}",
            result.ratio(),
            expected_comb
        );
    }

    /// 引張軸力+二軸曲げ: (σt+σby+σbz)/ft を手計算照合する。
    #[test]
    fn test_beam_check_tension_biaxial_bending_hand_calc() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(200_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(5e6),
            mz: Some(8e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 4000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let area = sec.area;
        let z_strong = sec.iy / (sec.depth / 2.0);
        let z_weak = sec.iz / (sec.width / 2.0);
        let sigma_t = 200_000.0 / area;
        let sigma_by = 8e7_f64 / z_strong;
        let sigma_bz = 5e6_f64 / z_weak;
        let ft = steel_ft(f, LoadTerm::Long);
        let expected_comb = (sigma_t + sigma_by + sigma_bz) / ft;
        assert!(
            (result.ratio() - expected_comb).abs() < 1e-9,
            "ratio={} expected_comb={}",
            result.ratio(),
            expected_comb
        );
    }

    /// 円形鋼管の合成曲げ: mz 単独と mz/my 分配で検定比がほぼ一致する
    /// （σb=√(mz²+my²)/Z強軸に一本化されるため、合成モーメントの大きさが
    /// 同じであれば分配方法によらず一致するはず）。
    #[test]
    fn test_beam_check_pipe_combines_biaxial_bending() {
        let mut sec = rect_section(300.0, 300.0, "PIPE-300x12");
        sec.iz = sec.iy;
        sec.thickness = Some(12.0);
        let mat_v = mat("SN400");
        let forces_mz_only = MemberForcesAt {
            pos: 0.5,
            n: Some(-50_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(30e6),
        };
        let forces_split = MemberForcesAt {
            pos: 0.5,
            n: Some(-50_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(30e6 / std::f64::consts::SQRT_2),
            mz: Some(30e6 / std::f64::consts::SQRT_2),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 3000.0,
            lk_y: Some(3000.0),
            lk_z: Some(3000.0),
            ..Default::default()
        };
        let r1 = SteelDesign
            .check(&forces_mz_only, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let r2 = SteelDesign
            .check(&forces_split, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(
            (r1.ratio() - r2.ratio()).abs() < 1e-6,
            "pipe combined bending mismatch: {} vs {}",
            r1.ratio(),
            r2.ratio()
        );
    }

    #[test]
    fn test_beam_check_bending_uses_asd2019() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 6000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let iz = sec.iz;
        let iw = steel_warping_constant(&sec, 13.0);
        let g = mat_v.young / (2.0 * (1.0 + mat_v.poisson));
        let fb_expected = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            6000.0,
            iz,
            iw,
            sec.j,
            mat_v.young,
            g,
            sec.iy / (sec.depth / 2.0),
            1.0,
            steel_p_lambda_b(&ctx, false),
        );
        assert!(
            crate::full_detail(&result).contains(&format!("fb={:.4}", fb_expected)),
            "detail={}",
            crate::full_detail(&result)
        );
    }

    /// AIJ-ASD19 fb: λb ≤ pλb（横座屈長さが短い）では fb=F/ν（全塑性域）。
    #[test]
    fn test_beam_check_fb_basis_asd2019_plastic_region() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 300.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let z_strong = sec.iy / (sec.depth / 2.0);
        let iw = steel_warping_constant(&sec, 13.0);
        let e = mat_v.young;
        let g = e / (2.0 * (1.0 + mat_v.poisson));
        let p_lambda_b = steel_p_lambda_b(&ctx, false);
        let lb = 300.0_f64;

        let my = f * z_strong;
        let pi2 = std::f64::consts::PI.powi(2);
        let pi4 = std::f64::consts::PI.powi(4);
        let me = (pi4 * e * sec.iz * e * iw / lb.powi(4)
            + pi2 * e * sec.iz * g * sec.j / lb.powi(2))
        .sqrt();
        let lambda_b = (my / me).sqrt();
        assert!(
            lambda_b <= p_lambda_b,
            "lambda_b={} p_lambda_b={} 全塑性域前提",
            lambda_b,
            p_lambda_b
        );
        let e_lambda_b = 1.0 / 0.6_f64.sqrt();
        let nu = 1.5 + (2.0 / 3.0) * (lambda_b / e_lambda_b).powi(2);
        let expected = f / nu;

        let fb_expected = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            lb,
            sec.iz,
            iw,
            sec.j,
            e,
            g,
            z_strong,
            1.0,
            p_lambda_b,
        );
        assert!(
            (fb_expected - expected).abs() < 1e-6,
            "fb_expected={} expected={}",
            fb_expected,
            expected
        );
        assert!(
            crate::full_detail(&result).contains(&format!("fb={:.4}", fb_expected)),
            "detail={}",
            crate::full_detail(&result)
        );
    }

    /// 梁の Asd2019 経路でも、部分補剛区間の pλb=0.3 を fb に反映する。
    #[test]
    fn test_beam_check_fb_basis_asd2019_partial_lb_uses_p_lambda_b_0_3() {
        use sepika_core::ids::ElemId;
        use sepika_core::model::SteelDesignAttr;

        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 6000.0,
            end_moments_z: Some((100.0, -100.0)),
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: Some(1),
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: None,
            }),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let iw = steel_warping_constant(&sec, 13.0);
        let e = mat_v.young;
        let g = e / (2.0 * (1.0 + mat_v.poisson));
        let fb_expected = steel_fb_h_asd2019(
            235.0,
            LoadTerm::Long,
            3000.0,
            sec.iz,
            iw,
            sec.j,
            e,
            g,
            sec.iy / (sec.depth / 2.0),
            1.0,
            0.3,
        );
        assert!(
            crate::full_detail(&result).contains(&format!("fb={fb_expected:.4}")),
            "detail={}",
            crate::full_detail(&result)
        );
    }

    /// AIJ-ASD19 fb: eλb < λb（横座屈長さが長い）では弾性域式 fb=F/(2.17λb²)。
    #[test]
    fn test_beam_check_fb_basis_asd2019_elastic_region() {
        let f = 235.0;
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let z_strong = sec.iy / (sec.depth / 2.0);
        let iw = steel_warping_constant(&sec, 13.0);
        let g = mat_v.young / (2.0 * (1.0 + mat_v.poisson));
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 20_000.0,
            ..Default::default()
        };
        let p_lambda_b = steel_p_lambda_b(&ctx, false);
        let lb = 20_000.0;
        let fb = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            lb,
            sec.iz,
            iw,
            sec.j,
            mat_v.young,
            g,
            z_strong,
            1.0,
            p_lambda_b,
        );

        let my = f * z_strong;
        let e = mat_v.young;
        let pi2 = std::f64::consts::PI.powi(2);
        let pi4 = std::f64::consts::PI.powi(4);
        let me = (pi4 * e * sec.iz * e * iw / lb.powi(4)
            + pi2 * e * sec.iz * g * sec.j / lb.powi(2))
        .sqrt();
        let lambda_b = (my / me).sqrt();
        let e_lambda_b = 1.0 / 0.6_f64.sqrt();
        assert!(lambda_b > e_lambda_b, "lambda_b={} 弾性域前提", lambda_b);
        let expected = f / (2.17 * lambda_b * lambda_b);
        assert!(
            (fb - expected).abs() < 1e-6,
            "fb={} expected={}",
            fb,
            expected
        );
    }

    #[test]
    fn beam_peak_at_any_interior_section_sets_the_interior_maximum_coefficients() {
        let ctx = DesignCtx {
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            ..Default::default()
        };
        assert_eq!(steel_beam_lateral_parameters(&ctx), Some((1.0, 0.3)));
    }

    /// 単曲率・等曲げ（M2/M1=−1）→ pλb=0.6−0.3=0.3。
    #[test]
    fn test_p_lambda_b_single_curvature_uniform_is_0_3() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, 100.0)),
            ..Default::default()
        };
        let p = steel_p_lambda_b(&ctx, false);
        assert!((p - 0.3).abs() < 1e-9, "p={}", p);
    }

    /// 複曲率・等曲げ（M2/M1=+1）→ pλb=0.6+0.3=0.9。
    #[test]
    fn test_p_lambda_b_double_curvature_uniform_is_0_9() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -100.0)),
            ..Default::default()
        };
        let p = steel_p_lambda_b(&ctx, false);
        assert!((p - 0.9).abs() < 1e-9, "p={}", p);
    }

    #[test]
    fn end_and_center_samples_alone_do_not_verify_beam_coefficients() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -100.0)),
            mid_moment_z: Some(0.0),
            ..Default::default()
        };
        assert_eq!(steel_beam_lateral_parameters(&ctx), None);
    }

    /// 部分補剛区間では、全長区間と同じ端部モーメントを与えても pλb=0.3 とする。
    #[test]
    fn test_p_lambda_b_partial_lb_is_0_3_independent_of_end_moments() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -50.0)),
            ..Default::default()
        };
        let full = steel_p_lambda_b(&ctx, false);
        let partial = steel_p_lambda_b(&ctx, true);
        assert!((full - 0.75).abs() < 1e-9, "full={}", full);
        assert!((partial - 0.3).abs() < 1e-9, "partial={}", partial);
        assert_eq!(steel_c_factor(&ctx, true), 1.0);
    }

    /// 梁検定 detail 末尾に必要横補剛数が出力されることを確認する。
    #[test]
    fn test_beam_check_without_model_reports_unconfirmed_reference() {
        let sec = h_section(400.0, 200.0, 10.0, 15.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 9000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(
            crate::full_detail(&result).contains("柱間全長・端条件未確認"),
            "detail={}",
            crate::full_detail(&result)
        );
    }
}
