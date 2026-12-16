//! RC 造壁部材の面内せん断検定。

use crate::wall_check::{WallIssue, WallResult, WallSkipKind};
use crate::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
use sepika_core::units::ConcreteClass;

/// 耐震壁の側柱（壁の両側または片側に取り付く柱）の諸元。
#[derive(Clone)]
pub struct WallSideColumn {
    /// 柱幅 b `[mm]`。
    pub b: f64,
    /// 柱の有効せい d `[mm]`。
    pub d_eff: f64,
    /// 柱の帯筋比 pw。
    pub pw: f64,
    /// 帯筋の短期許容引張応力度 [N/mm²]。
    pub w_ft: f64,
    /// 側柱コンクリートの短期許容せん断応力度 [N/mm²]。
    pub fs: f64,
}

/// RC 造耐震壁のせん断検定の入力。
#[derive(Clone)]
pub struct RcWallInput {
    /// 壁厚 t `[mm]`。
    pub t: f64,
    /// 側柱を含む壁全せい l `[mm]`。
    pub l: f64,
    /// 壁板内法長さ l′ `[mm]`。
    pub l_clear: f64,
    /// コンクリート設計基準強度 Fc [N/mm²]。
    pub fc: f64,
    /// コンクリート種類（軽量1種・2種は許容せん断応力度を 0.9 倍）。
    pub concrete_class: ConcreteClass,
    /// 横筋比を縦筋比の2倍で制限した壁筋比 ps。
    pub ps: f64,
    /// 壁筋の短期許容引張応力度 [N/mm²]。
    pub w_ft: f64,
    /// 側柱（0〜2本）。
    pub side_columns: Vec<WallSideColumn>,
    /// 許容せん断力の開口低減率。無開口は 1。
    pub opening_reduction: f64,
    /// 設計用せん断力 QD `[N]`。
    pub q_design: f64,
    /// 長期荷重時の検定かどうか（`true`=長期、`false`=短期）。
    pub long_term: bool,
}

/// RC 造壁部材の面内せん断検定。Q2の入力不足は損傷制御でのみQ1による適合判定を許す。
pub fn rc_wall_shear_check(
    inp: &RcWallInput,
    safety: bool,
    q2_issue: Option<&str>,
) -> CheckOutcome {
    let issue = q2_issue.map(|s| WallSkipKind::MissingInput.issue(s));
    match check_with_panels(inp, safety, issue.as_ref(), std::iter::once(inp)) {
        Ok(row) => CheckOutcome::Checked(row),
        Err(issue) => CheckOutcome::Skipped {
            reason: issue.reason,
        },
    }
}

/// 全体断面の柱は各1本、各壁板の筋比制限にはその壁板に接する柱を用いる。
pub(crate) fn check_with_panels<'a>(
    inp: &RcWallInput,
    safety: bool,
    q2_issue: Option<&WallIssue>,
    panels: impl Iterator<Item = &'a RcWallInput>,
) -> WallResult {
    let fs = crate::rc::concrete_allowable_shear_class(inp.fc, inp.concrete_class, inp.long_term);
    let r = inp.opening_reduction;
    let q1 = r * inp.t * inp.l * fs;
    if !q1.is_finite() || q1 <= 0.0 || !inp.q_design.is_finite() {
        return Err(WallSkipKind::InvalidInput
            .issue("壁の許容せん断力 Q1 または面内せん断力を確認できません"));
    }
    let (qa, q2_detail) = if inp.long_term {
        (q1, String::new())
    } else if let Some(reason) = q2_issue {
        if safety || inp.q_design.abs() > q1 {
            return Err(reason.kind.issue(format!(
                "Q2を算定できません（{reason}、QD={:.1} N、Q1={q1:.1} N）",
                inp.q_design,
            )));
        }
        (q1, format!(", Q1に基づく適合（Q2未算定: {reason}）"))
    } else {
        let allowable_stress = |ft: f64| if safety { ft } else { ft.min(390.0) };
        let mut panel_details = Vec::new();
        let mut sum_qw = 0.0;
        for panel in panels {
            let (length_factor, ps_cap) = match panel.side_columns.len() {
                2 => (1.0, 0.012),
                1 => (0.9, 0.006),
                _ => (0.8, 0.006),
            };
            let le = length_factor * panel.l_clear;
            let ps = panel
                .side_columns
                .iter()
                .fold(panel.ps.min(ps_cap), |ps, col| {
                    ps.min(col.pw.min(0.012) * col.b / panel.t)
                });
            let qw = ps * panel.t * le * allowable_stress(panel.w_ft);
            sum_qw += qw;
            panel_details.push(format!("le={le:.1} mm, ps={ps:.5}, Qw={qw:.1} N"));
        }
        let confinement = if inp.side_columns.len() >= 2 {
            1.5
        } else {
            1.0
        };
        let sum_qc: f64 = inp
            .side_columns
            .iter()
            .map(|col| {
                let j = 7.0 / 8.0 * col.d_eff;
                col.b
                    * j
                    * (confinement * col.fs
                        + 0.5 * allowable_stress(col.w_ft) * (col.pw.min(0.012) - 0.002))
            })
            .sum();
        let q2 = r * (sum_qw + sum_qc);
        if !q2.is_finite() {
            return Err(WallSkipKind::NotApplicable
                .issue("壁筋・側柱負担による許容せん断力 Q2 が有限範囲を超えています"));
        }
        (
            q1.max(q2),
            format!(
                ", {}, SumQc={sum_qc:.1} N, Q2={q2:.1} N",
                panel_details.join(" / ")
            ),
        )
    };
    let ratio = inp.q_design.abs() / qa;
    if !ratio.is_finite() {
        return Err(WallSkipKind::NotApplicable.issue("壁のせん断検定比が有限範囲を超えています"));
    }
    let clear_depth = if inp.l_clear > 0.0 {
        format!("{:.1} mm", inp.l_clear)
    } else {
        "未確認".into()
    };
    let basis = if inp.long_term {
        "RC規準19条3(1) 長期使用性"
    } else if safety {
        "RC規準19条3(3) 短期安全性"
    } else {
        "RC規準19条3(2) 短期損傷制御"
    };
    Ok(CheckResult {
        basis: basis.into(),
        detail: String::new(),
        components: vec![CheckComponent {
            section: None,
            kind: CheckKind::Shear,
            ratio,
            detail: format!(
                "l={:.1} mm, l'={clear_depth}, fs={fs:.4} N/mm2, r={r:.4}, QD={:.1} N, Q1={q1:.1} N{q2_detail}, Qa={qa:.1} N, ratio={ratio:.4}",
                inp.l, inp.q_design,
            ),
        }],
    })
}
#[cfg(test)]
mod tests {
    use super::*;

    fn checked(inp: &RcWallInput) -> CheckResult {
        let CheckOutcome::Checked(result) = rc_wall_shear_check(inp, false, None) else {
            panic!("壁のせん断検定を算定できません");
        };
        result
    }

    fn base_wall_input() -> RcWallInput {
        RcWallInput {
            t: 180.0,
            l: 4000.0,
            l_clear: 3600.0,
            fc: 24.0,
            concrete_class: ConcreteClass::Normal,
            ps: 0.006,
            w_ft: 195.0,
            side_columns: vec![
                WallSideColumn {
                    b: 500.0,
                    d_eff: 500.0,
                    pw: 0.004,
                    w_ft: 195.0,
                    fs: crate::rc::concrete_allowable_shear(24.0, false),
                },
                WallSideColumn {
                    b: 500.0,
                    d_eff: 500.0,
                    pw: 0.004,
                    w_ft: 195.0,
                    fs: crate::rc::concrete_allowable_shear(24.0, false),
                },
            ],
            opening_reduction: 1.0,
            q_design: 500_000.0,
            long_term: false,
        }
    }

    #[test]
    fn rc_wall_long_term_uses_q1_only() {
        let mut inp = base_wall_input();
        inp.long_term = true;
        let res = checked(&inp);

        let fs = crate::rc::concrete_allowable_shear(inp.fc, true);
        let q1 = inp.t * inp.l * fs;
        let expected_ratio = inp.q_design.abs() / q1;
        assert!((res.ratio() - expected_ratio).abs() < 1e-6);
    }

    #[test]
    fn rc_wall_hand_calc_short_term() {
        let inp = base_wall_input();
        let res = checked(&inp);

        let fs = crate::rc::concrete_allowable_shear(inp.fc, false);
        let q1 = inp.t * inp.l * fs;
        let le = inp.l_clear;
        let qw = inp.ps * inp.t * le * inp.w_ft;
        let sum_qc: f64 = inp
            .side_columns
            .iter()
            .map(|c| {
                let j = 7.0 / 8.0 * c.d_eff;
                let pw_term = (c.pw - 0.002).max(0.0);
                c.b * j * (1.5 * fs + 0.5 * c.w_ft * pw_term)
            })
            .sum();
        let q2 = qw + sum_qc;
        let qa = q1.max(q2);
        let expected_ratio = inp.q_design.abs() / qa;
        assert!((res.ratio() - expected_ratio).abs() < 1e-6);
    }

    #[test]
    fn concrete_alone_can_prove_damage_control_only_up_to_q1() {
        let mut input = base_wall_input();
        let fs = crate::rc::concrete_allowable_shear(24.0, false);
        input.q_design = -input.t * input.l * fs;
        let reason = Some("側柱帯筋材料が未割当です");
        assert!(matches!(
            rc_wall_shear_check(&input, false, reason),
            CheckOutcome::Checked(result)
                if result.ratio() == 1.0 && result.components[0].detail.contains("Q1に基づく適合")
        ));
        assert!(matches!(
            rc_wall_shear_check(&input, true, reason),
            CheckOutcome::Skipped { reason } if reason.contains("側柱帯筋材料")
        ));
        input.q_design -= 1.0;
        assert!(matches!(
            rc_wall_shear_check(&input, false, reason),
            CheckOutcome::Skipped { reason } if reason.contains("側柱帯筋材料")
        ));
    }

    /// 軽量コンクリート1種では壁の許容せん断応力度が普通コンクリートの
    /// 0.9 倍になり、長期（`Qa = Q1` で `fs` に比例）の検定比は 1/0.9 倍に
    /// なることを確認する。
    #[test]
    fn rc_wall_lightweight_reduces_shear_capacity() {
        let fs_n = crate::rc::concrete_allowable_shear_class(24.0, ConcreteClass::Normal, true);
        let fs_l =
            crate::rc::concrete_allowable_shear_class(24.0, ConcreteClass::Lightweight1, true);
        assert!((fs_l - fs_n * 0.9).abs() < 1e-12);

        let mut normal = base_wall_input();
        normal.long_term = true;
        normal.side_columns.clear();
        let mut light = base_wall_input();
        light.long_term = true;
        light.side_columns.clear();
        light.concrete_class = ConcreteClass::Lightweight1;

        let res_n = checked(&normal);
        let res_l = checked(&light);
        assert!((res_l.ratio() / res_n.ratio() - 1.0 / 0.9).abs() < 1e-9);
    }
}
