//! 地震時短期の設計用せん断力 QD = min(QD1, QD2)。

use crate::{DesignCtx, QdMethod, SeismicQd};
use sepika_element::frame::member_load::StrongSpanIssue;

pub(crate) fn shear_demand_without_main_rebar(
    ctx: &DesignCtx,
    pos: f64,
    q_signed: Option<f64>,
    q_index: usize,
) -> Option<f64> {
    let Some(qd) = &ctx.seismic_qd else {
        return q_signed.map(f64::abs);
    };
    if qd.method != QdMethod::Qd2 {
        return None;
    }
    if ctx.kind == crate::MemberKind::Column && ctx.rc_attached.in_plane(q_index - 1) {
        return attached_column_demand(ctx, pos, q_signed, q_index, None)
            .ok()
            .map(|v| v.0);
    }
    let ql = gravity_component(qd, pos, q_index)?;
    column_qd2(ql, q_signed, qd.n_factor).ok()
}

pub(crate) fn gravity_component(qd: &SeismicQd, pos: f64, index: usize) -> Option<f64> {
    if !pos.is_finite() {
        return None;
    }
    let mut records = qd.long_at.iter().filter(|(p, _)| *p == pos);
    let value = records.next()?.1[index]?;
    (records.next().is_none() && value.is_finite()).then_some(value)
}

pub(crate) fn gravity_shear_reason(index: usize) -> &'static str {
    if index == 1 {
        "Qy方向の設計用せん断力に必要な同位置の重力参照内力が不足または非有限です"
    } else {
        "Qz方向の設計用せん断力に必要な同位置の重力参照内力が不足または非有限です"
    }
}

pub(crate) fn column_qd2_reference_issue(
    qd: &SeismicQd,
    pos: f64,
    index: usize,
) -> Option<&'static str> {
    (qd.method != QdMethod::Qd1 && gravity_component(qd, pos, index).is_none())
        .then(|| gravity_shear_reason(index))
}

pub(crate) fn column_design_shear(
    qd: &SeismicQd,
    pos: f64,
    q_signed: Option<f64>,
    index: usize,
    sum_mu: f64,
) -> Result<(f64, QdMethod), &'static str> {
    if qd.method != QdMethod::Qd2 {
        return column_design_shear_with_confirmed_mechanism(qd, pos, q_signed, index, sum_mu);
    }
    let ql = gravity_component(qd, pos, index).ok_or_else(|| gravity_shear_reason(index))?;
    column_qd2(ql, q_signed, qd.n_factor).map(|q| (q, QdMethod::Qd2))
}

pub(super) fn column_design_shear_with_confirmed_mechanism(
    qd: &SeismicQd,
    pos: f64,
    q_signed: Option<f64>,
    index: usize,
    sum_mu: f64,
) -> Result<(f64, QdMethod), &'static str> {
    let qd1 = mechanism_shear(qd, sum_mu)
        .filter(|value| value.is_finite() && *value > 0.0)
        .ok_or("確認済みの候補から有限で正のQD1を算定できません")?;
    if qd.method == QdMethod::Qd1 {
        return Ok((qd1, QdMethod::Qd1));
    }
    let ql = gravity_component(qd, pos, index).ok_or_else(|| gravity_shear_reason(index))?;
    let qd2 = column_qd2(ql, q_signed, qd.n_factor)?;
    Ok(smaller_demand(qd1, qd2))
}

pub(super) fn attached_column_demand(
    ctx: &DesignCtx,
    pos: f64,
    q_signed: Option<f64>,
    index: usize,
    sum_my: Option<f64>,
) -> Result<(f64, QdMethod), &'static str> {
    let qd = ctx
        .seismic_qd
        .as_ref()
        .ok_or("設計用せん断力の条件がありません")?;
    let qd2 = || {
        let ql = gravity_component(qd, pos, index).ok_or_else(|| gravity_shear_reason(index))?;
        if ctx.rc_attached_shear {
            column_qd2(0., q_signed.map(|q| q - ql), qd.n_factor)
        } else {
            column_qd2(ql, q_signed, qd.n_factor)
        }
    };
    if qd.method == QdMethod::Qd2 {
        return Ok((qd2()?, QdMethod::Qd2));
    }
    let span = ctx.rc_attached.span(index - 1, qd.clear_length)?;
    let mut adjusted = qd.clone();
    adjusted.clear_length = span;
    let q1 = mechanism_shear(
        &adjusted,
        sum_my.ok_or("袖壁付き柱の両端降伏曲げを確認できません")?,
    )
    .filter(|q| q.is_finite() && *q > 0.)
    .ok_or("袖壁付き柱のQD1を算定できません")?;
    if qd.method == QdMethod::Qd1 {
        Ok((q1, QdMethod::Qd1))
    } else {
        Ok(smaller_demand(q1, qd2()?))
    }
}

fn smaller_demand(qd1: f64, qd2: f64) -> (f64, QdMethod) {
    if qd1 < qd2 {
        (qd1, QdMethod::Qd1)
    } else if qd2 < qd1 {
        (qd2, QdMethod::Qd2)
    } else {
        (qd1, QdMethod::Min)
    }
}

pub(super) fn qd2_note(qd: Option<&SeismicQd>, methods: [Option<QdMethod>; 2]) -> String {
    match qd {
        Some(qd)
            if qd.n_factor.is_finite() && methods.iter().flatten().any(|m| *m != QdMethod::Qd1) =>
        {
            format!(", QD2割増率 n={:.4}", qd.n_factor)
        }
        _ => String::new(),
    }
}

fn column_qd2(ql: f64, q_signed: Option<f64>, factor: f64) -> Result<f64, &'static str> {
    let q_signed = q_signed.ok_or("QD2に必要な検定位置のせん断力が欠落しています")?;
    if !factor.is_finite() || factor < crate::RcShearAmplification::default().minimum() {
        return Err("QD2用の水平荷重時せん断力の割増係数は有限で1.5以上が必要です");
    }
    let demand = super::beam_short_shear::qd2_signed(q_signed, ql, factor).abs();
    demand
        .is_finite()
        .then_some(demand)
        .ok_or("地震時応力に基づくQD2を有限な値で算定できません")
}

fn mechanism_shear_n(sum_moment_nmm: f64, clear_length_mm: f64, factor: f64) -> f64 {
    factor * sum_moment_nmm / clear_length_mm
}

fn mechanism_shear(qd: &SeismicQd, sum_mu: f64) -> Option<f64> {
    if qd.clear_length.is_finite() && qd.clear_length > 0.0 && sum_mu > 0.0 {
        let n_mech = if qd.n_mechanism > 0.0 {
            qd.n_mechanism
        } else {
            1.0
        };
        Some(mechanism_shear_n(sum_mu, qd.clear_length, n_mech))
    } else {
        None
    }
}

pub(super) fn beam_design_shear(
    qd: &SeismicQd,
    pos: f64,
    q_signed: Option<f64>,
    mechanism_issue: Option<&str>,
    recovered_q0: Option<Result<f64, &StrongSpanIssue>>,
    sum_my_nmm: impl FnOnce() -> Result<f64, String>,
) -> Result<(f64, QdMethod), String> {
    let ql_signed = gravity_component(qd, pos, 1);
    let qd2 = |ql_signed| {
        if !qd.n_factor.is_finite()
            || qd.n_factor < crate::RcShearAmplification::default().minimum()
        {
            return Err("QD2用の水平荷重時せん断力の割増係数は有限で1.5以上が必要です");
        }
        let q_signed = q_signed.ok_or("QD2に必要な検定位置のQyが欠落しています")?;
        let demand_n = super::beam_short_shear::qd2_signed(q_signed, ql_signed, qd.n_factor).abs();
        demand_n
            .is_finite()
            .then_some(demand_n)
            .ok_or("QD2の設計用せん断力が非有限です")
    };
    let ql_signed = ql_signed.ok_or(gravity_shear_reason(1));
    if qd.method == QdMethod::Qd2 {
        return ql_signed
            .and_then(qd2)
            .map(|q| (q, QdMethod::Qd2))
            .map_err(str::to_owned);
    }
    if qd.method == QdMethod::Min
        && mechanism_issue.is_none()
        && qd.n_mechanism == 1.0
        && matches!(
            recovered_q0,
            Some(Err(StrongSpanIssue::ExteriorLoadTransfer))
        )
    {
        let sum_my_nmm = sum_my_nmm()?;
        beam_mechanism_shear(qd, sum_my_nmm)?;
        return ql_signed
            .and_then(qd2)
            .map(|q| (q, QdMethod::Qd2))
            .map_err(|reason| format!("{}。{reason}", StrongSpanIssue::ExteriorLoadTransfer));
    }
    let qd1 = beam_qd1(qd, mechanism_issue, recovered_q0, sum_my_nmm);
    match (qd1, ql_signed) {
        (Ok(qd1), Ok(_)) if qd.method == QdMethod::Qd1 => Ok((qd1, QdMethod::Qd1)),
        (Ok(qd1), Ok(ql)) => {
            let qd2 = qd2(ql)?;
            Ok(smaller_demand(qd1, qd2))
        }
        (Err(qd1_reason), Err(ql_reason)) => Err(format!("{qd1_reason}。{ql_reason}")),
        (Err(reason), Ok(_)) => Err(reason),
        (Ok(_), Err(reason)) => Err(reason.into()),
    }
}

fn beam_qd1(
    qd: &SeismicQd,
    mechanism_issue: Option<&str>,
    recovered_q0: Option<Result<f64, &StrongSpanIssue>>,
    sum_my_nmm: impl FnOnce() -> Result<f64, String>,
) -> Result<f64, String> {
    let q0 = match recovered_q0 {
        Some(q0) => q0.map_err(ToString::to_string),
        None => qd
            .q_simple
            .filter(|q| q.is_finite() && *q >= 0.0)
            .ok_or_else(|| BEAM_Q0_ISSUE.to_string()),
    };
    if let Some(reason) = mechanism_issue {
        return Err(match q0 {
            Ok(_) => reason.into(),
            Err(q0_issue) => format!("{reason}。{q0_issue}"),
        });
    }
    let demand_n = q0? + beam_mechanism_shear(qd, sum_my_nmm()?)?;
    demand_n
        .is_finite()
        .then_some(demand_n)
        .ok_or_else(|| "QD1の設計用せん断力が非有限です".into())
}

fn beam_mechanism_shear(qd: &SeismicQd, sum_my_nmm: f64) -> Result<f64, String> {
    if !qd.clear_length.is_finite() || qd.clear_length <= 0.0 {
        return Err("QD1用の内法長さは有限な正値でなければなりません".into());
    }
    if !qd.n_mechanism.is_finite() || qd.n_mechanism < 1.0 {
        return Err("QD1用のメカニズム側割増係数は有限で1.0以上が必要です".into());
    }
    let q_n = mechanism_shear_n(sum_my_nmm, qd.clear_length, qd.n_mechanism);
    if !q_n.is_finite() || q_n <= 0.0 {
        return Err("QD1の両端降伏曲げによるせん断力は有限な正値が必要です".into());
    }
    Ok(q_n)
}

const BEAM_Q0_ISSUE: &str = "QD1用の部材荷重由来Q0が不足または不正です。FEMのQLでは代替しません";

/// 地震時短期の設計用せん断力 QD [N]。`QD = min(QD1, QD2)`。
/// `ctx.seismic_qd` が None の場合は解析せん断力 `|q_signed|` を返す。
/// `q_index`: 長期内力配列のせん断成分位置（qy=1, qz=2）。
pub(crate) fn legacy_column_design_shear(
    ctx: &DesignCtx,
    pos: f64,
    q_signed: Option<f64>,
    q_index: usize,
    sum_mu: f64,
) -> Option<f64> {
    let Some(qd) = &ctx.seismic_qd else {
        return q_signed.map(f64::abs);
    };
    let qd1 = mechanism_shear(qd, sum_mu);
    if qd.method == QdMethod::Qd1 {
        return qd1;
    }
    let ql = gravity_component(qd, pos, q_index)?;
    let qd2 = column_qd2(ql, q_signed, qd.n_factor).ok()?;
    Some(qd1.map_or(qd2, |qd1| qd.method.resolve(qd1, qd2)))
}
