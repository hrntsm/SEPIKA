use super::GroundMotion;
use sepika_math::solver::SolveError;
use std::borrow::Cow;

/// 入力加速度 [mm/s²] を積分時刻へ線形補間する。入力間隔 \[s\] を整数等分し、両端を含める。
/// 空列・非有限値・不正な刻みを拒否する。等分しない場合は元の列を借用する。
pub fn integration_accel(
    accel: &[f64],
    sample_dt_s: f64,
    dt_s: f64,
) -> Result<Cow<'_, [f64]>, SolveError> {
    if accel.is_empty() {
        return Err(SolveError::InvalidInput("地動加速度が空です。".into()));
    }
    let ratio = sample_dt_s / dt_s;
    let count = ratio.round();
    if dt_s <= 0.0
        || !(1.0..=f64::from(u16::MAX)).contains(&count)
        || (ratio - count).abs() > 4.0 * f64::EPSILON * count
    {
        return Err(SolveError::InvalidInput(
            "積分刻みは正の有限な入力間隔を1～65535等分した値にしてください。".into(),
        ));
    }
    let n = count as usize;
    if let Some(i) = accel.iter().position(|v| !v.is_finite()) {
        let time_s = i as f64 * sample_dt_s;
        return Err(SolveError::InvalidInput(format!(
            "入力時刻 {time_s} s の地動加速度が非有限です。"
        )));
    }
    if n == 1 || accel.len() == 1 {
        return Ok(Cow::Borrowed(accel));
    }
    let mut values = Vec::new();
    let len = (accel.len() - 1)
        .checked_mul(n)
        .and_then(|v| v.checked_add(1));
    if len.is_none_or(|len| values.try_reserve_exact(len).is_err()) {
        return Err(SolveError::InvalidInput(
            "積分点数が多すぎます。分割数を減らしてください。".into(),
        ));
    }
    values.push(accel[0]);
    for pair in accel.windows(2) {
        for i in 1..n {
            let t = i as f64 / count;
            values.push((1.0 - t) * pair[0] + t * pair[1]);
        }
        values.push(pair[1]);
    }
    Ok(Cow::Owned(values))
}

impl GroundMotion {
    pub(super) fn for_integration(&self, dt_s: f64) -> Result<Cow<'_, Self>, SolveError> {
        if self
            .accel_y
            .as_ref()
            .is_some_and(|y| y.len() != self.accel_x.len())
        {
            return Err(SolveError::InvalidInput(
                "X・Y の地動加速度の点数が異なります。".into(),
            ));
        }
        let dt = if dt_s == 0.0 { self.dt } else { dt_s };
        // 補間しない場合は各ステップでの非有限応答の検出と状態復元を維持する。
        if dt == self.dt && dt.is_finite() && dt > 0.0 && !self.accel_x.is_empty() {
            return Ok(Cow::Borrowed(self));
        }
        let x = integration_accel(&self.accel_x, self.dt, dt)?;
        let y = self
            .accel_y
            .as_ref()
            .map(|axis| integration_accel(axis, self.dt, dt))
            .transpose()?;
        Ok(Cow::Owned(Self {
            dt,
            accel_x: x.into_owned(),
            accel_y: y.map(Cow::into_owned),
        }))
    }
}
