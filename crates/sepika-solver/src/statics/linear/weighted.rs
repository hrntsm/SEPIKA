use num_rational::BigRational;
use num_traits::{Float, ToPrimitive};
use smallvec::SmallVec;

/// 応答と係数の積和を最後に一度だけ丸める。係数ゼロの応答は参照しない。
pub(super) fn sum(terms: impl Iterator<Item = (f64, f64)> + Clone) -> f64 {
    let mut terms =
        terms.filter(|&(value, factor)| factor != 0.0 && (value != 0.0 || !factor.is_finite()));
    let Some((a, k)) = terms.next() else {
        return 0.0;
    };
    let Some((b, l)) = terms.next() else {
        return a * k;
    };
    let mut terms = terms.peekable();
    if terms.peek().is_none() {
        if k.abs() == 1.0 {
            return b.mul_add(l, a * k);
        }
        if l.abs() == 1.0 {
            return a.mul_add(k, b * l);
        }
    }
    let mut terms = [(a, k), (b, l)].into_iter().chain(terms);
    if let Some(value) = fixed_sum(terms.clone()) {
        return value;
    }
    // 途中の積だけが倍精度の範囲外に出る場合も、相殺後の値は表現できる。
    let exact = terms.try_fold(BigRational::default(), |acc, (value, factor)| {
        Some(acc + BigRational::from_float(value)? * BigRational::from_float(factor)?)
    });
    exact.and_then(|s| s.to_f64()).unwrap_or(f64::NAN)
}

fn fixed_sum(terms: impl Iterator<Item = (f64, f64)>) -> Option<f64> {
    let mut sum = 0_i128;
    let mut exponent = 0;
    for (value, factor) in terms {
        if !value.is_finite() || !factor.is_finite() {
            return None;
        }
        let (a, e, s) = value.integer_decode();
        let (b, f, t) = factor.integer_decode();
        // 仮数の積は最大106ビット。指数をそろえる左シフトは上位桁が欠け得る。
        let product = i128::from(a) * i128::from(b) * i128::from(s * t);
        let zeros = product.trailing_zeros();
        let product = product >> zeros;
        let power = e + f + zeros as i16;
        if sum == 0 {
            exponent = power;
        }
        let common = exponent.min(power);
        let align = |n: i128, diff: i16| n.checked_mul(2_i128.checked_pow(diff as u32)?);
        sum = align(sum, exponent - common)?.checked_add(align(product, power - common)?)?;
        exponent = common;
    }
    // 正規数の2のべき乗でスケールできるときだけ整数の変換で一度丸める。
    (-1022..=1023)
        .contains(&exponent)
        .then(|| sum as f64 * f64::from_bits(((exponent + 1023) as u64) << 52))
}

pub(super) fn components<const N: usize>(
    terms: impl Iterator<Item = ([f64; N], f64)> + Clone,
) -> [f64; N] {
    std::array::from_fn(|i| sum(terms.clone().map(|(row, factor)| (row[i], factor))))
}

pub(super) fn checked<const N: usize>(
    terms: impl Iterator<Item = Result<([f64; N], f64), String>>,
    nonfinite: impl FnOnce() -> String,
) -> Result<[f64; N], String> {
    let rows: SmallVec<[_; 4]> = terms.collect::<Result<_, _>>()?;
    let values = components(rows.iter().copied());
    values
        .iter()
        .all(|v| v.is_finite())
        .then_some(values)
        .ok_or_else(nonfinite)
}
