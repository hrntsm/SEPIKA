//! 計算書の表と図に共通の表示単位と丸め。
use sepika_core::units::to_display;

pub(super) fn fixed(value: f64, places: usize) -> String {
    let text = format!("{value:.places$}");
    if text.starts_with('-') && text[1..].bytes().all(|b| b == b'0' || b == b'.') {
        return text[1..].to_owned();
    }
    text
}

pub(super) fn force(n: f64) -> String {
    fixed(to_display::force_kn(n), 2)
}

pub(super) fn area_load(n_per_mm2: f64) -> String {
    fixed(to_display::area_load_kn_per_m2(n_per_mm2), 3)
}

pub(super) fn moment(nmm: f64) -> String {
    fixed(to_display::moment_kn_m(nmm), 2)
}

pub(super) fn component(index: usize, value: f64) -> String {
    if index < 3 {
        force(value)
    } else {
        moment(value)
    }
}

pub(super) fn forces(values: &[f64; 6]) -> [String; 6] {
    std::array::from_fn(|i| component(i, values[i]))
}

pub(super) fn displacement(values: &[f64; 6]) -> [String; 6] {
    std::array::from_fn(|i| {
        fixed(
            if i < 3 {
                values[i]
            } else {
                to_display::rotation_mrad(values[i])
            },
            3,
        )
    })
}

pub(super) fn drift(rad: f64) -> String {
    if rad == 0.0 {
        return "0".into();
    }
    let denominator = rad.abs().recip();
    if !(1.0..1e9).contains(&denominator) {
        return format!("{rad:.3e}");
    }
    let sign = if rad < 0.0 { "-" } else { "" };
    format!("{sign}1/{denominator:.0}")
}

pub(super) fn position(xi: f64) -> String {
    compact(xi, 4)
}

pub(super) fn ratio(v: f64) -> String {
    let text = compact(v, 4);
    if text == "1" && v != 1.0 {
        return if v > 1.0 { "1超" } else { "1未満" }.into();
    }
    text
}

pub(super) fn compact(v: f64, places: usize) -> String {
    let s = fixed(v, places);
    s.trim_end_matches('0').trim_end_matches('.').to_owned()
}

pub(super) fn vector(values: &[f64], show: fn(f64) -> String) -> String {
    values
        .iter()
        .copied()
        .map(show)
        .collect::<Vec<_>>()
        .join(" / ")
}

pub(super) fn property(v: f64) -> String {
    if v < 0.001 {
        return format!("{v:.4e}");
    }
    let places = (4 - v.log10().floor() as i32).max(0) as usize;
    fixed(v, places)
}

pub(super) fn secondary(target: sepika_design_jp::floor::BeamCheckTarget) -> String {
    use sepika_design_jp::floor::BeamCheckTarget;
    match target {
        BeamCheckTarget::SecondaryBeam { member } => format!("小梁 #{}", member.0),
        BeamCheckTarget::SecondaryPost { member } => format!("間柱 #{}", member.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 層間変形角は符号を保って分母を整数で示しゼロを区別する() {
        assert_eq!(drift(1.0 / 180.0), "1/180");
        assert_eq!(drift(-0.015625), "-1/64");
        assert_eq!(drift(0.00004988111498498224), "1/20048");
        assert_eq!(drift(-0.0), "0");
        assert_eq!(drift(1e-15), "1.000e-15");
    }

    #[test]
    fn 検定比は丸めで境界値と区別できなくなる場合に大小を示す() {
        assert_eq!(ratio(0.99999), "1未満");
        assert_eq!(ratio(1.0), "1");
        assert_eq!(ratio(1.00001), "1超");
        assert_eq!(ratio(1.0004), "1.0004");
    }

    #[test]
    fn 並進と回転を別の単位で表示し丸めたゼロに負号を付けない() {
        assert_eq!(
            forces(&[12345.6, -9876., -0.0001, 12345678., -2100000., 0.]),
            ["12.35", "-9.88", "0.00", "12.35", "-2.10", "0.00"]
        );
        assert_eq!(
            displacement(&[-0.00001, 0.123456, 10., 0.00123456, -0.00000123, -1e-15]),
            ["0.000", "0.123", "10.000", "1.235", "-0.001", "0.000"]
        );
    }
}
