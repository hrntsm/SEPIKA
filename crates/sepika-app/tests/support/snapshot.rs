/// 環境による端数差と負のゼロを除き、有効数字 4 桁の指数表記で比較する。
pub fn sig4(v: f64) -> String {
    let v = if v == 0.0 { 0.0 } else { v };
    format!("{v:.3e}")
}
