pub const GRAVITY_MM_S2: f64 = 9_806.65;

/// コンクリートの種類（単位体積重量表の行。固定荷重の自重算定に用いる）。
/// 軽量1種・2種の許容せん断応力度は普通コンクリートの 0.9 倍（長短期とも）。
/// 許容圧縮応力度は種類によらず普通コンクリートと同じ。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ConcreteClass {
    #[default]
    Normal,
    Lightweight1,
    Lightweight2,
    /// 直接入力されたコンクリート。計算上は普通コンクリートとして扱う。
    UserDefined,
}

/// コンクリート系構造の区分（γC/γRC の列に対応）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ConcreteComposition {
    /// 無筋（気乾単位体積重量 γC）
    Plain,
    /// 鉄筋コンクリート（γRC = γC + 1.0）
    #[default]
    Rc,
}

/// コンクリートの単位体積重量 [kN/m³]。
/// 固定荷重の単位体積重量表（設計基準強度 Fc・種類・構造区分ごと）による。
/// 軽量コンクリートで表の範囲を超える Fc は最上段の値で頭打ちとする。
pub fn concrete_unit_weight_kn_m3(fc: f64, class: ConcreteClass, comp: ConcreteComposition) -> f64 {
    let gamma_c = match class {
        ConcreteClass::Normal | ConcreteClass::UserDefined => {
            if fc <= 36.0 {
                23.0
            } else if fc <= 48.0 {
                23.5
            } else if fc <= 120.0 {
                24.0
            } else {
                24.5
            }
        }
        ConcreteClass::Lightweight1 => {
            if fc <= 27.0 {
                19.0
            } else {
                20.0
            }
        }
        ConcreteClass::Lightweight2 => 17.0,
    };
    match (class, comp) {
        (ConcreteClass::Lightweight1, ConcreteComposition::Rc) if fc > 27.0 => 22.0,
        (_, ConcreteComposition::Plain) => gamma_c,
        (_, ConcreteComposition::Rc) => gamma_c + 1.0,
    }
}

/// 鋼材の設計用単位体積重量 [kN/m³]（固定荷重: γs = 78.5 kN/m³。基準資料による）。
/// DL 荷重・地震用重量の算定に用いる。物理質量密度 [`STEEL_MASS_DENSITY_T_M3`] とは
/// 用途が別であり、質量をこの値から導出してはならない。
pub const STEEL_UNIT_WEIGHT_KN_M3: f64 = 78.5;

/// 鋼材の物理質量密度 [t/m³]（質量行列・動的解析に用いる）。
/// 設計用単位体積重量 [`STEEL_UNIT_WEIGHT_KN_M3`] からは導出しない。
pub const STEEL_MASS_DENSITY_T_M3: f64 = 7.85;

/// 鋼材の物理質量密度 [t/mm³]（内部単位系 N-mm-s）。
/// [`STEEL_MASS_DENSITY_T_M3`] × 1e-9。`Material::density` はこの値を持つ。
pub const STEEL_MASS_DENSITY_TON_MM3: f64 = STEEL_MASS_DENSITY_T_M3 * 1.0e-9;

pub mod to_internal {
    /// 加速度 gal → mm/s²。
    pub fn acceleration_gal(gal: f64) -> f64 {
        gal * 10.0
    }
    /// 面荷重 N/m² → N/mm²。
    pub fn area_load_n_per_m2(n_per_m2: f64) -> f64 {
        n_per_m2 / 1.0e6
    }
    pub fn percent(percent: f64) -> f64 {
        percent / 100.0
    }

    pub fn length_m(m: f64) -> f64 {
        m * 1_000.0
    }
    pub fn force_kn(kn: f64) -> f64 {
        kn * 1_000.0
    }
    /// 並進ばね定数 kN/mm → N/mm。
    pub fn stiffness_kn_per_mm(kn_per_mm: f64) -> f64 {
        kn_per_mm * 1_000.0
    }
    /// 粘性係数 C0 [kN·(s/mm)^α] → [N·(s/mm)^α]。
    pub fn viscous_c0_kn(c0_kn: f64) -> f64 {
        c0_kn * 1_000.0
    }
    pub fn line_load_kn_per_m(v: f64) -> f64 {
        v
    }
    pub fn area_load_kn_per_m2(v: f64) -> f64 {
        v / 1_000.0
    }
    pub fn stress_n_per_mm2(v: f64) -> f64 {
        v
    }
    pub fn mass_density_g_per_cm3(v: f64) -> f64 {
        v * 1.0e-9
    }
    pub fn unit_weight_kn_per_m3(v: f64) -> f64 {
        v * 1.0e-6
    }
    pub fn weight_n_to_mass(w_n: f64) -> f64 {
        w_n / super::GRAVITY_MM_S2
    }
    /// 質量 \[t\] を重量 \[N\] に換算する。
    pub fn mass_to_weight_n(mass_t: f64) -> f64 {
        mass_t * super::GRAVITY_MM_S2
    }

    /// 単位体積重量 [kN/m³] → 質量密度 [ton/mm³]（内部単位系 N-mm-s）。
    /// 例: γRC=24.0 kN/m³ → 2.4473e-9 ton/mm³。
    pub fn mass_density_from_unit_weight_kn_m3(v: f64) -> f64 {
        weight_n_to_mass(unit_weight_kn_per_m3(v))
    }
    /// 質量密度 [ton/mm³] → 単位体積重量 [kN/m³]。
    pub fn unit_weight_kn_m3_from_mass_density(v: f64) -> f64 {
        mass_to_weight_n(v) * 1.0e6
    }
}

/// 内部単位系（N-mm）から表示用の単位への換算と、その単位ラベル。
///
/// **どの量をどの単位で見せるか**は日本の構造設計の慣例で決まっており（力は kN、
/// 断面性能は cm 系、応力度は N/mm² など）、量ごとに異なる。その慣例をここに 1 つ
/// だけ置き、画面ごとに違う単位で同じ量を表示することを防ぐ。
///
/// 値の関数とラベル定数は**分離**している。軸ラベル（`"層せん断力 [kN]"`）だけ
/// 要る場面と、値だけ要る場面の双方があるためである。小数桁は規約化しない
/// （一覧表では `{:.0}`、詳細表示では `{:.2}` のような使い分けが正当なため）。
pub mod to_display {
    /// 力の表示単位ラベル。
    pub const LABEL_FORCE: &str = "kN";
    /// モーメントの表示単位ラベル。
    pub const LABEL_MOMENT: &str = "kN·m";
    /// 長さ（階高・建物高さ・スパン）の表示単位ラベル。
    pub const LABEL_LENGTH: &str = "m";
    /// 断面寸法・鉄筋径・変位の表示単位ラベル（内部単位のまま）。
    pub const LABEL_LENGTH_MM: &str = "mm";
    /// 応力度・材料強度の表示単位ラベル（内部単位のまま）。
    pub const LABEL_STRESS: &str = "N/mm²";
    /// 断面積の表示単位ラベル。
    pub const LABEL_AREA: &str = "cm²";
    /// 断面二次モーメント・ねじり定数の表示単位ラベル。
    pub const LABEL_INERTIA: &str = "cm⁴";
    /// 断面係数の表示単位ラベル。
    pub const LABEL_MODULUS: &str = "cm³";
    /// 断面二次半径の表示単位ラベル。
    pub const LABEL_RADIUS: &str = "cm";
    /// 並進ばね剛性（力／並進変位）の表示単位ラベル。
    pub const LABEL_STIFFNESS: &str = "kN/mm";
    /// 面荷重（床・雑壁）の表示単位ラベル。
    pub const LABEL_AREA_LOAD: &str = "kN/m²";
    /// 単位幅あたりモーメント（スラブ検定など）の表示単位ラベル。
    pub const LABEL_MOMENT_PER_WIDTH: &str = "kN·m/m";
    /// 粘性係数 C0 の表示単位ラベル（マクスウェルダンパー）。
    pub const LABEL_VISCOUS_C0: &str = "kN·(s/mm)^α";

    /// 加速度 mm/s² → gal。
    pub fn acceleration_gal(mm_per_s2: f64) -> f64 {
        mm_per_s2 / 10.0
    }
    /// 回転角 rad → mrad。
    pub fn rotation_mrad(rad: f64) -> f64 {
        rad * 1.0e3
    }
    pub fn percent(ratio: f64) -> f64 {
        ratio * 100.0
    }
    pub fn area_m2(mm2: f64) -> f64 {
        mm2 / 1.0e6
    }
    pub fn area_load_n_per_m2(n_per_mm2: f64) -> f64 {
        n_per_mm2 * 1.0e6
    }
    pub fn volume_m3(mm3: f64) -> f64 {
        mm3 / 1.0e9
    }
    pub fn unit_weight_kn_per_m3(n_per_mm3: f64) -> f64 {
        n_per_mm3 / 1.0e-6
    }
    pub fn mass_density_t_per_m3(t_per_mm3: f64) -> f64 {
        t_per_mm3 / 1.0e-9
    }

    /// 力 N → kN。重量・せん断力・軸力に用いる。
    pub fn force_kn(n: f64) -> f64 {
        n / 1_000.0
    }

    /// モーメント N·mm → kN·m。
    pub fn moment_kn_m(n_mm: f64) -> f64 {
        n_mm / 1.0e6
    }

    /// 長さ mm → m。階高・建物高さ・スパンに用いる。
    pub fn length_m(mm: f64) -> f64 {
        mm / 1_000.0
    }

    /// 並進ばね定数 N/mm → kN/mm。
    pub fn stiffness_kn_per_mm(n_per_mm: f64) -> f64 {
        n_per_mm / 1_000.0
    }

    /// 面荷重 N/mm² → kN/m²。
    pub fn area_load_kn_per_m2(n_per_mm2: f64) -> f64 {
        n_per_mm2 * 1_000.0
    }

    /// 単位幅あたりモーメント N·mm/mm → kN·m/m。
    pub fn moment_kn_m_per_m(n_mm_per_mm: f64) -> f64 {
        n_mm_per_mm / 1_000.0
    }

    /// 粘性係数 C0 N·(s/mm)^α → kN·(s/mm)^α。
    pub fn viscous_c0_kn(c0_n: f64) -> f64 {
        c0_n / 1_000.0
    }

    /// 断面積 mm² → cm²（JIS 形鋼表の慣例）。
    pub fn area_cm2(mm2: f64) -> f64 {
        mm2 / 1.0e2
    }

    /// 断面二次モーメント・ねじり定数 mm⁴ → cm⁴（同上）。
    pub fn inertia_cm4(mm4: f64) -> f64 {
        mm4 / 1.0e4
    }

    /// 断面係数（弾性・塑性）mm³ → cm³（同上）。
    pub fn modulus_cm3(mm3: f64) -> f64 {
        mm3 / 1.0e3
    }

    /// 断面二次半径 mm → cm（同上）。
    pub fn radius_cm(mm: f64) -> f64 {
        mm / 1.0e1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_unit_scales_and_roundtrips() {
        assert_eq!(to_internal::acceleration_gal(-2.5), -25.0);
        assert_eq!(to_display::acceleration_gal(35.0), 3.5);
        assert_eq!(to_display::rotation_mrad(0.002), 2.0);
        assert_eq!(to_display::area_m2(500_000.0), 0.5);
        assert_eq!(to_display::volume_m3(750_000_000.0), 0.75);
        assert_eq!(to_display::percent(0.125), 12.5);
        assert_eq!(to_internal::percent(75.0), 0.75);
        assert_eq!(to_display::area_load_n_per_m2(0.003), 3000.0);
        assert_eq!(to_internal::area_load_n_per_m2(1800.0), 0.0018);
        assert_relative_eq!(to_display::unit_weight_kn_per_m3(24e-6), 24.0);
        assert_relative_eq!(to_display::mass_density_t_per_m3(2.4e-9), 2.4);

        assert_relative_eq!(to_display::force_kn(1000.0), 1.0, max_relative = 1e-12);
        assert_relative_eq!(to_display::length_m(1000.0), 1.0, max_relative = 1e-12);
        assert_relative_eq!(to_display::moment_kn_m(1.0e6), 1.0, max_relative = 1e-12);
        assert_relative_eq!(
            to_internal::area_load_kn_per_m2(2.9),
            0.0029,
            max_relative = 1e-12
        );
        assert_relative_eq!(
            to_internal::mass_density_g_per_cm3(2.4),
            2.4e-9,
            max_relative = 1e-12
        );
        assert_relative_eq!(
            to_internal::weight_n_to_mass(1.0e6),
            101.971_621_297_792_82,
            max_relative = 1e-12
        );
        assert_relative_eq!(
            to_internal::force_kn(to_display::force_kn(1234.5)),
            1234.5,
            max_relative = 1e-12
        );
        assert_relative_eq!(
            to_internal::area_load_kn_per_m2(to_display::area_load_kn_per_m2(0.0029)),
            0.0029,
            max_relative = 1e-12
        );
    }

    #[test]
    fn test_concrete_unit_weight_table() {
        use ConcreteClass::*;
        use ConcreteComposition::*;
        for class in [Normal, UserDefined] {
            assert_eq!(concrete_unit_weight_kn_m3(24.0, class, Plain), 23.0);
            assert_eq!(concrete_unit_weight_kn_m3(24.0, class, Rc), 24.0);
            assert_eq!(concrete_unit_weight_kn_m3(42.0, class, Rc), 24.5);
            assert_eq!(concrete_unit_weight_kn_m3(60.0, class, Rc), 25.0);
            assert_eq!(concrete_unit_weight_kn_m3(100.0, class, Rc), 25.0);
            assert_eq!(concrete_unit_weight_kn_m3(150.0, class, Rc), 25.5);
        }
        assert_eq!(concrete_unit_weight_kn_m3(24.0, Lightweight1, Rc), 20.0);
        assert_eq!(concrete_unit_weight_kn_m3(30.0, Lightweight1, Rc), 22.0);
        assert_eq!(concrete_unit_weight_kn_m3(21.0, Lightweight2, Rc), 18.0);
    }

    #[test]
    fn test_mass_density_from_unit_weight() {
        // γRC=24 kN/m³ → 24e-6 N/mm³ / 9806.65 mm/s² ≈ 2.4473e-9 t/mm³
        let rho = to_internal::mass_density_from_unit_weight_kn_m3(24.0);
        assert!((rho - 2.4473e-9).abs() / rho < 1e-3);
    }

    #[test]
    fn test_steel_design_weight_and_mass_density_are_separate() {
        let design_n_per_mm3 = to_internal::unit_weight_kn_per_m3(STEEL_UNIT_WEIGHT_KN_M3);
        assert_relative_eq!(design_n_per_mm3, 78.5e-6, max_relative = 1e-12);
        assert_relative_eq!(STEEL_MASS_DENSITY_TON_MM3, 7.85e-9, max_relative = 1e-12);
        // 78.5 kN/m³ を質量へ換算すると 7.85 t/m³ にはならない（約 8.005 t/m³）。
        let mass_from_design = design_n_per_mm3 / GRAVITY_MM_S2;
        assert!(
            (mass_from_design - STEEL_MASS_DENSITY_TON_MM3).abs() > 1e-10,
            "設計重量から物理質量を導出してはならない"
        );
        // 物理質量密度を重量へ換算しても 78.5 kN/m³ にはならない（約 76.98 kN/m³）。
        let weight_from_mass = STEEL_MASS_DENSITY_TON_MM3 * GRAVITY_MM_S2;
        assert!(
            (weight_from_mass * 1.0e6 - STEEL_UNIT_WEIGHT_KN_M3).abs() > 1e-3,
            "物理質量を設計重量として使ってはならない"
        );
    }
}
