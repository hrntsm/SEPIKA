//! 断面形状の型定義。

/// Parametric section shape definition.
///
/// Each variant carries the minimal parameters needed to define the geometry.
/// Call `to_section()` to compute the derived section properties (A, Iy, Iz, J, ...)
/// and produce a `sepika_core::Section`.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum SectionShape {
    /// 上下対称のH形断面。
    SteelH {
        height: f64,
        width: f64,
        web_thick: f64,
        flange_thick: f64,
        /// フィレット半径 `[mm]`。未指定は 0（直角）とする。
        root_r: Option<f64>,
    },
    /// Steel rectangular hollow section / box (角形鋼管).
    SteelBox {
        height: f64,
        width: f64,
        /// 左右の縦板厚 `[mm]`。
        thick: f64,
        /// 上下の横板厚 `[mm]`。異厚は明示した鋭角形状のみ。
        horizontal_thick: f64,
        /// 角R `[mm]`。None は未知、Some(0) は明示した直角。
        corner_r: Option<f64>,
    },
    /// Steel L‑angle (山形鋼).
    SteelAngle { leg_a: f64, leg_b: f64, thick: f64 },
    /// Steel C‑channel (溝形鋼).
    SteelChannel {
        height: f64,
        width: f64,
        web_thick: f64,
        flange_thick: f64,
    },
    /// Steel T‑shape (T形鋼).
    SteelTee {
        height: f64,
        width: f64,
        web_thick: f64,
        flange_thick: f64,
    },
    /// Steel round pipe (鋼管).
    SteelPipe { outer_dia: f64, thick: f64 },
    /// Steel flat bar / plate (平鋼・鋼板). 中実矩形。
    ///
    /// `width`: 幅 B `[mm]`（Z 方向）、`thick`: 板厚 t `[mm]`（Y 方向＝せい）。
    /// 部材のせい/幅の向きは局所座標（`ref_vector`）で与える。
    SteelFlatBar { width: f64, thick: f64 },
    /// Steel solid round bar (中実丸鋼).
    ///
    /// `dia`: 直径 D `[mm]`。
    SteelRoundBar { dia: f64 },
    /// RC 梁（実配筋）。`b`: 幅 `[mm]`, `d`: せい `[mm]`。
    RcBeamRect { b: f64, d: f64, rebar: RcBeamRebar },
    /// RC 矩形柱（実配筋）。
    RcColumnRect {
        b: f64,
        d: f64,
        rebar: RcRectColumnRebar,
    },
    /// RC 円形柱（実配筋）。
    RcColumnCircle { d: f64, rebar: RcCircleColumnRebar },
    /// RC壁。壁厚 [mm] と縦・横の配筋。
    RcWall { thickness: f64, bars: WallBars },
    /// RC スラブ（床）。
    ///
    /// `thickness`: 板厚 `[mm]`。
    RcSlab { thickness: f64 },
}

/// 壁の一方向の異形鉄筋。複配筋は同じ配筋を両面に配置する。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallBar {
    pub dia: super::StandardRebar,
    pub pitch_mm: f64,
    pub double: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallBars {
    pub vertical: WallBar,
    pub horizontal: WallBar,
}

impl WallBar {
    pub fn single(dia: super::StandardRebar, pitch_mm: f64) -> Self {
        Self {
            dia,
            pitch_mm,
            double: false,
        }
    }

    /// 実壁厚基準の鉄筋比（小数）。入力不正時は None。
    pub fn ratio(self, thickness_mm: f64) -> Option<f64> {
        let area_mm2 = self.dia.area_mm2() * if self.double { 2. } else { 1. };
        let ratio = area_mm2 / (self.pitch_mm * thickness_mm);
        (self.pitch_mm > self.dia.nominal_diameter_mm() && ratio > 0. && ratio < 1.)
            .then_some(ratio)
    }
}

impl WallBars {
    /// 縦筋と横筋を同じ配筋にする。
    pub fn both(bar: WallBar) -> Self {
        Self {
            vertical: bar,
            horizontal: bar,
        }
    }

    /// 実壁厚基準の縦筋比・横筋比。無効な方向を他方から推定しない。
    pub fn ratios(self, thickness_mm: f64) -> [Option<f64>; 2] {
        [self.vertical, self.horizontal].map(|bar| bar.ratio(thickness_mm))
    }

    pub fn minimum_ratio(self, thickness_mm: f64) -> Option<f64> {
        let [v, h] = self.ratios(thickness_mm);
        Some(v?.min(h?))
    }
}

impl SectionShape {
    pub fn rc_wall(thickness: f64, bars: WallBars) -> Self {
        Self::RcWall { thickness, bars }
    }

    pub fn wall_ratios(&self) -> Option<[Option<f64>; 2]> {
        let Self::RcWall { thickness, bars } = self else {
            return None;
        };
        Some(bars.ratios(*thickness))
    }

    pub fn validate_wall_bars(&self) -> Result<(), String> {
        if let Self::RcWall { thickness, bars } = self {
            if !thickness.is_finite() || *thickness <= 0. {
                return Err("壁厚を正の有限値で指定してください".into());
            }
            for (name, ratio) in ["縦筋", "横筋"].into_iter().zip(bars.ratios(*thickness)) {
                if ratio.is_none() {
                    return Err(format!("{name}の間隔は公称直径を超える有限値 [mm] とし、鉄筋比が0超1未満になるよう指定してください"));
                }
            }
        }
        Ok(())
    }

    /// RC梁柱の主筋とせん断補強筋の順に返す。対象外の形状は `None`。
    pub fn rebar_sizes(&self) -> Option<(super::RebarSize, super::RebarSize)> {
        match self {
            Self::RcBeamRect { rebar, .. } => Some((rebar.main_dia, rebar.stirrup.dia)),
            Self::RcColumnRect { rebar, .. } => Some((rebar.main_dia, rebar.hoop.dia)),
            Self::RcColumnCircle { rebar, .. } => Some((rebar.main_dia, rebar.hoop.dia)),
            _ => None,
        }
    }

    /// RC鉄筋に対象外の丸鋼材種が指定されていれば理由を返す。
    pub fn validate_rebar_size_materials(
        &self,
        main: Option<&crate::model::Material>,
        shear: Option<&crate::model::Material>,
    ) -> Result<(), String> {
        if self.is_concrete_like() {
            let sizes = self.rebar_sizes();
            for (role, size, material) in [
                ("主筋", sizes.map(|(main, _)| main), main),
                ("せん断補強筋", sizes.map(|(_, shear)| shear), shear),
            ] {
                if let Some(material) =
                    material.filter(|m| crate::material_grade::is_round_rebar(&m.name))
                {
                    let size = size.map(|size| format!(" {size}")).unwrap_or_default();
                    return Err(format!(
                        "{role}{size} の丸鋼材種 {} はRC鉄筋の対象外です。",
                        material.name
                    ));
                }
            }
        }
        Ok(())
    }

    /// 梁の実配筋を持つ形状はその参照を返す。
    pub fn beam_rebar(&self) -> Option<&RcBeamRebar> {
        match self {
            SectionShape::RcBeamRect { rebar, .. } => Some(rebar),
            _ => None,
        }
    }

    /// 矩形柱の実配筋を持つ形状はその参照を返す。
    pub fn rect_column_rebar(&self) -> Option<&RcRectColumnRebar> {
        match self {
            SectionShape::RcColumnRect { rebar, .. } => Some(rebar),
            _ => None,
        }
    }

    /// 円形柱の実配筋を持つ形状はその参照を返す。
    pub fn circle_column_rebar(&self) -> Option<&RcCircleColumnRebar> {
        match self {
            SectionShape::RcColumnCircle { rebar, .. } => Some(rebar),
            _ => None,
        }
    }

    /// 実配筋型（`RcBeamRect`・`RcColumnRect`・`RcColumnCircle`）の幾何検証。実鉄筋座標を生成できない場合は
    /// [`crate::error::RebarGeometryError`] を返す。実配筋を持たない形状は `Ok(())`。
    pub fn validate_rebar(&self) -> Result<(), crate::error::RebarGeometryError> {
        match self {
            SectionShape::RcBeamRect { b, d, rebar } => rebar.validate(*b, *d),
            SectionShape::RcColumnRect { b, d, rebar } => rebar.validate(*b, *d),
            SectionShape::RcColumnCircle { d, rebar } => rebar.validate(*d),
            _ => Ok(()),
        }
    }

    /// 主材料に鋼材を用いる鋼断面形状か。
    pub fn is_steel(&self) -> bool {
        match self {
            Self::SteelH { .. }
            | Self::SteelBox { .. }
            | Self::SteelAngle { .. }
            | Self::SteelChannel { .. }
            | Self::SteelTee { .. }
            | Self::SteelPipe { .. }
            | Self::SteelFlatBar { .. }
            | Self::SteelRoundBar { .. } => true,
            Self::RcBeamRect { .. }
            | Self::RcColumnRect { .. }
            | Self::RcColumnCircle { .. }
            | Self::RcWall { .. }
            | Self::RcSlab { .. } => false,
        }
    }

    /// コンクリート系（RC）の断面形状か。
    pub fn is_concrete_like(&self) -> bool {
        matches!(
            self,
            SectionShape::RcBeamRect { .. }
                | SectionShape::RcColumnRect { .. }
                | SectionShape::RcColumnCircle { .. }
                | SectionShape::RcWall { .. }
                | SectionShape::RcSlab { .. }
        )
    }
}

/// 円断面の径 \[mm\] から断面積 `[mm²]`。
pub fn one_bar_area(dia: f64) -> f64 {
    let r = dia / 2.0;
    std::f64::consts::PI * r * r
}

/// RC 梁の実配筋。
///
/// `main_dia`: 主筋の標準呼び名または正の有限な数値径 `[mm]`（全段共通）。`top`/`bottom`: 上端筋・下端筋の
/// かぶり側から内側へ数えた段別本数。`cover`: かぶり `[mm]`。`stirrup`: あばら筋。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcBeamRebar {
    pub main_dia: super::RebarSize,
    pub top: Vec<u32>,
    pub bottom: Vec<u32>,
    pub cover: f64,
    pub stirrup: BeamStirrup,
}

impl RcBeamRebar {
    /// 上端筋・下端筋とも未入力（段が空）か。
    pub fn is_unset(&self) -> bool {
        self.top.is_empty() && self.bottom.is_empty()
    }
}

/// RC 矩形柱の実配筋。
///
/// `main_dia`: 主筋の標準呼び名または正の有限な数値径 `[mm]`（全段共通）。`x`/`y`: X 方向・Y 方向の段別本数。
/// 各段は断面中心対称な 2 本の配筋線を 1 段とし、本数は片側 1 線あたり。
/// `cover`: かぶり `[mm]`。`hoop`: 帯筋。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcRectColumnRebar {
    pub main_dia: super::RebarSize,
    pub x: Vec<u32>,
    pub y: Vec<u32>,
    pub cover: f64,
    pub hoop: RectColumnHoop,
}

impl RcRectColumnRebar {
    /// X 方向・Y 方向とも未入力（段が空）か。
    pub fn is_unset(&self) -> bool {
        self.x.is_empty() && self.y.is_empty()
    }
}

/// RC 円形柱の実配筋。
///
/// `main_dia`: 主筋の標準呼び名または正の有限な数値径 `[mm]`。`count`: 主筋総本数（円周上へ等間隔配置）。
/// `cover`: かぶり `[mm]`。`hoop`: 帯筋。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcCircleColumnRebar {
    pub main_dia: super::RebarSize,
    pub count: u32,
    pub cover: f64,
    pub hoop: CircleColumnHoop,
}

impl RcCircleColumnRebar {
    /// 主筋総本数が未入力（0）か。
    pub fn is_unset(&self) -> bool {
        self.count == 0
    }
}

/// RC 梁のあばら筋。
///
/// `dia`: 標準呼び名または数値径 `[mm]`。`pitch`: 間隔 `[mm]`。`legs`: 脚数。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamStirrup {
    pub dia: super::RebarSize,
    pub pitch: f64,
    pub legs: u32,
}

/// RC 矩形柱の帯筋。
///
/// `dia`: 標準呼び名または数値径 `[mm]`。`pitch`: 間隔 `[mm]`。`legs_x`/`legs_y`: X 方向・Y 方向の脚数。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RectColumnHoop {
    pub dia: super::RebarSize,
    pub pitch: f64,
    pub legs_x: u32,
    pub legs_y: u32,
}

/// RC円形柱の帯筋形式。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CircleColumnHoopKind {
    /// 一重の円形スパイラル筋。
    SingleSpiral,
    /// 溶接によって閉じた円形帯筋。
    WeldedClosed,
    /// 独立したフック付き円形帯筋など、他の形式または未特定。
    #[default]
    Other,
}

/// RC 円形柱の帯筋。
///
/// `dia`: 標準呼び名または数値径 `[mm]`。`pitch`: 間隔 `[mm]`。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CircleColumnHoop {
    pub dia: super::RebarSize,
    pub pitch: f64,
    #[serde(default)]
    pub kind: CircleColumnHoopKind,
}

/// 主筋 1 本の断面内座標。
///
/// `x`: 幅 b 方向 `[mm]`、`y`: せい d 方向 `[mm]`。断面中心を原点とする。
/// 段別配筋から都度生成する派生値であり、モデルへは保存しない。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RebarPoint {
    pub x: f64,
    pub y: f64,
}

impl SectionShape {
    /// 角形鋼管の（左右縦板厚、上下横板厚）`[mm]`。他形状は `None`。
    pub fn box_thicknesses(&self) -> Option<(f64, f64)> {
        match *self {
            Self::SteelBox {
                thick,
                horizontal_thick,
                ..
            } => Some((thick, horizontal_thick)),
            _ => None,
        }
    }

    pub fn has_unequal_box_thickness(&self) -> bool {
        self.box_thicknesses().is_some_and(|(t1, t2)| t1 != t2)
    }
}
