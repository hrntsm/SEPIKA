use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum HighStrengthBolt {
    F10T,
    F8TGalvanized,
}

impl HighStrengthBolt {
    pub fn label(self) -> &'static str {
        match self {
            Self::F10T => "F10T",
            Self::F8TGalvanized => "F8T（溶融亜鉛めっき）",
        }
    }
}

/// 同じ断面符号を使用する小梁の各支持端に適用する接合条件。
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SecondaryBeamBoltConnection {
    pub bolt: HighStrengthBolt,
    pub diameter_mm: u32,
    pub friction_surfaces: u32,
    /// 片端のボルト本数。0は未設定。
    pub count: u32,
    /// 標準外の摩擦面ではボルト種類別の許容値を適用しない。
    #[serde(default)]
    pub nonstandard_friction_surface: bool,
    pub concentric_shear_only_confirmed: bool,
}

impl SecondaryBeamBoltConnection {
    pub fn friction_surface_label(&self) -> &'static str {
        if self.nonstandard_friction_surface {
            return "標準外の摩擦面（別途検討）";
        }
        match self.bolt {
            HighStrengthBolt::F10T => "一般の摩擦接合（すべり係数0.45以上）",
            HighStrengthBolt::F8TGalvanized => "溶融亜鉛めっき接合（すべり係数0.4以上）",
        }
    }
}

impl Default for SecondaryBeamBoltConnection {
    fn default() -> Self {
        Self {
            bolt: HighStrengthBolt::F10T,
            diameter_mm: 20,
            friction_surfaces: 1,
            count: 0,
            nonstandard_friction_surface: false,
            concentric_shear_only_confirmed: false,
        }
    }
}
