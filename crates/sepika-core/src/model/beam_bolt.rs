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

/// 断面符号ごとに保存する小梁の接合条件。
pub type SecondaryBeamBoltConnection = SecondaryBoltConnection;

/// 鋼小梁・間柱の接合面内でせん断を伝える高力ボルト群。
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SecondaryBoltConnection {
    pub bolt: HighStrengthBolt,
    pub diameter_mm: u32,
    pub friction_surfaces: u32,
    /// 片端のボルト本数。0は未設定。
    pub count: u32,
    /// 標準外の摩擦面ではボルト種類別の許容値を適用しない。
    #[serde(default)]
    pub nonstandard_friction_surface: bool,
}

impl SecondaryBoltConnection {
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

impl Default for SecondaryBoltConnection {
    fn default() -> Self {
        Self {
            bolt: HighStrengthBolt::F10T,
            diameter_mm: 20,
            friction_surfaces: 1,
            count: 0,
            nonstandard_friction_surface: false,
        }
    }
}
