use super::*;
use FrameSectionUse as U;
use SectionShape as S;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    H,
    Box,
    Pipe,
    Flat,
    Round,
    Angle,
    Channel,
    Tee,
    Beam,
    Column,
    Circle,
    Slab,
}
impl Kind {
    pub fn choices(usage: U) -> Vec<Self> {
        use Kind::*;
        let mut list = vec![H, Box, Pipe, Flat, Round, Angle, Channel, Tee];
        match usage {
            U::Girder | U::Beam => list.push(Beam),
            U::Column | U::Post => list.extend([Column, Circle]),
            U::Slab => return vec![Slab],
            U::Wall => return vec![],
            U::Brace => {}
        }
        list
    }
    pub fn label(self) -> &'static str {
        use Kind::*;
        match self {
            H => "H形",
            Box => "角形鋼管",
            Pipe => "円形鋼管",
            Flat => "平鋼",
            Round => "丸鋼",
            Angle => "山形",
            Channel => "溝形",
            Tee => "T形",
            Beam => "RC梁",
            Column => "RC矩形柱",
            Circle => "RC円形柱",
            Slab => "床板",
        }
    }
    pub fn labels(self) -> &'static [&'static str] {
        use Kind::*;
        match self {
            H => &["せい", "幅", "ウェブ厚", "フランジ厚", "フィレット半径"],
            Box => &["せい", "幅", "縦板厚", "横板厚", "角R"],
            Pipe => &["外径", "板厚"],
            Flat => &["幅", "板厚"],
            Round => &["直径"],
            Angle => &["辺長 A", "辺長 B", "板厚"],
            Channel | Tee => &["せい", "幅", "ウェブ厚", "フランジ厚"],
            Beam => &[
                "幅",
                "せい",
                "主筋径",
                "上端筋 各段",
                "下端筋 各段",
                "かぶり",
                "あばら筋径",
                "間隔",
                "脚数",
            ],
            Column => &[
                "幅",
                "せい",
                "主筋径",
                "X 各段片側",
                "Y 各段片側",
                "かぶり",
                "帯筋径",
                "間隔",
                "X 脚数",
                "Y 脚数",
            ],
            Circle => &[
                "直径",
                "主筋径",
                "主筋本数",
                "かぶり",
                "帯筋径",
                "間隔",
                "帯筋形式",
            ],
            Slab => &["板厚"],
        }
    }
    pub fn blank(self) -> Vec<String> {
        let mut fields = vec![String::new(); self.labels().len()];
        if self == Self::Circle {
            fields[6] = HOOPS[0].0.into();
        }
        fields
    }
    pub fn from_shape(shape: &S) -> Result<(Self, Vec<String>)> {
        let nums = |v: &[f64]| v.iter().map(f64::to_string).collect::<Vec<_>>();
        let layers = |v: &[u32]| v.iter().map(u32::to_string).collect::<Vec<_>>().join(",");
        let size = |v: RebarSize| v.to_string().trim_end_matches(" mm").to_owned();
        Ok(match shape {
            S::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                root_r,
            } => {
                let mut v = nums(&[*height, *width, *web_thick, *flange_thick]);
                v.push(root_r.map(|x| x.to_string()).unwrap_or_default());
                (Self::H, v)
            }
            S::SteelBox {
                height,
                width,
                thick,
                horizontal_thick,
                corner_r,
            } => {
                let mut v = nums(&[*height, *width, *thick, *horizontal_thick]);
                v.push(corner_r.map(|x| x.to_string()).unwrap_or_default());
                (Self::Box, v)
            }
            S::SteelPipe { outer_dia, thick } => (Self::Pipe, nums(&[*outer_dia, *thick])),
            S::SteelFlatBar { width, thick } => (Self::Flat, nums(&[*width, *thick])),
            S::SteelRoundBar { dia } => (Self::Round, nums(&[*dia])),
            S::SteelAngle {
                leg_a,
                leg_b,
                thick,
            } => (Self::Angle, nums(&[*leg_a, *leg_b, *thick])),
            S::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            }
            | S::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => (
                if matches!(shape, S::SteelChannel { .. }) {
                    Self::Channel
                } else {
                    Self::Tee
                },
                nums(&[*height, *width, *web_thick, *flange_thick]),
            ),
            S::RcSlab { thickness } => (Self::Slab, nums(&[*thickness])),
            S::RcBeamRect { b, d, rebar: r } => (
                Self::Beam,
                vec![
                    b.to_string(),
                    d.to_string(),
                    size(r.main_dia),
                    layers(&r.top),
                    layers(&r.bottom),
                    r.cover.to_string(),
                    size(r.stirrup.dia),
                    r.stirrup.pitch.to_string(),
                    r.stirrup.legs.to_string(),
                ],
            ),
            S::RcColumnRect { b, d, rebar: r } => (
                Self::Column,
                vec![
                    b.to_string(),
                    d.to_string(),
                    size(r.main_dia),
                    layers(&r.x),
                    layers(&r.y),
                    r.cover.to_string(),
                    size(r.hoop.dia),
                    r.hoop.pitch.to_string(),
                    r.hoop.legs_x.to_string(),
                    r.hoop.legs_y.to_string(),
                ],
            ),
            S::RcColumnCircle { d, rebar: r } => (
                Self::Circle,
                vec![
                    d.to_string(),
                    size(r.main_dia),
                    r.count.to_string(),
                    r.cover.to_string(),
                    size(r.hoop.dia),
                    r.hoop.pitch.to_string(),
                    HOOPS
                        .iter()
                        .find(|(_, k)| *k == r.hoop.kind)
                        .unwrap()
                        .0
                        .into(),
                ],
            ),
            S::RcWall { .. } => bail!("壁は壁入力で設定してください"),
        })
    }
    pub fn parse(self, v: &[String]) -> Result<S> {
        let labels = self.labels();
        ensure!(v.len() == labels.len(), "形状を選択し直してください");
        let value = |i: usize| v[i].trim();
        let mm = |i: usize| {
            value(i)
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite() && *x >= 0.)
                .ok_or_else(|| anyhow!("{} を mm で指定してください", labels[i]))
        };
        let positive = |i| {
            mm(i).and_then(|x| {
                ensure!(x > 0., "{} は正の値です", labels[i]);
                Ok(x)
            })
        };
        let count = |i: usize| {
            value(i)
                .parse::<u32>()
                .ok()
                .filter(|n| *n > 0)
                .ok_or_else(|| anyhow!("{} は正の整数です", labels[i]))
        };
        let bar = |i| -> Result<RebarSize> {
            if let Some(d) = StandardRebar::ALL
                .into_iter()
                .find(|d| d.to_string().eq_ignore_ascii_case(value(i)))
            {
                Ok(RebarSize::Standard(d))
            } else {
                Ok(RebarSize::DiameterMm(positive(i)?))
            }
        };
        let layers = |i: usize| -> Result<Vec<u32>> {
            if value(i).is_empty() {
                return Ok(vec![]);
            }
            value(i)
                .split([',', '、'])
                .map(|n| {
                    n.trim()
                        .parse::<u32>()
                        .ok()
                        .filter(|n| *n > 0)
                        .ok_or_else(|| {
                            anyhow!(
                                "{} は段ごとの本数を 4,2 のように指定してください",
                                labels[i]
                            )
                        })
                })
                .collect()
        };
        // 入力中も全主筋の座標を生成するため、桁の誤入力による大量確保を防ぐ。
        let shape = match self {
            Self::H => S::SteelH {
                height: positive(0)?,
                width: positive(1)?,
                web_thick: positive(2)?,
                flange_thick: positive(3)?,
                root_r: (!value(4).is_empty()).then(|| mm(4)).transpose()?,
            },
            Self::Box => S::SteelBox {
                height: positive(0)?,
                width: positive(1)?,
                thick: positive(2)?,
                horizontal_thick: positive(3)?,
                corner_r: Some(mm(4)?),
            },
            Self::Angle => S::SteelAngle {
                leg_a: positive(0)?,
                leg_b: positive(1)?,
                thick: positive(2)?,
            },
            Self::Tee => S::SteelTee {
                height: positive(0)?,
                width: positive(1)?,
                web_thick: positive(2)?,
                flange_thick: positive(3)?,
            },
            Self::Channel => S::SteelChannel {
                height: positive(0)?,
                width: positive(1)?,
                web_thick: positive(2)?,
                flange_thick: positive(3)?,
            },
            Self::Pipe => S::SteelPipe {
                outer_dia: positive(0)?,
                thick: positive(1)?,
            },
            Self::Flat => S::SteelFlatBar {
                width: positive(0)?,
                thick: positive(1)?,
            },
            Self::Round => S::SteelRoundBar { dia: positive(0)? },
            Self::Slab => S::RcSlab {
                thickness: positive(0)?,
            },
            Self::Beam => S::RcBeamRect {
                b: positive(0)?,
                d: positive(1)?,
                rebar: RcBeamRebar {
                    main_dia: bar(2)?,
                    top: layers(3)?,
                    bottom: layers(4)?,
                    cover: mm(5)?,
                    stirrup: BeamStirrup {
                        dia: bar(6)?,
                        pitch: positive(7)?,
                        legs: count(8)?,
                    },
                },
            },
            Self::Column => S::RcColumnRect {
                b: positive(0)?,
                d: positive(1)?,
                rebar: RcRectColumnRebar {
                    main_dia: bar(2)?,
                    x: layers(3)?,
                    y: layers(4)?,
                    cover: mm(5)?,
                    hoop: RectColumnHoop {
                        dia: bar(6)?,
                        pitch: positive(7)?,
                        legs_x: count(8)?,
                        legs_y: count(9)?,
                    },
                },
            },
            Self::Circle => S::RcColumnCircle {
                d: positive(0)?,
                rebar: RcCircleColumnRebar {
                    main_dia: bar(1)?,
                    count: count(2)?,
                    cover: mm(3)?,
                    hoop: CircleColumnHoop {
                        dia: bar(4)?,
                        pitch: positive(5)?,
                        kind: HOOPS
                            .iter()
                            .find(|(s, _)| *s == value(6))
                            .ok_or_else(|| anyhow!("帯筋形式を選択してください"))?
                            .1,
                    },
                },
            },
        };
        let sum = |a: &[u32], b: &[u32]| a.iter().chain(b).map(|&n| u64::from(n)).sum::<u64>();
        let bars = match &shape {
            S::RcColumnRect { rebar: r, .. } => 2 * sum(&r.x, &r.y),
            S::RcBeamRect { rebar: r, .. } => sum(&r.top, &r.bottom),
            S::RcColumnCircle { rebar: r, .. } => u64::from(r.count),
            _ => 0,
        };
        ensure!(
            bars <= 4096,
            "主筋の入力本数が多すぎます（隅筋の重複を含め4096本まで）"
        );
        shape.validate_rebar()?;
        shape
            .validate_surface_radius()
            .map_err(anyhow::Error::msg)?;
        Ok(shape)
    }
}
pub const HOOPS: [(&str, CircleColumnHoopKind); 3] = [
    ("一重の円形スパイラル筋", CircleColumnHoopKind::SingleSpiral),
    ("溶接閉鎖型", CircleColumnHoopKind::WeldedClosed),
    ("その他・未特定", CircleColumnHoopKind::Other),
];
