use super::*;

#[derive(Clone, Copy, PartialEq, Default, Debug)]
pub enum Mode {
    #[default]
    Factor,
    Ground,
    Brace,
    Coating,
    Finish,
    Line,
    Area,
    Point,
}
impl Mode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Factor => "鉄骨重量割増率",
            Self::Ground => "地盤面",
            Self::Brace => "K型ブレース",
            Self::Coating => "耐火被覆",
            Self::Finish => "仕上げ",
            Self::Line => "線重量",
            Self::Area => "面から換算",
            Self::Point => "集中重量",
        }
    }
    pub fn help(self) -> &'static str {
        match self {
            Self::Factor => {
                "倍率で指定。1.05 は 5% 増。鋼材の躯体に適用し、被覆・仕上げ・別途付加分は割増しません。"
            }
            Self::Ground => "地下階がない場合の地盤面標高（mm）。auto で最下構造節点を使用。",
            Self::Brace => "K型ブレースの地震用重量と物理質量の配分先を選びます。",
            Self::Coating => "S柱・S大梁・S小梁の被覆種別と面重量（kN/m²）。",
            Self::Finish => "仕上げ面重量（kN/m²）。周長は断面から自動計算します。",
            Self::Line => "付加線重量（kN/m）。躯体・仕上げに加算します。",
            Self::Area => "面重量（kN/m²）,負担幅または高さ（mm）。例　0.5,2400",
            Self::Point => "下向きの集中重量（kN）。",
        }
    }
}
pub const MODES: [Mode; 8] = [
    Mode::Factor,
    Mode::Ground,
    Mode::Brace,
    Mode::Coating,
    Mode::Finish,
    Mode::Line,
    Mode::Area,
    Mode::Point,
];

fn finite(input: &str) -> Result<f64> {
    let x = input
        .trim()
        .parse::<f64>()
        .map_err(|_| anyhow!("数値を入力してください"))?;
    ensure!(x.is_finite(), "有限な数値を入力してください");
    Ok(x)
}

fn common(cfg: &mut LoadCfg, mode: Mode, rule: KBraceWeightRule, input: &str) -> Result<String> {
    match mode {
        Mode::Ground => {
            cfg.ground_elevation_mm = if input.eq_ignore_ascii_case("auto") {
                None
            } else {
                Some(finite(input)?)
            };
            Ok(cfg.ground_elevation_mm.map_or_else(
                || "地盤面　最下構造節点".to_owned(),
                |z| format!("地盤面標高　{z} mm"),
            ))
        }
        Mode::Brace => {
            cfg.k_brace_rule = rule;
            Ok(format!("K型ブレース　{}", brace_label(rule)))
        }
        Mode::Factor => {
            let factor = finite(input)?;
            ensure!(factor > 0., "鉄骨重量割増率は正の倍率で入力してください");
            cfg.steel_weight_factor = factor;
            Ok(format!("建物共通　鉄骨重量割増率 × {factor}"))
        }
        _ => bail!("適用範囲を選択してください"),
    }
}
pub fn brace_label(rule: KBraceWeightRule) -> &'static str {
    match rule {
        KBraceWeightRule::InternalNodes => "内部節点を含む",
        KBraceWeightRule::BaseNodesOnly => "基準節点のみ",
    }
}
#[derive(Clone, Copy, Default, PartialEq)]
pub enum Range {
    #[default]
    Building,
    Story,
    Kind,
    Mark,
    Member,
    Node,
}

#[derive(Clone, Copy, Default, PartialEq)]
pub enum Operation {
    #[default]
    Assign,
    Save,
    RemoveSpec,
    Remove(usize),
}

#[derive(Default)]
pub struct Form {
    pub mode: Mode,
    pub range: Range,
    pub story: Option<StoryId>,
    pub usage: Option<FrameSectionUse>,
    pub coating: FireproofKind,
    pub brace: KBraceWeightRule,
    pub node: Option<NodeId>,
    pub operation: Operation,
    pub spec: Option<usize>,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Mode(Mode),
    Range(Range),
    Story(StoryId),
    Usage(FrameSectionUse),
    Coating(FireproofKind),
    Brace(KBraceWeightRule),
    Node(NodeId),
    Operation(Operation),
    Spec(usize),
}

pub fn mode(value: WeightValue) -> Mode {
    match value {
        WeightValue::SteelFactor(_) => Mode::Factor,
        WeightValue::Coating { .. } => Mode::Coating,
        WeightValue::Finish { .. } => Mode::Finish,
        WeightValue::Area { .. } => Mode::Area,
        WeightValue::Line { .. } => Mode::Line,
        WeightValue::Point { .. } => Mode::Point,
    }
}
pub fn coating_label(kind: FireproofKind) -> &'static str {
    match kind {
        FireproofKind::Spray => "吹きつけ",
        FireproofKind::Board => "成形版",
        FireproofKind::None => "被覆なし",
    }
}
pub fn value_text(v: WeightValue) -> String {
    match v {
        WeightValue::SteelFactor(f) => format!("× {f}"),
        WeightValue::Coating { kind, area_n_mm2 } => {
            format!("{} {} kN/m²", coating_label(kind), area_n_mm2 * 1e3)
        }
        WeightValue::Finish { area_n_mm2 } => format!("仕上げ {} kN/m²", area_n_mm2 * 1e3),
        WeightValue::Area {
            area_n_mm2,
            width_mm,
        } => format!(
            "{} kN/m² × {width_mm} mm → {} kN/m",
            area_n_mm2 * 1e3,
            v.line_n_mm().unwrap()
        ),
        WeightValue::Line { line_n_mm } => format!("{line_n_mm} kN/m"),
        WeightValue::Point { weight_n } => format!("{} kN", weight_n / 1e3),
    }
}
fn field(v: WeightValue) -> String {
    match v {
        WeightValue::SteelFactor(f) => f.to_string(),
        WeightValue::Coating { area_n_mm2, .. } | WeightValue::Finish { area_n_mm2 } => {
            (area_n_mm2 * 1e3).to_string()
        }
        WeightValue::Area {
            area_n_mm2,
            width_mm,
        } => format!("{},{width_mm}", area_n_mm2 * 1e3),
        WeightValue::Line { line_n_mm } => line_n_mm.to_string(),
        WeightValue::Point { weight_n } => (weight_n / 1e3).to_string(),
    }
}

pub fn describe(model: &Model, scope: &WeightScope) -> String {
    let line = |id: SupportMemberId| match id {
        SupportMemberId::Primary(e) => format!("部材 #{}", e.0),
        SupportMemberId::Secondary(e) => format!("二次部材 #{}", e.0),
    };
    match scope {
        WeightScope::Story(id, u) => format!(
            "{} {}",
            model
                .stories
                .get(id.index())
                .map_or("階不明", |s| s.name.as_str()),
            u.map_or("全種別", FrameSectionUse::label)
        ),
        WeightScope::Kind(u) => format!("全階 {}", u.label()),
        WeightScope::Mark(u, name) => format!("{} {name} 全階", u.label()),
        WeightScope::Member(id) => line(*id),
        WeightScope::Node(n) => format!("節点 N{}", n.0),
    }
}

impl Form {
    pub fn begin(s: &State, extra: bool) -> (Self, String) {
        let cfg = s.project.model().load_cfg.clone().unwrap_or_default();
        let f = Self {
            mode: if extra { Mode::Line } else { Mode::Factor },
            range: if extra {
                Range::Member
            } else {
                Range::Building
            },
            brace: cfg.k_brace_rule,
            ..Default::default()
        };
        let input = f.current(s);
        (f, input)
    }
    pub fn picking(&self) -> bool {
        self.mode == Mode::Point && self.range == Range::Node && self.operation == Operation::Assign
    }
    fn current(&self, s: &State) -> String {
        let model = s.project.model();
        match self.mode {
            Mode::Ground => model
                .load_cfg
                .as_ref()
                .and_then(|c| c.ground_elevation_mm)
                .map_or_else(|| "auto".into(), |v| v.to_string()),
            Mode::Factor if self.range == Range::Building => model
                .load_cfg
                .as_ref()
                .map_or(1., |c| c.steel_weight_factor)
                .to_string(),
            Mode::Factor => self
                .scopes(s)
                .ok()
                .filter(|v| v.len() == 1)
                .and_then(|v| {
                    model
                        .weight_settings
                        .assignments
                        .iter()
                        .find(|a| a.scope == v[0] && mode(a.value) == Mode::Factor)
                        .map(|a| field(a.value))
                })
                .unwrap_or_default(),
            _ => String::new(),
        }
    }
    pub fn pick(&mut self, s: &State, pick: Pick) -> Result<Option<String>> {
        self.operation = Operation::Assign;
        match pick {
            Pick::Mode(m) => {
                self.mode = m;
                self.spec = None;
                self.range = match m {
                    Mode::Factor | Mode::Ground | Mode::Brace => Range::Building,
                    Mode::Point => Range::Node,
                    _ => Range::Member,
                };
            }
            Pick::Range(r) => {
                self.range = r;
                if self.mode != Mode::Factor {
                    return Ok(None);
                }
            }
            Pick::Story(id) => {
                self.story = Some(id);
                if self.mode != Mode::Factor {
                    return Ok(None);
                }
            }
            Pick::Usage(u) => {
                self.usage = Some(u);
                if self.mode != Mode::Factor {
                    return Ok(None);
                }
            }
            Pick::Coating(k) => {
                self.coating = k;
                self.spec = None;
                return Ok((k == FireproofKind::None).then(|| "0".into()));
            }
            Pick::Brace(k) => self.brace = k,
            Pick::Node(n) => {
                self.node = Some(n);
                return Ok(None);
            }
            Pick::Operation(op) => {
                self.operation = op;
                if op == Operation::Save
                    && let Some((key, v)) = self
                        .spec
                        .and_then(|i| s.project.model().weight_settings.specs.iter().nth(i))
                {
                    return Ok(Some(format!("{key} {}", field(*v))));
                }
                return Ok(None);
            }
            Pick::Spec(i) => {
                let v = *s
                    .project
                    .model()
                    .weight_settings
                    .specs
                    .values()
                    .nth(i)
                    .ok_or_else(|| anyhow!("重量仕様を選び直してください"))?;
                self.mode = mode(v);
                self.spec = Some(i);
                if let WeightValue::Coating { kind, .. } = v {
                    self.coating = kind;
                }
                return Ok(Some(String::new()));
            }
        }
        Ok(Some(self.current(s)))
    }
    fn value(&self, input: &str) -> Result<WeightValue> {
        let v = match self.mode {
            Mode::Factor => WeightValue::SteelFactor(finite(input)?),
            Mode::Coating => WeightValue::Coating {
                kind: self.coating,
                area_n_mm2: finite(input)? / 1e3,
            },
            Mode::Finish => WeightValue::Finish {
                area_n_mm2: finite(input)? / 1e3,
            },
            Mode::Line => WeightValue::Line {
                line_n_mm: finite(input)?,
            },
            Mode::Area => {
                let (q, b) = input
                    .split_once([',', '、'])
                    .ok_or_else(|| anyhow!("面重量,負担幅を入力してください"))?;
                WeightValue::Area {
                    area_n_mm2: finite(q)? / 1e3,
                    width_mm: finite(b)?,
                }
            }
            Mode::Point => WeightValue::Point {
                weight_n: finite(input)? * 1e3,
            },
            _ => bail!("項目を指定してください"),
        };
        v.validate().map_err(anyhow::Error::msg)?;
        Ok(v)
    }
    fn scopes(&self, s: &State) -> Result<Vec<WeightScope>> {
        let m = s.project.model();
        let usage = || {
            self.usage
                .ok_or_else(|| anyhow!("部材種別を指定してください"))
        };
        let mut scopes = vec![];
        match self.range {
            Range::Building => bail!("適用範囲を選択してください"),
            Range::Story => scopes.push(WeightScope::Story(
                self.story.ok_or_else(|| anyhow!("階を選択してください"))?,
                if self.mode == Mode::Factor {
                    None
                } else {
                    Some(usage()?)
                },
            )),
            Range::Kind => scopes.push(WeightScope::Kind(usage()?)),
            Range::Node => scopes.push(WeightScope::Node(
                self.node
                    .ok_or_else(|| anyhow!("節点をスナップしてください"))?,
            )),
            Range::Mark | Range::Member => {
                ensure!(
                    !s.selection.is_empty(),
                    "先に図面で対象の部材を選択してください"
                );
                for &i in &s.selection {
                    let target = s.project.members[i]
                        .support
                        .ok_or_else(|| anyhow!("線材を選択してください"))?;
                    let sec = m
                        .weight_section(target)
                        .ok_or_else(|| anyhow!("断面を割り当ててください"))?;
                    let scope = if self.range == Range::Mark {
                        WeightScope::Mark(
                            m.weight_usage(target)
                                .ok_or_else(|| anyhow!("部材種別が未設定です"))?,
                            sec.name.clone(),
                        )
                    } else {
                        WeightScope::Member(target)
                    };
                    if !scopes.contains(&scope) {
                        scopes.push(scope)
                    }
                }
            }
        }
        Ok(scopes)
    }
}

pub fn summary(model: &Model, a: &WeightAssignment) -> String {
    format!(
        "{}　{} {}",
        describe(model, &a.scope),
        a.name,
        value_text(a.value)
    )
}

pub fn edit(s: &State, f: &Form, input: &str) -> Result<Draft> {
    let m = s.project.model();
    let mut d = Draft::default();
    for &i in &s.selection {
        d.select.push(s.project.members[i].key.clone());
    }
    let input = input.trim();
    if f.range == Range::Building && f.operation == Operation::Assign {
        let mut cfg = m.load_cfg.clone().unwrap_or_default();
        d.text = common(&mut cfg, f.mode, f.brace, input)?;
        d.ops.push(Box::new(SetLoadCfg { cfg: Some(cfg) }));
        return Ok(d);
    }
    let mut settings = m.weight_settings.clone();
    let spec = || {
        f.spec
            .and_then(|i| m.weight_settings.specs.iter().nth(i))
            .ok_or_else(|| anyhow!("登録済みの仕様を選択してください"))
    };
    match f.operation {
        Operation::Save => {
            let (key, data) = input
                .split_once(char::is_whitespace)
                .ok_or_else(|| anyhow!("符号と数値を空白で区切ってください"))?;
            let value = f.value(data.trim())?;
            let verb = if settings.specs.insert(key.into(), value).is_some() {
                "上書き"
            } else {
                "登録"
            };
            d.text = format!(
                "{key}　{} を{verb}。割当済みの値は保持します",
                value_text(value)
            );
        }
        Operation::RemoveSpec => {
            let (key, _) = spec()?;
            settings.specs.remove(key);
            d.text = format!("仕様 {key} を削除。割当済みの値は保持します");
        }
        Operation::Remove(i) => {
            ensure!(i < settings.assignments.len(), "割当を選び直してください");
            let old = settings.assignments.remove(i);
            d.text = format!("{} を解除", summary(m, &old));
        }
        Operation::Assign => {
            let (name, value) = if f.spec.is_some() {
                let (name, value) = spec()?;
                ensure!(
                    input.is_empty(),
                    "登録値を使います。直接入力は項目を選び直してください"
                );
                (name.clone(), *value)
            } else {
                let data = input;
                let (data, name) = data
                    .trim()
                    .split_once(char::is_whitespace)
                    .unwrap_or((data.trim(), ""));
                (name.trim().to_owned(), f.value(data)?)
            };
            let scopes = f.scopes(s)?;
            let mut replaced = 0;
            let mut names = vec![];
            for scope in scopes {
                let existing = settings.assignments.iter_mut().find(|a| {
                    a.scope == scope
                        && if value.line_n_mm().is_some() {
                            a.value.line_n_mm().is_some() && a.name == name
                        } else {
                            mode(a.value) == f.mode && (f.mode != Mode::Point || a.name == name)
                        }
                });
                if names.len() < 3 {
                    names.push(describe(m, &scope));
                }
                let a = WeightAssignment {
                    scope,
                    name: name.clone(),
                    value,
                };
                if let Some(old) = existing {
                    *old = a;
                    replaced += 1;
                } else {
                    settings.assignments.push(a);
                }
            }
            let added = settings.assignments.len() - m.weight_settings.assignments.len();
            d.text = format!(
                "{}　{name} {}　追加 {added}・置換 {replaced}",
                names.join("、"),
                value_text(value)
            );
        }
    }
    settings.validate(m).map_err(anyhow::Error::msg)?;
    d.ops.push(Box::new(SetWeightSettings(settings)));
    Ok(d)
}
