use super::*;
use sepika_app::units::to_display::area_load_kn_per_m2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Floor,
    Member,
    Nodal,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Self::Floor => "床荷重",
            Self::Member => "部材荷重",
            Self::Nodal => "節点荷重",
        }
    }
    pub fn help(self) -> &'static str {
        match self {
            Self::Floor => {
                "選択した床板全面に適用します。面荷重は kN/m²。床板の自重は別途自動算定します。"
            }
            Self::Member => {
                "位置は i1200・j500（mm）、1/3・25%、@X2（通り）、N3（節点）、#8（交差部材）。末尾に空白と荷重名を付けられます。"
            }
            Self::Nodal => {
                "図面で節点をスナップ。全体座標系の Fx,Fy,Fz（kN）,Mx,My,Mz（kN·m）の順で入力します。末尾に空白と荷重名を付けられます。"
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Default)]
pub enum Shape {
    #[default]
    Point,
    Uniform,
    Distributed,
}

#[derive(Clone, Copy, Default, PartialEq)]
pub enum FloorMode {
    #[default]
    Finish,
    Extra,
    Usage,
    Save,
    Apply(usize),
    Level(StoryId),
    FinishOnly(usize),
    Remove(usize),
}

#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Case(usize),
    Node(NodeId),
    Row(Option<usize>),
    Delete,
    Direction(usize),
    Shape(Shape),
    Floor(FloorMode),
    Datum(SlabDatum),
    Usage(Option<SlabUsage>),
}

#[derive(Default)]
pub struct Form {
    pub case: usize,
    pub node: Option<NodeId>,
    pub shape: Shape,
    pub direction: usize,
    pub row: Option<usize>,
    pub delete: bool,
    pub floor: FloorMode,
    pub datum: SlabDatum,
    pub usage: Option<SlabUsage>,
}

pub const DIRECTIONS: [(&str, [f64; 3]); 4] = [
    ("下向き", [0., 0., -1.]),
    ("+X", [1., 0., 0.]),
    ("+Y", [0., 1., 0.]),
    ("+Z", [0., 0., 1.]),
];

pub fn available(c: &LoadCase) -> bool {
    standard_seismic_case_axis(&c.name).is_none()
        && !matches!(c.kind, LoadCaseKind::Snow | LoadCaseKind::Wind)
}

pub fn primary(s: &State) -> Result<&ElementData> {
    ensure!(
        s.selection.len() == 1,
        "柱・大梁・ブレースを1本選択してください"
    );
    let i = *s.selection.first().unwrap();
    s.project.members[i]
        .element
        .and_then(|j| s.project.model().elements.get(j))
        .filter(|e| e.is_member_load_target())
        .ok_or_else(|| anyhow!("柱・大梁・ブレースを選択してください"))
}

fn floors(s: &State) -> Result<Vec<&Slab>> {
    ensure!(!s.selection.is_empty(), "床板を選択してください");
    s.selection
        .iter()
        .map(|&i| {
            s.project.members[i]
                .slab
                .and_then(|id| s.project.model().slab(id))
                .ok_or_else(|| anyhow!("通常の床板だけを選択してください"))
        })
        .collect()
}

fn position(raw: &str) -> Result<LoadPosition> {
    use LoadPosition::*;
    Ok(if let Some(x) = raw.strip_prefix('@') {
        Axis(x.to_string())
    } else if let Some(x) = raw.strip_prefix('#') {
        Member(ElemId(x.parse()?))
    } else if let Some(x) = raw.strip_prefix(['N', 'n']) {
        Node(NodeId(x.parse()?))
    } else if let Some(x) = raw.strip_prefix(['j', 'J']) {
        FromJ(x.parse()?)
    } else if let Some(x) = raw.strip_suffix('%') {
        Ratio(x.parse::<f64>()? / 100.)
    } else if let Some((a, b)) = raw.split_once('/') {
        let divisor = b.parse::<f64>()?;
        ensure!(
            divisor.is_finite() && divisor > 0.,
            "比率の分母は正の有限値で入力してください"
        );
        Ratio(a.parse::<f64>()? / divisor)
    } else {
        FromI(raw.trim_start_matches(['i', 'I']).parse()?)
    })
}
fn label(p: &LoadPosition) -> String {
    match p {
        LoadPosition::Axis(x) => format!("@{x}"),
        LoadPosition::Node(x) => format!("N{}", x.0),
        LoadPosition::Member(x) => format!("#{}", x.0),
        LoadPosition::FromI(x) => format!("i{x}"),
        LoadPosition::FromJ(x) => format!("j{x}"),
        LoadPosition::Ratio(x) => {
            let pct = x * 100.;
            if pct / 100. == *x {
                format!("{pct}%")
            } else {
                format!("{x}/1")
            }
        }
    }
}
fn list(values: impl IntoIterator<Item = f64>) -> String {
    values
        .into_iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join(",")
}
pub fn node_text(l: &NodalLoad) -> String {
    let factors = [1e3, 1e3, 1e3, 1e6, 1e6, 1e6];
    format!(
        "{} {}",
        list(l.values.into_iter().zip(factors).map(|(v, k)| v / k)),
        l.name
    )
    .trim_end()
    .into()
}
pub fn member_text(l: &MemberLoad) -> (Shape, String) {
    let mut pos = l.extent.positions();
    let mut at = |x| pos.next().map(label).unwrap_or_else(|| format!("i{x}"));
    let (shape, text) = match l.kind {
        MemberLoadKind::Point { a, p } => (Shape::Point, format!("{},{}", at(a), p / 1e3)),
        MemberLoadKind::Distributed { w1, .. }
            if l.extent == MemberLoadExtent::FullLengthUniform =>
        {
            (Shape::Uniform, w1.to_string())
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            (Shape::Distributed, format!("{},{},{w1},{w2}", at(a), at(b)))
        }
    };
    (shape, format!("{text} {}", l.name).trim_end().into())
}

impl Form {
    pub fn begin(s: &State, k: Kind) -> Result<(Self, String)> {
        let mut f = Self::default();
        if k == Kind::Floor {
            let input = f
                .pick(s, k, Pick::Floor(FloorMode::Finish))?
                .unwrap_or_default();
            return Ok((f, input));
        }
        if k == Kind::Member {
            primary(s)?;
        }
        let cases = &s.project.model().load_cases;
        f.case = cases
            .iter()
            .position(|c| available(c) && c.kind == LoadCaseKind::Dead)
            .or_else(|| cases.iter().position(available))
            .ok_or_else(|| anyhow!("入力可能な荷重ケースがありません"))?;
        Ok((f, String::new()))
    }

    pub fn pick(&mut self, s: &State, k: Kind, p: Pick) -> Result<Option<String>> {
        let model = s.project.model();
        self.delete = false;
        match p {
            Pick::Case(i) => self.case = i,
            Pick::Node(id) => self.node = Some(id),
            Pick::Row(None) => {}
            Pick::Delete => {
                ensure!(self.row.is_some(), "削除する荷重を選択してください");
                self.delete = true;
                return Ok(None);
            }
            Pick::Row(Some(i)) => {
                let c = &model.load_cases[self.case];
                let text = if k == Kind::Member {
                    let l = &c.member[i];
                    self.direction = DIRECTIONS.len();
                    let (shape, text) = member_text(l);
                    self.shape = shape;
                    text
                } else {
                    node_text(&c.nodal[i])
                };
                self.row = Some(i);
                return Ok(Some(text));
            }
            Pick::Shape(shape) => {
                self.shape = shape;
                return Ok(Some(String::new()));
            }
            Pick::Direction(i) => {
                self.direction = i;
                return Ok(None);
            }
            Pick::Datum(datum) => {
                self.datum = datum;
                return Ok(None);
            }
            Pick::Floor(mode) => {
                self.floor = mode;
                let plates = floors(s)?;
                let first = &plates[0].plate;
                self.usage = first.usage;
                self.datum = first.datum;
                return Ok(Some(match mode {
                    FloorMode::Finish | FloorMode::Extra if plates.len() == 1 => {
                        breakdown(first, mode == FloorMode::Extra)
                    }
                    FloorMode::Level(_) if plates.len() == 1 => plates[0]
                        .vertical_eccentricity_mm
                        .map_or_else(String::new, |mm| mm.to_string()),
                    FloorMode::Usage => usage_text(first.usage),
                    _ => String::new(),
                }));
            }
            Pick::Usage(u) => {
                self.usage = u;
                return Ok(Some(usage_text(u)));
            }
        }
        self.row = None;
        self.direction = 0;
        Ok(Some(String::new()))
    }
}

fn numbers<const N: usize>(raw: &str) -> Result<[f64; N]> {
    let values = raw
        .split([',', '、'])
        .map(|v| v.trim().parse::<f64>())
        .collect::<Result<Vec<_>, _>>()?;
    ensure!(
        values.len() == N && values.iter().all(|v| v.is_finite()),
        "有限な数値を {N} 個、カンマ区切りで入力してください"
    );
    Ok(std::array::from_fn(|i| values[i]))
}
fn loading(shape: Shape, input: &str) -> Result<MemberLoading> {
    let fields = input.split([',', '、']).map(str::trim).collect::<Vec<_>>();
    let (start, end, kind) = match (shape, fields.as_slice()) {
        (Shape::Point, [x, p]) => (
            position(x)?,
            None,
            MemberLoadKind::Point {
                a: 0.,
                p: p.parse::<f64>()? * 1e3,
            },
        ),
        (Shape::Distributed, [x, y, p, q]) => (
            position(x)?,
            Some(position(y)?),
            MemberLoadKind::Distributed {
                a: 0.,
                b: 0.,
                w1: p.parse()?,
                w2: q.parse()?,
            },
        ),
        (Shape::Uniform, [w]) => {
            return Ok(MemberLoading::FullLengthUniform {
                w_n_per_mm: w.parse()?,
            });
        }
        _ => bail!("位置と荷重を入力例の順にカンマで区切ってください"),
    };
    Ok(MemberLoading::Following { start, end, kind })
}

pub fn edit(s: &State, k: Kind, f: &Form, input: &str) -> Result<Draft> {
    let mut draft = Draft::default();
    for &i in &s.selection {
        draft.select.push(s.project.members[i].key.clone());
    }
    if k == Kind::Floor {
        floor_edit(s, f, input.trim(), &mut draft)?;
        return Ok(draft);
    }
    let model = s.project.model();
    let c = model
        .load_cases
        .get(f.case)
        .filter(|c| available(c))
        .ok_or_else(|| anyhow!("入力できない荷重ケースです"))?;
    let lc = c.id;
    let raw = input.trim();
    let (fields, name) = raw.split_once(char::is_whitespace).unwrap_or((raw, ""));
    let mut target = LoadEditTarget::New;
    let (entry, where_) = if k == Kind::Nodal {
        let node = f
            .node
            .ok_or_else(|| anyhow!("図面で節点を指定してください"))?;
        if let Some(index) = f.row {
            let snapshot = c
                .nodal
                .get(index)
                .filter(|l| !l.source.is_auto() && l.node == node)
                .ok_or_else(|| anyhow!("節点荷重を選び直してください"))?
                .clone();
            if f.delete {
                draft.ops.push(Box::new(DeleteNodalLoad { lc, index }));
                draft.text = format!("{} N{}　{} を削除", c.name, node.0, node_text(&snapshot));
                return Ok(draft);
            }
            target = LoadEditTarget::ExistingNodal { index, snapshot };
        }
        let [x, y, z, mx, my, mz] = numbers(fields)?;
        let values = [x * 1e3, y * 1e3, z * 1e3, mx * 1e6, my * 1e6, mz * 1e6];
        ensure!(values.iter().all(|v| v.is_finite()), "節点荷重が範囲外です");
        (
            ManualLoadInput::Nodal { node, values },
            format!("N{}　力 [kN]・モーメント [kN·m]", node.0),
        )
    } else {
        let e = primary(s)?;
        let elem = e.id;
        if let Some(index) = f.row {
            let snapshot = c
                .member
                .get(index)
                .filter(|l| !l.source.is_auto() && l.elem == elem)
                .ok_or_else(|| anyhow!("部材荷重を選び直してください"))?
                .clone();
            if f.delete {
                draft.ops.push(Box::new(DeleteMemberLoad { lc, index }));
                draft.text = format!(
                    "{} #{}　{} を削除",
                    c.name,
                    elem.0,
                    member_text(&snapshot).1
                );
                return Ok(draft);
            }
            target = LoadEditTarget::ExistingMember { index, snapshot };
        }
        let direction = if f.direction == DIRECTIONS.len() {
            MemberLoadDirection::Saved
        } else if e.kind == ElementKind::Brace {
            MemberLoadDirection::AlongAxis
        } else {
            MemberLoadDirection::Global(DIRECTIONS[f.direction].1)
        };
        let loading = loading(f.shape, fields)?;
        let len_mm = model.member_length(e);
        let (start, end, unit) = match &loading {
            MemberLoading::Following { start, end, .. } => (
                model
                    .load_position_mm(elem, start)
                    .map_err(anyhow::Error::msg)?,
                end.as_ref()
                    .map(|p| model.load_position_mm(elem, p))
                    .transpose()
                    .map_err(anyhow::Error::msg)?,
                if end.is_none() { "kN" } else { "kN/m" },
            ),
            _ => (0., Some(len_mm), "kN/m"),
        };
        ensure!(
            end.is_none_or(|b| b > start),
            "終点は始点より j 端側を指定してください"
        );
        let [a, b] = model
            .member_load_ends_mm(elem)
            .map_err(anyhow::Error::msg)?;
        let at = |x: f64| std::array::from_fn(|i| a[i] + (b[i] - a[i]) * x / len_mm);
        let mut line = vec![at(start)];
        let span = if let Some(x) = end {
            line.push(at(x));
            format!("〜{x:.1}")
        } else {
            String::new()
        };
        draft.lines.push(line);
        (
            ManualLoadInput::Member {
                elem,
                direction,
                loading,
            },
            format!("#{}　i + {start:.1}{span} mm　[{unit}]", elem.0),
        )
    };
    draft.text = format!(
        "{}　{}　{where_}　{raw}",
        c.name,
        if f.row.is_some() { "変更" } else { "追加" }
    );
    draft.ops.push(Box::new(EditManualLoad {
        lc,
        target,
        name: name.into(),
        input: entry,
    }));
    Ok(draft)
}
use SlabUsage::*;
pub const USES: &[(&str, SlabUsage)] = &[
    ("住宅等", Residential),
    ("事務室", Office),
    ("研究室", ResearchRoom),
    ("教室", Classroom),
    ("売場", Store),
    ("固定席", AssemblyFixed),
    ("集会室等", AssemblyOther),
    ("廊下等", Corridor),
    ("登記書庫", RegistryArchive),
    ("一般書庫", GeneralArchive),
    ("移動書架", MobileArchive),
    ("化学実験室", LabChemistry),
    ("物理実験室", LabPhysics),
    ("電算室", ComputerRoom),
    ("機械室", MachineRoom),
    ("体育館", Gymnasium),
    ("車庫", Garage),
    ("屋上広場", RoofResidential),
    ("学校等屋上", RoofStore),
    ("不使用屋上", RoofUnused),
    ("鉄骨体育館屋上", RoofSteelGym),
];

fn live_loads_n_per_mm2(u: SlabUsage) -> [f64; 4] {
    [
        LoadPurpose::Floor,
        LoadPurpose::Beam,
        LoadPurpose::Frame,
        LoadPurpose::Seismic,
    ]
    .map(|p| u.live_load(p))
}

fn usage_text(usage: Option<SlabUsage>) -> String {
    usage.map_or_else(String::new, |u| {
        list(live_loads_n_per_mm2(u).map(area_load_kn_per_m2))
    })
}

pub fn area_load_label(n_per_mm2: f64) -> String {
    let value = area_load_kn_per_m2(n_per_mm2);
    if value == 0. {
        return "0".into();
    }
    let rounded = (value * 1e6).round() / 1e6;
    // 任意指定の有効な桁は残し、単位換算で生じた末尾の誤差だけを省く。
    if (value - rounded).abs() <= value.abs() * f64::EPSILON {
        rounded.to_string()
    } else {
        value.to_string()
    }
}
pub fn datum_label(datum: SlabDatum) -> String {
    match datum {
        SlabDatum::Fl => "FL".into(),
        SlabDatum::Sl => "SL".into(),
        SlabDatum::Beam(s) => format!("{} 上端", super::floors::label(s)),
    }
}

pub fn usage_label(u: Option<SlabUsage>) -> String {
    let Some(usage) = u else {
        return "積載なし".into();
    };
    format!(
        "{}　{}",
        USES.iter()
            .find(|(_, v)| Some(*v) == u)
            .map_or("任意", |(n, _)| *n),
        live_loads_n_per_mm2(usage).map(area_load_label).join(",")
    )
}

const EXTRA: &str = "追加・";
fn extra(l: &AreaLoad) -> bool {
    l.kind.starts_with(EXTRA)
}
fn breakdown(p: &SlabPlate, additional: bool) -> String {
    p.loads
        .iter()
        .filter(|l| extra(l) == additional)
        .map(|l| {
            format!(
                "{}={}",
                l.kind.strip_prefix(EXTRA).unwrap_or(&l.kind),
                l.value * 1e3
            )
        })
        .collect::<Vec<_>>()
        .join(" ")
}
fn parse_loads(input: &str, additional: bool) -> Result<Vec<AreaLoad>> {
    if input == "clear" {
        return Ok(vec![]);
    }
    ensure!(
        !input.is_empty(),
        "入力欄に 内訳名=値 を入力。全解除は clear"
    );
    input
        .split_whitespace()
        .map(|item| {
            let (key, value) = item
                .split_once('=')
                .ok_or_else(|| anyhow!("内訳は 名称=値 の形式です"))?;
            let value = value.parse::<f64>()? / 1e3;
            ensure!(
                !key.is_empty() && !key.starts_with(EXTRA) && value.is_finite() && value >= 0.,
                "内訳名と非負の面荷重を指定してください"
            );
            Ok(AreaLoad {
                kind: if additional {
                    format!("{EXTRA}{key}")
                } else {
                    key.into()
                },
                value,
            })
        })
        .collect()
}
fn floor_edit(s: &State, f: &Form, input: &str, d: &mut Draft) -> Result<()> {
    use FloorMode::*;
    let plates = floors(s)?;
    let model = s.project.model();
    let sets = &model.floor_load_sets;
    let preset = |i| {
        sets.iter()
            .nth(i)
            .ok_or_else(|| anyhow!("登録符号を選び直してください"))
    };
    match f.floor {
        Save => {
            ensure!(plates.len() == 1, "登録元の床板を1枚選んでください");
            ensure!(
                !input.is_empty() && !input.contains([' ', '/', '=']) && !input.starts_with(EXTRA),
                "登録する符号を入力してください"
            );
            let p = &plates[0].plate;
            let mut loads = vec![];
            for l in p.loads.iter().filter(|l| !extra(l)) {
                let name = l
                    .kind
                    .split_once('/')
                    .filter(|(key, _)| sets.contains_key(*key))
                    .map_or(l.kind.as_str(), |(_, n)| n);
                loads.push(AreaLoad {
                    kind: format!("{input}/{name}"),
                    value: l.value,
                });
            }
            d.ops.push(Box::new(SetFloorLoadSet {
                name: input.into(),
                set: Some(FloorLoadSet {
                    section: p.section,
                    loads,
                    usage: p.usage,
                }),
            }));
            d.text = format!(
                "床荷重 {input} を{}（個別追加を除く）",
                if sets.contains_key(input) {
                    "上書き"
                } else {
                    "登録"
                }
            );
            return Ok(());
        }
        Remove(i) => {
            let (key, _) = preset(i)?;
            d.ops.push(Box::new(SetFloorLoadSet {
                name: key.clone(),
                set: None,
            }));
            d.text = format!("登録 {key} を削除。割当済みの床は保持");
            return Ok(());
        }
        _ => {}
    }
    let description = match f.floor {
        Level(story) => {
            let name = &model
                .stories
                .iter()
                .find(|v| v.id == story)
                .ok_or_else(|| anyhow!("基準階を選んでください"))?
                .name;
            let mm = input
                .parse::<f64>()
                .map_err(|_| anyhow!("基準から床上面までの距離を mm で入力してください"))?;
            ensure!(mm.is_finite(), "床上面位置は有限値を指定してください");
            for s in &plates {
                d.ops.push(Box::new(SetSlabDatum {
                    datum: f.datum,
                    placement: SetSlabPlacement {
                        id: s.id,
                        reference_story: Some(story),
                        vertical_eccentricity_mm: Some(mm),
                    },
                }));
            }
            let next = d.preview(&s.project)?;
            let mut text = format!("{name} {} {mm:+} mm", datum_label(f.datum));
            for slab in &plates {
                let z = next.slab_top_z_mm(slab.id).map_err(anyhow::Error::msg)?;
                text += &format!("　S{} 上面 Z {z:.1} mm", slab.id.0);
            }
            text
        }
        Usage => {
            let usage = if input == usage_text(f.usage) {
                f.usage
            } else {
                let [floor, beam, frame, seismic] = numbers::<4>(input)?.map(|x| x / 1e3);
                ensure!(
                    [floor, beam, frame, seismic].iter().all(|v| *v >= 0.),
                    "積載荷重は非負です"
                );
                Some(Custom {
                    floor,
                    beam,
                    frame,
                    seismic,
                })
            };
            for s in &plates {
                d.ops.push(Box::new(SetSlabUsage { id: s.id, usage }));
            }
            usage_label(usage)
        }
        Finish | Extra | Apply(_) | FinishOnly(_) => {
            let additional = f.floor == Extra;
            let (items, title) = match f.floor {
                Apply(i) | FinishOnly(i) => {
                    let (key, set) = preset(i)?;
                    let all = matches!(f.floor, Apply(_));
                    if all {
                        ensure!(
                            set.section.is_some(),
                            "床断面がない組合せです。仕上げのみを選択してください"
                        );
                        for s in &plates {
                            d.ops.push(Box::new(SetSlabSection {
                                id: s.id,
                                section: set.section,
                            }));
                            d.ops.push(Box::new(SetSlabUsage {
                                id: s.id,
                                usage: set.usage,
                            }));
                        }
                    }
                    (
                        set.loads.clone(),
                        format!(
                            "{key} {}",
                            if all {
                                "断面・仕上げ・積載"
                            } else {
                                "仕上げのみ"
                            }
                        ),
                    )
                }
                _ => (
                    parse_loads(input, additional)?,
                    if additional {
                        "個別追加".to_owned()
                    } else {
                        "仕上げ".to_owned()
                    },
                ),
            };
            for s in &plates {
                let mut loads = s
                    .plate
                    .loads
                    .iter()
                    .filter(|l| extra(l) != additional)
                    .cloned()
                    .collect::<Vec<_>>();
                loads.extend_from_slice(&items);
                d.ops.push(Box::new(SetSlabLoads { id: s.id, loads }));
            }
            format!(
                "{title} を置換　{} kN/m²",
                items.iter().map(|l| l.value).sum::<f64>() * 1e3
            )
        }
        _ => unreachable!(),
    };
    d.text = format!("床板 {} 枚全面　{description}", plates.len());
    for &i in &s.selection {
        d.lines.push(s.project.members[i].reference.clone());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn area_load_preview_keeps_custom_precision_and_normalizes_zero() {
        assert_eq!(area_load_label(-0.), "0");
        assert_eq!(area_load_label(0.00012345), "0.12345");
        assert_eq!(usage_label(Some(Office)), "事務室　2.9,2.9,1.8,0.8");
    }
}
