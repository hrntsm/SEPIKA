use super::*;

#[derive(Clone, Copy, PartialEq)]
pub enum Mode {
    New,
    Copy,
    Change,
    Delete,
    Assign,
    Spring,
    Zone,
    Standard,
    ClearStandard,
    Omit,
    Follow,
}
impl Mode {
    pub fn label(self) -> &'static str {
        match self {
            Self::New => "新規",
            Self::Copy => "複製",
            Self::Change => "編集",
            Self::Delete => "登録削除",
            Self::Spring => "ばねを含めて割当",
            Self::Zone => "下端剛域を入力",
            Self::Assign => "詳細のみ割当",
            Self::Standard => "断面の標準に設定",
            Self::ClearStandard => "標準解除",
            Self::Omit => "個別に省略",
            Self::Follow => "個別指定を解除",
        }
    }
    pub fn register(self) -> bool {
        matches!(self, Self::New | Self::Copy | Self::Change)
    }
}
#[derive(Clone, Copy, PartialEq)]
pub enum Field {
    Mark,
    Product,
    Plate,
    Anchors,
    Height,
    Bending,
}
impl Field {
    pub fn label(self, kind: ColumnBaseKind) -> &'static str {
        match self {
            Self::Mark => "柱脚符号",
            Self::Product => "メーカー・型式",
            Self::Plate => "ベースプレート",
            Self::Anchors => "アンカーボルト",
            Self::Height if kind == ColumnBaseKind::Wrapped => "根巻き高さ",
            Self::Height => "埋込み深さ",
            Self::Bending => "回転剛性 y,z",
        }
    }
    pub fn help(self) -> &'static str {
        match self {
            Self::Bending => "局所 y,z 軸まわりの2成分 [N·mm/rad]。空欄は未指定",
            Self::Mark => "柱の符号とは別に入力　例 CB1",
            Self::Product => "メーカー名・型式を入力。空欄は一般柱脚",
            Self::Plate => "幅,奥行き,板厚 [mm]　例 550,550,32",
            Self::Anchors => "本数,径 [mm],材種　例 8,24,ABR400",
            Self::Height => "納まり寸法 [mm]。解析上の接合位置とは別です",
        }
    }
}
#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Back,
    Row(usize),
    Mode(Mode),
    Kind(ColumnBaseKind),
    Field(Field),
    Source(BaseSpringSource),
    Details,
}

pub struct Form {
    pub row: Option<usize>,
    pub mode: Mode,
    pub kind: ColumnBaseKind,
    pub detail: bool,
    pub field: Field,
    pub source: BaseSpringSource,
    values: [String; 6],
}
impl Default for Form {
    fn default() -> Self {
        Self {
            row: None,
            mode: Mode::New,
            kind: ColumnBaseKind::Exposed,
            detail: false,
            field: Field::Mark,
            source: BaseSpringSource::Direct,
            values: Default::default(),
        }
    }
}
pub fn label(k: ColumnBaseKind) -> &'static str {
    match k {
        ColumnBaseKind::Exposed => "露出",
        ColumnBaseKind::Wrapped => "根巻き",
        ColumnBaseKind::Embedded => "埋込み",
    }
}
pub fn summary(a: &ColumnBaseSpec) -> String {
    format!(
        "{}　{}　{}",
        a.mark,
        label(a.kind),
        a.product.as_deref().unwrap_or("一般")
    )
}

fn selected_columns(s: &State) -> Result<Vec<(ElemId, usize, SectionId)>> {
    let m = s.project.model();
    ensure!(!s.selection.is_empty(), "鉄骨柱を選択してください");
    s.selection
        .iter()
        .map(|&i| {
            let member = &s.project.members[i];
            let e = member
                .element
                .and_then(|i| m.elements.get(i))
                .ok_or_else(|| anyhow!("主架構の柱を選択してください"))?;
            let (side, section) = m
                .column_foot(e)
                .ok_or_else(|| anyhow!("{} は鉄骨柱ではありません", member.key))?;
            Ok((e.id, side, section))
        })
        .collect()
}

impl Form {
    pub fn begin(s: &State) -> Self {
        let m = s.project.model();
        let mut f = Self::default();
        if m.column_bases.is_empty() {
            return f;
        }
        f.mode = Mode::Assign;
        if let Ok(ids) = selected_columns(s)
            && let [(id, _, _)] = ids.as_slice()
        {
            let mark = m
                .column_base(&m.elements[id.index()])
                .map(|a| a.mark.as_str());
            f.row = m
                .column_bases
                .iter()
                .position(|a| Some(a.mark.as_str()) == mark);
        }
        if let Some(a) = f.chosen(m) {
            f.fill(a);
        }
        f
    }
    pub fn chosen<'a>(&self, m: &'a Model) -> Option<&'a ColumnBaseSpec> {
        m.column_bases.get(self.row?)
    }
    pub fn text<'a>(&'a self, field: Field, input: &'a str) -> &'a str {
        if self.field == field {
            input.trim()
        } else {
            self.values[field as usize].trim()
        }
    }
    fn fill(&mut self, a: &ColumnBaseSpec) {
        self.kind = a.kind;
        self.source = a.springs.map_or(BaseSpringSource::Direct, |k| k.source);
        self.values = [
            a.mark.clone(),
            a.product.clone().unwrap_or_default(),
            a.plate_mm
                .map(|v| v.map(|x| x.to_string()).join(","))
                .unwrap_or_default(),
            a.anchors
                .as_ref()
                .map(|v| format!("{},{},{}", v.count, v.diameter_mm, v.grade))
                .unwrap_or_default(),
            a.detail_mm.map(|v| v.to_string()).unwrap_or_default(),
            a.springs
                .map(|k| k.bending_nmm_rad.map(|x| x.to_string()).join(","))
                .unwrap_or_default(),
        ];
    }
    pub fn pick(&mut self, m: &Model, pick: Pick, input: &str) -> Result<String> {
        if self.mode.register() {
            self.values[self.field as usize] = input.trim().to_owned();
        }
        match pick {
            Pick::Back => {
                self.mode = if m.column_bases.is_empty() {
                    Mode::New
                } else {
                    Mode::Assign
                };
                self.field = Field::Mark;
            }
            Pick::Row(i) => {
                let a = m
                    .column_bases
                    .get(i)
                    .ok_or_else(|| anyhow!("柱脚を選び直してください"))?;
                self.row = Some(i);
                self.mode = Mode::Assign;
                self.field = Field::Mark;
                self.fill(a);
            }
            Pick::Mode(mode) => {
                if mode == Mode::New {
                    *self = Self::default();
                }
                if matches!(
                    mode,
                    Mode::Copy
                        | Mode::Change
                        | Mode::Delete
                        | Mode::Standard
                        | Mode::Assign
                        | Mode::Spring
                ) {
                    let a = self
                        .chosen(m)
                        .ok_or_else(|| anyhow!("柱脚符号を選択してください"))?;
                    self.fill(a);
                    if mode == Mode::Copy {
                        self.values[0].push_str("_2");
                    }
                }
                self.mode = mode;
                self.field = Field::Mark;
            }
            Pick::Source(v) => {
                self.source = v;
                self.field = Field::Bending;
            }
            Pick::Kind(k) => {
                if self.kind != k && !self.values[Field::Bending as usize].is_empty() {
                    bail!("形式変更の前に柱脚のばね値を空欄にしてください")
                }
                if self.kind != k && !self.values[Field::Height as usize].is_empty() {
                    bail!("形式変更の前に納まり寸法を空欄にしてください")
                }
                self.kind = k;
                self.field = Field::Mark;
            }
            Pick::Field(v) => self.field = v,
            Pick::Details => {
                self.detail = !self.detail;
                if !self.detail {
                    self.field = Field::Mark
                }
            }
        }
        Ok(if self.mode.register() {
            self.values[self.field as usize].clone()
        } else {
            String::new()
        })
    }
    fn specification(&self, input: &str) -> Result<ColumnBaseSpec> {
        let field = |k| self.text(k, input);
        let optional = |k| (!field(k).is_empty()).then(|| field(k));
        let anchors = optional(Field::Anchors)
            .map(|raw| -> Result<AnchorBolts> {
                let mut it = raw.splitn(3, [',', '、']).map(str::trim);
                Ok(AnchorBolts {
                    count: it
                        .next()
                        .unwrap_or_default()
                        .parse()
                        .map_err(|_| anyhow!("アンカーボルト本数は正の整数です"))?,
                    diameter_mm: it
                        .next()
                        .unwrap_or_default()
                        .parse()
                        .map_err(|_| anyhow!("アンカーボルト径を mm で入力してください"))?,
                    grade: it.next().unwrap_or_default().into(),
                })
            })
            .transpose()?;
        let springs = optional(Field::Bending)
            .map(|v| {
                numbers::<2>(v).map(|bending_nmm_rad| BaseSprings {
                    bending_nmm_rad,
                    source: self.source,
                })
            })
            .transpose()?;
        let a = ColumnBaseSpec {
            springs,
            mark: field(Field::Mark).into(),
            kind: self.kind,
            product: optional(Field::Product).map(str::to_owned),
            plate_mm: optional(Field::Plate).map(numbers::<3>).transpose()?,
            anchors,
            detail_mm: optional(Field::Height)
                .map(|v| numbers::<1>(v).map(|n| n[0]))
                .transpose()?,
        };
        a.validate().map_err(anyhow::Error::msg)?;
        Ok(a)
    }
}

pub fn edit(s: &State, f: &Form, input: &str) -> Result<Draft> {
    let m = s.project.model();
    let mut data = SetColumnBases::from(m);
    let mut d = Draft::default();
    for &i in &s.selection {
        d.select.push(s.project.members[i].key.clone())
    }
    let selected = || {
        f.chosen(m)
            .ok_or_else(|| anyhow!("柱脚符号を選択してください"))
    };
    if f.mode == Mode::Zone {
        let [y, z] = numbers::<2>(input)?;
        ensure!(y >= 0. && z >= 0., "剛域長は 0 以上で指定してください");
        ensure!(
            m.stress_cfg.consider_rigid_zones,
            "解析条件で剛域を考慮する設定にしてください"
        );
        let ids = selected_columns(s)?;
        for &(elem, side, _) in &ids {
            let e = &m.elements[elem.index()];
            let mut zone = e.rigid_zone;
            let mut lengths = zone.local_z_lengths_mm();
            lengths[side] = z;
            if side == 0 {
                zone.length_i = y;
                zone.source_i = ZoneSource::Manual;
            } else {
                zone.length_j = y;
                zone.source_j = ZoneSource::Manual;
            }
            if let Some(z) = &mut zone.local_z_source {
                z[side] = ZoneSource::Manual;
            }
            zone.local_z_mm = Some(lengths);
            ensure!(
                zone.bending_arms_mm()
                    .iter()
                    .all(|[a, b]| a + b < m.member_length(e)),
                "柱 #{} の可撓長が残りません",
                elem.0
            );
            d.ops.push(Box::new(SetMemberRigidZone { elem, zone }));
        }
        d.text = format!(
            "{} 本の柱下端剛域を指定　局所 y {y} / z {z} mm。柱脚の割当とは独立",
            ids.len()
        );
        d.preview(&s.project)?;
        return Ok(d);
    }
    if !f.mode.register() {
        ensure!(input.trim().is_empty(), "リストから符号を選択してください");
    }
    if f.mode.register() {
        let a = f.specification(input)?;
        let change = f.mode == Mode::Change;
        ensure!(
            !data
                .specs
                .iter()
                .enumerate()
                .any(|(i, x)| x.mark == a.mark && (!change || Some(i) != f.row)),
            "登録済みの柱脚符号です"
        );
        d.text = format!("{}　{}", f.mode.label(), summary(&a));
        if change {
            let old = &selected()?.mark;
            let mut count = 0;
            for b in &mut data.members {
                if b.mark.as_ref() == Some(old) {
                    b.mark = Some(a.mark.clone());
                    count += 1;
                }
            }
            let mut sections = 0;
            for b in &mut data.standards {
                if &b.mark == old {
                    b.mark = a.mark.clone();
                    sections += 1;
                }
            }
            d.text.push_str(&format!(
                "　共有先も変更　標準 {sections} 断面・個別 {count} 本"
            ));
            data.specs[f.row.unwrap()] = a;
        } else {
            data.specs.push(a);
        }
    } else if f.mode == Mode::Delete {
        let key = &selected()?.mark;
        ensure!(
            !data.standards.iter().any(|b| &b.mark == key)
                && !data.members.iter().any(|b| b.mark.as_ref() == Some(key)),
            "使用中の柱脚です。先に割当を解除してください"
        );
        data.specs.retain(|a| &a.mark != key);
        d.text = format!("柱脚 {key} を削除");
    } else {
        let ids = selected_columns(s)?;
        let mark = if matches!(f.mode, Mode::Standard | Mode::Assign | Mode::Spring) {
            Some(selected()?.mark.clone())
        } else {
            None
        };
        let mut sections = std::collections::BTreeSet::new();
        let standard = matches!(f.mode, Mode::Standard | Mode::ClearStandard);
        for &(elem, side, section) in &ids {
            let n = m.elements[elem.index()].nodes[side];
            d.lines.push(vec![m.nodes[n.index()].coord]);
            if standard {
                if sections.insert(section) {
                    data.standards.retain(|b| b.section != section);
                    if let Some(key) = &mark {
                        data.standards.push(SectionBase {
                            section,
                            mark: key.clone(),
                        });
                    }
                }
            } else {
                data.members.retain(|b| b.elem != elem);
                if f.mode != Mode::Follow {
                    data.members.push(MemberBase {
                        elem,
                        mark: mark.clone(),
                        apply_springs: f.mode == Mode::Spring,
                    });
                }
            }
        }
        let scope = if standard {
            format!("柱下端の {} 断面", sections.len())
        } else {
            format!("柱下端 {} 本", ids.len())
        };
        d.text = format!(
            "{scope}　{}　{}",
            f.mode.label(),
            mark.as_deref().unwrap_or("")
        );
        if standard {
            d.text
                .push_str("　直下に鉄骨柱がない同断面の柱が対象（個別指定優先）");
        }
        if f.mode == Mode::Spring || f.mode == Mode::Standard && selected()?.springs.is_some() {
            let k = selected()?
                .springs
                .ok_or_else(|| anyhow!("回転剛性を登録済みの露出柱脚を選んでください"))?;
            d.text.push_str(&format!(
                "　下端曲げを局所 y,z {:?} N·mm/rad に変更。ねじりは材端条件",
                k.bending_nmm_rad
            ));
        } else if f.mode == Mode::Follow {
            d.text.push_str("　標準柱脚と登録ばねの適用を再判定します");
        } else if !standard
            && ids
                .iter()
                .any(|(id, _, _)| m.column_base_springs(&m.elements[id.index()]).is_some())
        {
            d.text.push_str("　既存の柱脚ばねを解除します");
        }
    }
    ensure!(data != SetColumnBases::from(m), "変更はありません");
    d.ops.push(Box::new(data));
    d.preview(&s.project)?;
    Ok(d)
}
