use super::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
    Assign,
    Register,
    Duplicate,
    Delete,
    Release,
}
#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Mode(Mode),
    Mark(usize),
    Kind(FoundationKind),
    Rigid(bool),
    Fixed(u8),
    Toggle(usize),
    Node(NodeId),
    Ends(usize),
}
pub struct Form {
    pub nodes: Vec<NodeId>,
    pub mark: Option<String>,
    pub kind: FoundationKind,
    pub rigid: bool,
    pub mode: Mode,
    pub fixed: u8,
}
impl Default for Form {
    fn default() -> Self {
        Self {
            nodes: vec![],
            mark: None,
            kind: FoundationKind::Spread,
            rigid: false,
            mode: Mode::Assign,
            fixed: 7,
        }
    }
}
pub fn label(t: FoundationKind) -> &'static str {
    match t {
        FoundationKind::Spread => "直接基礎",
        FoundationKind::Pile => "杭基礎",
        FoundationKind::Support => "支点のみ",
    }
}
fn ends(s: &State, side: usize) -> Result<Vec<NodeId>> {
    let m = s.project.model();
    let mut nodes = vec![];
    for &i in &s.selection {
        let a = &s.project.members[i];
        let e = a
            .element
            .and_then(|idx| m.elements.get(idx))
            .filter(|e| e.nodes.len() == 2)
            .ok_or_else(|| anyhow!("主架構の線材を選択してください"))?;
        let id = if side < 2 {
            e.nodes[side]
        } else {
            ensure!(a.kind == "柱", "柱を選択してください");
            let [n0, n1] = [e.nodes[0], e.nodes[1]];
            if m.nodes[n0.index()].coord[2] < m.nodes[n1.index()].coord[2] {
                n0
            } else {
                n1
            }
        };
        if !nodes.contains(&id) {
            nodes.push(id);
        }
    }
    ensure!(
        !nodes.is_empty(),
        "図面で節点をスナップするか、先に対象の部材を選択してください"
    );
    Ok(nodes)
}
pub fn describe(spec: SupportSpec) -> String {
    let k = spec.spring.unwrap_or_default();
    (0..6)
        .map(|i| {
            if spec.restraint.0 & (1 << i) != 0 {
                "固".into()
            } else if k[i] > 0. {
                k[i].to_string()
            } else {
                "自".into()
            }
        })
        .collect::<Vec<_>>()
        .join(" / ")
}
impl Form {
    pub fn begin(s: &State) -> (Self, String) {
        let mut f = Self {
            nodes: ends(s, 2).unwrap_or_default(),
            ..Default::default()
        };
        let m = s.project.model();
        let mut text = f.read(m);
        if m.foundations.specs.is_empty() {
            f.mode = Mode::Register;
            text = f.registration(m, false);
        }
        (f, text)
    }
    fn read(&mut self, m: &Model) -> String {
        if let [id] = self.nodes.as_slice()
            && let Some(a) = m.foundations.at(*id)
        {
            self.mark = Some(a.mark.clone());
            self.kind = a.kind;
            self.rigid = a.rigid();
            return format!("{},{}", a.offset_mm[0], a.offset_mm[1]);
        }
        "0,0".into()
    }
    fn registration(&mut self, m: &Model, copy: bool) -> String {
        let mut name = "S1".to_string();
        let mut spec = SupportSpec {
            restraint: Dof6Mask::PINNED,
            spring: None,
        };
        if copy {
            if let Some(key) = &self.mark {
                spec = m.foundations.specs[key];
                name = format!("{key}_2");
            }
        } else if let Some(n) = self.nodes.first().and_then(|&n| m.node(n))
            && (n.restraint.0 != 0 || n.support_spring.is_some())
        {
            spec = SupportSpec {
                restraint: n.restraint,
                spring: n.support_spring,
            };
        }
        self.fixed = spec.restraint.0;
        format!(
            "{name} {}",
            spec.spring
                .unwrap_or_default()
                .map(|x| x.to_string())
                .join(",")
        )
    }
    pub fn picking(&self) -> bool {
        matches!(self.mode, Mode::Assign | Mode::Release)
    }
    pub fn pick(&mut self, s: &State, pick: Pick) -> Result<Option<String>> {
        let m = s.project.model();
        match pick {
            Pick::Node(n) => {
                self.nodes = vec![m.foundations.at(n).map_or(n, |f| f.center)];
                if m.foundations.at(n).is_some() {
                    return Ok(Some(self.read(m)));
                }
            }
            Pick::Ends(i) => {
                self.nodes = ends(s, i)?;
                return Ok(Some(self.read(m)));
            }
            Pick::Mode(mode) => {
                ensure!(
                    !matches!(mode, Mode::Duplicate | Mode::Delete) || self.mark.is_some(),
                    "元の支点符号を選択してください"
                );
                self.mode = mode;
                return Ok(Some(if matches!(mode, Mode::Duplicate | Mode::Register) {
                    self.registration(m, mode == Mode::Duplicate)
                } else {
                    "0,0".into()
                }));
            }
            Pick::Kind(k) => {
                self.kind = k;
                if k == FoundationKind::Support {
                    self.rigid = false;
                    return Ok(Some("0,0".into()));
                }
            }
            Pick::Mark(i) => {
                self.mark = Some(
                    m.foundations
                        .specs
                        .keys()
                        .nth(i)
                        .ok_or_else(|| anyhow!("支点符号を選び直してください"))?
                        .clone(),
                );
                let reset = !self.picking();
                self.mode = Mode::Assign;
                if reset {
                    return Ok(Some("0,0".into()));
                }
            }
            Pick::Rigid(r) => self.rigid = r,
            Pick::Fixed(mask) => self.fixed = mask,
            Pick::Toggle(d) => self.fixed ^= 1 << d,
        }
        Ok(None)
    }
}
pub fn edit(s: &State, f: &Form, raw: &str) -> Result<Draft> {
    let m = s.project.model();
    let mut plan = m.foundations.clone();
    let mut d = Draft::default();
    for &i in &s.selection {
        d.select.push(s.project.members[i].key.clone())
    }
    let mark = || {
        f.mark
            .as_ref()
            .ok_or_else(|| anyhow!("支点符号を選択してください"))
    };
    match f.mode {
        Mode::Register | Mode::Duplicate => {
            let (name, data) = raw
                .trim()
                .split_once(char::is_whitespace)
                .ok_or_else(|| anyhow!("符号とばね6成分を入力してください"))?;
            ensure!(
                !plan.specs.contains_key(name),
                "登録済みです。別の支点符号を入力してください"
            );
            let k = numbers::<6>(data.trim())?;
            let spec = SupportSpec {
                restraint: Dof6Mask(f.fixed),
                spring: (k != [0.; 6]).then_some(k),
            };
            spec.validate().map_err(anyhow::Error::msg)?;
            plan.specs.insert(name.into(), spec);
            d.text = format!("支点符号 {name}　{} を登録（割当は別操作）", describe(spec));
        }
        Mode::Delete => {
            let name = mark()?;
            ensure!(
                !plan.sites.iter().any(|a| &a.mark == name),
                "使用中の支点符号です。先に解除か再割当をしてください"
            );
            plan.specs.remove(name);
            d.text = format!("支点符号 {name} を削除");
        }
        Mode::Assign | Mode::Release => {
            ensure!(!f.nodes.is_empty(), "図面で節点をスナップしてください");
            let release = f.mode == Mode::Release;
            let offset_mm = if release {
                [0.; 2]
            } else {
                numbers::<2>(raw.trim())?
            };
            ensure!(
                release || !f.rigid || offset_mm != [0.; 2],
                "実支持位置の偏心量を入力してください。偏心なしは柱芯支持を選びます"
            );
            ensure!(
                f.kind != FoundationKind::Support || offset_mm == [0.; 2],
                "支点のみの場合は偏心量を 0,0 にしてください"
            );
            let mut next = m.nodes.len();
            for &center in &f.nodes {
                let n = m.node(center).ok_or_else(|| anyhow!("節点がありません"))?;
                ensure!(
                    m.elements.iter().any(|e| e.nodes.contains(&center)),
                    "部材の接続する節点を指定してください"
                );
                let old = plan.at(center).cloned();
                plan.sites.retain(|a| a.center != center);
                if release {
                    ensure!(old.is_some(), "N{} に基礎の割当がありません", center.0);
                    d.lines.push(vec![n.coord]);
                    continue;
                }
                let support = if f.rigid {
                    if let Some(a) = old.filter(|a| a.rigid() && a.offset_mm == offset_mm) {
                        a.support
                    } else {
                        next += 1;
                        NodeId((next - 1) as u32)
                    }
                } else {
                    center
                };
                let a = Foundation {
                    center,
                    support,
                    mark: mark()?.clone(),
                    kind: f.kind,
                    offset_mm,
                };
                d.lines.push(vec![n.coord, a.position_mm(n.coord)]);
                plan.sites.push(a);
            }
            d.text = if release {
                format!("{} 箇所の基礎と支点拘束・ばねを解除", f.nodes.len())
            } else {
                format!(
                    "{} {}　{} 箇所の既存支点を置換　{} X={} Y={} mm",
                    label(f.kind),
                    mark()?,
                    f.nodes.len(),
                    if f.rigid {
                        "実支持位置へ剛体接続"
                    } else {
                        "柱芯支持"
                    },
                    offset_mm[0],
                    offset_mm[1]
                )
            };
        }
    }
    d.ops = SetFoundations(plan)
        .commands(m)
        .map_err(anyhow::Error::msg)?;
    Ok(d)
}
