use super::*;

#[derive(Clone, Copy, Default, PartialEq)]
pub enum Field {
    #[default]
    Height,
    Fl,
    Sl,
    Offset,
    Name,
    Add,
    Remove,
    Normal,
    Basement,
    Roof,
    Aux,
    DropAux,
    Slab,
    Automatic,
    Split,
    Combine,
    Assign,
    Release,
    Free,
    Weight,
}
impl Field {
    pub fn label(self) -> &'static str {
        use Field::*;
        match self {
            Height => "階高",
            Fl => "FL",
            Sl => "SL",
            Offset => "ΔSL",
            Name => "階名",
            Add => "階追加",
            Remove => "階削除",
            Normal => "一般",
            Basement => "地下",
            Roof => "塔屋",
            Aux => "補助レベル",
            DropAux => "補助解除",
            Slab => "床板上面",
            Automatic => "自動に戻す",
            Split => "分割",
            Combine => "統合",
            Assign => "所属指定",
            Release => "部分解除",
            Free => "剛床なし",
            Weight => "剛床重量",
        }
    }
    pub fn level(self) -> bool {
        matches!(self, Self::Height | Self::Fl | Self::Sl | Self::Offset)
    }
    pub fn picking(self) -> bool {
        matches!(self, Self::Split | Self::Assign | Self::Release)
    }
    pub fn help(self) -> &'static str {
        use Field::*;
        match self {
            Height => "直下階からの FL 間高さ [mm]",
            Fl => "床上端の基準標高 [mm]。空欄は未入力",
            Sl => "構造基準レベル [mm]。FL を保ち ΔSL を更新",
            Offset => "SL − FL [mm]。空欄は未入力",
            Name => "階名を入力",
            Add => "階名,FL,ΔSL　例 M2,4800,-300",
            Remove => "階定義を削除します。節点と部材は残ります",
            Normal => "一般階として扱います",
            Basement => "地盤面からの深さ [mm]",
            Roof => "塔屋の指定震度 k",
            Aux => "名前,SL からの高さ [mm]　例 M1,1500。取付位置は #0:@M1",
            DropAux => "解除する補助レベル名。取付に使用中のものは解除できません",
            Slab => "選択床板の上面とこの階の FL の差 [mm]。節点位置は保持",
            Split => "分ける節点を図上で選択、または N4,N5 のように入力",
            Combine => "選択した剛床に統合する相手の番号を入力",
            Assign => "選択した剛床に追加する節点を図上で選択、または節点番号を入力",
            Release => "節点を選択。剛床が1面残るときは解除節点にも重量比で載荷",
            Free => "階所属と床板は保持。水平力は節点質量比、未入力時は地震用重量比",
            Automatic => "SL 面の所属節点から一つの剛床を自動生成",
            Weight => "選択剛床の地震用重量 [kN]。空欄は自動集計。物理質量は変えません",
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Story(usize),
    Field(Field),
    Scope(LevelScope),
    Group(usize),
    Node(NodeId),
}
pub struct Form {
    pub index: usize,
    pub field: Field,
    pub scope: LevelScope,
    pub group: usize,
    pub nodes: Vec<NodeId>,
}
impl Default for Form {
    fn default() -> Self {
        Self {
            index: 0,
            field: Field::Height,
            scope: LevelScope::Above,
            group: 0,
            nodes: vec![],
        }
    }
}
pub fn value(v: Option<f64>) -> String {
    v.map_or_else(|| "—".into(), |v| v.to_string())
}
pub fn groups(m: &Model, id: StoryId) -> Vec<FloorGroup> {
    if let Some(g) = m.story_plan(id).and_then(|p| p.groups.as_ref()) {
        return g.clone();
    }
    let existing: Vec<_> = m
        .diaphragms_of(id)
        .filter(|d| {
            m.constraints.iter().any(|c| {
                matches!(c,Constraint::RigidDiaphragm{master,..} if *master==d.master)
                    && !m.is_automatic_seismic_diaphragm(c)
            })
        })
        .map(|d| FloorGroup {
            nodes: d.slaves.to_vec(),
            weight_n: d.weight,
        })
        .collect();
    if !existing.is_empty() {
        return existing;
    }
    let nodes = m.floor_nodes(id);
    if nodes.is_empty() {
        vec![]
    } else {
        vec![FloorGroup {
            nodes,
            weight_n: None,
        }]
    }
}
impl Form {
    pub fn begin(i: usize) -> Self {
        Self {
            index: i,
            field: if i == 0 { Field::Fl } else { Field::Height },
            ..Default::default()
        }
    }
    pub fn pick(&mut self, m: &Model, pick: Pick) -> Result<Option<String>> {
        match pick {
            Pick::Story(i) => {
                ensure!(i < m.stories.len(), "階を選択してください");
                *self = Self::begin(i);
            }
            Pick::Scope(scope) => {
                self.scope = scope;
                return Ok(None);
            }
            Pick::Group(i) => {
                self.group = i;
                self.nodes.clear();
            }
            Pick::Field(field) => {
                self.field = field;
                self.nodes.clear();
                self.scope = if matches!(field, Field::Height | Field::Fl) {
                    LevelScope::Above
                } else {
                    LevelScope::Only
                };
            }
            Pick::Node(n) => {
                let story = m
                    .stories
                    .get(self.index)
                    .ok_or_else(|| anyhow!("階を選択してください"))?;
                ensure!(
                    m.floor_nodes(story.id).contains(&n),
                    "対象階の SL 面上の節点を選択してください"
                );
                if let Some(i) = self.nodes.iter().position(|id| *id == n) {
                    self.nodes.remove(i);
                } else {
                    self.nodes.push(n)
                }
                return Ok(Some(String::new()));
            }
        }
        Ok(Some(String::new()))
    }
    fn plan(&self, m: &Model, id: StoryId, input: &str) -> Result<StoryPlan> {
        use Field::*;
        let mut p = m.story_plan(id).cloned().unwrap_or(StoryPlan {
            story: id,
            levels: vec![],
            groups: None,
        });
        if self.field == Aux {
            let (name, offset) = input
                .split_once([',', '、'])
                .ok_or_else(|| anyhow!(self.field.help()))?;
            let name = name.trim();
            p.levels.retain(|l| l.name != name);
            p.levels.push(AuxiliaryLevel {
                name: name.into(),
                offset_mm: offset.trim().parse()?,
            });
        } else if self.field == DropAux {
            ensure!(
                p.levels.iter().any(|l| l.name == input),
                "補助レベルがありません"
            );
            p.levels.retain(|l| l.name != input);
        } else if self.field == Automatic {
            p.groups = None;
        } else if self.field == Free {
            p.groups = Some(vec![]);
        } else {
            let mut g = groups(m, id);
            let available = m.floor_nodes(id);
            if g.is_empty() && self.field == Assign {
                g.push(FloorGroup {
                    nodes: vec![],
                    weight_n: None,
                });
            }
            let target = g
                .get_mut(self.group)
                .ok_or_else(|| anyhow!("対象の剛床がありません"))?;
            match self.field {
                Weight => target.weight_n = optional(input)?.map(|v| v * 1000.),
                Combine => {
                    let other: usize = input.trim_start_matches('D').parse()?;
                    ensure!(
                        other > 0 && other <= g.len() && other - 1 != self.group,
                        "相手の剛床番号を確認してください"
                    );
                    let removed = g.remove(other - 1);
                    let target = &mut g[self.group - usize::from(other - 1 < self.group)];
                    target.nodes.extend(removed.nodes);
                    target.weight_n = None;
                }
                Split | Release | Assign => {
                    let nodes = if input.is_empty() {
                        self.nodes.clone()
                    } else {
                        input
                            .split([',', '、', ' '])
                            .filter(|s| !s.is_empty())
                            .map(|s| Ok(NodeId(s.trim_start_matches(['N', 'n']).parse()?)))
                            .collect::<Result<Vec<_>>>()?
                    };
                    ensure!(
                        !nodes.is_empty() && nodes.iter().all(|n| available.contains(n)),
                        "SL 面の節点を指定してください"
                    );
                    if self.field == Assign {
                        target.nodes.extend(nodes);
                        target.weight_n = None;
                    } else {
                        ensure!(
                            nodes.iter().all(|n| target.nodes.contains(n)),
                            "対象剛床の節点を選択してください"
                        );
                        target.nodes.retain(|n| !nodes.contains(n));
                        target.weight_n = None;
                        ensure!(
                            !target.nodes.is_empty(),
                            "全節点を外す場合は「剛床なし」または「統合」を使用してください"
                        );
                        if self.field == Split {
                            g.push(FloorGroup {
                                nodes,
                                weight_n: None,
                            });
                        }
                    }
                }
                _ => bail!("剛床の操作を選択してください"),
            }
            p.groups = Some(g);
        }
        ensure!(
            m.story_plan(id) != Some(&p)
                && (m.story_plan(id).is_some() || !p.levels.is_empty() || p.groups.is_some()),
            "変更はありません"
        );
        Ok(p)
    }
}

fn optional(v: &str) -> Result<Option<f64>> {
    if v.is_empty() {
        return Ok(None);
    }
    let n: f64 = v.parse()?;
    ensure!(n.is_finite(), "有限値を入力してください");
    Ok(Some(n))
}
pub fn edit(s: &State, f: &Form, input: &str) -> Result<Draft> {
    use Field::*;
    let m = s.project.model();
    let input = input.trim();
    let mut d = Draft::default();
    if f.field == Add {
        let parts = input.split([',', '、']).map(str::trim).collect::<Vec<_>>();
        let [name, fl, offset] = parts.as_slice() else {
            bail!(f.field.help())
        };
        ensure!(
            !name.is_empty() && !m.stories.iter().any(|s| s.name == *name),
            "重複しない階名が必要です"
        );
        d.ops.push(Box::new(AddStory {
            name: (*name).into(),
            elevation: Some(fl.parse()?),
            sl_offset_mm: Some(offset.parse()?),
        }));
        d.text = format!("階追加 {name}　FL {fl} / ΔSL {offset} mm。既存部材は移動しません");
        return Ok(d);
    }
    let story = m
        .stories
        .get(f.index)
        .ok_or_else(|| anyhow!("階を追加してください"))?;
    let id = story.id;
    d.text = format!("{}　{}　{}", story.name, f.field.label(), input);
    match f.field {
        Name => {
            ensure!(
                !input.is_empty() && !m.stories.iter().any(|s| s.name == input),
                "重複しない階名が必要です"
            );
            d.ops.push(Box::new(SetStoryLevel {
                story: id,
                name: input.into(),
                elevation: story.elevation,
                sl_offset_mm: story.sl_offset_mm,
            }));
        }
        Remove => {
            ensure!(f.index > 0, "最下階は削除できません");
            d.ops.push(Box::new(DeleteStory { story: id }));
            d.text
                .push_str("　節点と部材は残ります。所属と拘束を再確認してください");
        }
        Slab => {
            ensure!(!s.selection.is_empty(), "床板を選択してください");
            for &i in &s.selection {
                let slab = s.project.members[i]
                    .slab
                    .ok_or_else(|| anyhow!("通常の床板を選択してください"))?;
                d.ops.push(Box::new(SetSlabPlacement {
                    id: slab,
                    reference_story: Some(id),
                    vertical_eccentricity_mm: optional(input)?,
                }));
                d.select.push(s.project.members[i].key.clone());
            }
            d.text.push_str("　床板の上面のみ変更。解析節点は保持");
        }
        Normal | Basement | Roof => {
            let level_kind = match f.field {
                Basement => {
                    let depth_mm = optional(input)?.ok_or_else(|| anyhow!(f.field.help()))?;
                    ensure!(depth_mm >= 0., "深さは 0 以上です");
                    StoryLevelKind::Basement { depth_mm }
                }
                Roof => {
                    let k = optional(input)?.ok_or_else(|| anyhow!(f.field.help()))?;
                    ensure!(k > 0., "指定震度は正値が必要です");
                    StoryLevelKind::Penthouse { k }
                }
                _ => StoryLevelKind::Normal,
            };
            d.ops.push(Box::new(SetStoryLevelKind {
                story: id,
                level_kind,
            }));
        }
        field => {
            let change = match field {
                Height => LevelValue::HeightMm(input.parse()?),
                Fl => LevelValue::FlMm(optional(input)?),
                Sl => LevelValue::SlMm(optional(input)?),
                Offset => LevelValue::OffsetMm(optional(input)?),
                _ => {
                    let plan = f.plan(m, id, input)?;
                    if !matches!(field, Aux | DropAux) {
                        let n = m.floor_nodes(id).len();
                        let count = plan.groups.as_ref().map_or(usize::from(n > 0), Vec::len);
                        let assigned = plan
                            .groups
                            .as_ref()
                            .map_or(n, |groups| groups.iter().map(|g| g.nodes.len()).sum());
                        d.text.push_str(&format!("　剛床 {count} 面　拘束 {assigned}/{n} 節点。水平力と重量の帰属を再確認"));
                        if field == Free {
                            d.text.push_str(
                                "　水平力は節点質量比、未入力時は地震用重量比。帰属不明時は Error",
                            );
                        }
                        if field == Release && count == 1 {
                            d.text.push_str(
                                "　残る剛床と解除節点に地震用重量比で載荷。帰属不明時は Error",
                            );
                        } else if field == Release {
                            d.text
                                .push_str("　解除節点に帰属先のない重量がある場合は Error");
                        }
                        if matches!(field, Split | Release | Assign | Combine) {
                            d.text.push_str("　変更した剛床の重量は再集計");
                        }
                        for group in plan.groups.iter().flatten() {
                            for n in &group.nodes {
                                d.lines.push(vec![m.nodes[n.index()].coord]);
                            }
                        }
                    }
                    LevelValue::Plan(plan)
                }
            };
            let op = EditLevels {
                story: id,
                scope: f.scope,
                value: change,
            };
            let preview = op.preview(m).map_err(anyhow::Error::msg)?;
            if field.level() {
                let top = &preview.stories[f.index];
                let count = m
                    .stories
                    .iter()
                    .zip(&preview.stories)
                    .filter(|(a, b)| a != b)
                    .count();
                d.text = format!(
                    "{}　FL {} → {}　SL {} → {} mm　{} 階変更・{} 節点移動",
                    story.name,
                    value(story.fl_mm()),
                    value(top.fl_mm()),
                    value(story.sl_mm()),
                    value(top.sl_mm()),
                    count,
                    preview.moved.len()
                );
                if f.scope == LevelScope::Definition {
                    d.text.push_str("　階定義のみ。階所属と剛床を再確認");
                }
            }
            for (n, to) in preview.moved {
                d.lines.push(vec![m.nodes[n.index()].coord, to]);
            }
            d.ops.push(Box::new(op));
        }
    }
    Ok(d)
}
