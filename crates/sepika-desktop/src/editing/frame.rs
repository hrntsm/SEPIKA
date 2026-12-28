use super::*;
use EndCondition as End;
use PanelZoneMode as Panel;
use SlabAttachment as SlabSide;
use sepika_app::frame_input::{preview, slab_attachment_candidate};

#[derive(Default, Clone, Copy, Debug, PartialEq)]
pub enum Page {
    #[default]
    Common,
    Zone,
    Ends,
    Factors,
    Slab,
    Panels,
}
#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Tab(Page),
    Zones(bool),
    Walls(bool),
    Torsion(GirderTorsionMode),
    CommonPanel(Panel),
    Joint(usize, Option<Panel>),
    Side(usize),
    Rotation(usize, usize),
    Reset,
    Slab(Option<SlabSide>),
    Batch,
}
#[derive(Default)]
pub struct Form {
    pub page: Page,
    pub choice: Option<Pick>,
    pub side: usize,
    pub info: String,
    pub candidates: Vec<(ElemId, SlabSide)>,
    pub excluded: Vec<String>,
}
pub fn target(s: &State) -> Result<&ElementData> {
    let e = loads::primary(s)?;
    ensure!(e.kind == ElementKind::Beam, "柱・大梁を1本選択してください");
    Ok(e)
}
pub fn label(c: Option<End>) -> String {
    match c {
        None => "継承".into(),
        Some(End::Fixed) => "剛接".into(),
        Some(End::Pinned) => "ピン".into(),
        Some(End::SemiRigid { k_theta }) => format!("半剛接 {k_theta}"),
    }
}
pub fn slab_name(v: Option<SlabSide>) -> &'static str {
    match v {
        None => "指定なし",
        Some(SlabSide::OneSide) => "片側",
        Some(SlabSide::BothSides) => "両側",
    }
}
fn detail(m: &Model, id: ElemId, page: Page) -> Result<String, String> {
    if page == Page::Slab {
        return slab_attachment_candidate(m, id).map(|c| {
            format!(
                "配置候補　{}　現在　{}",
                slab_name(c),
                slab_name(m.slab_attachment(id))
            )
        });
    }
    let p = preview(m, id)?;
    let z = p.zone;
    let pair = |[a, b]: [f64; 2]| format!("{a:.1} / {b:.1}");
    let arms = |[a, b]: [f64; 2]| format!("{}　可撓 {:.1}", pair([a, b]), p.length_mm - a - b);
    let panel = |on| if on { "生成" } else { "なし" };
    let reason = p.torsion_note;
    Ok(match page {
        Page::Zone => format!(
            "i / j 端距離（mm）\n剛域 y {}　z {}\n仕口偏心 {}\n採用 y {}\n採用 z {}\n検定フェース {}",
            pair([z.length_i, z.length_j]),
            pair(z.local_z_lengths_mm()),
            pair([z.panel_offset_i, z.panel_offset_j]),
            arms(p.arms_mm[0]),
            arms(p.arms_mm[1]),
            pair([z.face_i_or_zero(), z.face_j_or_zero()])
        ),
        Page::Panels => format!(
            "パネル要素　i {}　j {}\n仕口偏心 {} mm",
            panel(p.panels[0]),
            panel(p.panels[1]),
            pair([z.panel_offset_i, z.panel_offset_j])
        ),
        Page::Ends => format!("i 端ねじりの自動判定　{reason}"),
        _ => String::new(),
    })
}
impl Form {
    pub fn begin(s: &State, page: Page) -> (Self, String) {
        let m = s.project.model();
        let mut f = Self {
            page,
            ..Default::default()
        };
        if page == Page::Slab {
            for e in &m.elements {
                if !m.is_rc_rect_girder(e.id) || m.slab_attachment(e.id).is_some() {
                    continue;
                }
                match slab_attachment_candidate(m, e.id) {
                    Ok(Some(v)) => f.candidates.push((e.id, v)),
                    Ok(None) => (),
                    Err(why) => f.excluded.push(format!("#{} {why}", e.id.0)),
                }
            }
        }
        let mut input = String::new();
        if page != Page::Common {
            match target(s) {
                Ok(e) => {
                    if page == Page::Zone {
                        input = Property::Zone
                            .fields(s, 0)
                            .map(|v| v.input)
                            .unwrap_or_default();
                    }
                    if page == Page::Factors {
                        input = m
                            .elastic_member(e.id)
                            .factors
                            .map(|v| v.to_string())
                            .join(",");
                    }
                    if page != Page::Factors {
                        f.info =
                            detail(m, e.id, page).unwrap_or_else(|why| format!("要確認　{why}"));
                    }
                }
                Err(e) => f.info = e.to_string(),
            }
        }
        (f, input)
    }
    pub fn pick(&mut self, s: &State, pick: Pick) -> Result<String> {
        let mut input = String::new();
        match pick {
            Pick::Tab(page) => {
                (*self, input) = Self::begin(s, page);
                return Ok(input);
            }
            Pick::Slab(Some(side)) => {
                let set = s.project.model().girder_slab(target(s)?.id);
                let factor = if set.sides == Some(side) {
                    set.factor()
                } else {
                    side.factor()
                };
                input = factor.to_string();
            }
            Pick::Reset => {
                input = if self.page == Page::Factors {
                    "1,1,1,1,1,1"
                } else {
                    "auto,auto,auto,auto"
                }
                .into();
            }
            Pick::Side(k) => {
                self.side = k;
                self.choice = None;
                return Ok(input);
            }
            Pick::Rotation(axis, 3) => {
                let e = target(s)?;
                if let End::SemiRigid { k_theta } =
                    s.project.model().rotation_condition(e, self.side, axis)
                {
                    input = k_theta.to_string();
                }
            }
            _ => (),
        }
        self.choice = Some(pick);
        Ok(input)
    }
}
pub fn edit(s: &State, f: &Form, input: &str) -> Result<Draft> {
    let m = s.project.model();
    let mut d = Draft::default();
    let cfg = &m.stress_cfg;
    if f.choice == Some(Pick::Batch) {
        ensure!(
            !f.candidates.is_empty(),
            "一括採用できる未指定のRC大梁がありません"
        );
        let mut ids = Vec::new();
        for &(id, side) in &f.candidates {
            ensure!(
                m.slab_attachment(id).is_none()
                    && slab_attachment_candidate(m, id) == Ok(Some(side)),
                "配置が変わりました。再確認してください"
            );
            let mut set = m.girder_slab(id);
            set.sides = Some(side);
            d.ops.push(Box::new(SetSlabAttachment::new(set)));
            ids.push(format!(
                "#{} {} {}倍",
                id.0,
                slab_name(Some(side)),
                side.factor()
            ));
        }
        d.text = format!("取付きを一括採用　{}本　{}", ids.len(), ids.join("、"));
        return Ok(d);
    }
    if f.page == Page::Common {
        let op: Edit = match f.choice {
            Some(Pick::Zones(v)) => Box::new(SetRigidZones {
                enabled: v,
                consider_walls: cfg.rigid_zone_consider_walls,
                full_span_girder_loads: cfg.full_span_girder_loads,
            }),
            Some(Pick::Walls(v)) => Box::new(SetRigidZones {
                enabled: cfg.consider_rigid_zones,
                consider_walls: v,
                full_span_girder_loads: cfg.full_span_girder_loads,
            }),
            Some(Pick::Torsion(mode)) => Box::new(SetGirderTorsion { mode }),
            Some(Pick::CommonPanel(mode)) => Box::new(SetPanelZoneMode { mode }),
            _ => bail!("変更する共通条件を選択してください"),
        };
        d.text = match f.choice {
            Some(Pick::Zones(v)) => {
                format!("建物共通　剛域を{}", if v { "考慮" } else { "無効化" })
            }
            Some(Pick::Walls(v)) => format!("剛域算定で壁を{}", if v { "考慮" } else { "除外" }),
            Some(Pick::Torsion(v)) => format!(
                "i 端ねじりを{}",
                if v == GirderTorsionMode::Keep {
                    "保持"
                } else {
                    "自動解放"
                }
            ),
            Some(Pick::CommonPanel(v)) => format!(
                "仕口パネルを{}（個別指定を優先）",
                if v.is_enabled() {
                    "生成"
                } else {
                    "生成しない"
                }
            ),
            _ => unreachable!(),
        };
        d.ops.push(op);
        return Ok(d);
    }
    let e = target(s)?;
    let id = e.id;
    let member = &s.project.members[s.selected.unwrap()];
    d.select.push(member.key.clone());
    d.lines.push(member.reference.clone());
    match f.page {
        Page::Zone => {
            d = attributes::edit(
                s,
                Property::Zone,
                usize::from(f.choice == Some(Pick::Reset)),
                [false; 8],
                input,
            )?
        }
        Page::Panels => {
            let Some(Pick::Joint(side, mode)) = f.choice else {
                bail!("変更する接合部と生成条件を選んでください")
            };
            let node = e.nodes[side];
            let mut entries = m.panel_overrides.clone();
            entries.retain(|(n, _)| *n != node);
            if let Some(v) = mode {
                entries.push((node, v));
            }
            d.ops.push(Box::new(SetPanelOverrides(entries)));
            d.text = format!("節点 #{} の仕口パネルを変更", node.0);
        }
        Page::Slab => {
            let Some(Pick::Slab(v)) = f.choice else {
                bail!("個別指定または一括採用を選択してください")
            };
            ensure!(m.is_rc_rect_girder(id), "RC矩形大梁を選んでください");
            let mut set = m.girder_slab(id);
            set.sides = v;
            set.bending_factor = if let Some(side) = v {
                let value = if input.trim().is_empty() {
                    side.factor()
                } else {
                    numbers::<1>(input)?[0]
                };
                ensure!(
                    value > 0.,
                    "スラブによる強軸曲げ剛性倍率は正の値を入力してください"
                );
                (value != side.factor()).then_some(value)
            } else {
                None
            };
            d.ops.push(Box::new(SetSlabAttachment::new(set)));
            d.text = format!(
                "大梁 #{}　取付き {}（全長に{}倍）",
                id.0,
                slab_name(v),
                set.factor()
            );
        }
        Page::Factors | Page::Ends => {
            let mut a = m.elastic_member(id);
            if f.page == Page::Factors {
                a.factors = if f.choice == Some(Pick::Reset) {
                    [1.; 6]
                } else {
                    numbers(input)?
                };
                d.text = format!("部材 #{}　弾性剛性倍率 {:?}", id.0, a.factors);
            } else {
                let Some(Pick::Rotation(axis, k)) = f.choice else {
                    bail!("回転方向と材端条件を選択してください")
                };
                let c = match k {
                    0 => None,
                    1 => Some(End::Fixed),
                    2 => Some(End::Pinned),
                    _ => Some(End::SemiRigid {
                        k_theta: numbers::<1>(input)?[0],
                    }),
                };
                a.rotations[f.side][axis] = c;
                d.text = format!(
                    "部材 #{}　{}端 {}　{}",
                    id.0,
                    ["i", "j"][f.side],
                    ["ねじり", "弱軸", "強軸"][axis],
                    label(c)
                );
            }
            let mut entries = m.elastic_members.clone();
            entries.retain(|v| v.elem != id);
            if a != ElasticMember::new(id) {
                entries.push(a);
            }
            d.ops.push(Box::new(SetElasticMembers(entries)));
        }
        Page::Common => unreachable!(),
    }
    let mut next = m.clone();
    for op in &d.ops {
        op.apply(&mut next);
    }
    next.validate_elastic_members()
        .map_err(anyhow::Error::msg)?;
    next.validate_panel_overrides()
        .map_err(anyhow::Error::msg)?;
    if matches!(f.page, Page::Zone | Page::Panels) {
        d.text.push('\n');
        d.text.push_str(
            &detail(&next, id, f.page).unwrap_or_else(|e| format!("準備計算 Error　{e}")),
        );
    }
    Ok(d)
}
#[cfg(test)]
mod tests {
    use super::*;
    fn girder() -> State {
        let mut s = State::default();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        s
    }
    #[test]
    fn 独立した剛域と回転ばねと節点別パネルを取り消し再実行し保存する() {
        let mut s = girder();
        let id = target(&s).unwrap().id;
        for (page, choice, input) in [
            (Page::Zone, None, "auto,120,50,auto"),
            (Page::Ends, Some(Pick::Rotation(1, 3)), "1200000000"),
            (Page::Factors, None, "1,2,3,4,5,6"),
            (Page::Panels, Some(Pick::Joint(0, Some(Panel::None))), ""),
        ] {
            let (mut f, _) = Form::begin(&s, page);
            f.choice = choice;
            let d = edit(&s, &f, input).unwrap();
            s.project.commit(d.ops, "解析条件").unwrap();
        }
        s.project.history(false).unwrap();
        assert!(s.project.model().panel_overrides.is_empty());
        s.project.history(true).unwrap();
        let path = std::env::temp_dir().join(format!("sepika-frame-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        let m = p.model();
        let el = m.element(id).unwrap();
        use ZoneSource::{Auto, Manual};
        assert_eq!(el.rigid_zone.sources(), [[Auto, Manual], [Manual, Auto]]);
        let z = preview(m, id).unwrap().zone;
        assert_eq!([z.length_j, z.local_z_lengths_mm()[0]], [120., 50.]);
        assert_eq!(m.panel_mode(el.nodes[0]), Panel::None);
        assert_eq!(
            m.elastic_member(id).rotations[0],
            [None, Some(End::SemiRigid { k_theta: 1.2e9 }), None]
        );
        assert_eq!(m.elastic_member(id).factors, [1., 2., 3., 4., 5., 6.]);
    }
    #[test]
    fn 剛性とばねの無効値は確定前に拒否する() {
        let s = girder();
        let (mut f, _) = Form::begin(&s, Page::Factors);
        for v in ["0,1,1,1,1,1", "1,1,1,1,-1,1", "1,1,NaN,1,1,1"] {
            assert!(edit(&s, &f, v).is_err());
        }
        f.page = Page::Ends;
        f.choice = Some(Pick::Rotation(0, 3));
        assert!(edit(&s, &f, "0").is_err());
    }
}
