use super::*;

#[derive(Default)]
pub struct Form {
    pub member: Option<SecondaryMemberId>,
    pub reference: Option<SupportMemberId>,
    pub action: usize,
    pub direction: usize,
    pub levels: Vec<usize>,
    pub vector: Vec<Coord>,
    pub revision: u64,
    pub sample: Option<SlabPlate>,
    pub eyedropper: bool,
}

pub fn distribution(plate: &SlabPlate) -> &'static str {
    match plate.method {
        DistributionMethod::TriTrapezoid => "三角形・台形",
        DistributionMethod::TwoWayGrid => "二方向分割",
        DistributionMethod::OneWay => "一方向",
        DistributionMethod::TributaryArea => "負担面積",
    }
}

pub fn label(s: SupportMemberId) -> String {
    match s {
        SupportMemberId::Primary(id) => format!("#{}", id.0),
        SupportMemberId::Secondary(id) => format!("B{}", id.0),
    }
}
fn describe(m: &Model, id: SecondaryMemberId) -> String {
    let Some(b) = m.secondary_member(id) else {
        return "小梁なし".into();
    };
    let details = b
        .ends
        .anchors()
        .iter()
        .map(|a| {
            let len = m
                .support_member_axis(a.support)
                .map_or(0., |(u, v)| dist(u, v));
            format!("{} {:.1} mm", label(a.support), a.position * len)
        })
        .collect::<Vec<_>>()
        .join(" → ");
    format!("B{}　{details}", id.0)
}

impl Form {
    pub fn begin(
        &mut self,
        s: &State,
        mode: &mut usize,
        section: &mut Option<SectionId>,
    ) -> String {
        self.revision = batch::revision(s);
        if s.selection.len() != 1 {
            return String::new();
        }
        self.reference = s.selected.and_then(|i| s.project.members[i].support);
        if let Some(SupportMemberId::Secondary(id)) = self.reference {
            let m = s.project.model();
            if let Some(g) = m.beam_layouts.iter().find(|g| g.slots.contains(&Some(id))) {
                self.member = Some(id);
                self.action = 1;
                *mode = g.slots.len() + 1;
                *section = m.secondary_member(id).and_then(|b| b.section);
                use BeamDirection::*;
                self.direction = match g.direction {
                    X => 0,
                    Y => 1,
                    Parallel(r) | Perpendicular(r) => {
                        self.reference = Some(r);
                        if matches!(g.direction, Parallel(_)) {
                            2
                        } else {
                            3
                        }
                    }
                    Angle(v) => {
                        self.direction = 4;
                        return v.to_string();
                    }
                    Free([x, y]) => {
                        self.vector = vec![[0.; 3], [x, y, 0.]];
                        5
                    }
                };
            }
        }
        String::new()
    }

    pub fn summary(&self, m: &Model) -> String {
        let Some(id) = self.member else {
            return String::new();
        };
        let Some(g) = m.beam_layouts.iter().find(|g| g.slots.contains(&Some(id))) else {
            return "グループを選択し直してください".into();
        };
        let mut lines = vec![format!(
            "B{} を選択　1/{}　支持材 i 端から",
            id.0,
            g.slots.len() + 1
        )];
        if let Some(p) = m.assignment_region_boundary_coords(&g.boundary) {
            let xy = p.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>();
            let ([x, y], [u, v]) = sepika_app::geometry::polygon::bounding_box(&xy);
            lines.push(format!("範囲 X {x:.0}〜{u:.0} / Y {y:.0}〜{v:.0} mm"));
        }
        lines.extend(g.slots.iter().flatten().map(|&i| describe(m, i)));
        lines.join("\n")
    }

    pub fn beam(
        &self,
        s: &State,
        r: Option<&Region>,
        section: Option<SectionId>,
        divisions: usize,
        input: &str,
    ) -> Result<Draft> {
        ensure!(
            self.revision == batch::revision(s),
            "モデルが変わりました。小梁を選び直してください"
        );
        let mut description = String::new();
        let cmd = if self.action >= 2 {
            let member = self
                .member
                .ok_or_else(|| anyhow!("グループ内の小梁を選択してください"))?;
            let shift_mm = if input.trim().is_empty() {
                0.
            } else {
                input.trim().parse()?
            };
            description = format!(
                "B{}　{}解除　移動 {shift_mm:+} mm",
                member.0,
                if self.action == 3 { "全体" } else { "一本" }
            );
            EditBeamLayout::Release {
                member,
                all: self.action == 3,
                shift_mm,
            }
        } else {
            use BeamDirection::*;
            let direction = match self.direction {
                0 => X,
                1 => Y,
                2 | 3 => {
                    let r = self
                        .reference
                        .ok_or_else(|| anyhow!("基準材を選択してから小梁を開始してください"))?;
                    if self.direction == 2 {
                        Parallel(r)
                    } else {
                        Perpendicular(r)
                    }
                }
                4 => Angle(
                    input
                        .trim()
                        .parse()
                        .map_err(|_| anyhow!("X 軸からの角度を度で入力してください"))?,
                ),
                _ => {
                    let [a, b] = self.vector[..] else {
                        bail!("方向を定める2点を伏図で指定してください")
                    };
                    Free([b[0] - a[0], b[1] - a[1]])
                }
            };
            if self.action == 1 {
                EditBeamLayout::Resize {
                    member: self
                        .member
                        .ok_or_else(|| anyhow!("小梁を選択してください"))?,
                    divisions,
                    direction,
                    section,
                }
            } else {
                let r = r.ok_or_else(|| anyhow!("伏図の配置範囲を指定してください"))?;
                let RegionId::Floor(id) = r.id else {
                    bail!("床板割当領域を選択してください")
                };
                let mut regions = vec![id];
                description = format!("{} → 領域 {}　", s.project.level(s.level), id.0);
                for &level in &self.levels {
                    if level == s.level {
                        continue;
                    }
                    let m = s.project.model();
                    let story = m
                        .stories
                        .get(level)
                        .ok_or_else(|| anyhow!("対象階を選び直してください"))?;
                    let dest =
                        EditBeamLayout::corresponding_region(m, id, story.id).ok_or_else(|| {
                            anyhow!(
                                "{}　配置範囲の重心に対応する領域を一つに特定できません",
                                story.name
                            )
                        })?;
                    ensure!(
                        !regions.contains(&dest),
                        "{}　配置範囲の中心に対応する領域を一つに特定できません",
                        s.project.level(level)
                    );
                    regions.push(dest);
                    description += &format!("{} → 領域 {}　", s.project.level(level), dest.0);
                }
                EditBeamLayout::Place {
                    regions,
                    divisions,
                    direction,
                    section,
                }
            }
        };
        preview(&s.project, cmd, &description)
    }

    pub fn sample(&mut self, m: &Model, r: &Region) -> Result<Option<SectionId>> {
        let RegionId::Floor(id) = r.id else {
            bail!("床板を指定してください")
        };
        let src = m
            .floor_assignment_region(id)
            .and_then(|r| r.assignment.plate())
            .and_then(|id| m.slab(id))
            .ok_or_else(|| anyhow!("割当済みの床板を指定してください"))?;
        let mut plate = src.plate.clone();
        plate.fixed_reinforcement = None;
        plate.top_reinforcement = None;
        self.eyedropper = false;
        let section = plate.section;
        self.sample = Some(plate);
        Ok(section)
    }
}

pub fn preview(p: &Project, cmd: EditBeamLayout, description: &str) -> Result<Draft> {
    let before = p.model();
    let mut d = Draft::default();
    let mut text = vec![description.to_owned()];
    match &cmd {
        EditBeamLayout::Place { divisions, .. } | EditBeamLayout::Resize { divisions, .. } => {
            text.push(format!("1/{divisions} 等分"))
        }
        EditBeamLayout::Release { .. } => {}
    }
    d.ops.push(Box::new(cmd));
    let after = d.preview(p)?;
    for b in after.beams() {
        if before
            .secondary_member(b.id)
            .is_some_and(|old| old.ends == b.ends)
        {
            continue;
        }
        if let Some((a, z)) = after.secondary_member_end_points(b) {
            d.lines.push(vec![a, z]);
            d.select.push(format!("B{}", b.id.0));
            text.push(describe(&after, b.id));
        }
    }
    for b in before
        .beams()
        .filter(|b| after.secondary_member(b.id).is_none())
    {
        text.push(format!("B{} を除去", b.id.0));
    }
    for r in &before.floor_assignment_regions.regions {
        if after.floor_assignment_region(r.id).is_none() && !r.assignment.is_unset() {
            text.push(format!(
                "継承元 {}　{}",
                r.id.0,
                assignment_label(&r.assignment)
            ));
        }
    }
    for r in &after.floor_assignment_regions.regions {
        if before.floor_assignment_region(r.id).is_none() && !r.assignment.is_unset() {
            let spec = r
                .assignment
                .plate()
                .and_then(|id| after.slab(id))
                .map(|s| {
                    let height = s.vertical_eccentricity_mm.map_or_else(
                        || "高さ未入力".to_owned(),
                        |v| format!("{} {v:+} mm", loads::datum_label(s.plate.datum)),
                    );
                    format!(
                        "{}　仕上げ {} kN/m²　{}　{}　{height}",
                        s.section().and_then(|id| after.section(id)).map_or_else(
                            || "断面未割当".to_owned(),
                            |s| s.display_name().to_string()
                        ),
                        loads::area_load_label(s.plate.finish_intensity()),
                        loads::usage_label(s.plate.usage),
                        distribution(&s.plate)
                    )
                })
                .unwrap_or_else(|| "版なし".into());
            text.push(format!("→ 領域 {} に {spec}", r.id.0));
            if let Some(q) = after.floor_assignment_region_coords(r.id) {
                d.lines.push(q)
            }
        }
    }
    d.text = text.join("\n");
    Ok(d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::Selection;

    fn bay() -> State {
        let mut s = State::default();
        s.load(frame("9000 / 6000 / 3500", 0).unwrap());
        s
    }
    fn thirds(s: &mut State) -> SecondaryMemberId {
        let region = regions(s, View::Plan).remove(0);
        let d = divide(&s.project, &region, Some(SectionId(2)), 3, false).unwrap();
        s.project.commit(d.ops, "三等分").unwrap();
        s.project.model().beam_layouts[0].slots[0].unwrap()
    }
    fn resize(member: SecondaryMemberId, divisions: usize) -> EditBeamLayout {
        EditBeamLayout::Resize {
            member,
            divisions,
            direction: BeamDirection::Y,
            section: Some(SectionId(2)),
        }
    }
    fn xs(m: &Model) -> Vec<i32> {
        let mut v = m
            .beams()
            .map(|b| m.secondary_member_end_points(b).unwrap().0[0].round() as i32)
            .collect::<Vec<_>>();
        v.sort();
        v
    }
    #[test]
    fn 保存後の等分規則を変更して取消と再実行で本数と支持位置を戻す() {
        let mut s = bay();
        let id = thirds(&mut s);
        let path = std::env::temp_dir().join(format!("layout-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        s.load(Project::open(path.clone()).unwrap());
        std::fs::remove_file(path).unwrap();
        let d = preview(&s.project, resize(id, 2), "").unwrap();
        assert_eq!(xs(s.project.model()), [3000, 6000]);
        s.project.commit(d.ops, "二等分").unwrap();
        assert_eq!(xs(s.project.model()), [4500]);
        s.project.history(false).unwrap();
        assert_eq!(xs(s.project.model()), [3000, 6000]);
        assert_eq!(s.project.model().beam_layouts[0].slots[0], Some(id));
        s.project.history(true).unwrap();
        assert_eq!(xs(s.project.model()), [4500]);
    }
    #[test]
    fn 一本だけ移動後の重複は確定せず全体解除でも部材は残る() {
        let mut s = bay();
        let id = thirds(&mut s);
        s.project
            .commit(
                vec![Box::new(EditBeamLayout::Release {
                    member: id,
                    all: false,
                    shift_mm: 1500.,
                })],
                "個別移動",
            )
            .unwrap();
        let g = &s.project.model().beam_layouts[0];
        assert_eq!(g.slots[0], None);
        let other = g.slots[1].unwrap();
        let reason = s
            .project
            .commit(vec![Box::new(resize(other, 2))], "重複")
            .unwrap_err();
        assert!(reason.to_string().contains("4500"), "{reason}");
        assert_eq!(xs(s.project.model()), [4500, 6000]);
        s.project
            .commit(
                vec![Box::new(EditBeamLayout::Release {
                    member: other,
                    all: true,
                    shift_mm: 0.,
                })],
                "全体解除",
            )
            .unwrap();
        assert!(s.project.model().beam_layouts.is_empty());
        assert_eq!(xs(s.project.model()), [4500, 6000]);
    }
    #[test]
    fn 配筋のある床板は分割せず版なしと異なる仕様の統合も止める() {
        let mut s = bay();
        let r = regions(&s, View::Plan).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
        s.project.commit(vec![op], "床板").unwrap();
        s.project
            .commit(
                vec![Box::new(SetSlabTopReinforcement {
                    id: SlabId(0),
                    layout: Some(SlabTopReinforcement {
                        monolithic_pour: "A".into(),
                        straight_bars: vec![],
                    }),
                })],
                "上端筋",
            )
            .unwrap();
        assert!(
            divide(&s.project, &r, None, 2, true)
                .err()
                .unwrap()
                .to_string()
                .contains("配筋")
        );
        assert!(s.project.model().slabs[0].plate.top_reinforcement.is_some());
        assert_eq!(s.project.model().beams().count(), 0);
        s.project.history(false).unwrap();
        let member = thirds(&mut s);
        let r = regions(&s, View::Plan).remove(0);
        let op = plate(s.project.model(), &r, None, 1).unwrap();
        s.project.commit(vec![op], "版なし").unwrap();
        assert!(preview(&s.project, resize(member, 2), "").is_err());
        assert_eq!(s.project.model().slabs.len(), 2);
        assert_eq!(s.project.model().beams().count(), 2);
    }
    #[test]
    fn 複数階は各階の支持材で再配置し直交小梁を小梁へ取り付ける() {
        let mut s = State::default();
        s.load(frame("7200 / 6000 / 3500,3500", 0).unwrap());
        s.set_level(1);
        let r = regions(&s, View::Plan).remove(0);
        let f = Form {
            revision: batch::revision(&s),
            direction: 1,
            levels: vec![2],
            ..Default::default()
        };
        let d = f.beam(&s, Some(&r), Some(SectionId(2)), 3, "").unwrap();
        s.project.commit(d.ops, "二階分").unwrap();
        assert_eq!(xs(s.project.model()), [2400, 2400, 4800, 4800]);
        let r = regions(&s, View::Plan)
            .into_iter()
            .find(|r| {
                r.edges
                    .iter()
                    .filter(|(s, _)| matches!(s, SupportMemberId::Secondary(_)))
                    .count()
                    == 2
            })
            .unwrap();
        let reference = r
            .edges
            .iter()
            .map(|e| e.0)
            .find(|s| matches!(s, SupportMemberId::Secondary(_)))
            .unwrap();
        let f = Form {
            revision: batch::revision(&s),
            direction: 3,
            reference: Some(reference),
            ..Default::default()
        };
        let d = f.beam(&s, Some(&r), Some(SectionId(2)), 2, "").unwrap();
        s.project.commit(d.ops, "小梁受け").unwrap();
        let m = s.project.model();
        assert!(m.beams().any(|b| {
            b.ends
                .anchors()
                .iter()
                .all(|a| matches!(a.support, SupportMemberId::Secondary(_)))
        }));
        assert_eq!(m.beam_layouts.len(), 3);
    }
    #[test]
    fn 分割と再統合で仕上荷重の総量と高さを保ちスポイトでは高さを複写しない() {
        let mut s = bay();
        let r = regions(&s, View::Plan).remove(0);
        let spec = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
        s.project
            .commit(
                vec![
                    spec,
                    Box::new(SetSlabLoads {
                        id: SlabId(0),
                        loads: vec![AreaLoad {
                            kind: "仕上げ".into(),
                            value: 0.002,
                        }],
                    }),
                    Box::new(SetSlabDatum {
                        placement: SetSlabPlacement {
                            id: SlabId(0),
                            reference_story: Some(StoryId(1)),
                            vertical_eccentricity_mm: Some(30.),
                        },
                        datum: SlabDatum::Sl,
                    }),
                ],
                "床板",
            )
            .unwrap();
        let id = thirds(&mut s);
        let check = |m: &Model, count| {
            assert_eq!(m.slabs.len(), count);
            let mut sum = 0.;
            for slab in &m.slabs {
                let p = m.resolved_slab_placement(slab.id).unwrap();
                assert_eq!(p.top_z_mm, 3530.);
                let xy = p
                    .top_boundary
                    .iter()
                    .map(|p| [p[0], p[1]])
                    .collect::<Vec<_>>();
                sum += sepika_app::geometry::polygon::area(&xy) * slab.plate.finish_intensity();
            }
            assert!((sum - 108000.).abs() < 1e-6);
        };
        check(s.project.model(), 3);
        s.project
            .commit(vec![Box::new(resize(id, 2))], "二等分")
            .unwrap();
        check(s.project.model(), 2);
        let rs = regions(&s, View::Plan);
        let mut f = Form::default();
        assert_eq!(
            f.sample(s.project.model(), &rs[0]).unwrap(),
            Some(SectionId(5))
        );
        let RegionId::Floor(dest) = rs[1].id else {
            panic!()
        };
        let unset = plate(s.project.model(), &rs[1], None, 2).unwrap();
        s.project.commit(vec![unset], "未設定").unwrap();
        s.project
            .commit(
                vec![Box::new(ApplySlabSpec {
                    region: dest,
                    plate: f.sample.unwrap(),
                })],
                "スポイト",
            )
            .unwrap();
        let slab = s.project.model().slabs.last().unwrap();
        assert_eq!(slab.reference_story, None);
        assert_eq!(slab.vertical_eccentricity_mm, None);
        assert_eq!(slab.plate.datum, SlabDatum::Fl);
        assert_eq!(slab.plate.finish_intensity(), 0.002);
        s.project.history(false).unwrap();
        assert!(
            s.project
                .model()
                .floor_assignment_region(dest)
                .unwrap()
                .assignment
                .is_unset()
        );
    }

    #[test]
    fn 方向の二点と角度指定の配置が一致する() {
        let s = bay();
        let r = regions(&s, View::Plan).remove(0);
        let mut f = Form {
            revision: batch::revision(&s),
            direction: 5,
            vector: vec![[10., 20., 0.], [20., 30., 0.]],
            ..Default::default()
        };
        let free = f.beam(&s, Some(&r), None, 2, "").unwrap();
        f.direction = 4;
        let angle = f.beam(&s, Some(&r), None, 2, "45").unwrap();
        for d in [free, angle] {
            let mut line = d.lines[0].clone();
            line.sort_by(|a, b| a[0].total_cmp(&b[0]));
            assert!(dist(line[0], [1500., 0., 3500.]) < 1e-6);
            assert!(dist(line[1], [7500., 6000., 3500.]) < 1e-6);
        }
    }
    #[test]
    fn 床上面は構造レベルと選択した支持梁のみに追従する() {
        let mut s = bay();
        let r = regions(&s, View::Plan).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
        s.project.commit(vec![op], "床板").unwrap();
        let set = |datum| {
            Box::new(SetSlabDatum {
                datum,
                placement: SetSlabPlacement {
                    id: SlabId(0),
                    reference_story: Some(StoryId(1)),
                    vertical_eccentricity_mm: Some(20.),
                },
            }) as Edit
        };
        s.project.commit(vec![set(SlabDatum::Sl)], "SL").unwrap();
        let mut m = s.project.model().clone();
        m.stories[1].sl_offset_mm = Some(-80.);
        assert_eq!(
            m.resolved_slab_placement(SlabId(0)).unwrap().top_z_mm,
            3440.
        );
        let support = r.edges[0].0;
        s.project
            .commit(vec![set(SlabDatum::Beam(support))], "梁上端")
            .unwrap();
        let mut m = s.project.model().clone();
        let z = m.slab_top_z_mm(SlabId(0)).unwrap();
        let SupportMemberId::Primary(id) = support else {
            panic!()
        };
        m.elements[id.index()].end_offsets_mm = [[0., 0., 100.]; 2];
        assert_eq!(m.slab_top_z_mm(SlabId(0)).unwrap(), z + 100.);
        m.elements[id.index()].end_offsets_mm[0][2] = 0.;
        assert!(m.slab_top_z_mm(SlabId(0)).is_err());
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().slabs[0].plate.datum, SlabDatum::Sl);
    }
    #[test]
    fn 連続バルコニーの折点を梁境界で補間し一括変更後に個別編集できる() {
        let mut s = State::default();
        s.load(frame("4000,5000 / 6000 / 3500", 0).unwrap());
        let picked = s
            .project
            .members
            .iter()
            .enumerate()
            .filter(|(_, m)| {
                m.kind == "大梁" && m.reference.iter().all(|p| p[1] == 0. && p[2] > 0.)
            })
            .map(|(i, _)| i)
            .collect::<Vec<_>>();
        assert_eq!(picked.len(), 2);
        s.select(picked, Selection::Replace);
        let mut form = edge::fields(&s, None).unwrap();
        form.mode = 1;
        form.whole = true;
        form.input = "0:900,9000:1800 0.6 1.8 0.6 1".into();
        let d = edge::edit(&s, &form).unwrap();
        s.project.commit(d.ops, "連続バルコニー").unwrap();
        let m = s.project.model();
        assert_eq!(m.edge_slabs.len(), 2);
        assert!(m.edge_slabs[0].group.is_some());
        let shapes = m.resolve_edge_slabs().unwrap();
        for shape in shapes {
            assert!(
                shape
                    .free_tip
                    .iter()
                    .any(|p| p[0] == 4000. && p[1] == -1300.)
            )
        }
        let mut form = edge::fields(&s, Some(0)).unwrap();
        form.whole = true;
        form.input = "* 0.6 1.8 0.6 120x900".into();
        s.project
            .commit(edge::edit(&s, &form).unwrap().ops, "一括")
            .unwrap();
        assert!(
            s.project
                .model()
                .edge_slabs
                .iter()
                .all(|r| matches!(r.tip, EdgeTip::Upstand { .. }))
        );
        let mut form = edge::fields(&s, Some(0)).unwrap();
        form.input = edge::change_vertex(
            &s,
            Some(0),
            &form.input,
            false,
            2,
            Some([2000., -1500., 3500.]),
        )
        .unwrap();
        s.project
            .commit(edge::edit(&s, &form).unwrap().ops, "個別")
            .unwrap();
        let shapes = s.project.model().resolve_edge_slabs().unwrap();
        assert_eq!(shapes[0].free_tip.len(), 3);
        assert_eq!(shapes[1].free_tip.len(), 2);
    }
}
