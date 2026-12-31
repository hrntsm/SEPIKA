use crate::{
    project::{Coord, Member, Project},
    state::{State, View},
};
use anyhow::{Result, anyhow, bail, ensure};
use sepika_app::{
    edit::*,
    geometry::{FrameSpec, vec3::dist},
    ids::*,
    model::*,
};

pub mod arrangement;
pub mod attributes;
pub mod batch;
pub mod brace;
pub mod column_base;
pub mod connections;
pub mod edge;
pub mod floors;
pub mod foundation;
pub mod frame;
pub mod girder_run;
pub mod layout;
pub mod levels;
pub mod loads;
pub mod materials;
pub mod profile;
pub mod sections;
pub mod splice;
pub mod transform;
pub mod wall;
pub mod weights;
use attributes::Property;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Tool {
    Loads(loads::Kind),
    Weight(bool),
    Foundation,
    ColumnBase,
    Levels,
    Frame(frame::Page),
    Materials,
    Repair,
    Crossing,
    GirderRun,
    Attachment(usize),
    Attribute(Property),
    Column,
    Girder,
    Brace,
    Beam,
    Post,
    Slab,
    Edge,
    Wall,
    Assign,
    Resize,
    Profile,
    Splice,
    Duplicate,
    Ends,
    Offset,
    Delete,
    New,
    Move,
    Transform(transform::Kind),
    Geometry,
    Sections,
    Copy,
    Grid,
}
impl Tool {
    pub fn name(self) -> &'static str {
        match self {
            Self::Loads(k) => k.name(),
            Self::ColumnBase => "柱脚リスト",
            Self::Frame(_) => "解析条件",
            Self::Materials => "材料",
            Self::Levels => "階・剛床",
            Self::Foundation => "基礎・支点",
            Self::Weight(extra) => {
                if extra {
                    "付加重量"
                } else {
                    "自重算定条件"
                }
            }
            Self::Attribute(p) => p.name(),
            Self::Crossing => "交差部の接続",
            Self::GirderRun => "大梁の一本材",
            Self::Attachment(_) => "取付位置",
            Self::Repair => "未接続端の修正",
            Self::Column => "柱",
            Self::Girder => "大梁",
            Self::Brace => "ブレース",
            Self::Beam => "小梁",
            Self::Post => "間柱",
            Self::Slab => "床板",
            Self::Edge => "張出し床板",
            Self::Wall => "壁",
            Self::Assign => "断面割当",
            Self::Resize => "断面寸法",
            Self::Profile => "端部断面・ハンチ",
            Self::Splice => "鉄骨の継手",
            Self::Duplicate => "符号を分ける",
            Self::Ends => "端部断面",
            Self::Offset => "材端偏心",
            Self::Delete => "削除",
            Self::New => "架構作成",
            Self::Move => "節点移動",
            Self::Transform(k) => k.name(),
            Self::Sections => "断面登録・詳細編集",
            Self::Geometry => "通り芯・作図拘束",
            Self::Copy => "階複製",
            Self::Grid => "表入力",
        }
    }
    pub fn usage(self) -> Option<FrameSectionUse> {
        use FrameSectionUse as U;
        Some(match self {
            Self::Column => U::Column,
            Self::Girder => U::Girder,
            Self::Beam => U::Beam,
            Self::Brace => U::Brace,
            Self::Post => U::Post,
            Self::Slab | Self::Edge => U::Slab,
            Self::Wall => U::Wall,
            _ => return None,
        })
    }
    pub fn line(self) -> bool {
        matches!(
            self,
            Self::Column | Self::Girder | Self::Brace | Self::Move | Self::Transform(_)
        )
    }
    pub fn area(self) -> bool {
        matches!(self, Self::Beam | Self::Post | Self::Slab | Self::Wall)
    }
}
pub type Edit = Box<dyn EditCommand>;
#[derive(Default)]
pub struct Draft {
    pub ops: Vec<Edit>,
    pub lines: Vec<Vec<Coord>>,
    pub text: String,
    pub select: Vec<String>,
}

impl Draft {
    fn preview(&mut self, p: &Project) -> Result<Model> {
        let preview = p
            .session
            .preview_edits_preserving_assignments(std::mem::take(&mut self.ops))
            .map_err(anyhow::Error::msg)?;
        self.ops = preview.ops;
        Ok(preview.model)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Snap {
    pub point: SnapPoint,
    pub mm: Coord,
}
impl Snap {
    pub fn node_id(self) -> Result<NodeId> {
        if let SnapPoint::Node(n) = self.point {
            Ok(n)
        } else {
            bail!("既存節点を指定してください")
        }
    }
}

pub fn frame(input: &str, mode: usize) -> Result<Project> {
    let mut fields = input.split('/');
    let mut list = || -> Result<Vec<f64>> {
        let v = fields
            .next()
            .ok_or_else(|| anyhow!("X / Y / 階高 を入力してください"))?
            .split([',', '、', ' '])
            .filter(|s| !s.is_empty())
            .map(|s| s.parse::<f64>())
            .collect::<Result<Vec<_>, _>>()
            .map_err(|_| anyhow!("スパンと階高は mm で入力してください"))?;
        ensure!(
            !v.is_empty() && v.iter().all(|&x| x.is_finite() && x > 0.),
            "正のスパンと階高を入力してください"
        );
        Ok(v)
    };
    let (x_spans, y_spans, story_heights) = (list()?, list()?, list()?);
    ensure!(fields.next().is_none(), "入力は X / Y / 階高 の3項目です");
    use sepika_app::frame_input::initial::{InitialFrame, new_frame};
    let initial = match mode {
        0 => InitialFrame::Frame,
        1 => InitialFrame::Columns,
        2 => InitialFrame::Grid,
        3 => InitialFrame::Empty,
        _ => bail!("新規物件の種類を選択してください"),
    };
    let model = new_frame(
        FrameSpec {
            x_spans,
            y_spans,
            sl_offsets_mm: vec![Some(0.); story_heights.len() + 1],
            story_heights,
            ..Default::default()
        },
        initial,
    )
    .map_err(anyhow::Error::msg)?;
    Project::from_frame(model)
}
impl Project {
    pub fn beam_bolts(&mut self, cmd: &str) -> Result<String> {
        let fields = cmd.split_whitespace().collect::<Vec<_>>();
        let [_, symbol, grade, diameter, faces, count] = fields.as_slice() else {
            bail!("bolts 小梁符号 種類 径 摩擦面数 片端本数　例 bolts B1 F10T M20 1 3")
        };
        let bolt = match grade.to_ascii_uppercase().as_str() {
            "F10T" => HighStrengthBolt::F10T,
            "F8T" => HighStrengthBolt::F8TGalvanized,
            _ => bail!("F10T または F8T（溶融亜鉛めっき）を指定してください"),
        };
        let input = SecondaryBeamBoltConnection {
            bolt,
            diameter_mm: diameter
                .trim_start_matches(['M', 'm'])
                .parse()
                .map_err(|_| anyhow!("径を確認してください"))?,
            friction_surfaces: faces
                .parse()
                .map_err(|_| anyhow!("摩擦面数を確認してください"))?,
            count: count
                .parse()
                .map_err(|_| anyhow!("片端本数を確認してください"))?,
            nonstandard_friction_surface: false,
        };
        let text = format!(
            "{symbol}　{} M{}　{}面　片端{}本　{}",
            bolt.label(),
            input.diameter_mm,
            input.friction_surfaces,
            input.count,
            input.friction_surface_label()
        );
        let op = self
            .session
            .beam_bolt_edit(symbol, input)
            .map_err(anyhow::Error::msg)?;
        self.commit(vec![Box::new(op)], "小梁端部の高力ボルト")?;
        Ok(text)
    }

    pub fn commit(&mut self, ops: Vec<Edit>, label: &str) -> Result<()> {
        ensure!(!ops.is_empty(), "変更対象がありません");
        let changed = self
            .session
            .apply_edits_preserving_assignments(ops, label)
            .map_err(anyhow::Error::msg)?;
        ensure!(
            changed,
            "変更はありません。配置位置・支持先を確認してください"
        );
        self.refresh();
        Ok(())
    }
    pub fn can_history(&self, redo: bool) -> bool {
        let stack = &self.session.state().scoped.undo;
        if redo {
            stack.can_redo()
        } else {
            stack.can_undo()
        }
    }
    pub fn history(&mut self, redo: bool) -> Result<()> {
        ensure!(self.can_history(redo), "操作履歴がありません");
        let old = self.session.state().scoped.undo.revision();
        if redo {
            self.session.redo_action()
        } else {
            self.session.undo_action()
        }
        ensure!(
            self.session.state().scoped.undo.revision() != old,
            "履歴を反映できません"
        );
        self.refresh();
        Ok(())
    }
}

#[cfg(test)]
pub fn line(
    p: &Project,
    tool: Tool,
    a: Snap,
    b: Snap,
    section: Option<SectionId>,
) -> Result<Draft> {
    line_at(p, tool, a, b, section, [None, None])
}
pub fn line_at(
    p: &Project,
    tool: Tool,
    a: Snap,
    b: Snap,
    section: Option<SectionId>,
    bindings: [Option<connections::Binding>; 2],
) -> Result<Draft> {
    let model = p.model();
    let len = dist(a.mm, b.mm);
    ensure!(len > 1., "始点と終点が一致しています");
    let mut d = Draft {
        lines: vec![vec![a.mm, b.mm]],
        text: format!("{}　{len:.1} mm", tool.name()),
        ..Default::default()
    };
    if tool == Tool::Move {
        let node = a.node_id()?;
        ensure!(
            !model
                .nodes
                .iter()
                .any(|n| n.id != node && dist(n.coord, b.mm) < 1.),
            "移動先に節点があります。節点の統合は行いません"
        );
        d.select.extend(
            model
                .elements
                .iter()
                .filter(|e| e.nodes.contains(&node))
                .map(|e| format!("#{}", e.id.0)),
        );
        d.ops.push(Box::new(SetNodeCoord { node, coord: b.mm }));
        d.text = format!(
            "節点 #{}　接続 {} 件　移動 {len:.1} mm",
            node.0,
            model
                .elements
                .iter()
                .filter(|e| e.nodes.contains(&node))
                .count()
        );
        return Ok(d);
    }
    validate_span(p, tool, a, b)?;
    append_line(model, tool, [a, b], section, bindings, &mut d)?;
    Ok(d)
}

fn append_line(
    model: &Model,
    tool: Tool,
    [a, b]: [Snap; 2],
    section: Option<SectionId>,
    bindings: [Option<connections::Binding>; 2],
    d: &mut Draft,
) -> Result<()> {
    let (ids, connections) = connections::prepare_ends(model, tool, [a, b], bindings, d)?;
    let id = ElemId(model.elements.len() as u32);
    if tool == Tool::Brace {
        d.ops.push(horizontal_member(
            id,
            ElementKind::Brace,
            ids[0],
            ids[1],
            section,
        ));
    } else {
        let (cmd, _) = beam_command(model, a.point, b.point)
            .ok_or_else(|| anyhow!("同じ節点には配置できません"))?;
        d.ops.extend(cmd.children);
        if section.is_some() {
            d.ops
                .push(Box::new(SetElementSection { elem: id, section }))
        }
    }
    if connections != model.frame_connections {
        let mut trial = model.clone();
        trial.frame_connections.clone_from(&connections);
        for (n, point) in ids.into_iter().zip([a, b]) {
            if trial.node(n).is_none() {
                AddNode {
                    coord: point.mm,
                    restraint: Dof6Mask::FREE,
                }
                .apply(&mut trial);
            }
        }
        let topology = trial.frame_topology().map_err(anyhow::Error::msg)?;
        for link in &connections[model.frame_connections.len()..] {
            if let FrameConnection::Attachment { host, node, .. } = link {
                let spans = &topology.segments[host];
                if let Some(span) = spans.iter().find(|s| s.nodes[1] == *node) {
                    d.text.push_str(&format!(
                        "　#{} のi端から {:.1} mm・{} 区間",
                        host.0,
                        span.range_mm[1],
                        spans.len()
                    ));
                }
            }
        }
        d.ops.push(Box::new(SetFrameConnections(connections)));
    }
    d.select.push(format!("#{}", id.0));
    Ok(())
}

fn horizontal_member(
    id: ElemId,
    kind: ElementKind,
    na: NodeId,
    nb: NodeId,
    section: Option<SectionId>,
) -> Edit {
    Box::new(AddMember {
        elem: ElementData {
            id,
            kind,
            nodes: [na, nb].into_iter().collect(),
            section,
            local_axis: LocalAxis {
                ref_vector: [0., 0., 1.],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: Default::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.; 3]; 2],
            plastic_zone: None,
            spring: None,
        },
    })
}

fn validate_span(p: &Project, tool: Tool, a: Snap, b: Snap) -> Result<()> {
    let vertical = (a.mm[0] - b.mm[0]).hypot(a.mm[1] - b.mm[1]) < 1.;
    ensure!(
        vertical == (tool == Tool::Column),
        "柱は鉛直、大梁・ブレースは水平離れのある2点を指定してください"
    );
    for m in &p.members {
        if let [u, v] = m.reference[..] {
            ensure!(
                !((dist(a.mm, u) < 1. && dist(b.mm, v) < 1.)
                    || (dist(a.mm, v) < 1. && dist(b.mm, u) < 1.)),
                "{} と重複します",
                m.key
            );
            if tool == Tool::Column && m.element.is_some() && m.kind != "ブレース" {
                for q in [a.mm, b.mm] {
                    let du = dist(q, u);
                    let dv = dist(q, v);
                    ensure!(
                        du < 1. || dv < 1. || (du + dv - dist(u, v)).abs() > 1e-6,
                        "{} の途中への取付には部材分割が必要です。既存の端点を選んでください",
                        m.key
                    );
                }
            }
        }
    }

    if tool != Tool::Brace {
        ensure!(
            !p.model().nodes.iter().any(|n| between(a.mm, n.coord, b.mm)),
            "中間に節点があります。区間ごとに配置してください"
        );
    }
    Ok(())
}

fn between(a: Coord, q: Coord, b: Coord) -> bool {
    let u = dist(a, q);
    let v = dist(b, q);
    u >= 1. && v >= 1. && (u + v - dist(a, b)).abs() <= 1e-6
}

pub fn girder_row(p: &Project, a: Snap, b: Snap, section: Option<SectionId>) -> Result<Draft> {
    a.node_id()?;
    b.node_id()?;
    ensure!(
        (a.mm[2] - b.mm[2]).abs() <= 1e-6 && dist(a.mm, b.mm) > 1.,
        "同じ高さの両端の節点を指定してください"
    );
    let model = p.model();
    let mut sites = vec![a, b];
    sites.extend(
        model
            .nodes
            .iter()
            .filter(|n| between(a.mm, n.coord, b.mm))
            .map(|n| Snap {
                point: SnapPoint::Node(n.id),
                mm: n.coord,
            }),
    );
    sites.sort_by(|x, y| dist(x.mm, a.mm).total_cmp(&dist(y.mm, a.mm)));
    let mut d = Draft::default();
    for pair in sites.windows(2) {
        let (u, v) = (pair[0], pair[1]);
        ensure!(dist(u.mm, v.mm) > 1., "近接する節点を確認してください");
        validate_span(p, Tool::Girder, u, v)?;
        let id = ElemId((model.elements.len() + d.ops.len()) as u32);
        d.ops.push(horizontal_member(
            id,
            ElementKind::Beam,
            u.node_id()?,
            v.node_id()?,
            section,
        ));
        d.lines.push(vec![u.mm, v.mm]);
        d.select.push(format!("#{}", id.0));
    }
    d.text = format!(
        "大梁　独立した {} 本　全長 {:.1} mm",
        d.ops.len(),
        dist(a.mm, b.mm)
    );
    Ok(d)
}

pub fn point_at(model: &Model, mm: Coord) -> Result<Snap> {
    ensure!(
        mm.iter().all(|x| x.is_finite()),
        "有限の座標を指定してください"
    );
    let mut nodes = model.nodes.iter().filter(|n| dist(n.coord, mm) <= 1.);
    if let Some(n) = nodes.next() {
        ensure!(
            nodes.next().is_none(),
            "同位置に複数の節点があります。節点番号で指定してください"
        );
        Ok(Snap {
            point: SnapPoint::Node(n.id),
            mm: n.coord,
        })
    } else {
        Ok(Snap {
            point: SnapPoint::Grid(mm),
            mm,
        })
    }
}

pub fn below(s: &State, at: Snap) -> Result<Snap> {
    let model = s.project.model();
    let level = s
        .level
        .checked_sub(1)
        .ok_or_else(|| anyhow!("柱の上端となる階を選んでください"))?;
    let mut q = at.mm;
    q[2] = model.stories[level]
        .sl_mm()
        .ok_or_else(|| anyhow!("下階のSLが未設定です。軸組図で上下の節点を指定してください"))?;
    point_at(model, q)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RegionId {
    Floor(FloorPlateAssignmentRegionId),
    Wall(WallPlateAssignmentRegionId),
}
pub struct Region {
    pub id: RegionId,
    pub points: Vec<Coord>,
    pub state: &'static str,
    pub edges: Vec<(SupportMemberId, [f64; 2])>,
}
pub fn regions(s: &State, view: View) -> Vec<Region> {
    let m = s.project.model();
    let mut items = vec![];
    if view == View::Plan {
        for r in &m.floor_assignment_regions.regions {
            let Some(points) = m.floor_assignment_region_coords(r.id) else {
                continue;
            };
            let upper = points.iter().map(|p| p[2]).max_by(f64::total_cmp);
            let on = s.plan.as_ref().is_none_or(|f| {
                r.boundary.iter().any(|b| match b.support {
                    SupportMemberId::Primary(id) => {
                        f.elem_on.get(id.index()).copied().unwrap_or(false)
                    }
                    SupportMemberId::Secondary(id) => s.project.members.iter().any(|mem| {
                        mem.support == Some(SupportMemberId::Secondary(id)) && s.visible(mem, view)
                    }),
                }) || m.stories[s.level]
                    .sl_mm()
                    .zip(upper)
                    .is_some_and(|(a, b)| (a - b).abs() < 1.)
            });
            if on {
                items.push(Region {
                    id: RegionId::Floor(r.id),
                    points,
                    state: assignment_label(&r.assignment),
                    edges: r.boundary.iter().map(|b| (b.support, b.span)).collect(),
                });
            }
        }
    } else if view == View::Elevation {
        for r in &m.wall_assignment_regions.regions {
            let Some(points) = m.wall_assignment_region_coords(r.id) else {
                continue;
            };
            if s.elevation.as_ref().is_none_or(|f| {
                r.boundary.iter().all(|b| match b.support {
                    SupportMemberId::Primary(id) => {
                        f.elem_on.get(id.index()).copied().unwrap_or(false)
                    }
                    _ => points.iter().all(|&p| s.project.axes[s.axis].contains(p)),
                })
            }) {
                items.push(Region {
                    id: RegionId::Wall(r.id),
                    points,
                    state: assignment_label(&r.assignment),
                    edges: r.boundary.iter().map(|b| (b.support, b.span)).collect(),
                });
            }
        }
    }
    items
}
fn assignment_label<T>(a: &PlateAssignment<T>) -> &'static str {
    match a {
        PlateAssignment::Unset => "未設定",
        PlateAssignment::NoPlate => "版なし",
        PlateAssignment::Plate(_) => "割当済",
    }
}

pub fn plate(model: &Model, r: &Region, section: Option<SectionId>, mode: usize) -> Result<Edit> {
    let section = if mode == 0 {
        Some(section.ok_or_else(|| anyhow!("断面を指定してください"))?)
    } else {
        None
    };
    Ok(match r.id {
        RegionId::Floor(region) => match mode {
            1 => Box::new(SetFloorPlateRegionNoPlate { region }),
            2 => Box::new(UnsetFloorPlateRegion { region }),
            _ => {
                if let Some(id) = model
                    .floor_assignment_region(region)
                    .and_then(|r| r.assignment.plate())
                {
                    Box::new(SetSlabSection { id, section })
                } else {
                    Box::new(AssignSlabToFloorPlateRegion {
                        region,
                        plate: SlabPlate {
                            section,
                            ..Default::default()
                        },
                    })
                }
            }
        },
        RegionId::Wall(region) => match mode {
            1 => Box::new(SetWallPlateRegionNoPlate { region }),
            2 => Box::new(UnsetWallPlateRegion { region }),
            _ => {
                if let Some(id) = model
                    .wall_assignment_region(region)
                    .and_then(|r| r.assignment.plate())
                {
                    Box::new(SetWallPlateSection { id, section })
                } else {
                    Box::new(AssignWallPlateToRegion {
                        region,
                        section,
                        opening_weight: 0.,
                    })
                }
            }
        },
    })
}

#[cfg(test)]
pub fn divide(
    p: &Project,
    r: &Region,
    section: Option<SectionId>,
    divisions: usize,
    x_direction: bool,
) -> Result<Draft> {
    if let RegionId::Floor(id) = r.id {
        floors::preview(
            p,
            EditBeamLayout::Place {
                regions: vec![id],
                divisions,
                direction: if x_direction {
                    BeamDirection::X
                } else {
                    BeamDirection::Y
                },
                section,
            },
            "",
        )
    } else {
        divide_posts(p.model(), r, section, divisions, false, None)
    }
}

pub fn divide_posts(
    m: &Model,
    r: &Region,
    section: Option<SectionId>,
    divisions: usize,
    frame_post: bool,
    distance_mm: Option<f64>,
) -> Result<Draft> {
    ensure!((2..=12).contains(&divisions), "等分数を確認してください");
    ensure!(
        r.points.len() == 4 && r.edges.len() == 4,
        "等分配置は四辺の領域を選択してください"
    );
    ensure!(
        matches!(r.id, RegionId::Wall(_)),
        "間柱は壁版割当領域に配置してください"
    );
    let dir = 2;
    let along = |i: usize| {
        (r.points[(i + 1) % 4][dir] - r.points[i][dir]).abs()
            / dist(r.points[(i + 1) % 4], r.points[i]).max(1.)
    };
    let i = usize::from(along(0) > along(1));
    ensure!(
        (along(0) - along(1)).abs() > 1e-6,
        "架ける方向を特定できません"
    );
    let j = i + 2;
    let center = std::array::from_fn(|k| r.points.iter().map(|p| p[k]).sum::<f64>() / 4.);
    let parent = m
        .wall_regions
        .iter()
        .map(|a| SecondaryParent::Wall(a.id))
        .find(|p| p.contains_point(m, center))
        .unwrap_or(SecondaryParent::Unassigned);
    let anchor = |k: usize, t: f64| {
        let (support, [a, b]) = r.edges[k];
        SecondaryMemberAnchor {
            support,
            position: a + (b - a) * t,
        }
    };
    let mut d = Draft::default();
    let mut trial = frame_post.then(|| m.clone());
    let mut fractions = (1..divisions)
        .map(|n| n as f64 / divisions as f64)
        .collect::<Vec<_>>();
    if let Some(offset_mm) = distance_mm {
        let [a, b] = [r.points[i], r.points[(i + 1) % 4]];
        let width_mm = dist(a, b);
        ensure!(
            offset_mm > 0. && offset_mm < width_mm,
            "間柱の位置は領域の内側を指定してください"
        );
        let u = offset_mm / width_mm;
        fractions = vec![if a < b { u } else { 1. - u }];
    }
    for t in fractions {
        let mut anchors = [anchor(i, t), anchor(j, 1. - t)];
        let at = |a: SecondaryMemberAnchor| -> Result<(Coord, PostDistance)> {
            let (u, v) = m
                .support_member_axis(a.support)
                .ok_or_else(|| anyhow!("支持先を特定できません"))?;
            let point = std::array::from_fn(|k| u[k] + a.position * (v[k] - u[k]));
            Ok((point, PostDistance::from_anchor(u, v, a.position)))
        };
        let (p, start) = at(anchors[0])?;
        let (q, end) = at(anchors[1])?;
        let mut pts = vec![p, q];
        let mut post_distances = distance_mm.map(|_| [start, end]);
        if pts[0][2] > pts[1][2] {
            anchors.reverse();
            if let Some(pair) = &mut post_distances {
                pair.reverse();
            }
            pts.reverse()
        }
        if let Some(work) = &mut trial {
            ensure!(
                section
                    .and_then(|id| m.section(id))
                    .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Column)),
                "柱断面を指定してください"
            );
            let binding = |side: usize| -> Result<_> {
                let a = anchors[side];
                let SupportMemberId::Primary(id) = a.support else {
                    bail!("上下の支持先を大梁としてください")
                };
                ensure!(m.is_girder(id), "上下の支持先を大梁としてください");
                let position = post_distances
                    .map_or(AttachmentPosition::Ratio(a.position), |pair| {
                        pair[side].attachment()
                    });
                Ok(Some((id, position)))
            };
            let ends = [point_at(work, pts[0])?, point_at(work, pts[1])?];
            ensure!(
                ends.iter().zip(&pts).all(|(q, p)| dist(q.mm, *p) < 1e-6),
                "間柱の取付先近くに別の節点があります"
            );
            ensure!(
                !work.elements.iter().any(|e| e.nodes.len() == 2
                    && ends
                        .iter()
                        .all(|q| q.node_id().is_ok_and(|id| e.nodes.contains(&id)))),
                "同じ位置に部材があります"
            );
            let first = d.ops.len();
            let member = ElemId(work.elements.len() as u32);
            append_line(
                work,
                Tool::Column,
                ends,
                section,
                [binding(0)?, binding(1)?],
                &mut d,
            )?;
            for op in &d.ops[first..] {
                if let Some(reason) = op.apply_candidate(work).rejection() {
                    bail!("{reason}")
                }
            }
            work.frame_connections.push(FrameConnection::Post {
                member,
                restrained: [[true; 6]; 2],
            });
            work.validate_frame_connections()
                .map_err(anyhow::Error::msg)?;
            d.ops.push(Box::new(SetFrameConnections(
                work.frame_connections.clone(),
            )));
            d.lines.push(pts);
            continue;
        }
        d.lines.push(pts);
        d.ops.push(Box::new(PlaceSecondaryMember {
            post_distances,
            parent,
            kind: SecondaryMemberKind::Post,
            ends: SecondaryMemberEnds::Supported(anchors),
            section,
            name: String::new(),
        }));
    }
    let support = |id| match id {
        SupportMemberId::Primary(id) => format!("#{}", id.0),
        SupportMemberId::Secondary(id) => format!("P{}", id.0),
    };
    let role = if frame_post {
        "柱として解析・両端剛接　"
    } else {
        "荷重のみ伝達　"
    };
    let positions = distance_mm
        .map(|v| format!("始端から {v:.1} mm"))
        .unwrap_or_else(|| {
            format!(
                "1/{divisions} 等分　間隔 {:.1} mm",
                dist(r.points[i], r.points[(i + 1) % 4]) / divisions as f64
            )
        });
    d.text = format!(
        "{role}{positions}　{} 本　支持 {}・{}",
        d.lines.len(),
        support(r.edges[i].0),
        support(r.edges[j].0)
    );
    Ok(d)
}

pub fn member_usage(p: &Project, m: &Member) -> Option<FrameSectionUse> {
    use FrameSectionUse as U;
    p.section(m, 1)
        .and_then(|s| s.frame_use)
        .or_else(|| match m.kind {
            "柱" => Some(U::Column),
            "大梁" => Some(U::Girder),
            "小梁" => Some(U::Beam),
            "間柱" => Some(U::Post),
            "ブレース" => Some(U::Brace),
            "床板" => Some(U::Slab),
            "壁版" => Some(U::Wall),
            "柱・梁" if m.reference.len() == 2 => Some(
                if (m.reference[0][0] - m.reference[1][0])
                    .hypot(m.reference[0][1] - m.reference[1][1])
                    < 1.
                {
                    U::Column
                } else {
                    U::Girder
                },
            ),
            _ => None,
        })
}
pub fn numbers<const N: usize>(input: &str) -> Result<[f64; N]> {
    let nums = input
        .split([',', '、', ' '])
        .filter(|s| !s.is_empty())
        .map(|s| s.parse::<f64>())
        .collect::<Result<Vec<_>, _>>()
        .map_err(|_| anyhow!("数値をカンマで区切ってください"))?;
    ensure!(
        nums.iter().all(|x| x.is_finite()),
        "有限の数値を指定してください"
    );
    nums.try_into()
        .map_err(|_| anyhow!("数値を {N} 個入力してください"))
}
pub fn dimensions(s: &State) -> Result<(&Section, &'static str, String)> {
    ensure!(s.selection.len() == 1, "一つの部材を選択してください");
    let p = &s.project;
    let sec = p
        .section(&p.members[s.selected.unwrap()], 1)
        .ok_or_else(|| anyhow!("先に断面を割り当ててください"))?;
    let (help, v) = shape_fields(sec.shape.as_ref())?;
    Ok((sec, help, v))
}
fn shape_fields(shape: Option<&SectionShape>) -> Result<(&'static str, String)> {
    let (help, v) = match shape {
        Some(SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            root_r,
        }) => (
            "せい,幅,ウェブ厚,フランジ厚,フィレット半径",
            format!(
                "{height},{width},{web_thick},{flange_thick},{}",
                root_r.map(|r| r.to_string()).unwrap_or_default()
            ),
        ),
        Some(SectionShape::SteelBox {
            height,
            width,
            thick,
            horizontal_thick,
            corner_r,
        }) => (
            "せい,幅,縦板厚,横板厚,角R",
            format!(
                "{height},{width},{thick},{horizontal_thick},{}",
                corner_r.map(|r| r.to_string()).unwrap_or_default()
            ),
        ),
        Some(SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. }) => {
            ("幅,せい", format!("{b},{d}"))
        }
        Some(SectionShape::RcSlab { thickness } | SectionShape::RcWall { thickness, .. }) => {
            ("板厚", thickness.to_string())
        }
        _ => bail!("この断面形状の寸法編集は未対応です"),
    };
    Ok((help, v))
}
pub fn story_resize_member(s: &State) -> Option<ElemId> {
    let m = s.project.members.get(s.selected?)?;
    let SupportMemberId::Primary(id) = m.support? else {
        return None;
    };
    matches!(
        s.project.section(m, 1)?.frame_use,
        Some(FrameSectionUse::Girder | FrameSectionUse::Column | FrameSectionUse::Brace)
    )
    .then_some(id)
}

fn edited_shape(sec: &Section, input: &str) -> Result<SectionShape> {
    let mut new_shape = sec
        .shape
        .clone()
        .ok_or_else(|| anyhow!("断面形状がありません"))?;
    match &mut new_shape {
        SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            root_r,
        } => {
            let [h, b, w, f, r] = numbers(input)?;
            (*height, *width, *web_thick, *flange_thick, *root_r) = (h, b, w, f, Some(r));
        }
        SectionShape::SteelBox {
            height,
            width,
            thick,
            horizontal_thick,
            corner_r,
        } => {
            let [h, b, w, f, r] = numbers(input)?;
            (*height, *width, *thick, *horizontal_thick, *corner_r) = (h, b, w, f, Some(r));
        }
        SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
            [*b, *d] = numbers(input)?;
        }
        SectionShape::RcSlab { thickness } | SectionShape::RcWall { thickness, .. } => {
            [*thickness] = numbers(input)?
        }
        _ => bail!("寸法を編集できません"),
    }
    new_shape
        .input_section(sec.id, sec.name.clone())
        .map_err(anyhow::Error::msg)?;
    Ok(new_shape)
}
pub fn resize(s: &State, input: &str, story_only: bool) -> Result<Draft> {
    let (sec, _, _) = dimensions(s)?;
    let new_shape = edited_shape(sec, input)?;
    ensure!(
        sec.shape.as_ref() != Some(&new_shape),
        "寸法に変更がありません"
    );
    let mut d = Draft::default();
    d.select
        .push(s.project.members[s.selected.unwrap()].key.clone());
    if story_only {
        let id = story_resize_member(s)
            .ok_or_else(|| anyhow!("柱・大梁・ブレースのいずれかを選んでください"))?;
        let plan = StorySectionEdit::plan(s.project.model(), id, new_shape.clone())
            .map_err(anyhow::Error::msg)?;
        d.mark_section_targets(&s.project, sec.id, Some(&plan))?;
        d.text = format!(
            "{} の {}　{} 本のみ　{} → {}　{}",
            plan.floor,
            sec.name,
            d.lines.len(),
            sec.shape.as_ref().unwrap().dimension_label(),
            new_shape.dimension_label(),
            if plan.created {
                "階別断面を作成"
            } else {
                "階別断面を更新"
            }
        );
        d.ops.push(Box::new(plan.command));
        d.preview_section(&s.project, plan.target)?;
        return Ok(d);
    }
    d.mark_section_targets(&s.project, sec.id, None)?;
    d.text = format!(
        "{}　{} → {}　共有 {} 件",
        sec.display_name(),
        sec.shape.as_ref().unwrap().dimension_label(),
        new_shape.dimension_label(),
        d.lines.len()
    );
    d.ops.push(Box::new(EditSectionShape {
        section: sec.id,
        new_shape,
        frame_use: sec.frame_use,
    }));
    d.preview_section(&s.project, sec.id)?;
    Ok(d)
}

pub fn selected(
    s: &State,
    tool: Tool,
    section: Option<SectionId>,
    side: usize,
    input: &str,
) -> Result<Draft> {
    let p = &s.project;
    let model = p.model();
    ensure!(!s.selection.is_empty(), "対象の部材を選択してください");
    if tool == Tool::Delete && s.selection.iter().any(|&i| p.members[i].edge.is_some()) {
        let indices = s
            .selection
            .iter()
            .map(|&i| {
                p.members[i]
                    .edge
                    .ok_or_else(|| anyhow!("張出し床板は他の部材と分けて削除してください"))
            })
            .collect::<Result<Vec<_>>>()?;
        let remove = SetEdgeSlabs::remove(model, &indices).map_err(anyhow::Error::msg)?;
        return Ok(Draft {
            ops: vec![Box::new(remove)],
            text: format!("張出し床板 {} 枚を解除", s.selection.len()),
            ..Default::default()
        });
    }
    let mut d = Draft::default();
    let mut selection = s.selection.clone();
    if tool == Tool::Delete {
        let chosen: std::collections::HashSet<_> = s
            .selection
            .iter()
            .filter_map(|&i| p.members[i].element)
            .collect();
        let mut partners = std::collections::HashSet::new();
        for c in &model.frame_connections {
            let members = match c {
                FrameConnection::BracePair { members, .. } => members,
                FrameConnection::Crossing { members, .. }
                    if connections::is_brace_pair(model, *members) =>
                {
                    members
                }
                _ => continue,
            };
            if members.iter().any(|m| chosen.contains(&m.index())) {
                partners.extend(members.iter().map(|m| m.index()));
            }
        }
        selection.extend(
            p.members
                .iter()
                .enumerate()
                .filter_map(|(i, m)| partners.contains(&m.element?).then_some(i)),
        );
    }
    for &i in selection.iter().rev() {
        let m = &p.members[i];
        if matches!(tool, Tool::Assign | Tool::Ends)
            && let Some(id) = section
        {
            ensure!(
                model.section(id).and_then(|sec| sec.frame_use) == member_usage(p, m),
                "{} の用途に合う断面を指定してください",
                m.key
            );
        }
        let side = if side >= 3 && matches!(tool, Tool::Ends | Tool::Offset) {
            let a = p
                .axes
                .get(side - 3)
                .ok_or_else(|| anyhow!("通りを確認してください"))?;
            ensure!(
                m.reference.len() == 2 && a.contains(m.reference[0]) != a.contains(m.reference[1]),
                "{} の {} 端を特定できません",
                m.key,
                a.name
            );
            usize::from(a.contains(m.reference[1]))
        } else {
            side
        };
        let op: Edit = match (tool, m.support, m.slab, m.wall) {
            (Tool::Duplicate, Some(SupportMemberId::Primary(member)), _, _) => {
                ensure!(s.selection.len() == 1, "一つの部材を選択してください");
                Box::new(DuplicateSectionForMember { member })
            }
            (Tool::Delete, Some(SupportMemberId::Primary(id)), _, _) => {
                Box::new(DeleteMember { id })
            }
            (Tool::Delete, Some(SupportMemberId::Secondary(member)), _, _) => {
                Box::new(DeleteSecondaryMember { member })
            }
            (Tool::Delete, _, Some(id), _) => Box::new(DeleteSlab { id }),
            (Tool::Delete, _, _, Some(id)) => Box::new(DeleteWallPlate { id }),
            (Tool::Assign, Some(SupportMemberId::Primary(elem)), _, _) => {
                Box::new(SetElementSection { elem, section })
            }
            (Tool::Assign, Some(SupportMemberId::Secondary(member)), _, _) => {
                Box::new(SetSecondaryMemberSection { member, section })
            }
            (Tool::Assign, _, Some(id), _) => Box::new(SetSlabSection { id, section }),
            (Tool::Assign, _, _, Some(id)) => Box::new(SetWallPlateSection { id, section }),
            (Tool::Ends, Some(SupportMemberId::Primary(elem)), _, _) => {
                let mut sections = model.member_end_sections(elem);
                for (j, value) in sections.iter_mut().enumerate() {
                    if side == j || side == 2 {
                        *value = section
                    }
                }
                Box::new(SetMemberEndSections { elem, sections })
            }
            (Tool::Offset, Some(member), _, _) => {
                let delta = numbers::<3>(input)?;
                let mut value = match member {
                    SupportMemberId::Primary(id) => model.elements[id.index()].end_offsets_mm,
                    SupportMemberId::Secondary(id) => {
                        model
                            .secondary_member(id)
                            .ok_or_else(|| anyhow!("支持先がありません"))?
                            .end_offsets_mm
                    }
                };
                for (j, v) in value.iter_mut().enumerate() {
                    if side == j || side == 2 {
                        *v = delta
                    }
                }
                Box::new(SetMemberEndOffsets { member, value })
            }
            _ => bail!("{} は対象外です", m.key),
        };
        d.ops.push(op);
        d.lines.push(m.actual.clone());
        if tool != Tool::Delete {
            d.select.push(m.key.clone())
        }
    }
    let detail = if matches!(tool, Tool::Assign | Tool::Ends) {
        section
            .and_then(|id| model.section(id))
            .map_or_else(|| "指定解除".to_string(), |sec| sec.display_name())
    } else if tool == Tool::Offset {
        format!("({input}) mm")
    } else {
        String::new()
    };
    d.text = format!("{}　{} 件　{detail}", tool.name(), d.ops.len());
    Ok(d)
}
#[cfg(test)]
mod tests {
    use super::*;
    use sepika_app::analysis::{EdgeAction, GravitySource};

    fn trace(s: &State, source: GravitySource) -> sepika_app::analysis::LinearPreview {
        let result = s.project.session.gravity_preview_task(source)().unwrap();
        let path = result.gravity_trace().unwrap();
        assert_eq!(path.source, source);
        let reaction = result
            .single
            .response
            .support_reactions
            .as_ref()
            .unwrap()
            .total_n[2];
        assert!(
            (reaction - path.source_n).abs() < 0.01,
            "反力 {reaction} N、入力 {} N",
            path.source_n
        );
        result
    }
    #[test]
    fn 格子点から作成して取消と再実行後に保存できる() {
        let mut p = frame("5000,6000 / 4000 / 3500", 2).unwrap();
        let a = point_at(p.model(), [0., 0., 3500.]).unwrap();
        let b = point_at(p.model(), [2500., 0., 3500.]).unwrap();
        let d = line(&p, Tool::Girder, a, b, Some(SectionId(0))).unwrap();
        p.commit(d.ops, "大梁").unwrap();
        assert_eq!((p.members.len(), p.model().nodes.len()), (1, 13));
        assert_eq!(p.mark(&p.members[0]), "G1");
        assert!(line(&p, Tool::Girder, b, a, None).is_err());
        p.history(false).unwrap();
        assert_eq!((p.members.len(), p.model().nodes.len()), (0, 12));
        p.history(true).unwrap();
        assert!(p.unsaved());
        let path =
            std::env::temp_dir().join(format!("sepika-roundtrip-{}.ovika", std::process::id()));
        p.save(path.clone()).unwrap();
        assert!(!p.unsaved());
        let opened = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            opened.members[0].reference,
            [[0., 0., 3500.], [2500., 0., 3500.]]
        );
        assert_eq!(opened.mark(&opened.members[0]), "G1");
    }
    #[test]
    fn 床の三等分と床板を独立した履歴で扱う() {
        let mut s = State::default();
        s.load(frame("9000 / 6000 / 3500", 0).unwrap());
        let rs = regions(&s, View::Plan);
        assert_eq!(rs.len(), 1);
        let d = divide(&s.project, &rs[0], Some(SectionId(2)), 3, false).unwrap();
        s.project.commit(d.ops, "小梁").unwrap();
        let mut xs: Vec<_> = s
            .project
            .members
            .iter()
            .filter(|m| m.kind == "小梁")
            .map(|m| m.actual[0][0] as i32)
            .collect();
        xs.sort();
        assert_eq!(xs, [3000, 6000]);
        let rs = regions(&s, View::Plan);
        assert_eq!(rs.len(), 3);
        let op = plate(s.project.model(), &rs[0], Some(SectionId(5)), 0).unwrap();
        s.project.commit(vec![op], "床板").unwrap();
        assert_eq!(s.project.model().slabs.len(), 1);
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().beams().count(), 2);
        assert!(s.project.model().slabs.is_empty());
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().beams().count(), 0);
    }

    #[test]
    fn 支点の固定とばねは一括で取り消せて固定方向への重複指定は拒否する() {
        let mut s = bay();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "柱")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let element = s.project.members[i].element.unwrap();
        let n = s.project.model().elements[element].nodes[0];
        let before = s.project.model().node(n).unwrap().clone();
        let p = Property::Support(0);
        let f = p.fields(&s, 0).unwrap();
        assert!(f.caption.contains(&format!("#{}", n.0)));
        let mask = [true, true, false, false, false, false, false, false];
        assert!(attributes::edit(&s, p, 0, mask, "100,0,0,0,0,0").is_err());
        assert!(attributes::edit(&s, p, 0, mask, "0,0,-100,0,0,0").is_err());
        let d = attributes::edit(&s, p, 0, mask, "0,0,200,0,0,0").unwrap();
        s.project.commit(d.ops, "支点").unwrap();
        let node = s.project.model().node(n).unwrap();
        assert_eq!(node.restraint, Dof6Mask(3));
        assert_eq!(node.support_spring, Some([0., 0., 200., 0., 0., 0.]));
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().node(n).unwrap(), &before);
    }
    #[test]
    fn 方向別剛域と床板の一方向伝達を入力する() {
        let mut s = bay();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let element = s.project.members[i].element.unwrap();
        let d = attributes::edit(&s, Property::Zone, 0, [false; 8], "150,120,210,180").unwrap();
        s.project.commit(d.ops, "剛域").unwrap();
        let zone = s.project.model().elements[element].rigid_zone;
        assert_eq!((zone.length_i, zone.length_j), (150., 120.));
        assert_eq!(zone.local_z_mm, Some([210., 180.]));
        assert_eq!(zone.source_j, ZoneSource::Manual);
        let r = regions(&s, View::Plan).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
        s.project.commit(vec![op], "床板").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.slab.is_some())
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let d = attributes::edit(&s, Property::Transfer, 2, [false; 8], "").unwrap();
        s.project.commit(d.ops, "床板").unwrap();
        assert_eq!(s.project.model().slabs[0].plate.one_way, Some(OneWayDir::Y));
    }
    #[test]
    fn 床配筋は全位置の指定を要し個別変更と解除を取り消せる() {
        let mut s = bay();
        let r = regions(&s, View::Plan).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
        s.project.commit(vec![op], "床板").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.slab.is_some())
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let mut f = Property::FloorBars.fields(&s, 0).unwrap();
        assert_eq!(f.slab_span, SlabSpanBasis::BeamCenter);
        assert!(!f.checked[0]);
        f.checked[0] = true;
        assert!(attributes::edit_floor_bars(&s, &f).is_err());
        f.slab_bars.fill(SlabBars::choices().next());
        f.slab_bars[2] = SlabBars::choices().last();
        let d = attributes::edit_floor_bars(&s, &f).unwrap();
        s.project.commit(d.ops, "床配筋").unwrap();
        assert_eq!(
            Property::FloorBars.fields(&s, 0).unwrap().slab_bars,
            f.slab_bars
        );
        f.slab_span = SlabSpanBasis::Clear;
        let d = attributes::edit_floor_bars(&s, &f).unwrap();
        s.project.commit(d.ops, "内法に変更").unwrap();
        assert_eq!(
            Property::FloorBars.fields(&s, 0).unwrap().slab_span,
            SlabSpanBasis::Clear
        );
        s.project.history(false).unwrap();
        assert_eq!(
            Property::FloorBars.fields(&s, 0).unwrap().slab_span,
            SlabSpanBasis::BeamCenter
        );
        f.checked[0] = false;
        let d = attributes::edit_floor_bars(&s, &f).unwrap();
        s.project.commit(d.ops, "解除").unwrap();
        assert!(
            s.project.model().slabs[0]
                .plate
                .fixed_reinforcement
                .is_none()
        );
        s.project.history(false).unwrap();
        assert_eq!(
            Property::FloorBars.fields(&s, 0).unwrap().slab_bars,
            f.slab_bars
        );
    }

    fn wall_bay(section: u32) -> State {
        let mut s = bay();
        let r = regions(&s, View::Elevation).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(section)), 0).unwrap();
        s.project.commit(vec![op], "壁").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.wall.is_some())
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        s
    }
    fn wall_edit(s: &mut State, p: Property, mode: usize, checked: &[usize], input: &str) {
        let flags = std::array::from_fn(|i| checked.contains(&i));
        let draft = attributes::edit(s, p, mode, flags, input).unwrap();
        s.project.commit(draft.ops, p.name()).unwrap();
    }

    #[test]
    fn 立体表示の壁体は開口を除き床板は上面から下に厚さを取る() {
        use sepika_app::geometry::vec3::dist;
        let mut s = wall_bay(7);
        wall_edit(&mut s, Property::Opening, 0, &[], "OP1 2000,900,3000,1500");
        let r = regions(&s, View::Plan).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
        s.project.commit(vec![op], "床板").unwrap();
        let slab_index = s
            .project
            .members
            .iter()
            .position(|m| m.slab.is_some())
            .unwrap();
        assert!(crate::scene::solid::geometry(&s.project).parts[slab_index].is_empty());
        s.project
            .commit(
                vec![Box::new(SetSlabPlacement {
                    id: SlabId(0),
                    reference_story: Some(StoryId(1)),
                    vertical_eccentricity_mm: Some(20.),
                })],
                "床板上面",
            )
            .unwrap();
        let g = crate::scene::solid::geometry(&s.project);
        let wall = s
            .project
            .members
            .iter()
            .position(|m| m.wall.is_some())
            .unwrap();
        let slab = s
            .project
            .members
            .iter()
            .position(|m| m.slab.is_some())
            .unwrap();
        let area = g.parts[wall]
            .iter()
            .map(|p| {
                let a = p.origin;
                let b = p.world([0., 1., 1.]);
                assert!(
                    a[0].min(b[0]) >= 5000.
                        || a[0].max(b[0]) <= 2000.
                        || a[2] >= 2400.
                        || b[2] <= 900.
                );
                dist([0.; 3], p.axes[1]) * dist([0.; 3], p.axes[2])
            })
            .sum::<f64>();
        assert_eq!(area, 27_000_000.);
        let floor = g.parts[slab][0];
        assert_eq!(floor.origin[2], 3520.);
        assert_eq!(floor.world([1., 0., 0.])[2], 3370.);
    }

    #[test]
    fn 分割壁の取付区間だけに倍率を入力し偏心自重と支点反力を照合する() {
        let mut s = bay();
        omit_plates(&mut s);
        let baseline = s.project.session.linear_preview_task("DL".into())()
            .unwrap()
            .single
            .response
            .support_reactions
            .unwrap()
            .total_n[2];
        let region = regions(&s, View::Elevation).remove(0);
        let op = plate(s.project.model(), &region, Some(SectionId(7)), 0).unwrap();
        s.project.commit(vec![op], "壁").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.wall.is_some())
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        wall_edit(&mut s, Property::Weight, 1, &[], "");
        wall_edit(&mut s, Property::Alignment, 1, &[], "125");
        let weight = |p: &Project| {
            p.model()
                .wall_weight(&p.model().wall_plates[0])
                .unwrap()
                .totals
                .design_n
        };

        wall_edit(
            &mut s,
            Property::Rectangles,
            0,
            &[],
            "1000,0,3000,900 1000,2900,3000,600",
        );
        let topology = s.project.model().frame_topology().unwrap();
        let mut hosts = Vec::new();
        for (id, spans) in topology.segments {
            if spans.len() == 1 {
                continue;
            }
            assert_eq!(spans.len(), 3);
            assert_eq!(spans[0].wall_planes, [false; 2]);
            assert_eq!(spans[2].wall_planes, [false; 2]);
            let k = spans[1].wall_planes.iter().position(|v| *v).unwrap();
            let i = s
                .project
                .members
                .iter()
                .position(|m| m.element == Some(id.index()))
                .unwrap();
            s.select([i], crate::state::Selection::Replace);
            let form = Property::SlitFactors.fields(&s, k).unwrap();
            assert!(form.labels[k].contains("取付") && form.caption.contains("取付区間"));
            assert!(attributes::edit(&s, Property::SlitFactors, k, [false; 8], "1,0").is_err());
            wall_edit(&mut s, Property::SlitFactors, k, &[], "2,1.2");
            assert_eq!(s.project.model().slit_factors(id)[k], Some([2., 1.2]));
            hosts.push((id, k));
        }
        assert_eq!(hosts.len(), 2);
        let wall = trace(&s, GravitySource::Wall(s.project.model().wall_plates[0].id));
        let path = wall.gravity_trace().unwrap();
        assert_eq!(path.members_n.len(), 2);
        assert!((path.total_n - weight(&s.project)).abs() < 0.01);
        assert!(
            wall.single
                .response
                .loads
                .member
                .iter()
                .all(|m| m.wall_arm_mm == [0., 125., 0.])
        );
        let checked = s.project.session.frame_review_task(None, 1., true)();
        let frame = checked.prepared.unwrap().unwrap();
        assert!(frame.walls.is_empty());
        for (id, plane) in hosts {
            let parts = frame.segments(id).unwrap();
            let [left, middle, right] = [0, 1, 2].map(|k| parts[k].beam.as_ref().unwrap());
            assert_eq!(left.steps.strips, [None; 2]);
            assert_eq!(right.steps.strips, [None; 2]);
            assert_eq!(middle.steps.strips[plane], Some([2., 1.2]));
            assert_eq!(middle.steps.strips[1 - plane], None);
            assert_eq!(left.rigidities, right.rigidities);
            assert_eq!(middle.rigidities[plane] / left.rigidities[plane], 2.);
            assert!(
                (middle.rigidities[plane + 2] / left.rigidities[plane + 2] - 1.2).abs() < 1e-12
            );
            assert_eq!(middle.rigidities[1 - plane], left.rigidities[1 - plane]);
            assert_eq!(middle.rigidities[4..], left.rigidities[4..]);
        }
        let run = s.project.session.linear_preview_task("DL".into())().unwrap();
        let response = run.single.response;
        assert!(
            (response.support_reactions.unwrap().total_n[2] - baseline - weight(&s.project)).abs()
                < 0.01
        );
        let loads = response
            .loads
            .member
            .iter()
            .filter(|m| m.wall_arm_mm != [0.; 3])
            .collect::<Vec<_>>();
        assert_eq!(loads.len(), 2);
        for m in loads {
            assert_eq!(m.wall_arm_mm, [0., 125., 0.]);
            assert!(
                matches!(m.kind,MemberLoadKind::Distributed{a,b,..} if a.abs()<1e-4&&(b-3000.).abs()<1e-4)
            );
        }
    }

    #[test]
    fn 開口際で分けた四部分は負担する上下の梁だけに伝わる() {
        let mut s = bay();
        omit_plates(&mut s);
        let baseline = s.project.session.linear_preview_task("DL".into())()
            .unwrap()
            .single
            .response
            .support_reactions
            .unwrap()
            .total_n[2];
        let region = regions(&s, View::Elevation).remove(0);
        let op = plate(s.project.model(), &region, Some(SectionId(7)), 0).unwrap();
        s.project.commit(vec![op], "壁").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.wall.is_some())
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        wall_edit(&mut s, Property::Opening, 0, &[], "OP1 2000,900,3000,1500");
        wall_edit(&mut s, Property::Cuts, 0, &[0, 1, 2, 3], "");
        wall_edit(&mut s, Property::Weight, 1, &[], "");
        wall_edit(&mut s, Property::Alignment, 1, &[], "-125");
        let topology = s.project.model().frame_topology().unwrap();
        let mut count = 0;
        for (id, spans) in topology.segments {
            let Some(k) = spans[0].wall_planes.iter().position(|v| *v) else {
                continue;
            };
            count += 1;
            let i = s
                .project
                .members
                .iter()
                .position(|m| m.element == Some(id.index()))
                .unwrap();
            s.select([i], crate::state::Selection::Replace);
            wall_edit(&mut s, Property::SlitFactors, k, &[], "2,1.2");
        }
        assert_eq!(count, 4);
        let model = s.project.model();
        let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
        let run = s.project.session.linear_preview_task("DL".into())().unwrap();
        let response = run.single.response;
        assert!(
            (response.support_reactions.unwrap().total_n[2] - baseline - weight.totals.design_n)
                .abs()
                < 0.01
        );
        let mut by_height = [0.; 2];
        for load in response
            .loads
            .member
            .iter()
            .filter(|l| l.wall_arm_mm == [0., -125., 0.])
        {
            let segment = response
                .members
                .values()
                .flatten()
                .find(|s| s.element == load.elem)
                .unwrap();
            let host = &model.elements[segment.segment.member.index()];
            let z = model.nodes[host.nodes[0].index()].coord[2];
            let MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind else {
                panic!()
            };
            by_height[usize::from(z > 0.)] += (w1 + w2) * (b - a) / 2.;
        }
        for (actual, area) in by_height.into_iter().zip([23.7, 3.3]) {
            assert!(
                (actual - weight.totals.design_n * area / 27.).abs() < 0.01,
                "{actual}"
            );
        }
    }

    #[test]
    fn 壁の開口重量は一度だけ加え仕上げは開口を控除して算入する() {
        let mut s = wall_bay(6);
        wall_edit(&mut s, Property::Opening, 0, &[], "OP1 2000,900,3000,1500");
        wall_edit(&mut s, Property::Weight, 1, &[], "");
        wall_edit(&mut s, Property::WallLoads, 1, &[], "0.8 0.3");
        let model = s.project.model();
        let plate = &model.wall_plates[0];
        assert!(plate.opening_height_uses_beam_tops);
        let weight = model.wall_weight(plate).unwrap();
        assert!((weight.net_area_mm2 - 27000000.).abs() < 1.);
        assert!((weight.opening_n - 800.).abs() < 1e-6);
        assert!((weight.finish_n - 8100.).abs() < 1e-6);
        assert!(attributes::edit(&s, Property::WallLoads, 0, [false; 8], "0.8").is_err());
    }

    #[test]
    fn 開口際の上下を切ると腰壁と垂れ壁と左右の袖壁に分かれ保存できる() {
        let mut s = wall_bay(7);
        wall_edit(&mut s, Property::Opening, 0, &[], "OP1 2000,900,3000,1500");
        wall_edit(&mut s, Property::Cuts, 0, &[0, 1, 2, 3], "");
        let info = &s.project.walls[0];
        let g = info.diagram.as_ref().unwrap();
        assert_eq!(g.slits.len(), 4);
        assert_eq!(g.parts.len(), 4);
        let waist = g.parts.iter().find(|v| v.name == "腰壁").unwrap();
        assert_eq!(waist.connected, [false, false, true, false]);
        assert_eq!(waist.area_mm2, 2700000.);
        let hanging = g.parts.iter().find(|v| v.name == "垂れ壁").unwrap();
        assert_eq!(hanging.connected, [false, false, false, true]);
        assert_eq!(hanging.area_mm2, 3300000.);
        assert_eq!(
            g.parts.iter().map(|part| part.area_mm2).sum::<f64>(),
            27000000.
        );
        assert_eq!(info.seismic, Some(false));
        let model = s.project.model();
        let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
        assert!((weight.net_area_mm2 - 27000000.).abs() < 1.);
        assert!(
            model
                .linear_frame_topology()
                .unwrap_err()
                .contains("EI・GA")
        );
        wall_edit(&mut s, Property::Weight, 1, &[], "");
        let report = &s.project.walls[0];
        let ratios = report.support.as_ref().unwrap();
        let [l, r, b, t] = report
            .diagram
            .as_ref()
            .unwrap()
            .boundary_indices
            .map(|i| ratios[i]);
        assert_eq!([l, r], [0., 0.]);
        assert!(
            (b - 23.7 / 27.).abs() < 1e-6 && (t - 3.3 / 27.).abs() < 1e-6,
            "{ratios:?}"
        );
        assert!(
            attributes::edit(
                &s,
                Property::Slit,
                0,
                [false, false, true, false, false, false, false, false],
                ""
            )
            .is_err()
        );
        let path = std::env::temp_dir().join(format!("sepika-cuts-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let restored = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            restored.model().wall_layouts,
            s.project.model().wall_layouts
        );
        assert_eq!(restored.walls[0].diagram.as_ref().unwrap().parts.len(), 4);
        s.project
            .commit(
                vec![Box::new(DeleteWallPlate { id: WallPlateId(0) })],
                "壁版削除",
            )
            .unwrap();
        assert!(s.project.model().wall_layouts.is_empty());
        s.project.history(false).unwrap();
        assert_eq!(
            restored.model().wall_layouts,
            s.project.model().wall_layouts
        );
    }

    #[test]
    fn 同じ開口符号の間の水平スリットは次の開口で止まり補強筋を独立に保持する() {
        let mut s = wall_bay(7);
        wall_edit(&mut s, Property::Opening, 0, &[], "OP1 1000,900,2000,1500");
        wall_edit(&mut s, Property::Opening, 0, &[], "OP1 5000,900");
        assert!(
            attributes::edit(
                &s,
                Property::Opening,
                2,
                [false; 8],
                "OP1 5000,900,1000,1500"
            )
            .is_err()
        );
        wall_edit(
            &mut s,
            Property::Bars,
            1,
            &[],
            "1 2-D13-SD295 - 2-D13-SD295",
        );
        // 開口間の上下を同時に切ると方立壁が孤立する。
        let isolated = attributes::edit(
            &s,
            Property::Cuts,
            0,
            [false, false, false, false, false, false, true, true],
            "",
        );
        assert!(
            isolated
                .err()
                .unwrap()
                .to_string()
                .contains("接続先のない壁")
        );
        wall_edit(&mut s, Property::Cuts, 0, &[6], "");
        let g = s.project.walls[0].diagram.as_ref().unwrap();
        assert_eq!(g.slits.len(), 1);
        for &[a, b] in &g.slits {
            assert_eq!(dist(a, b), 2000.);
        }
        assert!(
            attributes::edit(
                &s,
                Property::Cuts,
                1,
                [false, false, false, false, true, false, false, false],
                ""
            )
            .is_err()
        );
        wall_edit(&mut s, Property::Opening, 1, &[], "clear");
        let wall = &s.project.model().wall_plates[0];
        assert_eq!(wall.openings.len(), 1);
        assert_eq!(wall.openings[0].width, 2000.);
        assert!(wall.openings[0].reinforcement.is_some());
        assert!(
            s.project.walls[0]
                .diagram
                .as_ref()
                .unwrap()
                .slits
                .is_empty()
        );
        assert!(!s.project.model().wall_layouts[0].divided());
    }

    #[test]
    fn 壁符号は剛性を強制せず自重支持は外周の縁切りを守る() {
        let mut s = wall_bay(7);
        assert_eq!(s.project.walls[0].intended, Some(false));
        assert_eq!(s.project.walls[0].seismic, Some(true));
        assert!(s.project.walls[0].mismatch());
        wall_edit(&mut s, Property::Weight, 4, &[], "0,0,70,30");
        let info = &s.project.walls[0];
        let g = info.diagram.as_ref().unwrap();
        assert_eq!(
            g.boundary_indices
                .map(|i| info.support.as_ref().unwrap()[i]),
            [0., 0., 0.7, 0.3]
        );
        wall_edit(&mut s, Property::Slit, 0, &[0, 1, 3], "");
        assert_eq!(s.project.walls[0].seismic, Some(false));
        assert!(!s.project.walls[0].mismatch());
        assert!(s.project.walls[0].support.is_err());
        assert!(attributes::edit(&s, Property::Weight, 2, [false; 8], "").is_err());
        wall_edit(&mut s, Property::Weight, 1, &[], "");
        assert!(s.project.walls[0].support.is_ok());
        assert!(attributes::edit(&s, Property::Slit, 0, [true; 8], "").is_err());
    }

    #[test]
    fn 壁面合わせと直接配置は作用位置と実面積を更新し解除できる() {
        let mut s = wall_bay(7);
        wall_edit(&mut s, Property::Alignment, 1, &[], "-125");
        assert_eq!(
            s.project.walls[0].diagram.as_ref().unwrap().offset_mm,
            -125.
        );
        assert!(s.project.analysis_stop.is_none());
        wall_edit(&mut s, Property::Alignment, 2, &[], "");
        assert!(s.project.walls[0].diagram.as_ref().unwrap().offset_mm > 0.);
        wall_edit(&mut s, Property::Alignment, 0, &[], "");
        assert!(s.project.analysis_stop.is_none());
        wall_edit(
            &mut s,
            Property::Rectangles,
            0,
            &[],
            "1000,0,3000,900 1000,2900,3000,600",
        );
        assert_eq!(s.project.walls[0].diagram.as_ref().unwrap().parts.len(), 2);
        let model = s.project.model();
        let w = model.wall_weight(&model.wall_plates[0]).unwrap();
        assert!((w.net_area_mm2 - 4500000.).abs() < 1.);
        let g = s.project.walls[0].diagram.as_ref().unwrap();
        let ratios = s.project.walls[0].support.as_ref().unwrap();
        assert!((ratios[g.boundary_indices[2]] - 0.6).abs() < 1e-6);
        assert!(
            attributes::edit(
                &s,
                Property::Rectangles,
                0,
                [false; 8],
                "0,0,3000,900 1000,0,3000,600"
            )
            .is_err()
        );
        assert!(attributes::edit(&s, Property::Opening, 0, [false; 8], "500,300,400,400").is_err());
        wall_edit(&mut s, Property::Rectangles, 0, &[], "clear");
        assert!(s.project.model().wall_layouts.is_empty());
    }
    #[test]
    fn 壁開口と外周スリットは互いの入力を保持する() {
        let mut s = bay();
        let r = regions(&s, View::Elevation).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(6)), 0).unwrap();
        s.project.commit(vec![op], "壁").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.wall.is_some())
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let open =
            |s: &State, input: &str| attributes::edit(s, Property::Opening, 0, [false; 8], input);
        assert!(open(&s, "8800,200,400,1200").is_err());
        let d = open(&s, "500,300,1600,1200").unwrap();
        s.project.commit(d.ops, "開口").unwrap();
        assert!(open(&s, "1000,800,1200,1400").is_err());
        let d = attributes::edit(
            &s,
            Property::Slit,
            0,
            [true, false, false, true, false, false, false, false],
            "",
        )
        .unwrap();
        s.project.commit(d.ops, "壁スリット").unwrap();
        let w = &s.project.model().wall_plates[0];
        assert_eq!(w.openings[0].offset, Some([500., 300.]));
        assert_eq!(w.slit.column_face, [true, false]);
        assert_eq!(w.slit.beam_face, [false, true]);
        assert_eq!(
            Property::Opening.fields(&s, 1).unwrap().input,
            "500,300,1600,1200"
        );
    }
    #[test]
    fn 逆向きの通り一括配置でも途中節点を共有し元に戻せる() {
        let mut p = frame("6000,9000,6000 / 4000 / 3500", 1).unwrap();
        let a = point_at(p.model(), [21000., 0., 3500.]).unwrap();
        let b = point_at(p.model(), [0., 0., 3500.]).unwrap();
        let initial = p.members.len();
        assert!(line(&p, Tool::Girder, a, b, Some(SectionId(0))).is_err());
        let d = girder_row(&p, a, b, Some(SectionId(0))).unwrap();
        assert_eq!(d.lines.len(), 3);
        p.commit(d.ops, "大梁一括").unwrap();
        let added = &p.model().elements[initial..];
        assert_eq!(added.len(), 3);
        assert_eq!(added[1].nodes[0], added[0].nodes[1]);
        assert_eq!(added[1].nodes[1], added[2].nodes[0]);
        assert_eq!(
            p.model().node(added[1].nodes[0]).unwrap().coord,
            [15000., 0., 3500.]
        );
        assert_eq!(
            p.model().node(added[1].nodes[1]).unwrap().coord,
            [6000., 0., 3500.]
        );
        assert!(girder_row(&p, b, a, None).is_err());
        p.history(false).unwrap();
        assert_eq!(p.members.len(), initial);
    }
    fn branch() -> (State, ElemId, ElemId, NodeId) {
        let mut s = bay();
        let m = s.project.model();
        let a = point_at(m, [2400., 0., 3500.]).unwrap();
        let b = point_at(m, [2400., 6000., 3500.]).unwrap();
        let host = m
            .elements
            .iter()
            .find(|e| m.interior_fraction(e.id, a.mm).is_some())
            .unwrap()
            .id;
        let child = ElemId(m.elements.len() as u32);
        let node = NodeId(m.nodes.len() as u32);
        let d = line_at(
            &s.project,
            Tool::Girder,
            a,
            b,
            Some(SectionId(0)),
            [Some((host, AttachmentPosition::FromI(2400.))), None],
        )
        .unwrap();
        s.project.commit(d.ops, "取付").unwrap();
        (s, host, child, node)
    }

    fn branch_without_plates() -> (State, ElemId, ElemId, NodeId) {
        let (mut s, host, child, node) = branch();
        omit_plates(&mut s);
        (s, host, child, node)
    }

    fn omit_plates(s: &mut State) {
        let mut ops: Vec<Edit> = s
            .project
            .model()
            .floor_assignment_regions
            .regions
            .iter()
            .map(|r| Box::new(SetFloorPlateRegionNoPlate { region: r.id }) as Edit)
            .collect();
        ops.extend(
            s.project
                .model()
                .wall_assignment_regions
                .regions
                .iter()
                .map(|r| Box::new(SetWallPlateRegionNoPlate { region: r.id }) as Edit),
        );
        s.project.commit(ops, "全階版なし").unwrap();
    }

    #[test]
    fn 表示例だけ版なしで新規物件の未設定を勝手に確定しない() {
        let s = State::default();
        let v = s.project.session.ratio_preview_task()().unwrap();
        assert_eq!(v.short.combinations.len(), 4);
        let s = bay();
        let error = s.project.session.ratio_preview_task()().unwrap_err();
        assert!(error.contains("未設定"), "{error}");
    }

    fn export_files(
        output: &sepika_app::app::ReportOutput,
        name: &str,
        files: &[&str],
    ) -> Vec<String> {
        let path = std::env::temp_dir().join(format!("sepika-{name}-{}.zip", std::process::id()));
        output.save(&path).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
        files
            .iter()
            .map(|name| std::io::read_to_string(zip.by_name(name).unwrap()).unwrap())
            .collect()
    }

    #[test]
    fn 空の建物から架構と支点を入力し再読込した計算記録から計算書を出力する() {
        complete_empty_project(frame("5000/3000/3200", 3).unwrap(), "startup-empty");
    }

    #[test]
    #[ignore = "Web版の操作試験で出力した両ブラウザの空の物件が必要"]
    fn web版の空の建物をwindowsで編集し計算書を作成する() {
        let dir = std::path::PathBuf::from(std::env::var_os("SEPIKA_HANDOFF_DIR").unwrap());
        for name in ["chrome-empty", "msedge-empty"] {
            let p = Project::open(dir.join(format!("{name}.ovika"))).unwrap();
            complete_empty_project(p, name);
        }
    }

    fn complete_empty_project(project: Project, name: &str) {
        use sepika_app::app::{ReportFormat, ReportOptions, calculation::CalculationScope};
        let mut s = State::default();
        s.load(project);
        assert!(s.project.model().nodes.is_empty());
        assert!(s.project.model().elements.is_empty());
        assert_eq!(s.project.model().stories.len(), 2);
        let d = arrangement::extend(&s.project, "0,0 / 5000 / 3000 / 1F,2F / C1,G1", true).unwrap();
        s.project.commit(d.ops, "架構追加").unwrap();
        let supports: Vec<Edit> = s
            .project
            .model()
            .nodes
            .iter()
            .filter(|n| n.coord[2] == 0.)
            .map(|n| {
                Box::new(SetNodeRestraint {
                    node: n.id,
                    restraint: Dof6Mask::PINNED,
                }) as Edit
            })
            .collect();
        assert_eq!(supports.len(), 4);
        s.project.commit(supports, "支点").unwrap();
        omit_plates(&mut s);
        let run = s
            .project
            .session
            .calculation_task(CalculationScope::Design, |_| Ok(()))()
        .unwrap();
        s.project.session.apply_calculation(run).unwrap();
        let bytes = s.project.session.ovika_bytes().unwrap();
        let p = Project::from_ovika("新規物件.ovika".into(), &bytes).unwrap();
        assert!(p.session.recorded_ratios().is_ok());
        let report = p
            .session
            .report_snapshot(
                ReportOptions::for_drawings(true, true).unwrap(),
                ReportFormat::Electronic,
                Default::default(),
            )
            .unwrap()
            .generate()
            .unwrap();
        let pages = export_files(&report, name, &["html/06_応力解析.html"]);
        assert!(pages[0].contains("応力解析"));
    }

    #[test]
    fn 計算実行で剛接取付点の左右と未検定を保存し再読込する() {
        use sepika_app::app::calculation::CalculationScope;
        let (mut s, host, _, _) = branch_without_plates();
        let run = s
            .project
            .session
            .calculation_task(CalculationScope::Design, |_| Ok(()))()
        .unwrap();
        s.project.session.apply_calculation(run).unwrap();
        let path = std::env::temp_dir().join(format!("sepika-record-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        use sepika_app::app::{ReportFormat, ReportOptions};
        let mut expected_cuts = None;
        for (index, project) in [&s.project, &p].into_iter().enumerate() {
            let options = ReportOptions::for_drawings(true, false).unwrap();
            if index == 1 {
                let results = project
                    .session
                    .result_drawing_snapshot(true, true)
                    .unwrap()
                    .generate()
                    .unwrap();
                let index = export_files(&results, "result-sheets", &["index.html"]);
                for expected in ["計算結果図", "実行ID", "応力", "検定比", "断面リスト"]
                {
                    assert!(index[0].contains(expected), "{expected}");
                }
                let pdf = project
                    .session
                    .report_snapshot(options, ReportFormat::Combined, Default::default())
                    .unwrap()
                    .generate()
                    .unwrap();
                assert!(pdf.page_count() > 0);
                assert!(pdf.preview_svg(1).is_some());
                let files = export_files(
                    &pdf,
                    "cut-pages",
                    &["data/pages.json", "html/06_応力解析.html"],
                );
                let pages: serde_json::Value = serde_json::from_str(&files[0]).unwrap();
                let locations = pages["locations"].as_object().unwrap();
                let cuts: Vec<_> = locations
                    .iter()
                    .filter(|(id, _)| id.starts_with("cut-"))
                    .collect();
                assert!(cuts.len() >= 4);
                for (id, sheets) in cuts {
                    assert!(files[1].contains(id));
                    assert!(sheets[0]["page"].as_u64().unwrap() >= 1);
                }
            }
            let doc = project
                .session
                .report_snapshot(options, ReportFormat::Electronic, Default::default())
                .unwrap()
                .generate()
                .unwrap();
            let files = export_files(
                &doc,
                "cuts",
                &["data/analysis.json", "markdown/06_応力解析.md"],
            );
            let loads: Vec<serde_json::Value> = serde_json::from_str(&files[0]).unwrap();
            let points: Vec<_> = loads
                .iter()
                .flat_map(|a| a["cuts"].as_array().unwrap())
                .filter(|p| p["member"] == host.0)
                .collect();
            assert!(points.len() >= 2);
            let saved = serde_json::to_value(&points).unwrap();
            if let Some(before) = expected_cuts.replace(saved.clone()) {
                assert_eq!(saved, before);
            }
            for point in points {
                assert!((point["xi"].as_f64().unwrap() - 2400. / 9000.).abs() < 1e-12);
                assert!(
                    (point["i_nmm"][0].as_f64().unwrap() - point["j_nmm"][0].as_f64().unwrap())
                        .abs()
                        > 1.
                );
                assert_eq!(point["force_sides_n"].as_array().unwrap().len(), 2);
            }
            for expected in ["取付点の左右", "左（i側）", "右（j側）", "支点反力"]
            {
                assert!(files[1].contains(expected), "{expected}");
            }
            let v = project.session.recorded_ratios().unwrap();
            for period in [&v.long, &v.short] {
                assert!(period.failures.is_empty(), "{:?}", period.failures);
                let member = &period.members[&host];
                assert_ne!(member.peak.verdict, "OK");
                let cut = &member.stations[1];
                assert_eq!(cut.xi, 2400. / 9000.);
                assert!(!cut.cases.is_empty());
                for case in &cut.cases {
                    let [left, right] = case.moment_sides_nmm.unwrap();
                    assert!((left[0] - right[0]).abs() > 1.);
                    assert!(case.incomplete && case.detail.contains("ねじり"));
                }
            }
        }
    }

    #[test]
    fn ハンチ途中の剛接でも元の大梁の検定位置とねじり判定を保つ() {
        let (mut s, host, _, _) = branch_without_plates();
        let index = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(host.index()))
            .unwrap();
        s.select([index], crate::state::Selection::Replace);
        let (d, _) = profile::edit(&s, 0, false, 0, "1800 1200 650,200,10,16,13").unwrap();
        s.project.commit(d.ops, "ハンチ").unwrap();
        let linear = s.project.session.linear_preview_task("DL".into())().unwrap();
        assert_eq!(linear.single.response.members[&host].len(), 2);
        let v = s.project.session.ratio_preview_task()().unwrap();
        for period in [&v.long, &v.short] {
            assert!(period.failures.is_empty(), "{:?}", period.failures);
            let member = &period.members[&host];
            assert_eq!(
                member.stations.iter().map(|p| p.xi).collect::<Vec<_>>(),
                [0., 2400. / 9000., 0.5, 1.]
            );
            assert!(member.peak.incomplete);
            assert_ne!(member.peak.verdict, "OK");
        }
    }

    #[test]
    fn 剛接した直交大梁の取付点でねじりを伝達し元材の検定を総合合格にしない() {
        let (s, host, child, _) = branch_without_plates();
        let v = s.project.session.ratio_preview_task()().unwrap();
        for period in [&v.long, &v.short] {
            assert!(period.failures.is_empty(), "{:?}", period.failures);
            let member = &period.members[&host];
            assert_eq!(
                member.stations.iter().map(|p| p.xi).collect::<Vec<_>>(),
                [0., 2400. / 9000., 0.5, 1.]
            );
            assert!(member.peak.incomplete, "{member:?}");
            assert_ne!(member.peak.verdict, "OK");
            let cut = &member.stations[1];
            assert_eq!(cut.cases.len(), period.combinations.len());
            for case in &cut.cases {
                let [i, j] = case.moment_sides_nmm.unwrap();
                let preview = s
                    .project
                    .session
                    .linear_preview_task(case.combination.clone())()
                .unwrap();
                let result = &preview.single.response;
                let at = result.member_cut_mm(host, 2400.).unwrap();
                let child_mz_nmm = result.member_cut_mm(child, 0.).unwrap().forces[5];
                assert!(
                    (i[0] - j[0] - child_mz_nmm).abs() < 1e-4,
                    "{case:?} {child_mz_nmm}"
                );
                for k in 0..3 {
                    assert!((i[k] - at.forces[3 + k]).abs() < 1e-4);
                    assert!((j[k] - at.j_side.unwrap()[3 + k]).abs() < 1e-4);
                }
                assert!((j[0] - i[0]).abs() > 1., "{case:?}");
                assert!(
                    case.incomplete && case.detail.contains("ねじり"),
                    "{case:?}"
                );
            }
        }
    }

    #[test]
    fn 取付点の集中曲げによる超過とねじりの未検定理由を併記する() {
        let (mut s, host, _, node) = branch_without_plates();
        let lc = s
            .project
            .model()
            .load_cases
            .iter()
            .find(|c| c.kind == LoadCaseKind::Live)
            .unwrap()
            .id;
        s.project
            .commit(
                vec![Box::new(EditManualLoad {
                    lc,
                    target: LoadEditTarget::New,
                    name: "取付点の集中曲げ".into(),
                    input: ManualLoadInput::Nodal {
                        node,
                        values: [0., 0., 0., 0., 5e9, 0.],
                    },
                })],
                "集中曲げ",
            )
            .unwrap();
        let v = s.project.session.ratio_preview_task()().unwrap();
        let member = &v.long.members[&host];
        let cut = &member.stations[1].cases[0];
        assert_eq!(member.peak.verdict, "NG（未検定あり）", "{member:?}");
        assert!(
            cut.ratio.is_some_and(|r| r > 1.) && cut.detail.contains("ねじり"),
            "{cut:?}"
        );
        let [i, j] = cut.moment_sides_nmm.unwrap();
        assert!((i[2] - j[2]).abs() > 4e9);
    }

    #[test]
    fn 小梁を三等分配置した大梁の検定に両取付点を含む() {
        let mut s = bay();
        let rs = regions(&s, View::Plan);
        let d = divide(&s.project, &rs[0], Some(SectionId(2)), 3, false).unwrap();
        s.project.commit(d.ops, "小梁").unwrap();
        omit_plates(&mut s);
        assert!(
            s.project.session.ratio_preview_task()()
                .unwrap_err()
                .contains("高力ボルト")
        );
        assert!(s.project.beam_bolts("bolts B1 F10T M20 1 0").is_err());
        assert!(s.project.beam_bolts("bolts B1 F10T M21 1 3").is_err());
        s.project.beam_bolts("bolts B1 F10T M20 1 3").unwrap();
        let v = s.project.session.ratio_preview_task()().unwrap();
        for p in [&v.long, &v.short] {
            assert!(p.failures.is_empty(), "{:?}", p.failures);
            let hosts = p
                .members
                .values()
                .filter(|m| m.stations.len() == 5)
                .collect::<Vec<_>>();
            assert_eq!(hosts.len(), 2, "{:?}", p.members.keys());
            for m in hosts {
                assert_eq!(
                    m.stations.iter().map(|s| s.xi).collect::<Vec<_>>(),
                    [0., 1. / 3., 0.5, 2. / 3., 1.]
                );
                assert!(m.peak.ratio.is_some(), "{m:?}");
            }
        }
    }

    #[test]
    fn ブレースを取り付けた大梁の全長と取付点の支配組合せを保つ() {
        let mut s = bay();
        let m = s.project.model();
        let a = point_at(m, [0., 0., 0.]).unwrap();
        let b = point_at(m, [3000., 0., 3500.]).unwrap();
        let host = m
            .elements
            .iter()
            .find(|e| m.interior_fraction(e.id, b.mm).is_some())
            .unwrap()
            .id;
        let d = line_at(
            &s.project,
            Tool::Brace,
            a,
            b,
            Some(SectionId(4)),
            [None, Some((host, AttachmentPosition::FromI(3000.)))],
        )
        .unwrap();
        s.project.commit(d.ops, "ブレース").unwrap();
        omit_plates(&mut s);
        let v = s.project.session.ratio_preview_task()().unwrap();
        for p in [&v.long, &v.short] {
            assert!(p.failures.is_empty(), "{:?}", p.failures);
            let m = &p.members[&host];
            assert_eq!(
                m.stations.iter().map(|s| s.xi).collect::<Vec<_>>(),
                [0., 1. / 3., 0.5, 1.]
            );
            let r = &m.stations[1];
            assert_eq!(r.label, "取付 3000 mm");
            assert!(
                !r.peak.combination.is_empty() && r.peak.ratio.is_some(),
                "{r:?}"
            );
            assert_eq!(r.cases.len(), p.combinations.len());
            assert!(r.peak.detail.contains("lb=9000 mm"), "{r:?}");
        }
        let rs = regions(&s, View::Plan);
        let d = divide(&s.project, &rs[0], Some(SectionId(2)), 3, false).unwrap();
        s.project.commit(d.ops, "小梁").unwrap();
        s.project.beam_bolts("bolts B1 F10T M20 1 3").unwrap();
        assert!(
            s.project
                .model()
                .floor_assignment_regions
                .regions
                .iter()
                .all(|r| r.assignment.is_no_plate())
        );
        let combined = s.project.session.ratio_preview_task()().unwrap();
        for p in [&combined.long, &combined.short] {
            assert!(p.failures.is_empty(), "{:?}", p.failures);
            let m = &p.members[&host];
            assert_eq!(
                m.stations.iter().map(|s| s.xi).collect::<Vec<_>>(),
                [0., 1. / 3., 0.5, 2. / 3., 1.]
            );
            assert!(m.stations[1].peak.ratio.is_some());
            assert!(
                m.stations
                    .iter()
                    .any(|row| row.peak.detail.contains("lb=3000 mm")),
                "{m:?}"
            );
        }
        let coincident = &combined.long.members[&host].stations[1].peak;
        assert_eq!(coincident.item, "せん断");
        assert!(coincident.detail.starts_with("j端側"));
    }

    #[test]
    fn 長期短期の検定比図と部材詳細図は同じ部材を参照し編集後は残らない() {
        use crate::{
            scene::{Key, Sheet},
            state::{Rect, Selection},
        };
        let mut s = bay();
        omit_plates(&mut s);
        s.stage = 4;
        let result = s.project.session.ratio_preview_task()().unwrap();
        assert_eq!(result.long.combinations.len(), 1);
        assert_eq!(result.short.combinations.len(), 4);
        s.project.ratios = Some(Ok(result));
        let girder = s
            .project
            .members
            .iter()
            .position(|m| s.project.mark(m) == "G1")
            .unwrap();
        s.select([girder], Selection::Replace);
        let area = Rect {
            x: 0.,
            y: 0.,
            w: 850.,
            h: 640.,
        };
        let long_key = Key::new(&s, View::Plan, area, 0);
        for short in [false, true] {
            s.short_checks = short;
            let check = s.member_ratios(girder).unwrap();
            let summary = s.check_summary(girder);
            assert!(summary.contains(check.peak.verdict.as_ref()));
            assert!(summary.contains(&crate::scene::results::ratio_text(&check.peak)));
            assert!(check.stations.len() >= 3);
            assert!(check.peak.ratio.is_some(), "{check:?}");
            let p = check
                .stations
                .iter()
                .find(|p| Some(p.xi) == check.peak.xi)
                .unwrap();
            assert_eq!(check.peak.combination, p.peak.combination);
            assert_eq!(check.peak.item, p.peak.item);
            assert_eq!(p.cases.len(), if short { 4 } else { 1 });
            for view in [View::Plan, View::Orbit, View::Elevation] {
                let key = Key::new(&s, view, area, 0);
                if view == View::Plan {
                    assert_eq!(key != long_key, short);
                }
                let sheet = Sheet::new(&s, key, 0);
                assert!(sheet.legend.contains(s.check_period()));
                if view == View::Plan {
                    assert!(!sheet.values.is_empty());
                }
            }
        }
        let short = s.check_summary(girder);
        s.stage = 0;
        assert_eq!(s.check_summary(girder), short);
        assert!(s.member_ratios(girder).is_none());
        s.stage = 4;
        s.project.history(false).unwrap();
        assert!(s.ratios().is_none());
        assert_eq!(s.check_summary(girder), "未検定");
    }

    #[test]
    fn 取付梁の同じ位置で積載と長期と正負の標準地震力を比較する() {
        use crate::{
            scene::{Key, Sheet},
            state::{ForceComponent, Plot, Rect, Selection},
        };
        let (mut s, host, child, node) = branch_without_plates();
        let ll = s
            .project
            .model()
            .load_cases
            .iter()
            .find(|c| c.kind == LoadCaseKind::Live)
            .unwrap()
            .id;
        s.project
            .commit(
                vec![Box::new(EditManualLoad {
                    lc: ll,
                    target: LoadEditTarget::New,
                    name: "検証用積載".into(),
                    input: ManualLoadInput::Member {
                        elem: host,
                        direction: MemberLoadDirection::Global([0., 0., -1.]),
                        loading: MemberLoading::Fixed(MemberLoadKind::Point { a: 2400., p: 5000. }),
                    },
                })],
                "取付位置の積載荷重",
            )
            .unwrap();
        s.set_level(s.level);
        s.set_axis(s.axis);
        s.stage = 3;
        s.project.linear = Some(s.project.session.linear_preview_task("LL".into())().unwrap());
        let index = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(host.index()))
            .unwrap();
        s.select([index], Selection::Replace);
        s.cursor_mm = Some(2400.);
        s.plot = Plot::Force(ForceComponent::Qy);
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 800.,
            h: 600.,
        };
        let mut key = Key::new(&s, View::Plan, rect, 0);
        let read = |s: &State| {
            let r = &s.project.linear.as_ref().unwrap().single.response;
            let at = r.member_cut_mm(host, s.cursor_mm.unwrap()).unwrap();
            [
                at.forces[5],
                at.forces[1],
                at.j_side.unwrap()[1],
                r.support_reactions.as_ref().unwrap().total_n[0],
                r.disp[node.index()][0],
            ]
        };
        let live = read(&s);
        let result = &s.project.linear.as_ref().unwrap().single.response;
        let child_qy_n = result.member_cut_mm(child, 0.).unwrap().forces[1];
        assert!((result.support_reactions.as_ref().unwrap().total_n[2] - 5000.).abs() < 1e-5);
        assert!(
            (live[1] - live[2] - child_qy_n - 5000.).abs() < 1e-5,
            "{live:?} {child_qy_n}"
        );
        let mut select = |name: &str| {
            let preview = s.project.linear.take().unwrap();
            let i = preview
                .single
                .sources
                .iter()
                .position(|v| v.name == name)
                .unwrap();
            let (next, status) = sepika_app::app::App::linear_selection_task(preview, Some(i))();
            status.unwrap();
            s.project.linear = Some(next);
            let current = Key::new(&s, View::Plan, rect, 0);
            assert!(key != current);
            assert_eq!(s.cursor_mm, Some(2400.));
            assert_eq!(s.selected, Some(index));
            assert!(s.show_detail());
            let sheet = Sheet::new(&s, current, 0);
            assert!(sheet.legend.contains(name));
            key = sheet.key;
            read(&s)
        };
        let dl = select("DL");
        let long = select("DL + LL");
        for i in 0..5 {
            assert!((long[i] - dl[i] - live[i]).abs() < 1e-5);
        }
        let mut directions = Vec::new();
        for axis in ["EX", "EY"] {
            let e = select(axis);
            let plus = select(&format!("DL + LL + {axis}"));
            let minus = select(&format!("DL + LL - {axis}"));
            directions.push((axis, e));
            assert!(e[0].abs() > 1.);
            for i in 0..5 {
                assert!((plus[i] - long[i] - e[i]).abs() < 1e-5);
                assert!((minus[i] - long[i] + e[i]).abs() < 1e-5);
            }
        }
        let preview = s.project.linear.take().unwrap();
        let previous = preview.single.active;
        let (preview, status) = sepika_app::app::App::linear_selection_task(preview, None)();
        status.unwrap();
        let env = preview.envelope.as_ref().unwrap();
        let cut = env.cut_mm(host, 2400.).unwrap();
        for (i, side) in [&cut[5].i, &cut[1].i, cut[1].j.as_ref().unwrap()]
            .iter()
            .enumerate()
        {
            let &(axis, e) = directions
                .iter()
                .max_by(|a, b| a.1[i].abs().total_cmp(&b.1[i].abs()))
                .unwrap();
            for (ex, sign) in side.iter().zip([1., -1.]) {
                assert!((ex.value - (long[i] + sign * e[i].abs())).abs() < 1e-5);
                let op = if sign * e[i] > 0. { "+" } else { "-" };
                assert!(ex.names.contains(&format!("DL + LL {op} {axis}").as_str()));
            }
        }
        assert_eq!(
            preview.traces(host, 0)[0].last().unwrap().1[1],
            cut[1].i[0].value
        );
        assert_eq!(
            preview.traces(host, 1)[1][0].1[1],
            cut[1].j.as_ref().unwrap()[1].value
        );
        assert!(env.cut_mm(host, 1234.56).unwrap()[1].j.is_none());
        assert!(env.cut_mm(host, -1.).is_err());
        s.project.linear = Some(preview);
        for view in [View::Plan, View::Orbit, View::Elevation] {
            let current = Key::new(&s, view, rect, 0);
            assert!(key != current);
            let sheet = Sheet::new(&s, current, 0);
            assert!(sheet.legend.contains("包絡"));
        }
        assert!(s.show_detail());
        assert_eq!(s.cursor_mm, Some(2400.));
        let preview = s.project.linear.take().unwrap();
        let (preview, status) =
            sepika_app::app::App::linear_selection_task(preview, Some(previous))();
        status.unwrap();
        assert!(preview.envelope.is_none());
        assert_eq!(preview.traces(host, 0).len(), 1);
    }

    #[test]
    fn 取付梁を入力した架構で自重を解く() {
        let (mut s, host, child, node) = branch_without_plates();
        let path = std::env::temp_dir().join(format!("sepika-linear-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let mut p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        let solve = p.session.linear_preview_task("DL".into());
        let preview = solve().unwrap();
        let result = &preview.single.response;
        assert_eq!(result.members[&host].len(), 2);
        assert_eq!(result.members[&child][0].segment.nodes[0], node);
        assert!(result.disp[node.index()][2] < 0.);
        assert!(result.support_reactions.as_ref().unwrap().total_n[2] > 0.);
        p.linear = Some(preview);
        s.load(p);
        use crate::{
            scene::{Key, Sheet},
            state::{ForceComponent, Plot, Rect},
        };
        s.stage = 3;
        let host_index = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(host.index()))
            .unwrap();
        assert!(!s.show_detail());
        s.select([host_index], crate::state::Selection::Replace);
        assert!(s.show_detail());
        let detail_width = s.frame(960., 600.).inspector;
        s.cursor_mm = Some(2400.);
        s.detail = false;
        assert!(detail_width > s.frame(960., 600.).inspector);
        s.select([host_index], crate::state::Selection::Segment(0));
        assert!(s.show_detail());
        assert_eq!(s.cursor_mm, None);
        s.stage = 0;
        assert!(!s.show_detail());
        s.stage = 3;
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 800.,
            h: 600.,
        };
        let mut previous = None;
        for plot in [
            Plot::Force(ForceComponent::Mz),
            Plot::Force(ForceComponent::Qy),
            Plot::Force(ForceComponent::N),
            Plot::Deformation,
            Plot::Reaction(2),
        ] {
            s.plot = plot;
            let key = Key::new(&s, View::Orbit, rect, 0);
            assert!(previous.is_none_or(|old| old != key));
            let mut sheet = Sheet::new(&s, key, 0);
            assert!(sheet.legend.contains(plot.label()), "{}", sheet.legend);
            assert!(!sheet.values.is_empty(), "{plot:?}");
            sheet.highlight(&s);
            assert!(
                sheet
                    .lines
                    .iter()
                    .all(|l| l.vertices([800., 600.]).into_iter().all(f32::is_finite))
            );
            previous = Some(sheet.key);
        }
        s.plot_values = false;
        for plot in [
            Plot::Force(ForceComponent::My),
            Plot::Force(ForceComponent::Qz),
            Plot::Reaction(0),
            Plot::Reaction(1),
            Plot::Reaction(3),
            Plot::Reaction(4),
            Plot::Reaction(5),
        ] {
            s.plot = plot;
            for view in View::ALL {
                let sheet = Sheet::new(&s, Key::new(&s, view, rect, 0), 0);
                assert!(sheet.legend.contains(plot.label()));
                assert!(sheet.values.is_empty());
                s.plot_step = 1;
                assert!(sheet.key != Key::new(&s, view, rect, 0));
                s.plot_step = 0;
            }
        }
        s.project.refresh();
        assert!(s.project.linear.is_none());
        assert!(s.active_plot().is_none());
    }

    #[test]
    fn 取付梁と解析区間は同一節点を共有し元の一本と材端を保存する() {
        let (s, host, child, node) = branch();
        let p = &s.project;
        let parts = &p.topology.segments[&host];
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0].range_mm, [0., 2400.]);
        assert_eq!(parts[1].range_mm, [2400., 9000.]);
        assert_eq!(parts[0].original_ends, [true, false]);
        assert_eq!(parts[1].original_ends, [false, true]);
        assert_eq!(parts[0].nodes[1], node);
        assert_eq!(parts[1].nodes[0], node);
        assert_eq!(p.topology.segments[&child][0].nodes[0], node);
        assert_eq!(p.model().element(host).unwrap().nodes.len(), 2);
        assert!(p.analysis_stop.is_none());
    }

    #[test]
    fn 取付材の削除で自動節点だけを消し取消再実行しても節点番号を壊さない() {
        let (mut s, host, child, node) = branch();
        let p = &mut s.project;
        let n = p.model().nodes.len();
        p.commit(
            vec![Box::new(AddNode {
                coord: [10000., 0., 0.],
                restraint: Dof6Mask::FREE,
            })],
            "独立節点",
        )
        .unwrap();
        p.commit(vec![Box::new(DeleteMember { id: child })], "削除")
            .unwrap();
        assert_eq!(p.model().nodes.len(), n - 1);
        assert_eq!(p.model().nodes.last().unwrap().coord, [10000., 0., 0.]);
        assert_eq!(p.topology.segments[&host].len(), 1);
        p.history(false).unwrap();
        assert_eq!(p.topology.segments[&host][0].nodes[1], node);
        assert_eq!(
            p.model().elements[child.index()].nodes.as_slice(),
            [node, NodeId(node.0 + 1)].as_slice()
        );
        p.history(true).unwrap();
        assert_eq!(p.model().nodes.len(), n - 1);
        assert_eq!(p.model().nodes.last().unwrap().coord, [10000., 0., 0.]);
    }

    #[test]
    fn 支点が残る取付位置は部材削除後も残す() {
        let (mut s, host, child, node) = branch();
        let p = &mut s.project;
        p.commit(
            vec![Box::new(SetNodeRestraint {
                node,
                restraint: Dof6Mask::PINNED,
            })],
            "拘束",
        )
        .unwrap();
        p.commit(vec![Box::new(DeleteMember { id: child })], "削除")
            .unwrap();
        assert_eq!(p.model().node(node).unwrap().restraint, Dof6Mask::PINNED);
        assert_eq!(p.topology.segments[&host].len(), 2);
    }

    #[test]
    fn 距離指定と中央指定はスパン変更に別々に追従し材外なら拒否する() {
        let (mut s, host, _, node) = branch();
        let j = s.project.model().element(host).unwrap().nodes[1];
        let move_to = |x| {
            Box::new(SetNodeCoord {
                node: j,
                coord: [x, 0., 3500.],
            }) as Edit
        };
        s.project.commit(vec![move_to(7000.)], "スパン").unwrap();
        assert_eq!(
            s.project.model().node(node).unwrap().coord,
            [2400., 0., 3500.]
        );
        assert!(s.project.commit(vec![move_to(2000.)], "材外").is_err());
        assert_eq!(s.project.model().node(j).unwrap().coord[0], 7000.);
        let d = connections::change_attachment(&s, 0, "mid", false).unwrap();
        s.project.commit(d.ops, "中央").unwrap();
        assert_eq!(s.project.model().node(node).unwrap().coord[0], 3500.);
        s.project.commit(vec![move_to(6000.)], "変更").unwrap();
        assert_eq!(s.project.model().node(node).unwrap().coord[0], 3000.);
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().node(node).unwrap().coord[0], 3500.);
    }

    #[test]
    fn 取付位置を保存して再読込すると同じ区間と取付先を再生成する() {
        let (mut s, host, _, node) = branch();
        let path = std::env::temp_dir().join(format!("sepika-branch-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            p.model().frame_connections,
            s.project.model().frame_connections
        );
        assert_eq!(p.topology.segments[&host][0].nodes[1], node);
        assert_eq!(p.topology.segments[&host][1].range_mm, [2400., 9000.]);
    }

    #[test]
    fn ブレース一組の取付節点を柱大梁と共有して解き移動と削除を取り消す() {
        use crate::state::Selection;
        let lo = [0., 0., 0.];
        let hi = [9000., 0., 3500.];
        for (shape, points) in [
            (
                BraceShape::InvertedV,
                [lo, [9000., 0., 0.], [3000., 0., 3500.]],
            ),
            (BraceShape::KLeft, [[9000., 0., 0.], hi, [0., 0., 1500.]]),
            (
                BraceShape::KRight,
                [lo, [0., 0., 3500.], [9000., 0., 1500.]],
            ),
            (BraceShape::V, [[0., 0., 3500.], hi, [4500., 0., 0.]]),
        ] {
            let mut s = bay();
            omit_plates(&mut s);
            let model = s.project.model();
            let count = model.nodes.len();
            let first = model.elements.len();
            let ends = points.map(|q| (point_at(model, q).unwrap(), None));
            let d = brace::converging(&s.project, ends, Some(SectionId(4)), shape).unwrap();
            assert_eq!(d.select.len(), 2);
            s.project.commit(d.ops, "組").unwrap();
            let model = s.project.model();
            assert_eq!(model.nodes.len(), count + 1);
            let FrameConnection::Attachment { node, host, .. } = model.frame_connections[0] else {
                panic!()
            };
            assert_eq!(model.nodes[node.index()].coord, points[2]);
            let result = s.project.session.linear_preview_task("DL".into())().unwrap();
            let rows = &result.single.response.members;
            assert_eq!(rows[&host].len(), 2);
            assert_eq!(rows[&host][0].segment.nodes[1], node);
            assert_eq!(rows[&host][1].segment.nodes[0], node);
            for id in [first, first + 1] {
                let part = &rows[&ElemId(id as u32)][0];
                assert_eq!(part.segment.nodes[1], node);
                assert!(part.forces.iter().any(|(_, f)| f[0].abs() > 1e-5));
            }
            let ratios = s.project.session.ratio_preview_task()().unwrap();
            for period in [&ratios.long, &ratios.short] {
                assert!(
                    period.failures.is_empty(),
                    "{shape:?} {:?}",
                    period.failures
                );
                let checks = &period.members[&host];
                let xi = rows[&host][0].segment.range_mm[1]
                    / model.member_length(&model.elements[host.index()]);
                let station = checks
                    .stations
                    .iter()
                    .find(|st| (st.xi - xi).abs() < 1e-10)
                    .unwrap_or_else(|| panic!("{shape:?} {checks:?}"));
                assert!(station.peak.ratio.is_some(), "{shape:?} {station:?}");
                if matches!(shape, BraceShape::KLeft | BraceShape::KRight) {
                    assert_eq!(station.cases.len(), period.combinations.len());
                    for case in &station.cases {
                        let linear = s
                            .project
                            .session
                            .linear_preview_task(case.combination.clone())(
                        )
                        .unwrap();
                        let sides = case.force_sides_n.unwrap();
                        let parts = &linear.single.response.members[&host];
                        let expected = [parts[0].forces.last().unwrap().1, parts[1].forces[0].1];
                        for (force, actual) in expected.into_iter().zip(sides) {
                            for k in 0..3 {
                                assert!((force[k] - actual[k]).abs() < 1e-4, "{case:?}");
                            }
                        }
                    }
                }
            }
            let d = connections::change_attachment(&s, 0, "i1200", false).unwrap();
            s.project.commit(d.ops, "取付").unwrap();
            assert!((s.project.topology.segments[&host][0].range_mm[1] - 1200.).abs() < 1e-6);
            s.project.history(false).unwrap();
            s.select([first], Selection::Replace);
            let d = selected(&s, Tool::Delete, None, 0, "").unwrap();
            s.project.commit(d.ops, "組削除").unwrap();
            assert_eq!(s.project.model().nodes.len(), count);
            assert_eq!(s.project.model().elements.len(), first);
            assert!(s.project.model().frame_connections.is_empty());
            s.project.history(false).unwrap();
            assert_eq!(s.project.model().nodes[node.index()].coord, points[2]);
            assert_eq!(s.project.model().frame_connections.len(), 2);
        }
    }

    #[test]
    fn ブレースの接合部を保存し交差節点を支点に含めない() {
        let mut s = bay();
        omit_plates(&mut s);
        let model = s.project.model();
        let count = model.nodes.len();
        let first = model.elements.len();
        let ends = [[0., 0., 0.], [9000., 0., 3500.]].map(|q| (point_at(model, q).unwrap(), None));
        let d = brace::cross(
            &s.project,
            ends,
            Some(SectionId(4)),
            [true, false, false, false],
        )
        .unwrap();
        s.project.commit(d.ops, "X形").unwrap();
        s.select([first], crate::state::Selection::Replace);
        for (mode, name) in ["標準", "下部", "上部", "中央"].into_iter().enumerate() {
            let d = attributes::edit(&s, Property::BraceJoint, mode, [false; 8], name).unwrap();
            s.project.commit(d.ops, "接合部").unwrap();
        }
        let path = std::env::temp_dir().join(format!("sepika-brace-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let saved = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        let model = saved.model();
        assert_eq!(model.splice_specification(SectionId(4)), Some("標準"));
        assert_eq!(
            model.brace_joints[0].overrides,
            ["下部", "上部", "中央"].map(|n| Some(n.to_owned()))
        );
        let run = saved.session.linear_preview_task("DL".into())().unwrap();
        let ratios = saved.session.ratio_preview_task()().unwrap();
        for period in [&ratios.long, &ratios.short] {
            assert!(period.failures.is_empty(), "{:?}", period.failures);
            for id in [first, first + 1] {
                let checks = &period.members[&ElemId(id as u32)];
                assert_eq!(
                    checks.stations.iter().map(|st| st.xi).collect::<Vec<_>>(),
                    [0., 0.5, 1.],
                    "{checks:?}"
                );
                assert!(
                    checks.stations.iter().all(|st| st.peak.ratio.is_some()),
                    "{checks:?}"
                );
            }
        }
        let response = &run.single.response;
        let crossing = response.members[&ElemId(first as u32)][0].segment.nodes[1];
        assert!(crossing.index() >= count);
        assert_eq!(
            response.members[&ElemId(first as u32 + 1)][1].segment.nodes[0],
            crossing
        );
        assert_eq!(response.disp[crossing.index()][1], 0.);
        assert!(
            response
                .support_reactions
                .as_ref()
                .unwrap()
                .nodes
                .iter()
                .all(|(id, _)| *id != crossing)
        );
    }

    #[test]
    fn 交差ブレースの座屈長さは元材を既定とし軸別指定で圧縮検定のみ変える() {
        use crate::state::Selection;
        let mut s = bay();
        omit_plates(&mut s);
        let m = s.project.model();
        let first = m.elements.len();
        let ends = [[0., 0., 0.], [9000., 0., 3500.]].map(|q| (point_at(m, q).unwrap(), None));
        let d = brace::cross(
            &s.project,
            ends,
            Some(SectionId(4)),
            [true, false, false, false],
        )
        .unwrap();
        s.project.commit(d.ops, "組").unwrap();
        let id = ElemId(first as u32);
        let baseline = s.project.session.ratio_preview_task()().unwrap();
        let base = &baseline.short.members[&id];
        s.select([first, first + 1], Selection::Replace);
        let d = connections::crossing(&s, true, true, false).unwrap();
        s.project.commit(d.ops, "拘束あり").unwrap();
        let before = s.project.session.ratio_preview_task()().unwrap();
        assert_eq!(base.peak.ratio, before.short.members[&id].peak.ratio);
        s.select([first], Selection::Replace);
        let edit =
            |s: &State, text: &str| attributes::edit(s, Property::Buckling, 0, [false; 8], text);
        for bad in ["0,1200", "3600,NaN", "-,-1", "1000"] {
            assert!(edit(&s, bad).is_err());
        }
        let length = 9000_f64.hypot(3500.);
        let d = edit(&s, &format!("{length},{length}")).unwrap();
        s.project.commit(d.ops, "元の節点間距離").unwrap();
        let explicit = s.project.session.ratio_preview_task()().unwrap();
        for (a, b) in before.short.members[&id]
            .stations
            .iter()
            .zip(&explicit.short.members[&id].stations)
        {
            assert_eq!(a.peak.ratio, b.peak.ratio);
        }
        let d = edit(&s, "-,4200").unwrap();
        s.project.commit(d.ops, "弱軸").unwrap();
        let attr = &s.project.model().steel_design_attrs[0];
        assert_eq!(
            (attr.elem, attr.lk_y_direct, attr.lk_z_direct),
            (id, None, Some(4200.))
        );
        let after = s.project.session.ratio_preview_task()().unwrap();
        let other = ElemId(first as u32 + 1);
        assert_eq!(
            after.short.members[&other].peak.ratio,
            before.short.members[&other].peak.ratio
        );
        let cut = &after.short.members[&id].stations[1];
        assert!(cut.label.contains("交差"));
        let mut changed = false;
        let mut tension = false;
        for case in &cut.cases {
            let prior = before.short.members[&id].stations[1]
                .cases
                .iter()
                .find(|c| c.combination == case.combination)
                .unwrap();
            assert_eq!(prior.force_sides_n, case.force_sides_n);
            let sides = case.force_sides_n.unwrap();
            if sides.iter().all(|f| f[0] < 0.) && case.ratio.unwrap() < prior.ratio.unwrap() {
                changed = true;
            }
            if sides.iter().all(|f| f[0] > 0.) {
                tension = true;
                assert_eq!(case.ratio, prior.ratio);
            }
        }
        assert!(changed && tension, "{cut:?}");
        let path =
            std::env::temp_dir().join(format!("sepika-buckling-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let saved = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            saved.model().steel_design_attrs,
            s.project.model().steel_design_attrs
        );
        let restored = saved.session.ratio_preview_task()().unwrap();
        assert_eq!(
            restored.short.members[&id].peak.ratio,
            after.short.members[&id].peak.ratio
        );
        let d = edit(&s, "").unwrap();
        s.project.commit(d.ops, "既定").unwrap();
        assert!(s.project.model().steel_design_attrs.is_empty());
        s.project.history(false).unwrap();
        assert_eq!(Property::Buckling.fields(&s, 0).unwrap().input, "-,4200");
    }

    #[test]
    fn 水平ブレースの交差部で面外自重を架空の支点に逃がさない() {
        let mut s = bay();
        omit_plates(&mut s);
        let model = s.project.model();
        let ends =
            [[0., 0., 3500.], [9000., 6000., 3500.]].map(|q| (point_at(model, q).unwrap(), None));
        let sec = model
            .sections
            .iter()
            .find(|sec| sec.name == "HBR1")
            .unwrap()
            .id;
        let d = brace::cross(&s.project, ends, Some(sec), [true, false, false, false]).unwrap();
        s.project.commit(d.ops, "水平X形").unwrap();
        let reason = s.project.session.linear_preview_task("DL".into())().unwrap_err();
        assert!(reason.contains("面外荷重"), "{reason}");
        let ids = s
            .project
            .members
            .iter()
            .enumerate()
            .filter_map(|(i, m)| (m.kind == "ブレース").then_some(i))
            .collect::<Vec<_>>();
        s.select(ids, crate::state::Selection::Replace);
        let d = connections::crossing(&s, false, false, false).unwrap();
        s.project.commit(d.ops, "非接続").unwrap();
        let run = s.project.session.linear_preview_task("DL".into())().unwrap();
        assert!(
            run.single
                .response
                .members
                .values()
                .all(|rows| rows.len() == 1)
        );
    }

    #[test]
    fn ブレース交差の接続と座屈拘束を独立させる() {
        let mut s = bay();
        omit_plates(&mut s);
        let mut ids = vec![];
        for (a, b) in [
            ([0., 0., 0.], [9000., 0., 3500.]),
            ([9000., 0., 0.], [0., 0., 3500.]),
        ] {
            let m = s.project.model();
            let d = line(
                &s.project,
                Tool::Brace,
                point_at(m, a).unwrap(),
                point_at(m, b).unwrap(),
                Some(SectionId(4)),
            )
            .unwrap();
            ids.push(m.elements.len());
            s.project.commit(d.ops, "斜材").unwrap();
        }
        s.select(ids, crate::state::Selection::Replace);
        let pair = connections::selected_pair(&s).unwrap();
        let count = s.project.model().nodes.len();
        let mut non_connected = None;
        for (transfer, restraint) in [(false, true), (true, false), (false, false)] {
            let d = connections::crossing(&s, transfer, restraint, false).unwrap();
            s.project.commit(d.ops, "交差").unwrap();
            assert_eq!(s.project.model().nodes.len(), count);
            let graph = &s.project.topology;
            assert_eq!(graph.nodes_mm.len(), count + usize::from(transfer));
            assert_eq!(graph.segments[&pair[0]].len(), if transfer { 2 } else { 1 });
            let review = s.project.session.frame_review_task(None, 1., false)();
            let row = review
                .findings
                .iter()
                .find(|f| {
                    f.correction == Some(sepika_app::app::frame_review::Correction::Crossing)
                        && f.members.contains(&pair[0])
                })
                .unwrap();
            assert_eq!(row.severity, DiagSeverity::Info);
            assert_eq!(row.message.contains("非接続"), !transfer);
            assert_eq!(row.message.contains("座屈拘束あり"), restraint);
            if transfer {
                assert_eq!(graph.nodes_mm[count], [4500., 0., 1750.]);
                assert_eq!(
                    graph.segments[&pair[0]][0].nodes[1],
                    graph.segments[&pair[1]][1].nodes[0]
                );
            }
            assert!(s.project.analysis_stop.is_none());
            assert!(s.project.model().frame_connections.iter().any(|c|matches!(c,FrameConnection::Crossing{buckling_restraint,..} if *buckling_restraint==restraint)));
            if !transfer {
                let check = s.project.session.ratio_preview_task()().unwrap();
                assert!(
                    check.short.failures.is_empty(),
                    "{:?}",
                    check.short.failures
                );
                let ratio = check.short.members[&pair[0]].peak.ratio.unwrap();
                assert_eq!(*non_connected.get_or_insert(ratio), ratio);
            }
            {
                let run = s.project.session.linear_preview_task("DL".into())().unwrap();
                assert_eq!(
                    run.single.response.members[&pair[0]].len(),
                    if transfer { 2 } else { 1 }
                );
            }
        }
    }
    #[test]
    fn 未接続端は指定した行だけを修正し取消で座標も戻す() {
        let mut s = bay();
        let m = s.project.model();
        let a = point_at(m, [2400., 3., 3500.]).unwrap();
        let b = point_at(m, [2400., 5997., 3500.]).unwrap();
        let d = line(&s.project, Tool::Girder, a, b, Some(SectionId(0))).unwrap();
        s.project.commit(d.ops, "追加").unwrap();
        let i = s.project.members.len() - 1;
        s.select([i], crate::state::Selection::Replace);
        assert!(connections::candidates(&s, "2").is_err());
        let review = s.project.session.frame_review_task(None, 4., false)();
        assert_eq!(
            review
                .findings
                .iter()
                .filter(|r| matches!(
                    r.correction,
                    Some(sepika_app::app::frame_review::Correction::End(_))
                ))
                .count(),
            2
        );
        assert!(review.prepared.is_none());
        s.project.review = Some(review);
        let mut rows = connections::candidates(&s, "4").unwrap();
        assert_eq!(rows.len(), 2);
        rows[0].checked = true;
        let before = rows[0].end;
        rows[0].end.new_mm[0] += 1.;
        assert!(connections::repair(&s.project, &rows).is_err());
        rows[0].end = before;
        let d = connections::repair(&s.project, &rows).unwrap();
        s.project.commit(d.ops, "修正").unwrap();
        assert!(s.project.review.is_none());
        assert_eq!(
            s.project.members[i].reference,
            [[2400., 0., 3500.], [2400., 5997., 3500.]]
        );
        s.project.history(false).unwrap();
        assert_eq!(s.project.members[i].reference, [a.mm, b.mm]);
        assert!(s.project.model().frame_connections.is_empty());
        s.project
            .commit(
                vec![Box::new(SetNodeSupportSpring {
                    node: rows[0].end.node,
                    spring: Some([1.; 6]),
                })],
                "ばね",
            )
            .unwrap();
        let remaining = connections::candidates(&s, "4").unwrap();
        assert_eq!(remaining.len(), 1);
        assert_eq!(remaining[0].end.node, rows[1].end.node);
    }

    #[test]
    fn 斜材作図中の交差設定を保存し投影だけの交点は接続しない() {
        let mut s = bay();
        let mut first = ElemId(0);
        for (i, (a, b)) in [
            ([0., 0., 0.], [9000., 0., 3500.]),
            ([9000., 0., 0.], [0., 0., 3500.]),
            ([9000., 6000., 0.], [0., 6000., 3500.]),
        ]
        .into_iter()
        .enumerate()
        {
            let m = s.project.model();
            let mut d = line(
                &s.project,
                Tool::Brace,
                point_at(m, a).unwrap(),
                point_at(m, b).unwrap(),
                Some(SectionId(4)),
            )
            .unwrap();
            match i {
                0 => first = ElemId(m.elements.len() as u32),
                1 => connections::pair_new_brace(m, &mut d, first, [true, false, false, false])
                    .unwrap(),
                _ => {
                    assert!(
                        connections::pair_new_brace(m, &mut d, first, [true, true, false, false])
                            .is_err()
                    );
                    continue;
                }
            }
            s.project.commit(d.ops, "X形").unwrap();
        }
        let path = std::env::temp_dir().join(format!("sepika-braces-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert!(matches!(
            p.model().frame_connections.as_slice(),
            [FrameConnection::Crossing {
                transfer: true,
                buckling_restraint: false,
                ..
            }]
        ));
        assert_eq!(p.topology.nodes_mm.last().unwrap(), &[4500., 0., 1750.]);
    }

    #[test]
    fn 柱途中の取付で下端からの距離を保存し斜材端を共有する() {
        let mut s = bay();
        let m = s.project.model();
        let col = m
            .elements
            .iter()
            .find(|e| m.interior_fraction(e.id, [0., 0., 1200.]).is_some())
            .unwrap()
            .id;
        let (snap, binding) = connections::reference(m, &format!("#{}:i1200", col.0)).unwrap();
        let b = point_at(m, [9000., 0., 3500.]).unwrap();
        let id = ElemId(m.elements.len() as u32);
        let d = line_at(
            &s.project,
            Tool::Brace,
            snap,
            b,
            Some(SectionId(4)),
            [Some(binding), None],
        )
        .unwrap();
        s.project.commit(d.ops, "ブレース").unwrap();
        let graph = &s.project.topology;
        assert_eq!(graph.segments[&col][0].range_mm, [0., 1200.]);
        assert_eq!(
            graph.segments[&col][1].nodes[0],
            graph.segments[&id][0].nodes[0]
        );
        assert_eq!(graph.segments[&col][1].range_mm, [1200., 3500.]);
    }

    #[test]
    fn 寸法と通りの参照は端部への丸めをせず交点を求める() {
        let p = frame("3000,6000 / 4000 / 3500", 2).unwrap();
        let mut m = p.model().clone();
        let a = point_at(&m, [0., 0., 3500.]).unwrap();
        let b = point_at(&m, [9000., 0., 3500.]).unwrap();
        let (cmd, id) = beam_command(&m, a.point, b.point).unwrap();
        assert!(cmd.apply(&mut m).rejection().is_none());
        assert_eq!(
            m.attachment_point(id, &AttachmentPosition::Axis("X2".into()), [0.; 3])
                .unwrap(),
            [3000., 0., 3500.]
        );
        assert_eq!(
            m.attachment_point(id, &AttachmentPosition::FromJ(1400.), [0.; 3])
                .unwrap(),
            [7600., 0., 3500.]
        );
        assert!(
            m.attachment_point(id, &AttachmentPosition::FromI(9000.), [0.; 3])
                .is_err()
        );
    }
    #[test]
    fn 隣接構面の組ブレースで耐震壁周辺柱が分割されると両材を示して停止する() {
        let mut s = bay();
        let r = regions(&s, View::Elevation).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(6)), 0).unwrap();
        s.project.commit(vec![op], "壁").unwrap();
        let m = s.project.model();
        let start = m.elements.len();
        let ends = [[0., 6000., 0.], [0., 6000., 3500.], [0., 0., 1500.]]
            .map(|p| (point_at(m, p).unwrap(), None));
        let d = brace::converging(&s.project, ends, Some(SectionId(4)), BraceShape::KLeft).unwrap();
        s.project.commit(d.ops, "K型").unwrap();
        let report = s.project.session.frame_review_task(None, 1., true)();
        let f = report
            .findings
            .iter()
            .find(|f| f.wall == Some(WallPlateId(0)))
            .unwrap();
        assert_eq!(f.severity, DiagSeverity::Error);
        assert!(
            f.members.contains(&ElemId(start as u32))
                && f.members.contains(&ElemId(start as u32 + 1))
        );
        assert!(f.node.is_some() && f.correction.is_some());
        assert!(report.prepared.as_ref().unwrap().is_err());
        s.project.review = Some(report);
        assert!(s.project.prepared().is_none());
        let reason = s.project.session.linear_preview_task("DL".into())().unwrap_err();
        for item in [
            "耐震壁 W0",
            "1500.0 mm",
            &format!("#{start}"),
            &format!("#{}", start + 1),
        ] {
            assert!(reason.contains(item), "{reason}");
        }
    }

    #[test]
    fn 周辺の梁に中間節点がある場合の停止理由は耐震壁とスリット壁で異なる() {
        let mut s = bay();
        let r = regions(&s, View::Elevation).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(6)), 0).unwrap();
        s.project.commit(vec![op], "壁").unwrap();
        let a = point_at(s.project.model(), [2400., 0., 3500.]).unwrap();
        let b = point_at(s.project.model(), [2400., 6000., 3500.]).unwrap();
        let d = line(&s.project, Tool::Girder, a, b, Some(SectionId(0))).unwrap();
        s.project.commit(d.ops, "取付").unwrap();
        let msg = s.project.model().check_frame_analysis().unwrap_err();
        assert!(
            msg.contains("耐震壁 W0") && msg.contains("2400.0 mm"),
            "{msg}"
        );
        let mut model = s.project.model().clone();
        model.wall_plates[0].slit.column_face[1] = true;
        let msg = model.check_frame_analysis().unwrap_err();
        assert!(!msg.contains("耐震壁") && msg.contains("未検証"), "{msg}");
        assert!(
            model
                .frame_wall_conflicts(&model.frame_topology().unwrap())
                .unwrap()
                .is_empty()
        );
        let a = point_at(s.project.model(), [6100., 0., 3500.]).unwrap();
        let b = point_at(s.project.model(), [6100., 6000., 3500.]).unwrap();
        let d = line(&s.project, Tool::Girder, a, b, Some(SectionId(0))).unwrap();
        s.project.commit(d.ops, "二つ目の取付").unwrap();
        let r = s.project.session.frame_review_task(None, 1., true)();
        let conflicts = r
            .findings
            .iter()
            .filter(|f| f.wall == Some(WallPlateId(0)))
            .collect::<Vec<_>>();
        assert_eq!(conflicts.len(), 2);
        assert!(conflicts[0].message.contains("2400.0 mm"));
        assert!(conflicts[1].message.contains("6100.0 mm"));
        assert_ne!(conflicts[0].node, conflicts[1].node);
        assert!(r.prepared.unwrap().is_err());
    }

    #[test]
    fn 材内同士の交差は明示時だけ分割して同じ解析節点を使う() {
        let mut s = bay();
        let mut ids = vec![];
        for (a, b) in [
            ([0., 0., 3500.], [9000., 6000., 3500.]),
            ([9000., 0., 3500.], [0., 6000., 3500.]),
        ] {
            let m = s.project.model();
            let d = line(
                &s.project,
                Tool::Girder,
                point_at(m, a).unwrap(),
                point_at(m, b).unwrap(),
                Some(SectionId(0)),
            )
            .unwrap();
            ids.push(m.elements.len());
            s.project.commit(d.ops, "大梁").unwrap();
        }
        s.select(ids, crate::state::Selection::Replace);
        let pair = connections::selected_pair(&s).unwrap();
        let candidates = |s: &State| {
            s.project
                .model()
                .review_connections(&s.project.topology, None, 1.)
                .unwrap()
                .intersections
        };
        assert_eq!(candidates(&s).len(), 1);
        let d = connections::crossing(&s, false, false, false).unwrap();
        s.project.commit(d.ops, "非接続").unwrap();
        assert!(candidates(&s).is_empty());
        assert_eq!(s.project.topology.segments[&pair[0]].len(), 1);
        let d = connections::crossing(&s, true, false, false).unwrap();
        s.project.commit(d.ops, "接続").unwrap();
        let g = &s.project.topology;
        assert_eq!(g.nodes_mm.last().unwrap(), &[4500., 3000., 3500.]);
        assert_eq!(
            g.segments[&pair[0]][0].nodes[1],
            g.segments[&pair[1]][1].nodes[0]
        );
        assert!(candidates(&s).is_empty());
        let m = s.project.model();
        let d = line(
            &s.project,
            Tool::Girder,
            point_at(m, [4500., 0., 3500.]).unwrap(),
            point_at(m, [4500., 6000., 3500.]).unwrap(),
            Some(SectionId(0)),
        )
        .unwrap();
        let third = ElemId(m.elements.len() as u32);
        s.project.commit(d.ops, "中央の梁").unwrap();
        let mut m = s.project.model().clone();
        m.frame_connections.push(FrameConnection::Crossing {
            members: [pair[0], third],
            transfer: true,
            buckling_restraint: false,
        });
        for _ in 0..2 {
            let g = m.frame_topology().unwrap();
            assert!(
                m.review_connections(&g, None, 1.)
                    .unwrap()
                    .intersections
                    .is_empty()
            );
            let node = g.segments[&third][0].nodes[1];
            for id in pair {
                assert_eq!(g.segments[&id].len(), 2);
                assert_eq!(g.segments[&id][0].nodes[1], node);
            }
            m.frame_connections.reverse();
        }
        m.frame_connections.push(FrameConnection::Crossing {
            members: [pair[1], third],
            transfer: false,
            buckling_restraint: false,
        });
        assert!(m.frame_topology().is_err());
        s.project.history(false).unwrap();
        s.project.history(false).unwrap();
        assert_eq!(s.project.topology.segments[&pair[0]].len(), 1);
    }

    #[test]
    fn 準備計算で取付位置と実際の区間数を確認し入力と履歴を変えない() {
        let (s, host, child, node) = branch_without_plates();
        let rev = batch::revision(&s);
        let p = &s.project;
        let r = p.session.frame_review_task(None, 1., true)();
        let (nodes, segments) = r.prepared.as_ref().unwrap().as_ref().unwrap().mesh_counts();
        assert_eq!(r.nodes, 10);
        assert_eq!(nodes, 12); // 架構10節点と各階の代表節点。
        assert_eq!(segments, p.model().elements.len() + 2);
        let row = r
            .findings
            .iter()
            .find(|f| {
                f.node == Some(node) && f.members.contains(&host) && f.members.contains(&child)
            })
            .unwrap();
        assert_eq!(row.severity, DiagSeverity::Info);
        assert!(row.message.contains("2400.00 mm"));
        assert_eq!(batch::revision(&s), rev);
        assert!(p.linear.is_none());
    }

    mod prepared;

    #[test]
    fn 最後の節点荷重を外すまで自動節点を保ち取消で参照を復元する() {
        let (mut s, host, child, node) = branch_without_plates();
        let p = &mut s.project;
        let lc = p
            .model()
            .load_cases
            .iter()
            .find(|c| c.kind == LoadCaseKind::Live)
            .unwrap()
            .id;
        let index = p.model().load_case(lc).unwrap().nodal.len();
        p.commit(
            vec![Box::new(EditManualLoad {
                lc,
                target: LoadEditTarget::New,
                name: "取付点".into(),
                input: ManualLoadInput::Nodal {
                    node,
                    values: [0., 0., -100., 0., 0., 0.],
                },
            })],
            "節点荷重",
        )
        .unwrap();
        p.commit(vec![Box::new(DeleteMember { id: child })], "取付材の削除")
            .unwrap();
        omit_plates(&mut s);
        let p = &mut s.project;
        let n = p.model().nodes.len();
        assert_eq!(p.topology.segments[&host][0].nodes[1], node);
        let r = p.session.frame_review_task(None, 1., true)();
        assert!(r.prepared.unwrap().is_ok(), "{:?}", r.findings);
        p.commit(
            vec![Box::new(DeleteNodalLoad { lc, index })],
            "節点荷重の削除",
        )
        .unwrap();
        assert_eq!(p.topology.segments[&host].len(), 1);
        assert_eq!(p.model().nodes.len(), n - 1);
        p.history(false).unwrap();
        assert_eq!(p.model().load_case(lc).unwrap().nodal[index].node, node);
        assert_eq!(p.topology.segments[&host][0].nodes[1], node);
        p.history(true).unwrap();
        assert_eq!(p.model().nodes.len(), n - 1);
    }
    mod level_tests {
        use super::*;
        use levels::{Field, Form, Pick};
        fn apply(s: &mut State, f: &Form, input: &str) {
            let d = levels::edit(s, f, input).unwrap();
            s.project.commit(d.ops, "階・剛床").unwrap()
        }
        fn two() -> State {
            let mut s = State::default();
            s.load(frame("9000 / 6000 / 3500,3500", 0).unwrap());
            omit_plates(&mut s);
            s
        }
        #[test]
        fn 階高変更は上階全体と一階だけと階定義だけを分けて元へ戻せる() {
            let mut s = two();
            let original = s.project.model().nodes.clone();
            let mut f = Form::begin(1);
            apply(&mut s, &f, "4100");
            let m = s.project.model();
            assert_eq!(m.stories[2].fl_mm(), Some(7600.));
            assert_eq!(m.layers()[0].height, 4100.);
            for (a, b) in original.iter().zip(&m.nodes) {
                assert_eq!(
                    b.coord[2],
                    if a.coord[2] == 0. {
                        0.
                    } else {
                        a.coord[2] + 600.
                    }
                );
            }
            s.project.session.linear_preview_task("DL".into())().unwrap();
            s.project.history(false).unwrap();
            assert_eq!(s.project.model().nodes, original);
            f.pick(s.project.model(), Pick::Field(Field::Sl)).unwrap();
            apply(&mut s, &f, "3250");
            let m = s.project.model();
            assert_eq!(m.stories[1].sl_offset_mm, Some(-250.));
            assert_eq!(m.layers()[1].height, 3500.);
            assert_eq!(m.layers()[1].structural_height_mm, 3750.);
            assert!(m.nodes.iter().any(|n| n.coord[2] == 3250.));
            let saved = m.nodes.clone();
            assert!(levels::edit(&s, &f, "7100").is_err());
            f.scope = LevelScope::Definition;
            apply(&mut s, &f, "");
            assert_eq!(s.project.model().stories[1].sl_mm(), None);
            assert_eq!(s.project.model().nodes, saved);
            assert!(s.project.session.linear_preview_task("DL".into())().is_err());
            f.field = Field::Offset;
            apply(&mut s, &f, "0");
            assert_eq!(s.project.model().stories[1].sl_mm(), Some(3500.));
            assert_eq!(s.project.model().nodes, saved);
        }
        #[test]
        fn 階高変更で補助レベルと比率と端からの固定寸法を区別し材外になると拒否() {
            let mut s = two();
            let mut f = Form::begin(1);
            f.field = Field::Aux;
            apply(&mut s, &f, "中段,1250");
            let mut m = s.project.model().clone();
            let host = m
                .elements
                .iter()
                .find(|e| {
                    m.column_foot(e)
                        .is_some_and(|(i, _)| m.nodes[e.nodes[i].index()].coord[2] == 3500.)
                })
                .unwrap();
            let side = m.column_foot(host).unwrap().0;
            let host = host.id;
            let first = m.nodes.len();
            for position in [
                AttachmentPosition::Level("中段".into()),
                AttachmentPosition::Ratio(0.5),
                if side == 0 {
                    AttachmentPosition::FromI(1000.)
                } else {
                    AttachmentPosition::FromJ(1000.)
                },
            ] {
                let mut n = m.nodes[0].clone();
                n.id = NodeId(m.nodes.len() as u32);
                n.coord = m.attachment_point(host, &position, [0.; 3]).unwrap();
                n.story = None;
                n.restraint = Dof6Mask::FREE;
                m.frame_connections.push(FrameConnection::Attachment {
                    host,
                    node: n.id,
                    position,
                    generated: false,
                });
                m.nodes.push(n);
            }
            let op = EditLevels {
                story: StoryId(1),
                scope: LevelScope::Only,
                value: LevelValue::HeightMm(4000.),
            };
            let inverse = op.apply(&mut m);
            assert_eq!(inverse.rejection(), None);
            let heights = |m: &Model| {
                m.nodes[first..]
                    .iter()
                    .map(|n| n.coord[2])
                    .collect::<Vec<_>>()
            };
            assert_eq!(heights(&m), [5250., 5500., 5000.]);
            let bad = EditLevels {
                value: LevelValue::HeightMm(6000.),
                ..op
            };
            assert!(bad.apply(&mut m).rejection().is_some());
            assert_eq!(heights(&m), [5250., 5500., 5000.]);
            inverse.apply(&mut m);
            assert_eq!(heights(&m), [4750., 5250., 4500.]);
        }
        #[test]
        fn 補助レベルと独立階で層数と取付標高を区別し追加と削除と保存で基準階を保つ() {
            let mut s = two();
            let mut f = Form::begin(1);
            f.field = Field::Aux;
            apply(&mut s, &f, "M1,1250");
            let m = s.project.model();
            assert_eq!(m.layers().len(), 2);
            let host = m
                .elements
                .iter()
                .find(|e| {
                    m.column_foot(e)
                        .is_some_and(|(i, _)| m.nodes[e.nodes[i].index()].coord[2] == 3500.)
                })
                .unwrap();
            let (at, _) = connections::reference(m, &format!("#{}:@M1", host.id.0)).unwrap();
            assert_eq!(at.mm[2], 4750.);
            f.field = Field::Add;
            apply(&mut s, &f, "中間階,2000,-100");
            let m = s.project.model();
            assert_eq!(m.layers().len(), 3);
            assert_eq!(m.story_plans[0].story, StoryId(2));
            assert_eq!(m.auxiliary_level_mm("M1"), Some(4750.));
            f.field = Field::Remove;
            apply(&mut s, &f, "");
            assert_eq!(s.project.model().story_plans[0].story, StoryId(1));
            s.project.history(false).unwrap();
            assert_eq!(s.project.model().story_plans[0].story, StoryId(2));
            let path =
                std::env::temp_dir().join(format!("sepika-level-{}.ovika", std::process::id()));
            s.project.save(path.clone()).unwrap();
            let mut p = Project::open(path.clone()).unwrap();
            p.save(path.clone()).unwrap();
            let p = Project::open(path.clone()).unwrap();
            std::fs::remove_file(path).unwrap();
            assert_eq!(p.model().auxiliary_level_mm("M1"), Some(4750.));
        }
        #[test]
        fn 部分解除と剛床なしでも階所属を保持して静的地震力を解く() {
            let mut s = two();
            let mut f = Form::begin(1);
            let nodes = s.project.model().floor_nodes(StoryId(1));
            f.field = Field::Release;
            f.nodes.push(nodes[0]);
            apply(&mut s, &f, "");
            assert_eq!(s.project.model().floor_nodes(StoryId(1)), nodes);
            assert_eq!(
                levels::groups(s.project.model(), StoryId(1))[0].nodes.len(),
                3
            );
            s.project.session.linear_preview_task("EX".into())().unwrap();
            s.project.session.linear_preview_task("EY".into())().unwrap();
            f.field = Field::Assign;
            apply(&mut s, &f, "");
            s.project.session.linear_preview_task("EX".into())().unwrap();
            f.field = Field::Free;
            apply(&mut s, &f, "");
            assert_eq!(s.project.model().floor_nodes(StoryId(1)), nodes);
            s.project.session.linear_preview_task("EX".into())().unwrap();
            s.project.session.linear_preview_task("EY".into())().unwrap();
        }
        #[test]
        fn 剛床の図上分割と統合と重量不一致を準備計算で確認() {
            let mut s = two();
            let mut f = Form::begin(1);
            f.field = Field::Split;
            let nodes = s.project.model().floor_nodes(StoryId(1));
            assert_eq!(nodes.len(), 4);
            for n in &nodes[..2] {
                f.pick(s.project.model(), Pick::Node(*n)).unwrap();
            }
            apply(&mut s, &f, "");
            let m = s.project.model();
            let g = levels::groups(m, StoryId(1));
            assert_eq!(g.len(), 2);
            assert_eq!(g[1].nodes, nodes[..2]);
            s.project.session.linear_preview_task("EX".into())().unwrap();
            f.field = Field::Weight;
            apply(&mut s, &f, "2000");
            let msg = s.project.session.linear_preview_task("EX".into())().unwrap_err();
            assert!(msg.contains("剛床重量合計"), "{msg}");
            f.field = Field::Combine;
            apply(&mut s, &f, "2");
            assert_eq!(
                levels::groups(s.project.model(), StoryId(1))[0].nodes.len(),
                4
            );
            f.field = Field::Automatic;
            apply(&mut s, &f, "");
            assert!(s.project.model().story_plans.is_empty());
            s.project.session.linear_preview_task("EX".into())().unwrap();
        }
    }
    mod column_base_tests {
        use super::*;
        use crate::state::Selection;
        use column_base::{Field, Form, Mode, Pick};
        fn base() -> State {
            let mut s = bay();
            omit_plates(&mut s);
            let ids = s
                .project
                .members
                .iter()
                .enumerate()
                .filter_map(|(i, m)| (m.kind == "柱").then_some(i))
                .collect::<Vec<_>>();
            s.select(ids, Selection::Replace);
            s
        }
        fn apply(s: &mut State, f: &Form, input: &str) {
            let d = column_base::edit(s, f, input).unwrap();
            s.project.commit(d.ops, "柱脚").unwrap()
        }
        #[test]
        fn 柱下端の個別回転に標準柱脚ばねを重ねる操作はプレビューで拒否し履歴を保つ() {
            let mut s = base();
            let mut f = Form::begin(&s);
            f.pick(s.project.model(), Pick::Field(Field::Product), "CB1")
                .unwrap();
            f.pick(
                s.project.model(),
                Pick::Source(BaseSpringSource::Manufacturer),
                "メーカー 型式",
            )
            .unwrap();
            apply(&mut s, &f, "1e9,2e9");
            f.pick(s.project.model(), Pick::Row(0), "").unwrap();
            f.mode = Mode::Standard;
            let d = column_base::edit(&s, &f, "").unwrap();
            let m = s.project.model();
            let (id, side) = m
                .elements
                .iter()
                .find_map(|e| m.column_foot(e).map(|(side, _)| (e.id, side)))
                .unwrap();
            let mut entry = ElasticMember::new(id);
            entry.rotations[side][1] = Some(EndCondition::Pinned);
            s.project
                .commit(vec![Box::new(SetElasticMembers(vec![entry]))], "下端回転")
                .unwrap();
            s.project.linear = Some(s.project.session.linear_preview_task("DL".into())().unwrap());
            let revision = batch::revision(&s);
            let message = column_base::edit(&s, &f, "").err().unwrap().to_string();
            assert!(message.contains("柱脚ばねと重複"), "{message}");
            let err = s.project.commit(d.ops, "柱脚").unwrap_err();
            assert!(err.to_string().contains(&message));
            assert!(s.project.linear.is_some());
            assert_eq!(batch::revision(&s), revision);
            assert!(!s.project.model().has_column_base_springs());
            s.project.history(false).unwrap();
            assert!(s.project.model().elastic_members.is_empty());
            assert!(column_base::edit(&s, &f, "").is_ok());
        }

        #[test]
        fn 柱脚省略でも解析と検定ができ標準と個別指定を保存して支点を保つ() {
            let mut s = base();
            let m = s.project.model();
            let nodes = m.nodes.clone();
            let id = m
                .elements
                .iter()
                .find(|e| m.column_foot(e).is_some())
                .unwrap()
                .id;
            s.project.session.linear_preview_task("DL".into())().unwrap();
            assert_eq!(
                s.project.session.ratio_preview_task()()
                    .unwrap()
                    .long
                    .combinations
                    .len(),
                1
            );
            let mut f = Form::begin(&s);
            f.pick(m, Pick::Field(Field::Product), "CB1").unwrap();
            f.pick(m, Pick::Field(Field::Plate), "メーカー 型式")
                .unwrap();
            f.pick(m, Pick::Field(Field::Anchors), "500,500,32")
                .unwrap();
            f.pick(
                m,
                Pick::Source(BaseSpringSource::Manufacturer),
                "8,24,ABR400",
            )
            .unwrap();
            for bad in ["1", "1,-2", "0,1", "NaN,1"] {
                assert!(column_base::edit(&s, &f, bad).is_err());
            }
            apply(&mut s, &f, "1e9,2e9");
            let m = s.project.model();
            assert!(!m.has_column_base_springs());
            f.pick(m, Pick::Row(0), "").unwrap();
            f.mode = Mode::Standard;
            apply(&mut s, &f, "");
            let m = s.project.model();
            assert_eq!(m.nodes, nodes);
            let e = &m.elements[id.index()];
            assert_eq!(
                m.column_base_springs(e).unwrap().1.bending_nmm_rad,
                [1e9, 2e9]
            );
            assert_eq!(m.column_base(e).unwrap().anchors.as_ref().unwrap().count, 8);
            assert!(m.check_frame_analysis().is_err());
            s.project.session.linear_preview_task("DL".into())().unwrap();
            assert_eq!(
                s.project.session.ratio_preview_task()()
                    .unwrap()
                    .short
                    .combinations
                    .len(),
                4
            );
            let mut rename = Form::begin(&s);
            rename.pick(s.project.model(), Pick::Row(0), "").unwrap();
            rename
                .pick(s.project.model(), Pick::Mode(Mode::Delete), "")
                .unwrap();
            assert!(column_base::edit(&s, &rename, "").is_err());
            rename
                .pick(s.project.model(), Pick::Mode(Mode::Change), "")
                .unwrap();
            apply(&mut s, &rename, "CB3");
            assert_eq!(s.project.model().section_bases[0].mark, "CB3");
            f.mode = Mode::Assign;
            apply(&mut s, &f, "");
            assert!(!s.project.model().has_column_base_springs());
            f.mode = Mode::Spring;
            apply(&mut s, &f, "");
            assert!(s.project.model().has_column_base_springs());
            f.mode = Mode::Omit;
            apply(&mut s, &f, "");
            let path =
                std::env::temp_dir().join(format!("sepika-base-{}.ovika", std::process::id()));
            s.project.save(path.clone()).unwrap();
            let mut p = Project::open(path.clone()).unwrap();
            p.save(path.clone()).unwrap();
            let p = Project::open(path.clone()).unwrap();
            std::fs::remove_file(path).unwrap();
            assert_eq!(p.model().member_bases, s.project.model().member_bases);
            assert!(
                p.model()
                    .column_base(&p.model().elements[id.index()])
                    .is_none()
            );
            assert_eq!(p.model().column_bases, s.project.model().column_bases);
            assert_eq!(p.model().section_bases, s.project.model().section_bases);
            f.mode = Mode::Follow;
            apply(&mut s, &f, "");
            assert!(s.project.model().has_column_base_springs());
            s.project.history(false).unwrap();
            assert!(!s.project.model().has_column_base_springs());
            s.project.history(true).unwrap();
            assert!(s.project.model().has_column_base_springs());
        }
        #[test]
        fn 同断面でも直下に鉄骨柱があると標準を適用せず下階が鉄筋コンクリートなら適用() {
            let p = frame("9000 / 6000 / 3500,3500", 0).unwrap();
            let mut m = p.model().clone();
            let lower = m
                .elements
                .iter()
                .find(|e| {
                    m.column_foot(e)
                        .is_some_and(|(i, _)| m.nodes[e.nodes[i].index()].coord[2] == 0.)
                })
                .unwrap();
            let (side, section) = m.column_foot(lower).unwrap();
            let top = lower.nodes[1 - side];
            let lo = lower.id.index();
            let hi = m
                .elements
                .iter()
                .find(|e| m.column_foot(e).is_some_and(|(i, _)| e.nodes[i] == top))
                .unwrap()
                .id
                .index();
            m.elements[hi].section = Some(section);
            m.elements[hi].nodes.reverse();
            m.elements[lo].nodes.reverse();
            m.column_bases.push(ColumnBaseSpec {
                mark: "CB".into(),
                kind: ColumnBaseKind::Wrapped,
                product: None,
                plate_mm: None,
                anchors: None,
                detail_mm: None,
                springs: None,
            });
            m.section_bases.push(SectionBase {
                section,
                mark: "CB".into(),
            });
            assert!(m.column_base(&m.elements[lo]).is_some());
            assert!(m.column_base(&m.elements[hi]).is_none());
            let mut rc = m.sections[section.index()].clone();
            rc.id = SectionId(m.sections.len() as u32);
            rc.shape = Some(SectionShape::RcColumnCircle {
                d: 600.,
                rebar: RcCircleColumnRebar {
                    main_dia: RebarSize::DiameterMm(25.),
                    count: 12,
                    cover: 40.,
                    hoop: CircleColumnHoop {
                        dia: RebarSize::DiameterMm(13.),
                        pitch: 100.,
                        kind: Default::default(),
                    },
                },
            });
            m.elements[lo].section = Some(rc.id);
            m.sections.push(rc);
            assert!(m.column_base(&m.elements[lo]).is_none());
            assert!(m.column_base(&m.elements[hi]).is_some());
        }
        #[test]
        fn 根巻き高さと埋込み深さは剛域に換算せず下端剛域は独立指定() {
            for k in [ColumnBaseKind::Wrapped, ColumnBaseKind::Embedded] {
                let mut s = base();
                let mut f = Form::begin(&s);
                let m = s.project.model();
                let e = m
                    .elements
                    .iter()
                    .find(|e| m.column_foot(e).is_some())
                    .unwrap();
                let i = e.id.index();
                let side = m.column_foot(e).unwrap().0;
                let before = e.rigid_zone;
                f.pick(m, Pick::Kind(k), "CB2").unwrap();
                f.pick(m, Pick::Field(Field::Height), "CB2").unwrap();
                apply(&mut s, &f, "900");
                f.pick(s.project.model(), Pick::Row(0), "").unwrap();
                apply(&mut s, &f, "");
                let m = s.project.model();
                assert_eq!(m.elements[i].rigid_zone, before);
                assert_eq!(m.column_base(&m.elements[i]).unwrap().detail_mm, Some(900.));
                f.mode = Mode::Zone;
                assert!(column_base::edit(&s, &f, "3500,0").is_err());
                apply(&mut s, &f, "450,500");
                let m = s.project.model();
                let a = m.elements[i].rigid_zone.bending_arms_mm();
                assert_eq!([a[0][side], a[1][side]], [450., 500.]);
                for (new, old) in a.into_iter().zip(before.bending_arms_mm()) {
                    assert_eq!(new[1 - side], old[1 - side]);
                }
                s.project.session.linear_preview_task("DL".into())().unwrap();
            }
        }
    }
    mod foundations {
        use super::*;
        use crate::state::Selection;
        use foundation::{Form, Mode, Pick};
        fn apply(s: &mut State, f: &Form, text: &str) {
            let d = foundation::edit(s, f, text).unwrap();
            s.project.commit(d.ops, "基礎").unwrap()
        }
        fn base() -> State {
            let mut s = bay();
            omit_plates(&mut s);
            let ids = s
                .project
                .members
                .iter()
                .enumerate()
                .filter_map(|(i, m)| (m.kind == "柱").then_some(i))
                .collect::<Vec<_>>();
            s.select(ids, Selection::Replace);
            s
        }
        #[test]
        fn 基礎梁を識別し支点条件を複製して複数の柱下端に割当てる() {
            let mut s = base();
            assert_eq!(
                s.project
                    .members
                    .iter()
                    .filter(|m| s.project.member_label(m) == "基礎梁")
                    .count(),
                4
            );
            let (mut f, _) = Form::begin(&s);
            assert_eq!(f.nodes.len(), 4);
            assert!(foundation::edit(&s, &f, "P 0,0,1,0,0,0").is_err());
            apply(&mut s, &f, "P 0,0,0,0,0,0");
            f.pick(&s, Pick::Mark(0)).unwrap();
            assert_eq!(
                f.pick(&s, Pick::Mode(Mode::Duplicate)).unwrap().unwrap(),
                "P_2 0,0,0,0,0,0"
            );
            f.pick(&s, Pick::Toggle(2)).unwrap();
            apply(&mut s, &f, "P2 0,0,50000,0,0,0");
            f.pick(&s, Pick::Mark(1)).unwrap();
            apply(&mut s, &f, "200,-100");
            let m = s.project.model();
            assert_eq!(m.foundations.sites.len(), 4);
            assert_eq!(m.foundations.specs["P"].restraint, Dof6Mask::PINNED);
            for site in &m.foundations.sites {
                assert_eq!(site.center, site.support);
                assert_eq!(
                    m.node(site.support).unwrap().support_spring.unwrap()[2],
                    50000.
                );
            }
            f.pick(&s, Pick::Mode(Mode::Delete)).unwrap();
            assert!(foundation::edit(&s, &f, "").is_err());
            s.project.history(false).unwrap();
            assert!(s.project.model().foundations.sites.is_empty());
            s.project.history(true).unwrap();
            assert_eq!(s.project.model().foundations.sites.len(), 4);
        }
        #[test]
        fn 杭基礎の実支点に自重が伝達され保存と再割当と取消で重複しない() {
            let mut s = base();
            let reactions = |p: &Project| {
                p.session.linear_preview_task("DL".into())()
                    .unwrap()
                    .single
                    .response
                    .support_reactions
                    .unwrap()
            };
            let before = reactions(&s.project);
            let n = s.project.model().nodes.len();
            let (mut f, _) = Form::begin(&s);
            let center = f.nodes[0];
            f.pick(&s, Pick::Fixed(63)).unwrap();
            apply(&mut s, &f, "P1 0,0,0,0,0,0");
            f.pick(&s, Pick::Mark(0)).unwrap();
            f.pick(&s, Pick::Node(center)).unwrap();
            f.pick(&s, Pick::Kind(FoundationKind::Pile)).unwrap();
            f.pick(&s, Pick::Rigid(true)).unwrap();
            apply(&mut s, &f, "200,-100");
            let m = s.project.model();
            let stored = m.foundations.clone();
            assert_eq!(m.nodes.len(), n + 1);
            assert_eq!(m.node(center).unwrap().restraint, Dof6Mask::FREE);
            let checked = s.project.session.frame_review_task(None, 1., true)();
            let mesh = checked.prepared.unwrap().unwrap();
            assert_eq!(mesh.links.len(), 1);
            let link = &mesh.links[0];
            assert_eq!(link.master.index(), n);
            assert_eq!(link.slaves.len(), 1);
            assert_eq!(link.slaves[0].node, center);
            assert_eq!(link.slaves[0].adopted, Dof6Mask::FIXED);
            assert_eq!(link.dofs, Dof6Mask::FIXED);
            let r = reactions(&s.project);
            assert!((r.total_n[2] - before.total_n[2]).abs() < 1e-4);
            assert!(!r.nodes.iter().any(|(id, _)| *id == center));
            assert!(r.nodes.iter().any(|(id, v)| id.index() == n && v[2] > 0.));
            let path = std::env::temp_dir()
                .join(format!("sepika-foundation-{}.ovika", std::process::id()));
            s.project.save(path.clone()).unwrap();
            let p = Project::open(path.clone()).unwrap();
            std::fs::remove_file(path).unwrap();
            assert_eq!(p.model().foundations, stored);
            assert!((reactions(&p).total_n[2] - before.total_n[2]).abs() < 1e-4);
            f.rigid = false;
            apply(&mut s, &f, "200,-100");
            assert_eq!(s.project.model().nodes.len(), n);
            s.project.history(false).unwrap();
            assert_eq!(s.project.model().foundations, stored);
            assert_eq!(s.project.model().nodes.len(), n + 1);
            f.mode = Mode::Release;
            apply(&mut s, &f, "");
            assert_eq!(s.project.model().nodes.len(), n);
            assert_eq!(
                s.project.model().node(center).unwrap().restraint,
                Dof6Mask::FREE
            );
        }
    }
    mod load_input {
        use super::*;
        use crate::state::Selection;
        use loads::{FloorMode, Form, Kind, Pick, Shape};
        fn reaction(p: &Project, case: &str) -> [f64; 3] {
            p.session.linear_preview_task(case.into())()
                .unwrap()
                .single
                .response
                .support_reactions
                .unwrap()
                .total_n
        }
        fn apply(s: &mut State, k: Kind, f: &Form, input: &str) {
            let d = loads::edit(s, k, f, input).unwrap();
            s.project.commit(d.ops, k.name()).unwrap();
        }
        fn girder() -> State {
            let mut s = bay();
            omit_plates(&mut s);
            let i = s
                .project
                .members
                .iter()
                .position(|m| {
                    m.kind == "大梁" && m.reference.iter().all(|p| p[1] == 0. && p[2] > 0.)
                })
                .unwrap();
            s.select([i], Selection::Replace);
            s
        }
        fn close(v: f64, x: f64) {
            assert!((v - x).abs() < 1e-4, "{v} ≠ {x}");
        }
        #[test]
        fn 小梁の付加重量は支持大梁のフェース間だけを伝達し削除と取消で割当を復元する() {
            let mut s = bay();
            let r = regions(&s, View::Plan);
            let d = divide(&s.project, &r[0], Some(SectionId(2)), 2, false).unwrap();
            s.project.commit(d.ops, "小梁").unwrap();
            s.project.beam_bolts("bolts B1 F10T M20 1 3").unwrap();
            omit_plates(&mut s);
            let i = s
                .project
                .members
                .iter()
                .position(|m| m.kind == "小梁")
                .unwrap();
            s.select([i], Selection::Replace);
            let base = reaction(&s.project, "DL")[2];
            let f = weights::Form::begin(&s, true).0;
            put_weight(&mut s, &f, "2 設備");
            // 6 mの両端で幅200 mmの大梁の半幅ずつを控除する。
            close(reaction(&s.project, "DL")[2] - base, 11600.);
            let old = s.project.model().weight_settings.clone();
            let d = selected(&s, Tool::Delete, None, 0, "").unwrap();
            s.project.commit(d.ops, "小梁削除").unwrap();
            assert!(s.project.model().weight_settings.assignments.is_empty());
            s.project.history(false).unwrap();
            assert_eq!(s.project.model().weight_settings, old);
            close(reaction(&s.project, "DL")[2] - base, 11600.);
        }

        #[test]
        fn 主架構削除時は自重条件の参照を繰り上げ取消で元の対象へ戻す() {
            let mut s = girder();
            let id = loads::primary(&s).unwrap().id;
            assert!(id.0 > 0);
            let f = weights::Form::begin(&s, true).0;
            put_weight(&mut s, &f, "0.6");
            let old = s.project.model().weight_settings.clone();
            s.project
                .commit(
                    vec![Box::new(DeleteMember { id: ElemId(0) })],
                    "別部材を削除",
                )
                .unwrap();
            assert_eq!(
                s.project.model().weight_settings.assignments[0].scope,
                WeightScope::Member(SupportMemberId::Primary(ElemId(id.0 - 1)))
            );
            s.project.history(false).unwrap();
            assert_eq!(s.project.model().weight_settings, old);
            s.project
                .commit(vec![Box::new(DeleteMember { id })], "対象を削除")
                .unwrap();
            assert!(s.project.model().weight_settings.assignments.is_empty());
            s.project.history(false).unwrap();
            assert_eq!(s.project.model().weight_settings, old);
        }

        fn put_weight(s: &mut State, f: &weights::Form, input: &str) {
            let d = weights::edit(s, f, input).unwrap();
            s.project.commit(d.ops, "重量の変更").unwrap();
        }

        #[test]
        fn 付加重量を個別に換算して集中重量と共に自動反映し再読込と取消でも重複しない() {
            use weights::{Form as WeightForm, Mode, Operation, Pick as W};
            let mut s = girder();
            let base = reaction(&s.project, "DL")[2];
            let node = loads::primary(&s).unwrap().nodes[0];
            let mut f = WeightForm::begin(&s, true).0;
            f.pick(&s, W::Mode(Mode::Area)).unwrap();
            f.pick(&s, W::Operation(Operation::Save)).unwrap();
            put_weight(&mut s, &f, "P1 0.5,2400");
            close(reaction(&s.project, "DL")[2], base);
            f.pick(&s, W::Spec(0)).unwrap();
            put_weight(&mut s, &f, "");
            close(reaction(&s.project, "DL")[2] - base, 10800.);
            f.pick(&s, W::Mode(Mode::Line)).unwrap();
            put_weight(&mut s, &f, "0.4 設備");
            put_weight(&mut s, &f, "0.6 設備");
            close(reaction(&s.project, "DL")[2] - base, 16200.);
            f.pick(&s, W::Mode(Mode::Point)).unwrap();
            f.pick(&s, W::Node(node)).unwrap();
            put_weight(&mut s, &f, "2.5 機器");
            assert!(weights::edit(&s, &f, "-0.1 機器").is_err());
            close(reaction(&s.project, "DL")[2] - base, 18700.);
            let path =
                std::env::temp_dir().join(format!("sepika-extra-{}.ovika", std::process::id()));
            s.project.save(path.clone()).unwrap();
            let p = Project::open(path.clone()).unwrap();
            std::fs::remove_file(path).unwrap();
            assert_eq!(p.model().weight_settings.assignments.len(), 3);
            assert_eq!(p.model().weight_settings, s.project.model().weight_settings);
            close(reaction(&p, "DL")[2] - base, 18700.);
            f.pick(&s, W::Operation(Operation::Remove(0))).unwrap();
            put_weight(&mut s, &f, "");
            close(reaction(&s.project, "DL")[2] - base, 7900.);
            s.project.history(false).unwrap();
            close(reaction(&s.project, "DL")[2] - base, 18700.);
            s.project.history(true).unwrap();
            close(reaction(&s.project, "DL")[2] - base, 7900.);
        }

        #[test]
        fn 鉄骨の割増率は部材別に躯体のみに効き被覆と仕上げには掛からない() {
            use weights::{Form as WeightForm, Mode, Pick as W, Range};
            let mut s = girder();
            let e = loads::primary(&s).unwrap();
            let id = SupportMemberId::Primary(e.id);
            let before = s
                .project
                .model()
                .analysis_element_mass_properties(e)
                .unwrap();
            let base = reaction(&s.project, "DL")[2];
            let mut f = WeightForm::begin(&s, false).0;
            f.pick(&s, W::Range(Range::Member)).unwrap();
            assert!(weights::edit(&s, &f, "0").is_err());
            put_weight(&mut s, &f, "1.2");
            let scaled = s
                .project
                .model()
                .analysis_element_mass_properties(loads::primary(&s).unwrap())
                .unwrap();
            close(scaled.mass_per_length / before.mass_per_length, 1.2);
            close(
                scaled.rotary_inertia_y_per_length / before.rotary_inertia_y_per_length,
                1.2,
            );
            close(
                scaled.rotary_inertia_z_per_length / before.rotary_inertia_z_per_length,
                1.2,
            );
            let body = reaction(&s.project, "DL")[2];
            assert!(body > base);
            f.pick(&s, W::Mode(Mode::Coating)).unwrap();
            f.pick(&s, W::Coating(FireproofKind::Board)).unwrap();
            put_weight(&mut s, &f, "0.3 FP1");
            f.pick(&s, W::Mode(Mode::Finish)).unwrap();
            put_weight(&mut s, &f, "0.2 F1");
            // H-500×200 の成形版は周長1.4 m、三面仕上げは1.2 m。対象は9 mの1本。
            close(reaction(&s.project, "DL")[2] - body, 5940.);
            assert_eq!(s.project.model().member_steel_factor(id).unwrap(), 1.2);
            f.pick(&s, W::Mode(Mode::Factor)).unwrap();
            put_weight(&mut s, &f, "1.1");
            assert_eq!(s.project.model().member_steel_factor(id).unwrap(), 1.2);
        }

        #[test]
        fn 同じ部材に競合する指定があるときは割当順で倍率や表面重量を選ばない() {
            use weights::{Form as WeightForm, Mode, Pick as W, Range};
            let mut s = girder();
            let id = SupportMemberId::Primary(loads::primary(&s).unwrap().id);
            let mut f = WeightForm::begin(&s, false).0;
            f.pick(&s, W::Range(Range::Member)).unwrap();
            put_weight(&mut s, &f, "1.2");
            f.pick(&s, W::Mode(Mode::Finish)).unwrap();
            put_weight(&mut s, &f, "0.2 仕上");
            f.pick(&s, W::Mode(Mode::Coating)).unwrap();
            f.pick(&s, W::Coating(FireproofKind::Board)).unwrap();
            put_weight(&mut s, &f, "0.3 被覆");
            let mut m = s.project.model().clone();
            let mut by_mark = m.weight_settings.assignments.clone();
            for a in &mut by_mark {
                a.scope = WeightScope::Mark(
                    FrameSectionUse::Girder,
                    m.weight_section(id).unwrap().name.clone(),
                );
            }
            m.weight_settings.assignments.extend(by_mark);
            for _ in 0..2 {
                assert!(m.member_steel_factor(id).is_err());
                assert!(m.member_finish_n_mm2(id, None).is_err());
                assert!(m.weight_assignment(id, WeightComponent::Coating).is_err());
                m.weight_settings.assignments.reverse();
            }
        }

        #[test]
        fn 階別と部材種別と符号別の鉄骨重量割増率は該当する入力材にだけ適用する() {
            use weights::{Form as WeightForm, Range};
            for range in [Range::Story, Range::Kind, Range::Mark] {
                let mut s = girder();
                let id = SupportMemberId::Primary(loads::primary(&s).unwrap().id);
                let f = WeightForm {
                    range,
                    story: s.project.model().weight_story(id),
                    usage: Some(FrameSectionUse::Girder),
                    ..Default::default()
                };
                put_weight(&mut s, &f, "1.15");
                let m = s.project.model();
                assert_eq!(m.member_steel_factor(id).unwrap(), 1.15);
                let col = m
                    .elements
                    .iter()
                    .find(|e| {
                        m.element_section(e).unwrap().frame_use == Some(FrameSectionUse::Column)
                    })
                    .unwrap();
                assert_eq!(
                    m.member_steel_factor(SupportMemberId::Primary(col.id))
                        .unwrap(),
                    if range == Range::Story { 1.15 } else { 1. }
                );
            }
        }

        #[test]
        fn 部材荷重と節点荷重を編集しても自重と重複せず保存後も反力が一致する() {
            let mut s = girder();
            let node = loads::primary(&s).unwrap().nodes[0];
            let base = reaction(&s.project, "DL");
            let mut f = Form::begin(&s, Kind::Member).unwrap().0;
            apply(&mut s, Kind::Member, &f, "1/3,8 設備");
            f.shape = Shape::Distributed;
            apply(&mut s, Kind::Member, &f, "i1000,j2000,2,4 間仕切");
            f.shape = Shape::Uniform;
            apply(&mut s, Kind::Member, &f, "1 手すり");
            close(reaction(&s.project, "DL")[2] - base[2], 35000.);
            let i = s.project.model().load_cases[f.case]
                .manual_member()
                .next()
                .unwrap()
                .0;
            let text = f
                .pick(&s, Kind::Member, Pick::Row(Some(i)))
                .unwrap()
                .unwrap();
            assert!(text.ends_with("8 設備"));
            apply(&mut s, Kind::Member, &f, "50%,6 設備");
            close(reaction(&s.project, "DL")[2] - base[2], 33000.);
            f.pick(&s, Kind::Member, Pick::Delete).unwrap();
            apply(&mut s, Kind::Member, &f, "");
            close(reaction(&s.project, "DL")[2] - base[2], 27000.);
            s.project.history(false).unwrap();
            let mut n = Form::begin(&s, Kind::Nodal).unwrap().0;
            n.pick(&s, Kind::Nodal, Pick::Node(node)).unwrap();
            apply(&mut s, Kind::Nodal, &n, "2,0,-5,0,3,0 機器");
            let l = s.project.model().load_cases[n.case]
                .manual_nodal()
                .next()
                .unwrap()
                .1;
            assert_eq!(l.values, [2000., 0., -5000., 0., 3e6, 0.]);
            let path =
                std::env::temp_dir().join(format!("sepika-load-{}.ovika", std::process::id()));
            s.project.save(path.clone()).unwrap();
            let p = Project::open(path.clone()).unwrap();
            std::fs::remove_file(path).unwrap();
            let r = reaction(&p, "DL");
            close(r[0] - base[0], -2000.);
            close(r[2] - base[2], 38000.);
            n.case = 3;
            assert!(loads::edit(&s, Kind::Nodal, &n, "2,0,-5,0,3,0").is_err());
        }

        #[test]
        fn 部材荷重の参照位置が長さ変更と履歴に追従し不成立なら編集全体を戻す() {
            let mut s = girder();
            let el = loads::primary(&s).unwrap();
            let id = el.id;
            let n = el.nodes[1];
            let f = Form::begin(&s, Kind::Member).unwrap().0;
            for text in ["1/3,1", "j2000,3", "i1200,2"] {
                apply(&mut s, Kind::Member, &f, text);
            }
            let positions = |s: &State| {
                s.project.model().load_cases[f.case]
                    .manual_member()
                    .map(|(_, l)| match l.kind {
                        MemberLoadKind::Point { a, .. } => a,
                        _ => panic!(),
                    })
                    .collect::<Vec<_>>()
            };
            let model = s.project.model();
            let [a, b] = model.member_load_ends_mm(id).unwrap();
            let at = |t: f64| SetNodeCoord {
                node: n,
                coord: std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t),
            };
            let other = model
                .elements
                .iter()
                .find(|e| e.id != id && e.nodes.contains(&n) && e.is_member_load_target())
                .unwrap()
                .id;
            close(
                model
                    .load_position_mm(id, &LoadPosition::Member(other))
                    .unwrap(),
                9000.,
            );
            close(
                model.load_position_mm(id, &LoadPosition::Node(n)).unwrap(),
                9000.,
            );
            close(
                model
                    .load_position_mm(id, &LoadPosition::Axis("X2".into()))
                    .unwrap(),
                if b[0] > a[0] { 9000. } else { 0. },
            );
            assert!(
                model
                    .load_position_mm(id, &LoadPosition::Axis("Y1".into()))
                    .is_err()
            );
            assert!(loads::edit(&s, Kind::Member, &f, "1/0,1").is_err());
            s.project
                .commit(vec![Box::new(at(2. / 3.))], "短縮")
                .unwrap();
            assert_eq!(positions(&s), [2000., 4000., 1200.]);
            assert!(s.project.commit(vec![Box::new(at(0.1))], "範囲外").is_err());
            assert_eq!(positions(&s), [2000., 4000., 1200.]);
            s.project.history(false).unwrap();
            assert_eq!(positions(&s), [3000., 7000., 1200.]);
            s.project.history(true).unwrap();
            assert_eq!(positions(&s), [2000., 4000., 1200.]);
        }

        #[test]
        fn 部材荷重が通りの改名と節点及び他部材の交点に追従する() {
            let mut s = girder();
            let model = s.project.model();
            let el = loads::primary(&s).unwrap();
            let n = el.nodes[1];
            let other = model
                .elements
                .iter()
                .find(|e| e.id != el.id && e.nodes.contains(&n) && e.is_member_load_target())
                .unwrap()
                .id;
            let [a, b] = model.member_load_ends_mm(el.id).unwrap();
            let name = if b[0] > a[0] { "X2" } else { "X1" };
            let (group, axis) = model
                .axes
                .iter()
                .enumerate()
                .find_map(|(g, v)| v.axes.iter().position(|ax| ax.name == name).map(|i| (g, i)))
                .unwrap();
            let (f, _) = Form::begin(&s, Kind::Member).unwrap();
            for t in [
                format!("@{name},2"),
                format!("N{},3", n.0),
                format!("#{},4", other.0),
            ] {
                apply(&mut s, Kind::Member, &f, &t);
            }
            s.project
                .commit(
                    vec![Box::new(RenameAxis {
                        group,
                        axis,
                        name: "X9".into(),
                    })],
                    "通り変更",
                )
                .unwrap();
            let at = |s: &State| {
                s.project.model().load_cases[f.case]
                    .manual_member()
                    .map(|(_, l)| loads::member_text(l).1)
                    .collect::<Vec<_>>()
            };
            assert_eq!(at(&s)[0], "@X9,2");
            s.project.history(false).unwrap();
            assert_eq!(at(&s)[0], format!("@{name},2"));
            assert!(
                s.project
                    .commit(vec![Box::new(DeleteMember { id: other })], "参照先削除")
                    .is_err()
            );
            let coord = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * 1.5);
            s.project
                .commit(vec![Box::new(SetNodeCoord { node: n, coord })], "延長")
                .unwrap();
            let xs = s.project.model().load_cases[f.case]
                .manual_member()
                .map(|(_, l)| match l.kind {
                    MemberLoadKind::Point { a, .. } => a,
                    _ => panic!(),
                })
                .collect::<Vec<_>>();
            assert_eq!(xs, [9000., 13500., 13500.]);
        }

        fn place_slabs(s: &mut State, count: usize) -> sepika_app::ids::SlabId {
            omit_plates(s);
            for r in regions(s, View::Plan) {
                let op = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
                s.project.commit(vec![op], "床板").unwrap();
            }
            let slabs: Vec<_> = s
                .project
                .members
                .iter()
                .enumerate()
                .filter_map(|(i, m)| m.slab.map(|_| i))
                .collect();
            assert_eq!(slabs.len(), count);
            let idx = slabs[0];
            s.select(slabs, Selection::Replace);
            let level = s
                .project
                .model()
                .stories
                .iter()
                .find(|v| v.elevation == Some(3500.))
                .unwrap()
                .id;
            apply(
                s,
                Kind::Floor,
                &Form {
                    floor: FloorMode::Level(level),
                    ..Default::default()
                },
                "0",
            );
            s.select([idx], Selection::Replace);
            s.project.members[idx].slab.unwrap()
        }

        #[test]
        fn 床板の自重と仕上げと地震用積載だけを重量内訳に一度ずつ含める() {
            use sepika_app::app::frame_review::{WeightReceiver, WeightSource};
            let mut s = bay();
            place_slabs(&mut s, 1);
            let mut form = Form::begin(&s, Kind::Floor).unwrap().0;
            apply(&mut s, Kind::Floor, &form, "仕上げ=0.4 天井=0.1");
            form.floor = FloorMode::Usage;
            apply(&mut s, Kind::Floor, &form, "3,2,1,0.4");
            let weights = s.project.session.frame_review_task(None, 1., true)()
                .weights
                .unwrap()
                .unwrap();
            let mut slab_n = 0.;
            let mut finish_n = 0.;
            let mut live_n = 0.;
            for &(source, w) in &weights.floors[1].entries {
                match source {
                    WeightSource::Slab(WeightReceiver::Member(_)) => slab_n += w.design_n,
                    WeightSource::RemainingDead(_) => {
                        finish_n += w.design_n;
                        close(w.design_n, w.physical_n);
                    }
                    WeightSource::Gravity { case, .. } => {
                        assert_eq!(weights.cases[&case], "LL(地震用)");
                        live_n += w.design_n;
                        close(w.design_n, w.physical_n);
                    }
                    _ => {}
                }
            }
            close(slab_n, 194400.);
            close(finish_n, 27000.);
            close(live_n, 21600.);
        }

        #[test]
        fn 対称な床板の架構用積載荷重だけでは四隅の柱の圧縮と支点反力が等しい() {
            let mut s = bay();
            let id = place_slabs(&mut s, 1);
            let f = Form {
                floor: FloorMode::Usage,
                ..Default::default()
            };
            apply(&mut s, Kind::Floor, &f, "3,2,1,0.4");
            let solve =
                s.project
                    .session
                    .gravity_preview_task(sepika_app::analysis::GravitySource::Slab(
                        id,
                        sepika_app::analysis::FloorAction::Live,
                    ));
            let p = solve().unwrap();
            assert!(p.gravity_trace().unwrap().ends.is_empty());
            let r = &p.single.response;
            let columns: Vec<_> = s
                .project
                .members
                .iter()
                .filter(|m| m.kind == "柱")
                .collect();
            assert_eq!(columns.len(), 4);
            let reactions = r.support_reactions.as_ref().unwrap();
            close(reactions.total_n[2], 54000.);
            for m in columns {
                let model = s.project.model();
                let elem = &model.elements[m.element.unwrap()];
                close(r.members[&elem.id][0].forces[0].1[0], -13500.);
                let base = elem
                    .nodes
                    .iter()
                    .find(|n| model.node(**n).unwrap().coord[2] == 0.)
                    .unwrap();
                let (_, forces) = reactions.nodes.iter().find(|(n, _)| n == base).unwrap();
                close(forces[2], 13500.);
            }
        }

        #[test]
        fn 計算実行で小梁と床板を同時に記録して設計条件の変更で失効する() {
            use sepika_app::app::calculation::CalculationScope;
            let mut s = bay();
            let r = regions(&s, View::Plan);
            let d = divide(&s.project, &r[0], Some(SectionId(2)), 2, false).unwrap();
            s.project.commit(d.ops, "小梁").unwrap();
            s.project.beam_bolts("bolts B1 F10T M20 1 3").unwrap();
            let id = place_slabs(&mut s, 2);
            let f = Form {
                floor: FloorMode::Usage,
                ..Default::default()
            };
            apply(&mut s, Kind::Floor, &f, "3,2,1,0.4");
            let run = s
                .project
                .session
                .calculation_task(CalculationScope::Design, |_| Ok(()))()
            .unwrap();
            s.project.session.apply_calculation(run).unwrap();
            let floor = s.project.session.recorded_floor_checks().unwrap();
            assert!(floor.slab(id).is_some());
            let b = s.project.session.current_design_results().unwrap();
            assert_eq!(b.beam_checks.len(), 1);
            assert_eq!(b.slab_checks.len(), 2);
            s.project.beam_bolts("bolts B1 F10T M20 1 4").unwrap();
            assert!(s.project.session.recorded_floor_checks().is_err());
            assert!(s.project.session.recorded_ratios().is_err());
        }

        #[test]
        fn 一枚の仕上げだけを小梁端と大梁と支点まで追い全体荷重と切り替える() {
            use sepika_app::analysis::{FloorAction, GravityBasis, GravitySource, TransferTarget};
            let mut s = bay();
            let r = regions(&s, View::Plan);
            let d = divide(&s.project, &r[0], Some(SectionId(2)), 2, false).unwrap();
            s.project.commit(d.ops, "小梁").unwrap();
            s.project.beam_bolts("bolts B1 F10T M20 1 3").unwrap();
            let id = place_slabs(&mut s, 2);
            let error = s
                .project
                .session
                .gravity_preview_task(GravitySource::Slab(id, FloorAction::Finish))(
            )
            .unwrap_err();
            assert!(error.contains("0 です"), "{error}");
            let mut f = Form::begin(&s, Kind::Floor).unwrap().0;
            apply(&mut s, Kind::Floor, &f, "仕上げ=0.4 天井=0.1");
            f.floor = FloorMode::Usage;
            apply(&mut s, Kind::Floor, &f, "3,2,1,0.4");
            let cases = s.project.model().load_cases.clone();
            let solve = |action| {
                s.project
                    .session
                    .gravity_preview_task(GravitySource::Slab(id, action))()
                .unwrap()
            };
            let p = solve(FloorAction::Finish);
            let path = p.gravity_trace().unwrap();
            let GravityBasis::Surface { area_mm2, .. } = path.basis else {
                panic!()
            };
            close(area_mm2, 27e6);
            close(path.total_n, 13500.);
            close(
                p.single
                    .response
                    .support_reactions
                    .as_ref()
                    .unwrap()
                    .total_n[2],
                13500.,
            );
            assert_eq!(path.ends.len(), 2);
            for e in &path.ends {
                close(e.down_n, 2109.375);
                let TransferTarget::Member(SupportMemberId::Primary(id), x) = e.target else {
                    panic!()
                };
                close(x, 4500.);
                close(path.members_n[&id], 4640.625);
            }
            assert_eq!(path.members_n.len(), 3);
            assert!(path.nodes_n.is_empty());
            let index = p
                .single
                .sources
                .iter()
                .position(|c| c.name == "DL")
                .unwrap();
            let (p, status) = sepika_app::app::App::linear_selection_task(p, Some(index))();
            status.unwrap();
            assert!(p.gravity_trace().is_none());
            close(
                p.single.response.support_reactions.unwrap().total_n[2],
                reaction(&s.project, "DL")[2],
            );
            let vertical = |action| {
                solve(action)
                    .single
                    .response
                    .support_reactions
                    .unwrap()
                    .total_n[2]
            };
            close(vertical(FloorAction::Live), 27000.);
            close(
                vertical(FloorAction::Dead) - vertical(FloorAction::SelfWeight),
                13500.,
            );
            assert_eq!(s.project.model().load_cases, cases);
            s.project.linear = Some(solve(FloorAction::Dead));
            s.stage = 3;
            let rect = crate::state::Rect {
                x: 0.,
                y: 0.,
                w: 1100.,
                h: 700.,
            };
            let mut sheet =
                crate::scene::Sheet::new(&s, crate::scene::Key::new(&s, View::Orbit, rect, 0), 0);
            sheet.highlight(&s);
            let count = sheet.lines.len();
            sheet.highlight(&s);
            assert_eq!(count, sheet.lines.len());
            s.stage = 1;
            sheet.highlight(&s);
            assert!(sheet.lines.len() < count);
            s.project.history(false).unwrap();
            assert!(s.project.linear.is_none());
        }

        #[test]
        fn 床荷重は床板全面に載せ登録一式を再適用しても個別追加を一度だけ含める() {
            let mut s = bay();
            omit_plates(&mut s);
            let r = regions(&s, View::Plan).into_iter().next().unwrap();
            let op = plate(s.project.model(), &r, Some(SectionId(5)), 0).unwrap();
            s.project.commit(vec![op], "床板").unwrap();
            let i = s
                .project
                .members
                .iter()
                .position(|m| m.slab.is_some())
                .unwrap();
            s.select([i], Selection::Replace);
            let id = s
                .project
                .model()
                .stories
                .iter()
                .find(|v| v.elevation == Some(3500.))
                .unwrap()
                .id;
            apply(
                &mut s,
                Kind::Floor,
                &Form {
                    floor: FloorMode::Level(id),
                    ..Default::default()
                },
                "0",
            );
            let base = reaction(&s.project, "DL")[2];
            let mut f = Form::begin(&s, Kind::Floor).unwrap().0;
            apply(&mut s, Kind::Floor, &f, "仕上げ=0.4 天井=0.1");
            f.floor = FloorMode::Extra;
            apply(&mut s, Kind::Floor, &f, "設備=0.2");
            f.floor = FloorMode::Usage;
            f.usage = Some(SlabUsage::Office);
            apply(&mut s, Kind::Floor, &f, "2.9,2.9,1.8,0.8");
            f.floor = FloorMode::Save;
            apply(&mut s, Kind::Floor, &f, "F1");
            f.floor = FloorMode::Usage;
            apply(&mut s, Kind::Floor, &f, "3,2,1,0.4");
            f.floor = FloorMode::FinishOnly(0);
            apply(&mut s, Kind::Floor, &f, "");
            close(reaction(&s.project, "LL(架構用)")[2], 54000.);
            f.floor = FloorMode::Apply(0);
            apply(&mut s, Kind::Floor, &f, "");
            let path = std::env::temp_dir()
                .join(format!("sepika-floor-load-{}.ovika", std::process::id()));
            s.project.save(path.clone()).unwrap();
            let p = Project::open(path.clone()).unwrap();
            std::fs::remove_file(path).unwrap();
            assert_eq!(p.model().floor_load_sets["F1"].loads.len(), 2);
            assert_eq!(p.model().slabs[0].plate.loads.len(), 3);
            close(reaction(&p, "DL")[2] - base, 37800.);
            close(reaction(&p, "LL(架構用)")[2], 97200.);
        }
    }

    fn run_example() -> State {
        use crate::state::Selection;
        let mut s = State::default();
        s.load(frame("4000,4000 / 6000 / 3500", 0).unwrap());
        let column = s
            .project
            .members
            .iter()
            .find(|m| m.kind == "柱" && m.reference[0][0] == 4000. && m.reference[0][1] == 0.)
            .unwrap()
            .element
            .unwrap();
        s.project
            .commit(
                vec![Box::new(DeleteMember {
                    id: ElemId(column as u32),
                })],
                "中間柱を除く",
            )
            .unwrap();
        omit_plates(&mut s);
        let ids = s
            .project
            .members
            .iter()
            .enumerate()
            .filter_map(|(i, m)| {
                (m.kind == "大梁" && m.reference.iter().all(|p| p[1] == 0. && p[2] == 3500.))
                    .then_some(i)
            })
            .collect::<Vec<_>>();
        assert_eq!(ids.len(), 2);
        s.select(ids, Selection::Replace);
        s
    }
    #[test]
    fn 一本材の軸別指定は元の値を保護して分離と保存履歴を往復する() {
        let mut s = run_example();
        let ids = transform::members(&s).unwrap();
        let edits = ids
            .iter()
            .map(|&elem| {
                Box::new(SetSteelDesignAttr {
                    attr: SteelDesignAttr {
                        elem,
                        lb_direct: None,
                        lateral_brace_count: None,
                        lk_y_direct: None,
                        lk_z_direct: Some(4000.),
                        shear_areas_mm2: [None; 2],
                        column_lateral_buckling_end_supports: None,
                    },
                }) as Edit
            })
            .collect();
        s.project.commit(edits, "座屈長さ").unwrap();
        assert!(girder_run::preview(&s, false, "").is_err());
        assert!(girder_run::preview(&s, false, "full,-").is_err());
        assert!(girder_run::preview(&s, false, "full,0").is_err());
        assert!(girder_run::preview(&s, false, "-,full").is_ok());
        let d = girder_run::preview(&s, false, "-,6300").unwrap();
        assert_eq!(d.lines.len(), 2);
        let before = s.project.model().elements.clone();
        s.project.commit(d.ops, "一本材").unwrap();
        assert_eq!(s.project.model().elements, before);
        s.project.history(false).unwrap();
        assert!(s.project.model().girder_runs.is_empty());
        s.project.history(true).unwrap();
        let path =
            std::env::temp_dir().join(format!("sepika-girder-run-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        s.project = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        let m = s.project.model();
        assert_eq!(m.girder_runs[0].buckling_mm, [None, Some(6300.)]);
        assert_eq!(
            sepika_app::frame_input::girder_run_lengths_mm(m, *ids.first().unwrap()),
            Some((8000., 6300.))
        );
        let d = girder_run::preview(&s, true, "").unwrap();
        s.project.commit(d.ops, "分離").unwrap();
        assert!(s.project.model().girder_runs.is_empty());
        for id in ids {
            assert_eq!(
                s.project
                    .model()
                    .steel_design_attrs
                    .iter()
                    .find(|a| a.elem == id)
                    .unwrap()
                    .lk_z_direct,
                Some(4000.)
            );
        }
    }

    #[test]
    fn 計算実行は一本材のハンチ変更前の応答を採用せず各材三点を記録する() {
        use sepika_app::app::calculation::CalculationScope;
        let mut s = run_example();
        let d = girder_run::preview(&s, false, "").unwrap();
        s.project.commit(d.ops, "一本材").unwrap();
        let ids = s.project.model().girder_runs[0].members.clone();
        let old = s
            .project
            .session
            .calculation_task(CalculationScope::Design, |_| Ok(()));
        let left = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(ids[0].index()))
            .unwrap();
        s.select([left], crate::state::Selection::Replace);
        let (d, _) = profile::edit(&s, 0, false, 0, "1/8 1/2 650,200,10,16,13").unwrap();
        s.project.commit(d.ops, "ハンチ").unwrap();
        let app = &mut s.project.session;
        assert!(app.apply_calculation(old().unwrap()).is_err());
        assert!(app.recorded_ratios().is_err());
        let run = app.calculation_task(CalculationScope::Design, |_| Ok(()))().unwrap();
        app.apply_calculation(run).unwrap();
        let path =
            std::env::temp_dir().join(format!("sepika-haunch-output-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let reopened = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        let app = &reopened.session;
        let doc = app
            .report_snapshot(
                sepika_app::app::ReportOptions::for_drawings(false, true).unwrap(),
                sepika_app::app::ReportFormat::Electronic,
                Default::default(),
            )
            .unwrap()
            .generate()
            .unwrap();
        let files = export_files(
            &doc,
            "haunch",
            &["data/checks.json", "markdown/07_断面検定.md"],
        );
        let checks: serde_json::Value = serde_json::from_str(&files[0]).unwrap();
        for (id, xi) in [(ids[0], 1.), (ids[1], 0.)] {
            let p = checks["positions"]
                .as_array()
                .unwrap()
                .iter()
                .find(|p| p["member"] == id.0 && p["xi"] == xi)
                .unwrap();
            assert_eq!(p["run_position_mm"], 4000.);
            assert_eq!(p["checked_shape"]["SteelH"]["height"], 537.5);
        }
        assert!(files[1].contains("一本材・変断面の入力断面"));
        assert!(files[1].contains("ハンチ長"));
        let v = app.recorded_ratios().unwrap();
        for period in [&v.long, &v.short] {
            assert!(period.failures.is_empty(), "{:?}", period.failures);
            for id in &ids {
                assert_eq!(
                    period.members[id]
                        .stations
                        .iter()
                        .map(|p| p.xi)
                        .collect::<Vec<_>>(),
                    [0., 0.5, 1.]
                );
            }
        }
    }

    #[test]
    fn 一本材は解析上二本のまま各材三点を検定し端部断面は両外端だけに適用する() {
        let mut s = run_example();
        let d = girder_run::preview(&s, false, "").unwrap();
        s.project.commit(d.ops, "一本材").unwrap();
        let ids = s.project.model().girder_runs[0].members.clone();
        let left = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(ids[0].index()))
            .unwrap();
        s.select([left], crate::state::Selection::Replace);
        let (d, _) = profile::edit(&s, 0, false, 0, "1/10 300 650,200,10,16,13").unwrap();
        s.project.commit(d.ops, "ハンチ").unwrap();
        let ends = s.project.model().resolve_girder_profiles().unwrap();
        assert_eq!(ends[&ids[0]][0].unwrap().constant_mm, 800.);
        assert!(ends[&ids[0]][1].is_none());
        assert!(!ends.contains_key(&ids[1]));
        let linear = s.project.session.linear_preview_task("DL".into())().unwrap();
        let v = s.project.session.ratio_preview_task()().unwrap();
        for id in ids {
            assert_eq!(linear.single.response.members[&id].len(), 1);
            for period in [&v.long, &v.short] {
                assert!(period.failures.is_empty(), "{:?}", period.failures);
                let m = &period.members[&id];
                assert_eq!(
                    m.stations.iter().map(|p| p.xi).collect::<Vec<_>>(),
                    [0., 0.5, 1.]
                );
            }
        }
    }
    #[test]
    fn 一本材のハンチ内の材中央と分割点は実寸で照査し中央断面の剛性を維持する() {
        let mut s = run_example();
        let d = girder_run::preview(&s, false, "").unwrap();
        s.project.commit(d.ops, "一本材").unwrap();
        let ids = s.project.model().girder_runs[0].members.clone();
        let left = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(ids[0].index()))
            .unwrap();
        s.select([left], crate::state::Selection::Replace);
        let (d, _) = profile::edit(&s, 0, false, 0, "1/8 1/2 650,200,10,16,13").unwrap();
        s.project.commit(d.ops, "ハンチ").unwrap();
        let g = crate::scene::solid::geometry(&s.project);
        let right = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(ids[1].index()))
            .unwrap();
        let a = *g.parts[left].last().unwrap();
        let b = g.parts[right][0];
        let end = &g.meshes[a.mesh].vertices[12..];
        let start = &g.meshes[b.mesh].vertices[..12];
        assert_eq!(end.len(), 12);
        for (&u, &v) in end.iter().zip(start) {
            assert_eq!(a.world(u), b.world(v));
        }
        assert_eq!(end[0][1] - end[6][1], 537.5);
        let mut model = s.project.model().clone();
        let center = model.elements[ids[0].index()].section.unwrap();
        model.prepare_girder_profiles().unwrap();
        model
            .prepare_run_sections(&[0., 0.5, 1.], &[(ids[1], vec![0.125])].into())
            .unwrap();
        let [a, b] = [ids[0], ids[1]].map(|id| {
            model.girder_run_checks[&id]
                .iter()
                .map(|p| p.1)
                .collect::<Vec<_>>()
        });
        assert_eq!(a[2], b[0]);
        assert!(matches!(
            model.section(b[1]).unwrap().shape,
            Some(SectionShape::SteelH { height: 518.75, .. })
        ));
        assert_eq!([b[2], b[3]], [center; 2]);
        for (id, h) in a.into_iter().zip([650., 612.5, 537.5]) {
            let section = model.section(id).unwrap();
            assert!(matches!(section.shape,Some(SectionShape::SteelH{height,..}) if height==h));
            assert!(
                (section.resolved_area().unwrap()
                    - model.section(center).unwrap().resolved_area().unwrap()
                    - (h - 500.) * 10.)
                    .abs()
                    < 1e-6
            );
        }
        for &id in &ids {
            assert_eq!(model.elements[id.index()].section, Some(center));
        }
        let v = s.project.session.ratio_preview_task()().unwrap();
        for period in [&v.long, &v.short] {
            assert!(period.failures.is_empty(), "{:?}", period.failures);
            for id in &ids {
                let stations = &period.members[id].stations;
                assert_eq!(stations.len(), 3);
                for station in stations {
                    assert!(
                        station.cases.iter().any(|c| c.ratio.is_some()
                            && c.detail.contains("照査断面")
                            && c.detail.contains("補剛区間 [0.000, 8000.000]")),
                        "{:?}",
                        station.peak
                    );
                }
            }
        }
    }

    #[test]
    fn 一本材は異なる端部構成と両端の重なりを拒否し板厚の異なるハンチの算定を止める() {
        let mut s = run_example();
        let d = girder_run::preview(&s, false, "").unwrap();
        s.project.commit(d.ops, "一本材").unwrap();
        let id = s.project.model().girder_runs[0].members[0];
        let mut invalid = s.project.model().clone();
        invalid.set_member_end_sections(id, [invalid.elements[id.index()].section, None]);
        assert!(
            invalid
                .validate_frame_connections()
                .unwrap_err()
                .contains("断面構成")
        );
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(id.index()))
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        assert!(profile::edit(&s, 2, false, 0, "1/4 1/4 650,200,10,16,13").is_err());
        let (d, _) = profile::edit(&s, 0, false, 0, "1/8 1/2 650,200,12,16,13").unwrap();
        s.project.commit(d.ops, "板厚変更").unwrap();
        let err = s.project.session.ratio_preview_task()().unwrap_err();
        assert!(err.contains("板厚"), "{err}");
    }
    #[test]
    fn 一本材は同じ梁符号でも柱をまたげない() {
        let mut s = State::default();
        s.load(frame("4000,4000 / 6000 / 3500", 0).unwrap());
        let ids = s
            .project
            .members
            .iter()
            .enumerate()
            .filter_map(|(i, m)| {
                (m.kind == "大梁" && m.reference.iter().all(|p| p[1] == 0. && p[2] == 3500.))
                    .then_some(i)
            })
            .collect::<Vec<_>>();
        s.select(ids, crate::state::Selection::Replace);
        let err = girder_run::preview(&s, false, "").err().unwrap();
        assert!(err.to_string().contains("柱"), "{err}");
        assert!(s.project.model().girder_runs.is_empty());
    }
    fn bay() -> State {
        let mut s = State::default();
        s.load(frame("9000 / 6000 / 3500", 0).unwrap());
        let i = s.project.axes.iter().position(|a| a.name == "Y1").unwrap();
        s.set_axis(i);
        s
    }

    #[test]
    fn バルコニー先端線荷重の鉛直反力と内側版なしの警告を保存後も保つ() {
        use crate::state::Selection;
        let mut s = bay();
        omit_plates(&mut s);
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁" && m.reference.iter().all(|p| p[1] == 0. && p[2] > 0.))
            .unwrap();
        s.select([i], Selection::Replace);
        let id = ElemId(s.project.members[i].element.unwrap() as u32);
        let mut form = edge::fields(&s, None).unwrap();
        form.mode = 1;
        form.input = "1500 0.6 1.8 0.6 0".into();
        let draft = edge::edit(&s, &form).unwrap();
        assert!(draft.text.contains("Warn"));
        s.project.commit(draft.ops, "バルコニー").unwrap();
        let reaction = |p: &Project| {
            let run = p.session.linear_preview_task("DL".into())().unwrap();
            assert!(run.single.notices.iter().any(|n| n.code == "D08017"
                && n.severity == sepika_app::model::DiagSeverity::Warning
                && n.message.contains("ねじり")));
            run.single.response.support_reactions.unwrap().total_n[2]
        };
        let base = reaction(&s.project);
        assert!(edge::edit(&s, &form).is_err());
        let index = s
            .project
            .members
            .iter()
            .position(|m| m.edge == Some(0))
            .unwrap();
        s.select([index], Selection::Replace);
        let mut form = edge::fields(&s, None).unwrap();
        // 内側に実際の床板がなければ「連続」を選んでも注意は消えない。
        form.continuity = 1;
        form.input = "1500 0.6 1.8 0.6 2.1".into();
        let draft = edge::edit(&s, &form).unwrap();
        s.project.commit(draft.ops, "先端").unwrap();
        assert!((reaction(&s.project) - base - 18900.).abs() < 1e-4);
        for (action, n) in [
            (EdgeAction::Tip, 18900.),
            (EdgeAction::Finish, 8100.),
            (EdgeAction::Live, 24300.),
        ] {
            let run = trace(&s, GravitySource::Edge(0, action));
            assert!((run.gravity_trace().unwrap().members_n[&id] - n).abs() < 1e-4);
            assert!(run.single.notices.iter().any(|n| n.code == "D08017"));
        }
        let sw = trace(&s, GravitySource::Edge(0, EdgeAction::SelfWeight));
        let dl = trace(&s, GravitySource::Edge(0, EdgeAction::Dead));
        assert!(
            (dl.gravity_trace().unwrap().total_n - sw.gravity_trace().unwrap().total_n - 27000.)
                .abs()
                < 1e-4
        );
        let ratios = s.project.session.ratio_preview_task()().unwrap();
        assert!(ratios.notices.iter().any(|(severity, text)| {
            *severity == sepika_app::model::DiagSeverity::Warning && text.contains("ねじり")
        }));
        assert!(ratios.long.members[&id].peak.ratio.is_some());
        assert!(!ratios.long.members[&id].peak.incomplete);
        let path = std::env::temp_dir().join(format!("sepika-edge-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let loaded = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(loaded.model().edge_slabs, s.project.model().edge_slabs);
        assert!((reaction(&loaded) - base - 18900.).abs() < 1e-4);
        assert!(
            s.project
                .commit(vec![Box::new(DeleteMember { id })], "支持梁の削除")
                .is_err()
        );
        let draft = selected(&s, Tool::Delete, None, 0, "").unwrap();
        s.project.commit(draft.ops, "解除").unwrap();
        assert!(s.project.edges.is_empty());
        s.project.history(false).unwrap();
        assert_eq!(s.project.edges.len(), 1);
        s.project.history(true).unwrap();
        assert!(s.project.edges.is_empty());
    }

    #[test]
    fn 出隅を直交する二本で作成し負担面積や支持の二重指定を拒否する() {
        use crate::state::Selection;
        let mut s = bay();
        omit_plates(&mut s);
        let ids: Vec<_> = s
            .project
            .members
            .iter()
            .enumerate()
            .filter_map(|(i, m)| {
                (m.kind == "大梁"
                    && m.reference
                        .iter()
                        .any(|p| p[0] == 0. && p[1] == 0. && p[2] > 0.))
                .then_some(i)
            })
            .collect();
        assert_eq!(ids.len(), 2);
        s.select(ids, Selection::Replace);
        let mut form = edge::fields(&s, None).unwrap();
        form.mode = 2;
        form.input = "3000,2000 0.5 1.8 0.6 120x900".into();
        let draft = edge::edit(&s, &form).unwrap();
        s.project.commit(draft.ops, "出隅").unwrap();
        assert_eq!(s.project.edges[0].supports.len(), 2);
        let run = trace(&s, GravitySource::Edge(0, EdgeAction::Live));
        let mut reactions: Vec<_> = run
            .gravity_trace()
            .unwrap()
            .members_n
            .values()
            .copied()
            .collect();
        reactions.sort_by(f64::total_cmp);
        assert_eq!(reactions.len(), 2);
        assert!((reactions[0] - 3600.).abs() < 1e-5 && (reactions[1] - 7200.).abs() < 1e-5);
        assert!(edge::edit(&s, &form).is_err());
        let run = s.project.session.linear_preview_task("DL".into())().unwrap();
        assert!(run.single.response.support_reactions.unwrap().total_n[2] > 0.);
        assert_eq!(
            run.single
                .notices
                .iter()
                .filter(|n| n.message.contains("内側床板"))
                .count(),
            2
        );
    }
    #[test]
    fn 間柱の距離と等分は再読込後も別の基準でスパン変更に追従する() {
        for frame_post in [false, true] {
            for offset in [Some(2800.), None] {
                let mut s = bay();
                let region = regions(&s, View::Elevation).remove(0);
                let section = SectionId(if frame_post { 1 } else { 3 });
                let d = divide_posts(
                    s.project.model(),
                    &region,
                    Some(section),
                    2,
                    frame_post,
                    offset,
                )
                .unwrap();
                s.project.commit(d.ops, "間柱配置").unwrap();
                let path = std::env::temp_dir()
                    .join(format!("sepika-post-distance-{}.ovika", std::process::id()));
                s.project.save(path.clone()).unwrap();
                let mut p = Project::open(path.clone()).unwrap();
                std::fs::remove_file(path).unwrap();
                let positions = |m: &Model| {
                    if frame_post {
                        let e = m
                            .elements
                            .iter()
                            .find(|e| m.post_restraints(e.id).is_some())
                            .unwrap();
                        [
                            m.nodes[e.nodes[0].index()].coord[0],
                            m.nodes[e.nodes[1].index()].coord[0],
                        ]
                    } else {
                        let (a, b) = m
                            .secondary_member_end_points(m.posts().next().unwrap())
                            .unwrap();
                        [a[0], b[0]]
                    }
                };
                let ends: Vec<_> = p
                    .model()
                    .nodes
                    .iter()
                    .filter(|n| n.coord[0] == 9000. && n.coord[1] == 0.)
                    .map(|n| (n.id, n.coord[2]))
                    .collect();
                assert_eq!(ends.len(), 2);
                let resize = |x| {
                    ends.iter()
                        .map(|&(node, z)| {
                            Box::new(SetNodeCoord {
                                node,
                                coord: [x, 0., z],
                            }) as Edit
                        })
                        .collect()
                };
                if frame_post && offset.is_none() {
                    let (node, z) = ends[0];
                    assert!(
                        p.commit(
                            vec![Box::new(SetNodeCoord {
                                node,
                                coord: [7000., 0., z]
                            })],
                            "片側のみ"
                        )
                        .is_err()
                    );
                    assert_eq!(positions(p.model()), [4500.; 2]);
                }
                p.commit(resize(7000.), "スパン変更").unwrap();
                assert_eq!(positions(p.model()), [offset.unwrap_or(3500.); 2]);
                if offset.is_some() {
                    assert!(p.commit(resize(2000.), "材外").is_err());
                    assert_eq!(positions(p.model()), [2800.; 2]);
                }
                p.history(false).unwrap();
                assert_eq!(positions(p.model()), [offset.unwrap_or(4500.); 2]);
                p.history(true).unwrap();
                assert_eq!(positions(p.model()), [offset.unwrap_or(3500.); 2]);
            }
        }
    }

    #[test]
    fn 間柱の上下で梁を分割し柱検定と鉛直滑りを反映する() {
        use crate::state::Selection;
        let mut s = bay();
        let m = s.project.model();
        let id = ElemId(m.elements.len() as u32);
        let nodes = m.nodes.len();
        let r = regions(&s, View::Elevation).remove(0);
        let d = divide_posts(m, &r, Some(SectionId(1)), 2, true, Some(2800.)).unwrap();
        s.project.commit(d.ops, "柱として解析").unwrap();
        let m = s.project.model();
        assert_eq!(m.nodes.len(), nodes + 2);
        assert_eq!(m.posts().count(), 0);
        assert_eq!(m.post_restraints(id), Some([[true; 6]; 2]));
        let e = m.element(id).unwrap();
        for (k, n) in e.nodes.iter().enumerate() {
            assert_eq!(m.node(*n).unwrap().coord, [2800., 0., 3500. * k as f64]);
            let parts = s
                .project
                .topology
                .segments
                .values()
                .find(|v| v.len() == 2 && v[0].nodes[1] == *n)
                .unwrap();
            assert_eq!(parts[1].nodes[0], *n);
        }
        omit_plates(&mut s);
        let run = s.project.session.linear_preview_task("DL".into())().unwrap();
        let fixed = &run.single.response.members[&id][0];
        assert!(fixed.forces[0].1[0].abs() > 1.);
        let ratios = s.project.session.ratio_preview_task()().unwrap();
        assert!(
            ratios.long.members.contains_key(&id),
            "{:?}",
            ratios.long.failures
        );
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.element == Some(id.index()))
            .unwrap();
        s.select([i], Selection::Replace);
        let end = |s: &State, k, flags| attributes::edit(s, Property::PostEnd(k), 0, flags, "");
        let pin = [true, true, true, false, false, false, false, false];
        let slide = [false, true, true, false, false, false, false, false];
        let draft = end(&s, 0, pin).unwrap();
        s.project.commit(draft.ops, "下端ピン").unwrap();
        let draft = end(&s, 1, slide).unwrap();
        s.project.commit(draft.ops, "上端滑り").unwrap();
        assert!(end(&s, 0, slide).is_err());
        let isolated = trace(&s, GravitySource::FramePost(id));
        let path = isolated.gravity_trace().unwrap();
        assert_eq!(path.members_n.len(), 1);
        assert!(path.nodes_n.is_empty() && path.ends.is_empty());
        assert!(path.members_n[&id] > 0.);
        let run2 = s.project.session.linear_preview_task("DL".into())().unwrap();
        let f = &run2.single.response.members[&id][0].forces;
        assert!(
            f[0].1[0] < -1. && f.last().unwrap().1[0].abs() < 1e-5,
            "{f:?}"
        );
        for row in [&f[0], f.last().unwrap()] {
            assert!(row.1[3..].iter().all(|v| v.abs() < 1e-4), "{row:?}");
        }
        assert!(
            (run.single.response.support_reactions.unwrap().total_n[2]
                - run2.single.response.support_reactions.unwrap().total_n[2])
                .abs()
                < 1e-5
        );
        let draft = attributes::edit(&s, Property::Buckling, 0, [false; 8], "3500,3500").unwrap();
        s.project.commit(draft.ops, "間柱の座屈長さ").unwrap();
        let checked = s.project.session.ratio_preview_task()().unwrap();
        for period in [&checked.long, &checked.short] {
            let member = &period.members[&id];
            assert!(member.peak.ratio.is_some(), "{member:?}");
        }
        let path = std::env::temp_dir().join(format!("sepika-post-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let saved = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            saved.model().post_restraints(id),
            s.project.model().post_restraints(id)
        );
        let d = selected(&s, Tool::Delete, None, 0, "").unwrap();
        s.project.commit(d.ops, "間柱を削除").unwrap();
        assert!(s.project.model().frame_connections.is_empty());
        s.project.history(false).unwrap();
        assert_eq!(
            saved.model().post_restraints(id),
            s.project.model().post_restraints(id)
        );
    }

    #[test]
    fn 柱として三等分配置した間柱は上下に四節点を追加して取付梁を各三区間にする() {
        let mut s = bay();
        let m = s.project.model();
        let n = m.nodes.len();
        let r = regions(&s, View::Elevation).remove(0);
        let d = divide_posts(m, &r, Some(SectionId(1)), 3, true, None).unwrap();
        s.project.commit(d.ops, "三等分").unwrap();
        let m = s.project.model();
        assert_eq!(m.nodes.len(), n + 4);
        assert_eq!(
            m.frame_connections
                .iter()
                .filter(|c| matches!(c, FrameConnection::Post { .. }))
                .count(),
            2
        );
        assert_eq!(
            s.project
                .topology
                .segments
                .values()
                .filter(|parts| parts.len() == 3)
                .count(),
            2
        );
        for x in [3000., 6000.] {
            for z in [0., 3500.] {
                assert!(point_at(m, [x, 0., z]).unwrap().node_id().is_ok());
            }
        }
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().nodes.len(), n);
        assert!(s.project.model().frame_connections.is_empty());
    }

    #[test]
    fn 間柱を通る全量と壁版から間柱への中継分を別々に追跡する() {
        let mut s = bay();
        let r = regions(&s, View::Elevation).remove(0);
        let draft = divide(&s.project, &r, Some(SectionId(3)), 2, false).unwrap();
        s.project.commit(draft.ops, "間柱").unwrap();
        omit_plates(&mut s);
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "間柱")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        wall_edit(&mut s, Property::PostShare, 0, &[], "75");
        let id = s.project.model().posts().next().unwrap().id;
        let own = trace(&s, GravitySource::Post(id));
        let own_n = own.gravity_trace().unwrap().total_n;
        assert!(own_n > 0.);
        let r = regions(&s, View::Elevation).remove(0);
        let op = plate(s.project.model(), &r, Some(SectionId(7)), 0).unwrap();
        s.project.commit(vec![op], "片側に壁版").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.wall.is_some())
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let fields = Property::Weight.fields(&s, 0).unwrap();
        assert!(fields.caption.contains(&format!("間柱 P{}", id.0)));
        let shares = fields
            .caption
            .split(" → ")
            .map(|name| {
                if name.starts_with("間柱") {
                    "100"
                } else {
                    "0"
                }
            })
            .collect::<Vec<_>>()
            .join(",");
        wall_edit(&mut s, Property::Weight, 4, &[], &shares);
        assert_eq!(Property::Weight.fields(&s, 0).unwrap().input, shares);
        let model = s.project.model();
        let wall = &model.wall_plates[0];
        let wall_n = model.wall_weight(wall).unwrap().totals.design_n;
        let part = trace(&s, GravitySource::Wall(wall.id));
        let path = part.gravity_trace().unwrap();
        assert!((path.total_n - wall_n).abs() < 0.01);
        assert_eq!(path.ends.len(), 2);
        assert!((path.ends[0].down_n - wall_n * 0.75).abs() < 0.01);
        assert!((path.ends[1].down_n - wall_n * 0.25).abs() < 0.01);
        let all = trace(&s, GravitySource::Post(id));
        let path = all.gravity_trace().unwrap();
        assert!((path.total_n - own_n - wall_n).abs() < 0.01);
        assert!((path.ends[0].down_n - path.total_n * 0.75).abs() < 0.01);
    }

    #[test]
    fn 間柱の荷重伝達は節点を増やさず下端負担率を設定できる() {
        let mut s = bay();
        let m = s.project.model();
        let nodes = m.nodes.len();
        let r = regions(&s, View::Elevation).remove(0);
        let d = divide_posts(m, &r, Some(SectionId(3)), 2, false, Some(2800.)).unwrap();
        s.project.commit(d.ops, "荷重のみ").unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "間柱")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let edit = |s: &State, v| attributes::edit(s, Property::PostShare, 0, [false; 8], v);
        assert!(edit(&s, "110").is_err());
        let d = edit(&s, "75").unwrap();
        s.project.commit(d.ops, "負担率").unwrap();
        let m = s.project.model();
        assert_eq!(m.nodes.len(), nodes);
        assert!(m.frame_connections.is_empty());
        let p = m.posts().next().unwrap();
        assert_eq!(p.gravity_end_shares, Some([0.75, 0.25]));
        assert_eq!(Property::PostShare.fields(&s, 0).unwrap().input, "75");
        let d = edit(&s, "").unwrap();
        s.project.commit(d.ops, "未指定").unwrap();
        assert_eq!(
            s.project.model().posts().next().unwrap().gravity_end_shares,
            None
        );
    }

    #[test]
    fn 腰壁と垂れ壁は梁からの高さで入力し全高の方立壁は開口間の自動加算に含めない() {
        let mut s = wall_bay(7);
        wall_edit(&mut s, Property::Strip, 0, &[], "1000,3000,900");
        wall_edit(&mut s, Property::Strip, 1, &[], "1000,3000,600");
        wall_edit(&mut s, Property::Strip, 2, &[], "5000,1000");
        let w = &s.project.walls[0];
        let g = w.diagram.as_ref().unwrap();
        assert_eq!(
            g.parts.iter().map(|v| v.name).collect::<Vec<_>>(),
            ["腰壁", "垂れ壁", "方立壁"]
        );
        assert_eq!(g.contacts_mm(&g.parts[0], 2), [[1000., 4000.]]);
        assert_eq!(g.contacts_mm(&g.parts[1], 3), [[1000., 4000.]]);
        assert_eq!(g.contacts_mm(&g.parts[2], 2), [[5000., 6000.]]);
        assert_eq!(g.contacts_mm(&g.parts[2], 3), [[5000., 6000.]]);
        assert!(w.pier_widths_mm.is_empty());
        assert!(attributes::edit(&s, Property::Strip, 2, [false; 8], "1500,500").is_err());
        assert!(attributes::edit(&s, Property::Pier, 1, [false; 8], "0.01").is_err());
    }

    #[test]
    fn 方立壁は開口間だけを層ごとに認識し水平スリットを横切らない() {
        let mut s = wall_bay(7);
        wall_edit(&mut s, Property::Opening, 0, &[], "1000,900,2000,1500");
        wall_edit(&mut s, Property::Opening, 0, &[], "4500,900,2000,1500");
        wall_edit(&mut s, Property::Slit, 0, &[0], "");
        assert_eq!(s.project.walls[0].pier_widths_mm, [1500.]);
        let count = s.project.model().elements.len();
        wall_edit(&mut s, Property::Pier, 1, &[], "0.01");
        assert_eq!(s.project.model().elements.len(), count);
        let f = Property::Pier.fields(&s, 0).unwrap();
        assert_eq!((f.mode, f.input.as_str()), (1, "0.01"));
        wall_edit(&mut s, Property::Cuts, 0, &[6], "");
        assert!(s.project.walls[0].pier_widths_mm.is_empty());
        wall_edit(&mut s, Property::Pier, 0, &[], "");
        assert!(
            s.project
                .model()
                .stress_cfg
                .irregularity
                .opening_piers
                .is_empty()
        );
    }

    #[test]
    fn 軸組の壁と間柱の分割を別々に確認する() {
        let mut s = bay();
        let rs = regions(&s, View::Elevation);
        assert_eq!(rs.len(), 1);
        let op = plate(s.project.model(), &rs[0], Some(SectionId(6)), 0).unwrap();
        s.project.commit(vec![op], "壁").unwrap();
        assert_eq!(s.project.model().wall_plates.len(), 1);
        s.project.history(false).unwrap();
        let d = divide(&s.project, &rs[0], Some(SectionId(3)), 2, false).unwrap();
        s.project.commit(d.ops, "間柱").unwrap();
        let post = s.project.members.iter().find(|m| m.kind == "間柱").unwrap();
        assert_eq!(post.reference, [[4500., 0., 0.], [4500., 0., 3500.]]);
    }

    #[test]
    fn ブレースは引き直しを拒否し削除を取り消せる() {
        let mut s = bay();
        let a = point_at(s.project.model(), [0., 0., 0.]).unwrap();
        let b = point_at(s.project.model(), [9000., 0., 3500.]).unwrap();
        let d = line(&s.project, Tool::Brace, a, b, Some(SectionId(4))).unwrap();
        s.project.commit(d.ops, "ブレース").unwrap();
        assert!(line(&s.project, Tool::Brace, a, b, None).is_err());
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "ブレース")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let d = selected(&s, Tool::Delete, None, 0, "").unwrap();
        s.project.commit(d.ops, "削除").unwrap();
        assert!(!s.project.members.iter().any(|m| m.kind == "ブレース"));
        s.project.history(false).unwrap();
        assert_eq!(s.project.mark(&s.project.members[i]), "BR1");
    }
    #[test]
    fn 版なしと未設定を区別し小梁の追加で既存の床板を失わない() {
        let mut s = bay();
        let r = regions(&s, View::Plan).remove(0);
        for (mode, label) in [(1, "版なし"), (2, "未設定"), (0, "割当済")] {
            let op = plate(s.project.model(), &r, Some(SectionId(5)), mode).unwrap();
            s.project.commit(vec![op], label).unwrap();
            assert_eq!(regions(&s, View::Plan)[0].state, label);
        }
        let d = divide(&s.project, &r, Some(SectionId(2)), 2, true).unwrap();
        assert!(d.text.contains("継承元"));
        s.project.commit(d.ops, "小梁").unwrap();
        assert_eq!(s.project.model().slabs.len(), 2);
        assert!(
            s.project
                .model()
                .slabs
                .iter()
                .all(|sl| sl.section() == Some(SectionId(5)))
        );
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().slabs.len(), 1);
        assert_eq!(s.project.model().beams().count(), 0);
    }
    #[test]
    fn 既存の物件を別名保存してから入力を再度取得する() {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../sepika-app/tests/fixtures/full_model.ovika");
        let mut s = State::default();
        s.load(Project::open(path).unwrap());
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.key == "#58")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let d = selected(&s, Tool::Offset, None, 2, "0,0,-270").unwrap();
        s.project.commit(d.ops, "偏心").unwrap();
        let path =
            std::env::temp_dir().join(format!("sepika-existing-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(p.model().elements[58].end_offsets_mm, [[0., 0., -270.]; 2]);
        assert_eq!(p.members.len(), 253);
        assert_eq!(p.model().slabs.len(), 82);
    }

    #[test]
    fn 青葉事務所の三階だけ同じ符号で寸法を変更し保存と再検定に反映する() {
        let mut s = State::default();
        let p = &s.project;
        let i = p
            .members
            .iter()
            .position(|m| m.kind == "大梁" && p.story(m) == "3階")
            .unwrap();
        let count = p.model().sections.len();
        let source = p.members[i].sections[1].unwrap();
        let grade = p.model().section(source).unwrap().material;
        s.set_level(1);
        s.select([i], crate::state::Selection::Replace);
        let id = story_resize_member(&s).unwrap();
        let initial = s.project.session.ratio_preview_task()().unwrap();
        s.project.ratios = Some(Ok(initial));
        let draft = resize(&s, "600,200,10,16,13", true).unwrap();
        assert_eq!(draft.lines.len(), 17);
        assert!(draft.text.contains("3階") && draft.text.contains("作成"));
        assert_eq!(s.project.model().sections.len(), count);
        assert!(s.project.ratios.is_some());
        s.project.commit(draft.ops, "階別寸法").unwrap();
        assert!(s.project.ratios.is_none());
        let check = |p: &Project, depth: f64| {
            assert_eq!(p.model().sections.len(), count + 1);
            for m in p.members.iter().filter(|m| m.kind == "大梁") {
                let sec = p.section(m, 1).unwrap();
                assert_eq!(sec.name, "G1");
                assert_eq!(sec.material, grade);
                if p.story(m) == "3階" {
                    assert_eq!(sec.floor.as_deref(), Some("3階"));
                    assert_eq!(sec.depth, depth);
                } else {
                    assert_eq!(sec.id, source);
                    assert_eq!(sec.depth, 500.);
                }
            }
        };
        check(&s.project, 600.);
        let d = resize(&s, "550,200,10,16,13", true).unwrap();
        assert!(d.text.contains("更新"));
        s.project.commit(d.ops, "階別再編集").unwrap();
        check(&s.project, 550.);
        s.project.history(false).unwrap();
        check(&s.project, 600.);
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().sections.len(), count);
        assert!(
            s.project
                .members
                .iter()
                .filter(|m| m.kind == "大梁")
                .all(|m| m.sections == [Some(source); 3])
        );
        s.project.history(true).unwrap();
        check(&s.project, 600.);
        let path =
            std::env::temp_dir().join(format!("sepika-story-section-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let loaded = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        check(&loaded, 600.);
        let v = loaded.session.ratio_preview_task()().unwrap();
        for period in [&v.long, &v.short] {
            assert!(period.failures.is_empty(), "{:?}", period.failures);
            assert!(period.members.contains_key(&id));
        }
    }

    #[test]
    fn 階別寸法は別符号の端を維持し他階からの端部参照を巻き込まない() {
        let mut s = State::default();
        let p = &s.project;
        let beam = |floor: &str| {
            p.members
                .iter()
                .position(|m| m.kind == "大梁" && p.story(m) == floor)
                .unwrap()
        };
        let (i, j) = (beam("3階"), beam("2階"));
        let id = ElemId(p.members[i].element.unwrap() as u32);
        let other = ElemId(p.members[j].element.unwrap() as u32);
        let shared = p.members[i].sections[1];
        let alternate = SectionId(p.model().sections.len() as u32);
        s.project
            .commit(
                vec![
                    Box::new(DuplicateSectionForMember { member: other }),
                    Box::new(SetMemberEndSections {
                        elem: id,
                        sections: [shared, Some(alternate)],
                    }),
                ],
                "端部",
            )
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let d = resize(&s, "600,200,10,16,13", true).unwrap();
        s.project.commit(d.ops, "階別寸法").unwrap();
        let target = s.project.members[i].sections[1];
        assert_ne!(target, shared);
        assert_eq!(
            s.project.model().member_end_sections(id),
            [target, Some(alternate)]
        );
        assert_eq!(
            s.project.section(&s.project.members[i], 2).unwrap().depth,
            500.
        );
        s.project
            .commit(
                vec![Box::new(SetMemberEndSections {
                    elem: other,
                    sections: [target, None],
                })],
                "他階からの参照",
            )
            .unwrap();
        assert!(
            resize(&s, "650,200,10,16,13", true)
                .err()
                .unwrap()
                .to_string()
                .contains("対象外")
        );
        assert_eq!(
            resize(&s, "650,200,10,16,13", false).unwrap().lines.len(),
            18
        );
        s.project.history(false).unwrap();
        s.project.history(false).unwrap();
        assert_eq!(
            s.project.model().member_end_sections(id),
            [shared, Some(alternate)]
        );
    }

    #[test]
    fn 同じ階と符号に共有断面と階別断面が混在したらどちらからも上書きしない() {
        let mut s = State::default();
        let p = &s.project;
        let mut beams = p
            .members
            .iter()
            .enumerate()
            .filter(|(_, m)| m.kind == "大梁" && p.story(m) == "3階");
        let (i, a) = beams.next().unwrap();
        let (j, b) = beams.next().unwrap();
        let shared = a.sections[1];
        let elem = ElemId(b.element.unwrap() as u32);
        s.select([i], crate::state::Selection::Replace);
        let d = resize(&s, "600,200,10,16,13", true).unwrap();
        s.project.commit(d.ops, "階別寸法").unwrap();
        s.project
            .commit(
                vec![Box::new(SetElementSection {
                    elem,
                    section: shared,
                })],
                "別の割当",
            )
            .unwrap();
        for (k, reason) in [(i, "混在"), (j, "登録済み")] {
            s.select([k], crate::state::Selection::Replace);
            assert!(
                resize(&s, "550,200,10,16,13", true)
                    .err()
                    .unwrap()
                    .to_string()
                    .contains(reason)
            );
        }
        assert_eq!(
            s.project.section(&s.project.members[i], 1).unwrap().depth,
            600.
        );
        assert_eq!(
            s.project.section(&s.project.members[j], 1).unwrap().depth,
            500.
        );
    }

    #[test]
    fn せん断有効断面積を共有断面の指定方向だけ変更し空欄で自動に戻す() {
        let mut s = bay();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let area = Property::ShearArea;
        let fields = area.fields(&s, 0).unwrap();
        assert_eq!(fields.labels, ["Asz（Qy）", "Asy（Qz）"]);
        let before = &s.project.model().sections[0];
        let (asy, asz) = (before.as_y, before.as_z);
        assert!(fields.caption.contains(&format!("Asz（Qy）　自動 {asz}")));
        assert!(fields.caption.contains(&format!("Asy（Qz）　自動 {asy}")));
        assert!(fields.input.is_empty());
        let edit = |s: &State, mode, text: &str| attributes::edit(s, area, mode, [false; 8], text);
        for text in ["NaN", "inf", "0", "-1", "12,34", ""] {
            assert!(edit(&s, 0, text).is_err(), "{text}");
        }
        let same_value = asz.to_string();
        let draft = edit(&s, 0, &same_value).unwrap();
        s.project.commit(draft.ops, "Asz 同値指定").unwrap();
        assert!(edit(&s, 0, &same_value).is_err());
        let draft = edit(&s, 0, "").unwrap();
        s.project.commit(draft.ops, "Asz 同値自動").unwrap();
        assert!(edit(&s, 0, "").is_err());
        let draft = edit(&s, 0, "3012.3456789").unwrap();
        assert!(draft.lines.len() > 1);
        assert!(
            draft
                .text
                .contains(&format!("Asz（Qy）　{asz} → 指定 3012.3456789 mm²"))
        );
        s.project.commit(draft.ops, "Asz 指定").unwrap();
        assert_eq!(area.fields(&s, 0).unwrap().input, "3012.3456789");
        assert!(area.fields(&s, 1).unwrap().input.is_empty());
        let draft = edit(&s, 1, "4200").unwrap();
        s.project.commit(draft.ops, "Asy 指定").unwrap();
        let draft = edit(&s, 0, "").unwrap();
        s.project.commit(draft.ops, "Asz 自動").unwrap();
        let section = &s.project.model().sections[0];
        assert_eq!((section.as_z, section.as_y), (asz, 4200.));
        assert_eq!(section.property_basis.as_z, PropertyBasis::Shape);
        assert_eq!(section.property_basis.as_y, PropertyBasis::Supplied);
    }

    #[test]
    fn 断面の共有変更と個別の符号分離を区別する() {
        let mut s = bay();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let d = resize(&s, "550,200,10,16,13", false).unwrap();
        assert!(d.lines.len() > 1);
        assert_eq!(s.project.model().sections[0].depth, 500.);
        s.project.commit(d.ops, "寸法").unwrap();
        assert_eq!(s.project.model().sections[0].depth, 550.);
        assert_eq!(s.project.mark(&s.project.members[i]), "G1");
        let d = selected(&s, Tool::Duplicate, None, 0, "").unwrap();
        s.project.commit(d.ops, "分離").unwrap();
        assert_ne!(s.project.mark(&s.project.members[i]), "G1");
        let d = resize(&s, "600,200,10,16,13", false).unwrap();
        assert_eq!(d.lines.len(), 1);
        s.project.commit(d.ops, "寸法").unwrap();
        assert_eq!(s.project.model().sections[0].depth, 550.);
    }
    #[test]
    fn 軸名で梁の片端だけを指定できる() {
        let mut s = bay();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.reference == [[0., 0., 3500.], [9000., 0., 3500.]])
            .unwrap();
        let j = s.project.axes.iter().position(|a| a.name == "X2").unwrap();
        s.select([i], crate::state::Selection::Replace);
        let d = selected(&s, Tool::Offset, None, 3 + j, "0,0,-50").unwrap();
        s.project.commit(d.ops, "偏心").unwrap();
        assert_eq!(
            s.project.members[i].actual,
            [[0., 0., 3500.], [9000., 0., 3450.]]
        );
    }
}
