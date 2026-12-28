use super::*;

pub type Binding = (ElemId, AttachmentPosition);

pub fn reference(model: &Model, raw: &str) -> Result<(Snap, Binding)> {
    let (id, value) = raw
        .split_once(':')
        .ok_or_else(|| anyhow!("部材番号:位置 を入力してください"))?;
    let host = ElemId(id.trim_start_matches('#').parse()?);
    let pos = parse_position(value)?;
    let q = model
        .attachment_point(host, &pos, [0.; 3])
        .map_err(anyhow::Error::msg)?;
    let snap = point_at(model, q)?;
    ensure!(
        dist(snap.mm, q) < 1e-6,
        "取付位置の近くに別の節点があります。節点番号と位置を確認してください"
    );
    Ok((snap, (host, pos)))
}

fn parse_position(value: &str) -> Result<AttachmentPosition> {
    use AttachmentPosition::*;
    let value = value.trim();
    Ok(if let Some(name) = value.strip_prefix('@') {
        Level(name.to_owned())
    } else if let Some(mm) = value.strip_prefix(['i', 'I']) {
        FromI(mm.parse()?)
    } else if let Some(mm) = value.strip_prefix(['j', 'J']) {
        FromJ(mm.parse()?)
    } else if let Some((a, b)) = value.split_once('/') {
        Ratio(a.parse::<f64>()? / b.parse::<f64>()?)
    } else if value.eq_ignore_ascii_case("mid") {
        Ratio(0.5)
    } else {
        Axis(value.to_uppercase())
    })
}

pub fn position_name(pos: &AttachmentPosition) -> String {
    match pos {
        AttachmentPosition::Ratio(t) if *t == 0.5 => "中央".into(),
        AttachmentPosition::Ratio(t) => format!("比率 {:.4}", t),
        AttachmentPosition::FromI(mm) => format!("i端から {mm} mm"),
        AttachmentPosition::FromJ(mm) => format!("j端から {mm} mm"),
        AttachmentPosition::Level(s) => format!("補助レベル {s}"),
        AttachmentPosition::Axis(s) => s.clone(),
        AttachmentPosition::Fixed => "節点位置を保持".into(),
    }
}

pub fn prepare_ends(
    model: &Model,
    tool: Tool,
    ends: [Snap; 2],
    bindings: [Option<Binding>; 2],
    d: &mut Draft,
) -> Result<([NodeId; 2], Vec<FrameConnection>)> {
    let mut next = model.nodes.len() as u32;
    let mut ids = [NodeId(0); 2];
    let mut connections = model.frame_connections.clone();
    for (k, (q, binding)) in ends.into_iter().zip(bindings).enumerate() {
        let new = matches!(q.point, SnapPoint::Grid(_));
        let node = match q.point {
            SnapPoint::Node(n) => n,
            SnapPoint::Grid(_) => {
                let id = NodeId(next);
                next += 1;
                if tool == Tool::Brace {
                    d.ops.push(Box::new(AddNode {
                        coord: q.mm,
                        restraint: Dof6Mask::FREE,
                    }))
                }
                id
            }
        };
        ids[k] = node;
        let target = if let Some(explicit) = binding {
            Some(explicit)
        } else if matches!(tool, Tool::Girder | Tool::Brace) {
            let mut hosts = model.elements.iter().filter_map(|e| {
                let t = model.interior_fraction(e.id, q.mm)?;
                Some((
                    e.id,
                    if new {
                        AttachmentPosition::Ratio(t)
                    } else {
                        AttachmentPosition::Fixed
                    },
                ))
            });
            let first = hosts.next();
            ensure!(
                hosts.next().is_none(),
                "取付先が競合しています。#部材番号:位置 で指定してください"
            );
            first
        } else {
            None
        };
        if let Some((host, position)) = target {
            if let Some(old) = connections.iter().find_map(|c| match c {
                FrameConnection::Attachment { host, node: n, .. } if *n == node => Some(*host),
                _ => None,
            }) {
                ensure!(old == host, "既存の取付先 #{} と競合しています", old.0);
                continue;
            }
            ensure!(
                new || !model
                    .elements
                    .iter()
                    .any(|e| e.nodes.contains(&node) && e.kind == ElementKind::NodalSpring),
                "ばね節点は自動接続しません"
            );
            d.text.push_str(&format!(
                "　#{} {} → 節点 #{}",
                host.0,
                position_name(&position),
                node.0
            ));
            connections.push(FrameConnection::Attachment {
                host,
                node,
                position,
                generated: new,
            });
        } else {
            ensure!(
                tool != Tool::Brace || !new,
                "ブレースは既存節点または柱・梁の途中に取り付けてください"
            );
        }
    }
    Ok((ids, connections))
}

pub fn selected_pair(s: &State) -> Result<[ElemId; 2]> {
    ensure!(s.selection.len() == 2, "交差する部材を2本選択してください");
    let mut ids = [ElemId(0); 2];
    for (dest, i) in ids.iter_mut().zip(&s.selection) {
        let m = &s.project.members[*i];
        *dest = ElemId(
            m.element
                .ok_or_else(|| anyhow!("柱・梁・ブレースを選択してください"))? as u32,
        )
    }
    s.project
        .model()
        .member_intersection(ids)
        .map_err(anyhow::Error::msg)?;
    Ok(ids)
}

pub fn crossing(
    s: &State,
    transfer: bool,
    buckling_restraint: bool,
    remove: bool,
) -> Result<Draft> {
    let members = selected_pair(s)?;
    let m = s.project.model();
    let mut items = m.frame_connections.clone();
    items.retain(|c| !matches!(c,FrameConnection::Crossing{members:pair,..} if pair.contains(&members[0]) && pair.contains(&members[1])));
    if !remove {
        items.push(FrameConnection::Crossing {
            members,
            transfer,
            buckling_restraint,
        });
    }
    ensure!(items != m.frame_connections, "交差条件に変更がありません");
    let q = m.member_intersection(members).map_err(anyhow::Error::msg)?;
    Ok(Draft {
        ops: vec![Box::new(SetFrameConnections(items))],
        lines: vec![vec![q]],
        select: members.map(|id| format!("#{}", id.0)).to_vec(),
        text: if remove {
            "組を解除".into()
        } else if !is_brace_pair(m, members) {
            if transfer {
                "交差部を接続".into()
            } else {
                "交差部を非接続".into()
            }
        } else {
            format!(
                "X形　{}　座屈拘束{}",
                if transfer { "接続" } else { "非接続" },
                if buckling_restraint {
                    "あり"
                } else {
                    "なし"
                }
            )
        },
    })
}

pub fn change_attachment(s: &State, index: usize, input: &str, release: bool) -> Result<Draft> {
    let m = s.project.model();
    let mut items = m.frame_connections.clone();
    let Some(FrameConnection::Attachment {
        host,
        node,
        generated,
        ..
    }) = items.get(index).cloned()
    else {
        bail!("取付位置を選択してください")
    };
    let q = m
        .node(node)
        .ok_or_else(|| anyhow!("取付節点がありません"))?
        .coord;
    let mut d = Draft::default();
    items.remove(index);
    d.ops.push(Box::new(SetFrameConnections(items.clone())));
    d.select.push(format!("#{}", host.0));
    if release {
        d.lines.push(vec![q]);
        d.text = format!("節点 #{} を残し #{} との接続を解除", node.0, host.0);
    } else {
        let position = if input.eq_ignore_ascii_case("fix") {
            AttachmentPosition::Fixed
        } else {
            parse_position(input)?
        };
        let next = m
            .attachment_point(host, &position, q)
            .map_err(anyhow::Error::msg)?;
        ensure!(
            !m.nodes
                .iter()
                .any(|n| n.id != node && dist(n.coord, next) <= 1.),
            "移動先に別の節点があります"
        );
        if dist(next, q) > 1e-6 {
            d.ops.push(Box::new(SetNodeCoord { node, coord: next }))
        }
        d.text = format!(
            "節点 #{}　{}　移動 {:.1} mm",
            node.0,
            position_name(&position),
            dist(q, next)
        );
        d.lines.push(vec![q, next]);
        d.lines.push(vec![next]);
        items.insert(
            index,
            FrameConnection::Attachment {
                host,
                node,
                position,
                generated,
            },
        );
        d.ops.push(Box::new(SetFrameConnections(items)));
    }
    Ok(d)
}
pub fn is_brace_pair(model: &Model, pair: [ElemId; 2]) -> bool {
    pair.iter().all(|id| {
        model
            .element(*id)
            .is_some_and(|e| e.kind == ElementKind::Brace)
    })
}

pub fn pair_new_brace(
    model: &Model,
    draft: &mut Draft,
    first: ElemId,
    flags: [bool; 4],
) -> Result<()> {
    let mut trial = model.clone();
    for op in &draft.ops {
        let inverse = op.apply_candidate(&mut trial);
        if let Some(r) = inverse.rejection() {
            bail!("{r}")
        }
    }
    let members = [first, ElemId(model.elements.len() as u32)];
    register_x(trial, draft, members, flags)
}

pub(super) fn register_x(
    mut trial: Model,
    draft: &mut Draft,
    members: [ElemId; 2],
    flags: [bool; 4],
) -> Result<()> {
    let q = trial
        .member_intersection(members)
        .map_err(anyhow::Error::msg)?;
    trial.frame_connections.push(FrameConnection::Crossing {
        members,
        transfer: flags[0],
        buckling_restraint: flags[1],
    });
    trial
        .validate_frame_connections()
        .map_err(anyhow::Error::msg)?;
    draft
        .ops
        .push(Box::new(SetFrameConnections(trial.frame_connections)));
    draft.lines.push(vec![q]);
    draft.text.push_str(if flags[0] {
        "　X形・接続"
    } else {
        "　X形・非接続"
    });
    Ok(())
}
pub struct Repair {
    pub source: ElemId,
    pub node: NodeId,
    pub host: ElemId,
    pub old_mm: Coord,
    pub new_mm: Coord,
    pub ratio: f64,
    pub checked: bool,
}

pub fn candidates(s: &State, input: &str) -> Result<Vec<Repair>> {
    let [limit_mm] = numbers::<1>(input)?;
    ensure!(limit_mm > 0., "探索距離を正の数で入力してください");
    let p = &s.project;
    let m = p.model();
    let mut refs = vec![0usize; m.nodes.len()];
    m.clone().visit_node_ids(|id| {
        if let Some(n) = refs.get_mut(id.index()) {
            *n += 1
        }
    });
    let mut found = vec![];
    for &i in &s.selection {
        let Some(idx) = p.members[i].element else {
            continue;
        };
        let source = &m.elements[idx];
        if !matches!(source.kind, ElementKind::Beam | ElementKind::Brace) {
            continue;
        }
        for &node in &source.nodes {
            let n = &m.nodes[node.index()];
            if refs[node.index()] != 2
                || n.restraint != Dof6Mask::FREE
                || n.support_spring.is_some()
                || n.mass.is_some()
            {
                continue;
            }
            let mut options = vec![];
            for host in &m.elements {
                if host.kind != ElementKind::Beam
                    || host.nodes.len() != 2
                    || host.id == source.id
                    || host.nodes.iter().any(|id| source.nodes.contains(id))
                {
                    continue;
                }
                let [a, b] = [
                    m.nodes[host.nodes[0].index()].coord,
                    m.nodes[host.nodes[1].index()].coord,
                ];
                let v = sepika_app::geometry::vec3::sub(b, a);
                let offset = sepika_app::geometry::vec3::sub(n.coord, a);
                let dot = sepika_app::geometry::vec3::dot;
                let ratio = dot(offset, v) / dot(v, v);
                if !(0.0..1.0).contains(&ratio) {
                    continue;
                }
                let target = std::array::from_fn(|k| a[k] + ratio * v[k]);
                if dist(n.coord, target) > limit_mm
                    || m.interior_fraction(host.id, target).is_none()
                {
                    continue;
                }
                options.push(Repair {
                    source: source.id,
                    node,
                    host: host.id,
                    old_mm: n.coord,
                    new_mm: target,
                    ratio,
                    checked: false,
                });
            }
            if options.len() == 1
                && !m
                    .nodes
                    .iter()
                    .any(|other| other.id != node && dist(other.coord, options[0].new_mm) <= 1.)
            {
                found.push(options.pop().unwrap());
            }
        }
    }
    ensure!(
        !found.is_empty(),
        "一意に修正できる未接続端はありません。共有節点・ばね・支持・荷重・取付先の競合を除外しました"
    );
    Ok(found)
}

pub fn repair(model: &Model, rows: &[Repair]) -> Result<Draft> {
    let mut d = Draft::default();
    let mut links = model.frame_connections.clone();
    let chosen = rows.iter().filter(|r| r.checked).collect::<Vec<_>>();
    ensure!(!chosen.is_empty(), "修正する行を選択してください");
    for row in &chosen {
        ensure!(
            !chosen.iter().any(|other| other.source == row.host
                || (other.node != row.node && dist(other.new_mm, row.new_mm) <= 1.)),
            "移動先が競合しています。別の操作に分けてください"
        );
        if dist(row.old_mm, row.new_mm) > 1e-6 {
            d.ops.push(Box::new(SetNodeCoord {
                node: row.node,
                coord: row.new_mm,
            }));
        }
        links.push(FrameConnection::Attachment {
            host: row.host,
            node: row.node,
            position: AttachmentPosition::Ratio(row.ratio),
            generated: false,
        });
        d.lines.push(vec![row.old_mm, row.new_mm]);
        d.lines.push(vec![row.new_mm]);
        d.select.push(format!("#{}", row.source.0));
    }
    d.ops.push(Box::new(SetFrameConnections(links)));
    d.text = format!("未接続端 {} 件を接続", chosen.len());
    Ok(d)
}
