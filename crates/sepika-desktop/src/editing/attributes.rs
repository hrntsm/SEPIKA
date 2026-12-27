use super::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Property {
    Support(usize),
    Zone,
    Transfer,
    Opening,
    Slit,
}

impl Property {
    pub fn name(self) -> &'static str {
        match self {
            Self::Support(0) => "i 端支点",
            Self::Support(_) => "j 端支点",
            Self::Zone => "剛域",
            Self::Transfer => "伝達方向",
            Self::Opening => "壁開口",
            Self::Slit => "スリット",
        }
    }
    pub fn help(self) -> &'static str {
        match self {
            Self::Support(_) => {
                "接続する部材で共有する節点です。ばねは X,Y,Z,Rx,Ry,Rz の順で N/mm・N·mm/rad。空欄でばねを解除。"
            }
            Self::Zone => {
                "局所 y の i,j 端、局所 z の i,j 端の順で剛域長を mm で入力。自動に戻すと両端を再算定します。"
            }
            Self::Transfer => "床板の荷重伝達方向を選択してください。",
            Self::Opening => {
                "壁始端からの距離, 下端からの高さ, 幅, 高さ（mm）。既存の補強筋は保持します。"
            }
            Self::Slit => "完全スリットを設ける壁外周を選択。柱際は下端の節点番号で示します。",
        }
    }
    pub fn fields(self, s: &State, index: usize) -> Result<Fields> {
        let (model, m) = target(s)?;
        let mut f = Fields::default();
        match self {
            Self::Support(side) => {
                let node = &model.nodes[end_node(model, m, side)?.index()];
                f.labels = ["X", "Y", "Z", "Rx", "Ry", "Rz"].map(String::from).to_vec();
                f.checked = std::array::from_fn(|j| node.restraint.0 & (1 << j) != 0);
                f.input = node.support_spring.map_or_else(String::new, values);
                f.caption = format!("節点 #{}　選択した方向を固定", node.id.0);
            }
            Self::Zone => {
                let z = primary(model, m)?.rigid_zone;
                let [a, b] = z.local_z_mm.unwrap_or([z.length_i, z.length_j]);
                f.input = values([z.length_i, z.length_j, a, b]);
                let source = |v| match v {
                    ZoneSource::Auto => "自動",
                    ZoneSource::RequiresManual => "要入力",
                    ZoneSource::Manual => "指定",
                };
                f.caption = format!(
                    "現在　i 端 {} ／ j 端 {}",
                    source(z.source_i),
                    source(z.source_j)
                );
                f.labels = vec!["長さ指定".into(), "両端自動".into()];
            }
            Self::Transfer => {
                let id = m.slab.ok_or_else(|| anyhow!("床板を選択してください"))?;
                let dir = model.slabs[id.index()].plate.one_way;
                f.labels = ["二方向", "X", "Y", "短辺"].map(String::from).to_vec();
                f.mode = DIRECTIONS.iter().position(|d| *d == dir).unwrap();
                f.caption = format!("現在　{}", f.labels[f.mode]);
            }
            Self::Slit | Self::Opening => {
                let wall = wall(model, m)?;
                let [a, b] = wall
                    .column_face_nodes(model)
                    .ok_or_else(|| anyhow!("四隅に節点のある壁を選択してください"))?;
                if self == Self::Slit {
                    f.labels = vec![
                        format!("柱際 #{}", a.0),
                        format!("柱際 #{}", b.0),
                        "下梁際".into(),
                        "上梁際".into(),
                    ];
                    f.checked[..2].copy_from_slice(&wall.slit.column_face);
                    f.checked[2..4].copy_from_slice(&wall.slit.beam_face);
                    f.caption = "外周の縁切り".into();
                } else {
                    f.caption = format!(
                        "始端 #{} → #{}　既存 {} か所",
                        a.0,
                        b.0,
                        wall.openings.len()
                    );
                    f.labels.push("追加".into());
                    for (i, o) in wall.openings.iter().enumerate() {
                        f.labels.push(format!("開口 {}", i + 1));
                        if index == i + 1 {
                            let [x, z] = o.offset.ok_or_else(|| anyhow!("開口位置が未入力です"))?;
                            f.input = values([x, z, o.width, o.height]);
                        }
                    }
                    f.mode = index;
                }
            }
        }
        Ok(f)
    }
}

fn values<const N: usize>(v: [f64; N]) -> String {
    v.map(|x| x.to_string()).join(",")
}
const DIRECTIONS: [Option<OneWayDir>; 4] = [
    None,
    Some(OneWayDir::X),
    Some(OneWayDir::Y),
    Some(OneWayDir::Short),
];

#[derive(Default)]
pub struct Fields {
    pub checked: [bool; 6],
    pub labels: Vec<String>,
    pub input: String,
    pub mode: usize,
    pub caption: String,
}

fn target(s: &State) -> Result<(&Model, &Member)> {
    ensure!(s.selection.len() == 1, "対象を一件選択してください");
    Ok((s.project.model(), &s.project.members[s.selected.unwrap()]))
}
fn primary<'a>(model: &'a Model, m: &Member) -> Result<&'a ElementData> {
    m.element
        .and_then(|i| model.elements.get(i))
        .filter(|e| e.nodes.len() == 2)
        .ok_or_else(|| anyhow!("主架構の線材を選択してください"))
}
fn end_node(model: &Model, m: &Member, side: usize) -> Result<NodeId> {
    Ok(primary(model, m)?.nodes[side])
}
fn wall<'a>(model: &'a Model, m: &Member) -> Result<&'a WallPlate> {
    m.wall
        .and_then(|id| model.wall_plate(id))
        .ok_or_else(|| anyhow!("壁版を選択してください"))
}

pub fn outline(model: &Model, wall: &WallPlate, o: &WallOpening) -> Option<Vec<Coord>> {
    let [i, j] = wall.column_face_nodes(model)?;
    let a = model.node(i)?.coord;
    let b = model.node(j)?.coord;
    let span = (a[0] - b[0]).hypot(a[1] - b[1]);
    if span <= 0. || (a[2] - b[2]).abs() > 1e-6 {
        return None;
    }
    let pt = |u: f64, v: f64| {
        [
            a[0] + (b[0] - a[0]) * u / span,
            a[1] + (b[1] - a[1]) * u / span,
            a[2] + v,
        ]
    };
    let [x, z] = o.offset?;
    Some(vec![
        pt(x, z),
        pt(x + o.width, z),
        pt(x + o.width, z + o.height),
        pt(x, z + o.height),
    ])
}

pub fn edit(
    s: &State,
    property: Property,
    mode: usize,
    flags: [bool; 6],
    input: &str,
) -> Result<Draft> {
    let (model, m) = target(s)?;
    let mut d = Draft {
        select: vec![m.key.clone()],
        lines: vec![m.reference.clone()],
        ..Default::default()
    };
    let detail = match property {
        Property::Support(side) => {
            let n = &model.nodes[end_node(model, m, side)?.index()];
            let node = n.id;
            let mut restraint = Dof6Mask::FREE;
            for (fixed, dof) in
                flags
                    .into_iter()
                    .zip([Dof::Ux, Dof::Uy, Dof::Uz, Dof::Rx, Dof::Ry, Dof::Rz])
            {
                restraint.set(dof, fixed)
            }
            let spring = if input.trim().is_empty() {
                None
            } else {
                let v = numbers::<6>(input)?;
                ensure!(
                    v.iter().all(|k| *k >= 0.),
                    "ばね剛性は非負で指定してください"
                );
                ensure!(
                    v.iter().zip(flags).all(|(&k, f)| !f || k == 0.),
                    "固定方向のばねは 0 を指定してください"
                );
                Some(v)
            };
            if n.restraint != restraint {
                d.ops.push(Box::new(SetNodeRestraint { node, restraint }))
            }
            if n.support_spring != spring {
                d.ops.push(Box::new(SetNodeSupportSpring { node, spring }))
            }
            d.lines = vec![vec![n.coord]];
            let fixed = flags.map(|f| if f { "固" } else { "自" }).join("");
            format!(
                "節点 #{}　{fixed}　ばね {}",
                node.0,
                if spring.is_some() { input } else { "なし" }
            )
        }
        Property::Zone => {
            let el = primary(model, m)?;
            ensure!(el.kind == ElementKind::Beam, "柱・大梁を選択してください");
            let mut zone = el.rigid_zone;
            let text = if mode == 1 {
                zone.source_i = ZoneSource::Auto;
                zone.source_j = ZoneSource::Auto;
                zone.length_i = 0.;
                zone.length_j = 0.;
                zone.local_z_mm = None;
                "両端自動".into()
            } else {
                let v = numbers::<4>(input)?;
                let [i, j, a, b] = v;
                let len = dist(m.actual[0], m.actual[1]);
                ensure!(
                    v.iter().all(|x| *x >= 0.) && i + j < len && a + b < len,
                    "各方向で剛域長を非負、両端の合計を材長未満としてください"
                );
                zone.source_i = ZoneSource::Manual;
                zone.source_j = ZoneSource::Manual;
                zone.length_i = i;
                zone.length_j = j;
                zone.local_z_mm = Some([a, b]);
                format!("両端指定　{input} mm")
            };
            d.ops
                .push(Box::new(SetMemberRigidZone { elem: el.id, zone }));
            text
        }
        Property::Transfer => {
            let id = m.slab.ok_or_else(|| anyhow!("床板を選択してください"))?;
            d.ops.push(Box::new(SetSlabOneWay {
                id,
                one_way: DIRECTIONS[mode],
            }));
            ["二方向", "X", "Y", "短辺"][mode].into()
        }
        Property::Opening | Property::Slit => {
            let w = wall(model, m)?;
            let mut attr = SetWallPlateAttrs {
                id: w.id,
                opening_height_uses_beam_tops: w.opening_height_uses_beam_tops,
                dl_support: w.dl_support,
                self_weight_shares: w.self_weight_shares.clone(),
                opening_weight: w.opening_weight,
                openings: w.openings.clone(),
                loads: w.loads.clone(),
                slit: w.slit,
            };
            let text = if property == Property::Slit {
                attr.slit = WallSlit {
                    column_face: [flags[0], flags[1]],
                    beam_face: [flags[2], flags[3]],
                };
                format!("外周 {} 辺", flags[..4].iter().filter(|x| **x).count())
            } else {
                let [x, z, width, height] = numbers::<4>(input)?;
                let mut o = WallOpening {
                    offset: Some([x, z]),
                    width,
                    height,
                    reinforcement: None,
                };
                if mode > 0 {
                    o.reinforcement = attr.openings[mode - 1].reinforcement.clone()
                }
                o.validate().map_err(anyhow::Error::msg)?;
                let vertices = outline(model, w, &o)
                    .ok_or_else(|| anyhow!("壁下端が水平な四辺形を選択してください"))?;
                let [a, b] = w.column_face_nodes(model).unwrap();
                let start = model.node(a).unwrap().coord;
                let span = dist(start, model.node(b).unwrap().coord);
                let top = m
                    .reference
                    .iter()
                    .map(|p| p[2])
                    .fold(f64::NEG_INFINITY, f64::max);
                ensure!(
                    m.reference.iter().all(|p| (p[2] - start[2]).abs() < 1e-6
                        || ((p[2] - top).abs() < 1e-6
                            && [a, b].iter().any(|id| {
                                let q = model.node(*id).unwrap().coord;
                                (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-6
                            }))),
                    "矩形壁を選択してください"
                );
                ensure!(
                    x >= 0. && z >= 0. && x + width <= span && z + height <= top - start[2],
                    "開口が壁の外に出ています"
                );
                for (i, other) in attr.openings.iter().enumerate() {
                    if mode == i + 1 {
                        continue;
                    }
                    let [u, v] = other
                        .offset
                        .ok_or_else(|| anyhow!("既存開口の位置を確認してください"))?;
                    ensure!(
                        x + width <= u
                            || u + other.width <= x
                            || z + height <= v
                            || v + other.height <= z,
                        "開口 {} と重複します",
                        i + 1
                    );
                }
                d.lines = vec![vertices];
                if mode == 0 {
                    attr.openings.push(o)
                } else {
                    attr.openings[mode - 1] = o
                }
                format!("{}　{input} mm", if mode == 0 { "追加" } else { "変更" })
            };
            d.ops.push(Box::new(attr));
            text
        }
    };
    ensure!(!d.ops.is_empty(), "変更はありません");
    d.text = format!("{}　{}　{detail}", m.key, property.name());
    Ok(d)
}
