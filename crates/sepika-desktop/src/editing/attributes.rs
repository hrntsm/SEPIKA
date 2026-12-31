use super::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Property {
    ShearArea,
    BraceJoint,
    Buckling,
    Support(usize),
    Zone,
    SlitFactors,
    FloorBars,
    Transfer,
    Opening,
    Slit,
    Cuts,
    Weight,
    WallLoads,
    Alignment,
    Bars,
    Rectangles,
    Strip,
    Pier,
    PostShare,
    PostEnd(usize),
}

impl Property {
    pub fn name(self) -> &'static str {
        match self {
            Self::ShearArea => "せん断有効断面積",
            Self::Support(0) => "i 端支点",
            Self::Support(_) => "j 端支点",
            Self::BraceJoint => "接合部",
            Self::Buckling => "座屈長さ",
            Self::Zone => "剛域",
            Self::SlitFactors => "壁倍率",
            Self::FloorBars => "床配筋",
            Self::Transfer => "伝達方向",
            Self::Opening => "壁開口",
            Self::Slit => "外周スリット",
            Self::Cuts => "開口際スリット",
            Self::Weight => "自重支持",
            Self::WallLoads => "開口重量・仕上げ",
            Self::Alignment => "壁位置",
            Self::Bars => "開口補強筋",
            Self::Rectangles => "矩形一覧",
            Self::Strip => "雑壁を追加",
            Self::Pier => "方立壁の層加算",
            Self::PostShare => "下端負担率",
            Self::PostEnd(0) => "下端接続",
            Self::PostEnd(_) => "上端接続",
        }
    }
    pub fn help(self) -> &'static str {
        match self {
            Self::ShearArea => {
                "中央断面を使う全ての部材・端部に反映します。弾性・増分・時刻歴解析で共用する方向を選び、正の面積（mm²）を入力。空欄でその方向のみ自動に戻します。"
            }
            Self::Strip => {
                "腰壁は下梁、垂れ壁は上梁からの高さ。始端からの距離,幅,高さ（mm）。全高の方立壁は距離,幅。初回は壁全面を指定部分に置換。修正・削除は矩形一覧で行います。"
            }
            Self::Pier => {
                "同じ層の自動認識した方立壁すべてに適用。単位面積当たりの水平剛性（N/mm³）または基準柱の部材番号,倍率（1以上）。偏心率・剛性率だけに加算します。"
            }
            Self::PostEnd(_) => {
                "チェックした局所成分は梁の節点に接続、外すと解放。x は鉛直上向き。鋼柱で個別に解放した場合は座屈長さを直接指定してください。"
            }
            Self::PostShare => {
                "間柱が受ける鉛直荷重の下端負担率（0～100％）。残りは上端へ渡します。空欄で未指定。"
            }
            Self::Buckling => {
                "強軸,弱軸 の順で座屈長さを mm で入力。例 -,3500。- は既定、空欄で両軸を既定に戻します。交差部の設定では自動短縮しません。"
            }
            Self::BraceJoint => {
                "断面標準は同じ断面を使う全材に反映。個別指定は空欄で標準に戻ります。力の伝達・座屈拘束は交差部で設定します。"
            }
            Self::Support(_) => {
                "接続する部材で共有する節点です。ばねは X,Y,Z,Rx,Ry,Rz の順で N/mm・N·mm/rad。空欄でばねを解除。"
            }
            Self::Zone => {
                "局所 y の i,j 端、局所 z の i,j 端の順で剛域長を mm で入力。自動の欄は auto。例 auto,150,0,auto。"
            }
            Self::SlitFactors => {
                "取付方向を選択し、EI,GA の順で正の倍率を入力。例 1.5,1.2。空欄で指定を解除。分割壁は取付区間のみ有効です。"
            }
            Self::FloorBars => "周辺固定を確認し、全箇所または位置ごとに配筋を選択します。",
            Self::Transfer => "床板の荷重伝達方向を選択してください。",
            Self::Opening => {
                "始端距離,下端高さ,幅,高さ mm。例 OP1 500,300,1600,1200。登録済みは OP1 500,300。個別は符号を省略。"
            }
            Self::Cuts => {
                "開口を選び、隅から次の開口または外周までの完全スリットを指定。左右は始端・終端側です。"
            }
            Self::WallLoads => {
                "開口評価の壁高さ基準を選択。開口全体の重量 kN に続けて仕上げ等の面荷重 kN/m² を空白区切りで入力。例 0.8 0.3。不要な既存項目は 0 を指定。"
            }
            Self::Weight => {
                "任意辺は表示した支持辺の順に％を入力。例 0,0,70,30。地震用の階配分は別設定です。"
            }
            Self::Alignment => {
                "始端から終端を見て左が＋側。偏心は mm。面合わせは始端柱の面に追従します。"
            }
            Self::Bars => {
                "単層 1 または複層 2 に続けて 辺 斜め 隅 の順に指定。例 1 2-D13-SD295 - 2-D13-SD295。4か所の個別指定は / で区切ります。"
            }
            Self::Rectangles => {
                "W 符号の壁に始端距離,下端高さ,幅,高さ mm を入力。複数は空白区切り。開口とは併用できません。"
            }
            Self::Slit => "完全スリットを設ける壁外周を選択。柱際は下端の節点番号で示します。",
        }
    }
    pub fn fields(self, s: &State, index: usize) -> Result<Fields> {
        let (model, m) = target(s)?;
        let mut f = Fields::default();
        match self {
            Self::ShearArea => {
                let section = s
                    .project
                    .section(m, 1)
                    .ok_or_else(|| anyhow!("断面を指定してください"))?;
                f.caption = format!("中央断面 {} [mm²]", section.display_name());
                for (i, (field, label)) in SHEAR_AREAS.into_iter().enumerate() {
                    let (area_mm2, basis) = field
                        .steel_shear_area_mm2(section)
                        .ok_or_else(|| anyhow!("この断面はせん断有効断面積の編集対象外です"))?;
                    let source = if basis == PropertyBasis::Supplied {
                        if index == i {
                            f.input = area_mm2.to_string();
                        }
                        "指定"
                    } else {
                        "自動"
                    };
                    f.labels.push(label.into());
                    f.caption
                        .push_str(&format!("\n{label}　{source} {area_mm2}"));
                }
                f.mode = index;
            }
            Self::PostEnd(k) => {
                let id = primary(model, m)?.id;
                let mask = model
                    .post_restraints(id)
                    .ok_or_else(|| anyhow!("柱として解析する間柱を選択してください"))?[k];
                f.labels = ["並進 x", "並進 y", "並進 z", "回転 x", "回転 y", "回転 z"]
                    .map(String::from)
                    .to_vec();
                f.checked[..6].copy_from_slice(&mask);
                f.caption = if mask == [true; 6] {
                    "剛接".into()
                } else {
                    format!(
                        "解放 {}",
                        f.labels
                            .iter()
                            .zip(mask)
                            .filter_map(|(n, on)| (!on).then_some(n.as_str()))
                            .collect::<Vec<_>>()
                            .join("・")
                    )
                };
            }
            Self::PostShare => {
                let post = post(model, m)?;
                let lower = post
                    .vertical_post_lower_end(model)
                    .ok_or_else(|| anyhow!("両端支持の鉛直間柱を選択してください"))?;
                f.caption = if let Some(shares) = post.gravity_end_shares {
                    f.input = (100. * shares[lower]).to_string();
                    format!(
                        "下端 {:.2}％　上端 {:.2}％",
                        100. * shares[lower],
                        100. * shares[1 - lower]
                    )
                } else {
                    "下端負担率 未指定".into()
                };
            }
            Self::Buckling => {
                let elem = primary(model, m)?;
                let attr = model.steel_design_attrs.iter().find(|a| a.elem == elem.id);
                let lengths = [
                    attr.and_then(|a| a.lk_y_direct),
                    attr.and_then(|a| a.lk_z_direct),
                ];
                f.input = lengths
                    .map(|l| l.map_or_else(|| "-".to_owned(), |v| v.to_string()))
                    .join(",");
                let default = if m.kind == "柱" {
                    "接続架構から算定".to_owned()
                } else {
                    format!("節点間 {:.1} mm", dist(m.reference[0], m.reference[1]))
                };
                f.caption = format!("{}　既定 {}　強軸,弱軸　{}", m.key, default, f.input);
            }
            Self::BraceJoint => {
                let (id, section) = brace_section(m)?;
                let standard = model.splice_specification(section);
                f.labels = ["断面標準", "i 端", "j 端"].map(String::from).to_vec();
                if model.frame_connections.iter().any(|c| matches!(c,FrameConnection::Crossing{members,..} if members.contains(&id) && connections::is_brace_pair(model,*members))){
                    f.labels.push("交差部".into());
                }
                ensure!(index < f.labels.len(), "X形を選択してください");
                f.mode = index;
                f.input = if index == 0 {
                    standard.unwrap_or_default().to_string()
                } else {
                    model
                        .brace_joints
                        .iter()
                        .find(|row| row.elem == id)
                        .and_then(|row| row.overrides[index - 1].clone())
                        .unwrap_or_default()
                };
                f.caption = format!(
                    "{}　断面標準　{}",
                    s.project.mark(m),
                    standard.unwrap_or("未指定")
                );
            }
            Self::Support(side) => {
                let node = &model.nodes[end_node(model, m, side)?.index()];
                f.labels = ["X", "Y", "Z", "Rx", "Ry", "Rz"].map(String::from).to_vec();
                f.checked = std::array::from_fn(|j| node.restraint.0 & (1 << j) != 0);
                f.input = node.support_spring.map_or_else(String::new, values);
                f.caption = format!("節点 #{}　選択した方向を固定", node.id.0);
            }
            Self::SlitFactors => {
                let id = primary(model, m)?.id;
                let spans = s
                    .project
                    .topology
                    .segments
                    .get(&id)
                    .map(Vec::as_slice)
                    .unwrap_or_default();
                f.labels = ["y", "z"]
                    .into_iter()
                    .enumerate()
                    .map(|(k, axis)| {
                        if spans.iter().any(|v| v.wall_planes[k]) {
                            format!("局所 {axis}・取付")
                        } else {
                            format!("局所 {axis}")
                        }
                    })
                    .collect();
                let ranges = spans
                    .iter()
                    .filter(|v| v.wall_planes[index])
                    .map(|v| {
                        let [a, b] = v.range_mm;
                        format!("{a:.1}～{b:.1}")
                    })
                    .collect::<Vec<_>>();
                f.mode = index;
                f.input = model.slit_factors(id)[index]
                    .map(values)
                    .unwrap_or_default();
                f.caption = format!(
                    "部材 #{}　EI・GA倍率　{}",
                    id.0,
                    model.stress_cfg.rc_frame_stiffness.slit.label()
                );
                if !ranges.is_empty() {
                    f.caption
                        .push_str(&format!("　取付区間 i 端から {} mm", ranges.join("、")));
                }
            }
            Self::Zone => {
                let z = primary(model, m)?.rigid_zone;
                let [a, b] = z.local_z_mm.unwrap_or([z.length_i, z.length_j]);
                let [y, other] = z.sources();
                f.input = [z.length_i, z.length_j, a, b]
                    .into_iter()
                    .zip([y, other].into_iter().flatten())
                    .map(|(v, src)| {
                        if src == ZoneSource::Manual {
                            v.to_string()
                        } else {
                            "auto".into()
                        }
                    })
                    .collect::<Vec<_>>()
                    .join(",");
                let source = |v| match v {
                    ZoneSource::Auto => "自動",
                    ZoneSource::RequiresManual => "要入力",
                    ZoneSource::Manual => "指定",
                };
                f.caption = format!(
                    "i / j　y {} / {}　z {} / {}",
                    source(y[0]),
                    source(y[1]),
                    source(other[0]),
                    source(other[1])
                );
                f.labels = vec!["長さ指定".into(), "両端自動".into()];
            }
            Self::FloorBars => {
                let id = m.slab.ok_or_else(|| anyhow!("床板を選択してください"))?;
                if let Some(layout) = model.slabs[id.index()].plate.fixed_reinforcement {
                    f.checked[0] = true;
                    f.slab_span = layout.span_basis;
                    f.slab_bars = layout.bars.map(Some);
                }
                f.mode = 6;
                f.caption = format!(
                    "長期曲げの略算。上端は短手、下端は長手が外側です。{}",
                    sepika_app::check_view::slab_bar_axes(model, &model.slabs[id.index()])
                );
            }
            Self::Transfer => {
                let id = m.slab.ok_or_else(|| anyhow!("床板を選択してください"))?;
                let dir = model.slabs[id.index()].plate.one_way;
                f.labels = ["二方向", "X", "Y", "短辺"].map(String::from).to_vec();
                f.mode = DIRECTIONS.iter().position(|d| *d == dir).unwrap();
                f.caption = format!("現在　{}", f.labels[f.mode]);
            }
            property => return super::wall::fields(model, wall(model, m)?, property, index),
        }
        Ok(f)
    }
}

fn values<const N: usize>(v: [f64; N]) -> String {
    v.map(|x| x.to_string()).join(",")
}
const SHEAR_AREAS: [(SectionField, &str); 2] = [
    (SectionField::AsZ, "Asz（Qy）"),
    (SectionField::AsY, "Asy（Qz）"),
];
const DIRECTIONS: [Option<OneWayDir>; 4] = [
    None,
    Some(OneWayDir::X),
    Some(OneWayDir::Y),
    Some(OneWayDir::Short),
];

#[derive(Default)]
pub struct Fields {
    pub slab_span: SlabSpanBasis,
    pub slab_bars: [Option<SlabBars>; 6],
    pub checked: [bool; 8],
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
fn post<'a>(model: &'a Model, m: &Member) -> Result<&'a SecondaryMember> {
    let Some(SupportMemberId::Secondary(id)) = m.support else {
        bail!("二次部材の間柱を選択してください")
    };
    model
        .secondary_member(id)
        .filter(|p| p.kind == SecondaryMemberKind::Post)
        .ok_or_else(|| anyhow!("間柱がありません"))
}
fn wall<'a>(model: &'a Model, m: &Member) -> Result<&'a WallPlate> {
    m.wall
        .and_then(|id| model.wall_plate(id))
        .ok_or_else(|| anyhow!("壁版を選択してください"))
}

fn brace_section(m: &Member) -> Result<(ElemId, SectionId)> {
    ensure!(m.kind == "ブレース", "ブレースを選択してください");
    Ok((
        ElemId(m.element.unwrap() as u32),
        m.sections[1].ok_or_else(|| anyhow!("断面を指定してください"))?,
    ))
}

pub fn edit_floor_bars(s: &State, fields: &Fields) -> Result<Draft> {
    let (model, m) = target(s)?;
    let id = m.slab.ok_or_else(|| anyhow!("床板を選択してください"))?;
    let slab = &model.slabs[id.index()];
    let layout = if fields.checked[0] {
        ensure!(
            slab.plate.one_way.is_none(),
            "伝達方向を二方向に設定してください"
        );
        ensure!(
            fields.slab_bars.iter().all(Option::is_some),
            "6か所すべての配筋を選択してください"
        );
        Some(FixedSlabReinforcement {
            span_basis: fields.slab_span,
            bars: fields.slab_bars.map(Option::unwrap),
        })
    } else {
        None
    };
    ensure!(
        layout != slab.plate.fixed_reinforcement,
        "周辺固定の指定またはスパン・配筋の変更が必要です"
    );
    let detail = layout.map_or_else(
        || "指定解除".into(),
        |l| {
            format!(
                "周辺固定　{}　{}",
                l.span_basis.label(),
                l.bars.map(|b| b.to_string()).join(" / ")
            )
        },
    );
    Ok(Draft {
        select: vec![m.key.clone()],
        lines: vec![m.reference.clone()],
        ops: vec![Box::new(SetFixedSlabReinforcement { id, layout })],
        text: format!("{}　床配筋　{detail}", m.key),
    })
}

pub fn edit(
    s: &State,
    property: Property,
    mode: usize,
    flags: [bool; 8],
    input: &str,
) -> Result<Draft> {
    let (model, m) = target(s)?;
    let mut d = Draft {
        select: vec![m.key.clone()],
        lines: vec![m.reference.clone()],
        ..Default::default()
    };
    let detail = match property {
        Property::ShearArea => {
            let section = s
                .project
                .section(m, 1)
                .ok_or_else(|| anyhow!("断面を指定してください"))?;
            let id = section.id;
            let &(field, label) = SHEAR_AREAS
                .get(mode)
                .ok_or_else(|| anyhow!("方向を選択してください"))?;
            let (area_mm2, basis) = field
                .steel_shear_area_mm2(section)
                .ok_or_else(|| anyhow!("この断面はせん断有効断面積の編集対象外です"))?;
            let source = if input.trim().is_empty() {
                if basis == PropertyBasis::Shape {
                    let (asy, asz) = section
                        .shape
                        .as_ref()
                        .and_then(|s| s.steel_shear_areas_mm2())
                        .ok_or_else(|| anyhow!("この断面は自動算定できません"))?;
                    ensure!(area_mm2 != [asz, asy][mode], "変更はありません");
                }
                d.ops.push(Box::new(ResetSectionShearArea { id, field }));
                "自動"
            } else {
                let value: f64 = input
                    .trim()
                    .parse()
                    .map_err(|_| anyhow!("面積を数値で入力してください"))?;
                ensure!(
                    value.is_finite() && value > 0.,
                    "面積は正の有限値で入力してください"
                );
                ensure!(
                    basis != PropertyBasis::Supplied || area_mm2 != value,
                    "変更はありません"
                );
                d.ops.push(Box::new(SetSectionField { id, field, value }));
                "指定"
            };
            let preview = d.preview(&s.project)?;
            let (after_mm2, _) = preview
                .section(id)
                .and_then(|section| field.steel_shear_area_mm2(section))
                .ok_or_else(|| anyhow!("変更後のせん断有効断面積を確認できません"))?;
            d.lines.clear();
            d.mark_section_targets(&s.project, id, None)?;
            format!(
                "{}　{label}　{area_mm2} → {source} {after_mm2} mm²　共有 {} 件",
                section.display_name(),
                d.lines.len()
            )
        }
        Property::PostEnd(k) => {
            let id = primary(model, m)?.id;
            let mut links = model.frame_connections.clone();
            let ends = links
                .iter_mut()
                .find_map(|c| match c {
                    FrameConnection::Post { member, restrained } if *member == id => {
                        Some(restrained)
                    }
                    _ => None,
                })
                .ok_or_else(|| anyhow!("間柱の接続先を確認してください"))?;
            ensure!(ends[k] != flags[..6], "変更はありません");
            ends[k].copy_from_slice(&flags[..6]);
            let description = ["x", "y", "z", "θx", "θy", "θz"]
                .into_iter()
                .zip(ends[k])
                .filter_map(|(label, on)| on.then_some(label))
                .collect::<Vec<_>>()
                .join("・");
            d.ops.push(Box::new(SetFrameConnections(links)));
            d.preview(&s.project)?;
            format!("接続 {description}")
        }
        Property::PostShare => {
            let post = post(model, m)?;
            let cmd = if input.trim().is_empty() {
                SetPostGravityEndShares {
                    member: post.id,
                    shares: None,
                }
            } else {
                let [v] = numbers(input)?;
                ensure!((0.0..=100.0).contains(&v), "下端負担率は0～100％です");
                SetPostGravityEndShares::from_lower_share(model, post, v / 100.)
                    .ok_or_else(|| anyhow!("鉛直間柱を指定してください"))?
            };
            ensure!(post.gravity_end_shares != cmd.shares, "変更はありません");
            d.ops.push(Box::new(cmd));
            if input.trim().is_empty() {
                "未指定".into()
            } else {
                format!("下端 {input}％")
            }
        }
        Property::Buckling => {
            let elem = primary(model, m)?.id;
            ensure!(
                matches!(m.kind, "ブレース" | "柱"),
                "鋼柱か鋼ブレースを選択してください"
            );
            let old = model.steel_design_attrs.iter().find(|a| a.elem == elem);
            let mut attr = old.cloned().unwrap_or(SteelDesignAttr {
                elem,
                lb_direct: None,
                lateral_brace_count: None,
                lk_y_direct: None,
                lk_z_direct: None,
                shear_areas_mm2: [None; 2],
                column_lateral_buckling_end_supports: None,
            });
            let parse = |raw: &str| -> Result<Option<f64>> {
                if raw.trim() == "-" {
                    return Ok(None);
                }
                let value = raw
                    .trim()
                    .parse::<f64>()
                    .map_err(|_| anyhow!("座屈長さは正の数値か - を入力してください"))?;
                ensure!(
                    value.is_finite() && value > 0.,
                    "座屈長さは有限な正値にしてください"
                );
                Ok(Some(value))
            };
            let raw = if input.trim().is_empty() {
                "-,-"
            } else {
                input.trim()
            };
            let (y, z) = raw
                .split_once([',', '、'])
                .ok_or_else(|| anyhow!("強軸,弱軸 の順で入力してください"))?;
            attr.lk_y_direct = parse(y)?;
            attr.lk_z_direct = parse(z)?;
            ensure!(
                old != Some(&attr) && (old.is_some() || !attr.is_empty()),
                "変更はありません"
            );
            if attr.is_empty() {
                d.ops.push(Box::new(RemoveSteelDesignAttr { elem }));
            } else {
                d.ops.push(Box::new(SetSteelDesignAttr { attr }));
            }
            format!("強軸,弱軸　{raw} mm")
        }
        Property::BraceJoint => {
            let (elem, section) = brace_section(m)?;
            let fields = property.fields(s, mode)?;
            let spec = input.trim();
            ensure!(fields.input != spec, "変更はありません");
            if mode == 0 {
                let mut rows = model.section_splices.clone();
                rows.retain(|r| r.section != section);
                if !spec.is_empty() {
                    rows.push(SectionSplice {
                        section,
                        specification: spec.into(),
                    });
                }
                d.ops.push(Box::new(SetSectionSplices(rows)));
            } else {
                let mut rows = model.brace_joints.clone();
                let mut overrides = rows
                    .iter()
                    .find(|r| r.elem == elem)
                    .map(|r| r.overrides.clone())
                    .unwrap_or_default();
                rows.retain(|r| r.elem != elem);
                overrides[mode - 1] = (!spec.is_empty()).then(|| spec.to_owned());
                if overrides.iter().any(Option::is_some) {
                    rows.push(BraceJoints { elem, overrides });
                }
                d.ops.push(Box::new(SetBraceJoints(rows)));
            }
            format!(
                "{}　{}",
                fields.labels[mode],
                if spec.is_empty() {
                    "指定解除"
                } else {
                    spec
                }
            )
        }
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
        Property::SlitFactors => {
            let el = primary(model, m)?;
            ensure!(
                el.kind == ElementKind::Beam && mode < 2,
                "柱・大梁と方向を選択してください"
            );
            let mut planes = model.slit_factors(el.id);
            let pair = if input.trim().is_empty() {
                None
            } else {
                let v = numbers::<2>(input)?;
                ensure!(
                    v.iter().all(|x| x.is_finite() && *x > 0.),
                    "EI・GA倍率は正の有限値で指定してください"
                );
                Some(v)
            };
            ensure!(planes[mode] != pair, "変更はありません");
            planes[mode] = pair;
            d.ops.push(Box::new(SetSlitFactors {
                elem: el.id,
                planes,
            }));
            format!(
                "局所{}　{}",
                ["y", "z"][mode],
                if pair.is_some() {
                    input
                } else {
                    "指定解除"
                }
            )
        }
        Property::Zone => {
            let el = primary(model, m)?;
            ensure!(el.kind == ElementKind::Beam, "柱・大梁を選択してください");
            let mut zone = el.rigid_zone;
            let text = if mode == 1 {
                zone.set_sources([[ZoneSource::Auto; 2]; 2]);
                zone.length_i = 0.;
                zone.length_j = 0.;
                zone.local_z_mm = None;
                "両端自動".into()
            } else {
                let parts: Vec<_> = input
                    .split([',', '、', ' '])
                    .filter(|v| !v.is_empty())
                    .collect();
                ensure!(
                    parts.len() == 4,
                    "y の i,j、z の i,j に auto または mm 値を入力してください"
                );
                let mut v = [0.; 4];
                let mut sources = [[ZoneSource::Auto; 2]; 2];
                for (k, part) in parts.into_iter().enumerate() {
                    if !part.eq_ignore_ascii_case("auto") && part != "自動" {
                        v[k] = numbers::<1>(part)?[0];
                        sources[k / 2][k % 2] = ZoneSource::Manual;
                    }
                }
                let [i, j, a, b] = v;
                let len = dist(m.actual[0], m.actual[1]);
                ensure!(
                    v.iter().all(|x| *x >= 0.) && i + j < len && a + b < len,
                    "各方向で剛域長を非負、両端の合計を材長未満としてください"
                );
                zone.set_sources(sources);
                zone.length_i = i;
                zone.length_j = j;
                zone.local_z_mm = Some([a, b]);
                format!("y・z 指定　{input} mm")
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
        property => {
            return super::wall::edit(model, m, wall(model, m)?, property, mode, flags, input);
        }
    };
    ensure!(!d.ops.is_empty(), "変更はありません");
    d.text = format!("{}　{}　{detail}", m.key, property.name());
    Ok(d)
}
