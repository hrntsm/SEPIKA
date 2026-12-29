use super::*;
use Property::*;
use attributes::Fields;

pub const SIDES: [&str; 4] = ["始端柱", "終端柱", "下梁", "上梁"];
pub const CUTS: [&str; 8] = [
    "左上から上",
    "右上から上",
    "左下から下",
    "右下から下",
    "左下から左",
    "左上から左",
    "右下から右",
    "右上から右",
];

fn pier_layer(model: &Model, w: &WallPlate) -> Result<(StoryId, String)> {
    let g = model.wall_diagram(w).map_err(anyhow::Error::msg)?;
    model
        .layers()
        .into_iter()
        .find(|l| {
            model.on_diaphragm_level(l.bottom, g.corners[0][2])
                && model.on_diaphragm_level(l.top, g.corners[2][2])
        })
        .map(|l| (l.top, l.name))
        .ok_or_else(|| anyhow!("階高に一致する壁を選択してください"))
}

fn weight_order(model: &Model, w: &WallPlate) -> Result<[usize; 4]> {
    if w.column_face_nodes(model).is_some() {
        return Ok(model
            .wall_diagram(w)
            .map_err(anyhow::Error::msg)?
            .boundary_indices);
    }
    ensure!(
        model
            .wall_plate_assignment_region(w.id)
            .is_some_and(|r| r.boundary.len() == 4),
        "四辺で囲まれた壁版を選択してください"
    );
    Ok([0, 1, 2, 3])
}

pub fn fields(model: &Model, w: &WallPlate, p: Property, index: usize) -> Result<Fields> {
    let mut f = Fields::default();
    if p == Weight {
        let order = weight_order(model, w)?;
        f.caption = if w.column_face_nodes(model).is_some() {
            SIDES.join(" → ")
        } else {
            model
                .wall_plate_assignment_region(w.id)
                .ok_or_else(|| anyhow!("壁版割当領域がありません"))?
                .boundary
                .iter()
                .map(|edge| match edge.support {
                    SupportMemberId::Primary(id) => format!("#{}", id.0),
                    SupportMemberId::Secondary(id) => format!("間柱 P{}", id.0),
                })
                .collect::<Vec<_>>()
                .join(" → ")
        };
        f.labels = ["未指定", "下梁全量", "上梁全量", "階高中央", "任意辺負担率"]
            .map(String::from)
            .to_vec();
        f.mode = match w.dl_support {
            Some(WallDlSupport::LowerBeam) => 1,
            Some(WallDlSupport::UpperBeam) => 2,
            Some(WallDlSupport::HeightMidpoint) => 3,
            None if w.self_weight_shares.is_empty() => 0,
            None => {
                if w.self_weight_shares.len() == 4 {
                    f.input = order
                        .map(|k| (w.self_weight_shares[k] * 100.).to_string())
                        .join(",");
                }
                4
            }
        };

        return Ok(f);
    }
    let [a, b] = w
        .column_face_nodes(model)
        .ok_or_else(|| anyhow!("四隅に節点のある壁を選択してください"))?;
    let empty = WallLayout::new(w.id);
    let layout = model.wall_layout(w.id).unwrap_or(&empty);
    f.caption = format!("始端 #{} → #{}　開口 {} か所", a.0, b.0, w.openings.len());
    match p {
        Strip => {
            f.labels = ["腰壁", "垂れ壁", "方立壁（全高）"]
                .map(String::from)
                .to_vec();
            f.caption
                .push_str(&format!("　直接配置 {} 枚", layout.rectangles_mm.len()));
        }
        Pier => {
            let (story, name) = pier_layer(model, w)?;
            f.caption = format!("{name}層全体　開口間の方立壁");
            f.labels = ["認識のみ", "単位面積剛性", "基準柱と倍率"]
                .map(String::from)
                .to_vec();
            match model.stress_cfg.irregularity.opening_piers.get(&story) {
                Some(WallStiffnessBasis::UnitArea { n_per_mm3 }) => {
                    f.mode = 1;
                    f.input = n_per_mm3.to_string();
                }
                Some(WallStiffnessBasis::Column { element, factor }) => {
                    f.mode = 2;
                    f.input = format!("{},{}", element.0, factor);
                }
                None => {}
            }
        }
        Slit => {
            f.labels = vec![
                format!("柱際 #{}", a.0),
                format!("柱際 #{}", b.0),
                "下梁際".into(),
                "上梁際".into(),
            ];
            f.checked[..2].copy_from_slice(&w.slit.column_face);
            f.checked[2..4].copy_from_slice(&w.slit.beam_face);
        }
        Opening | Cuts | Bars => {
            if p == Opening {
                f.labels.push("追加".into())
            } else {
                ensure!(!w.openings.is_empty(), "先に開口を入力してください")
            }
            for (i, o) in w.openings.iter().enumerate() {
                let attr = layout.openings.get(i).cloned().unwrap_or_default();
                let label = if attr.mark.is_empty() {
                    format!("開口 {}", i + 1)
                } else {
                    format!("{}・{}", attr.mark, i + 1)
                };
                f.labels.push(label);
                if f.labels.len() != index + 1 {
                    continue;
                }
                if p == Opening {
                    let [x, z] = o.offset.ok_or_else(|| anyhow!("開口位置が未設定です"))?;
                    let prefix = if attr.mark.is_empty() {
                        String::new()
                    } else {
                        format!("{} ", attr.mark)
                    };
                    f.input = format!("{prefix}{x},{z},{},{}", o.width, o.height);
                } else if p == Cuts {
                    f.checked = attr.cuts;
                } else if let Some(bars) = o.reinforcement.as_deref() {
                    f.input = bar_text(bars);
                }
            }
            f.mode = index;
        }
        WallLoads => {
            f.labels = ["梁芯間", "梁上端間"].map(String::from).to_vec();
            f.mode = usize::from(w.opening_height_uses_beam_tops);
            f.input = std::iter::once(w.opening_weight / 1000.)
                .chain(w.loads.iter().map(|l| l.value * 1000.))
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(" ");
            for load in &w.loads {
                f.caption.push_str(&format!(" ／ {}", load.kind));
            }
        }
        Alignment => {
            f.labels = ["芯合わせ", "偏心量", "＋側面合わせ", "－側面合わせ"]
                .map(String::from)
                .to_vec();
            f.mode = match layout.alignment {
                WallAlignment::Center => 0,
                WallAlignment::Offset(v) => {
                    f.input = v.to_string();
                    1
                }
                WallAlignment::Face { positive: true } => 2,
                WallAlignment::Face { positive: false } => 3,
            };
        }
        Rectangles => {
            f.input = layout
                .rectangles_mm
                .iter()
                .map(|[x, z, r, t]| format!("{x},{z},{},{}", r - x, t - z))
                .collect::<Vec<_>>()
                .join(" ");
        }
        _ => unreachable!(),
    }
    Ok(f)
}

fn bar_text(data: &OpeningReinforcement) -> String {
    let group = |items: &[Vec<OpeningBar>; 4]| {
        items
            .iter()
            .map(|bars| {
                if bars.is_empty() {
                    return "-".to_string();
                }
                bars.iter()
                    .map(|bar| format!("{}-{}-{}", bar.count, bar.size, bar.grade))
                    .collect::<Vec<_>>()
                    .join("+")
            })
            .collect::<Vec<_>>()
            .join("/")
    };
    format!(
        "{} {} {} {}",
        if data.double_layer {
            "複層"
        } else {
            "単層"
        },
        group(&data.edges),
        group(&data.diagonals),
        group(&data.corner_bars)
    )
}

fn bars(input: &str) -> Result<OpeningReinforcement> {
    let fields = input.split_whitespace().collect::<Vec<_>>();
    let [layer, e, d, c] = fields[..] else {
        bail!("単層または複層と、辺・斜め・隅の3組を入力してください")
    };
    ensure!(
        matches!(layer, "単層" | "複層" | "1" | "2"),
        "単層または複層を指定してください"
    );
    let group = |s: &str| -> Result<[Vec<OpeningBar>; 4]> {
        let mut groups = Vec::new();
        for entry in s.split('/') {
            let mut items = vec![];
            if entry != "-" {
                for bar in entry.split('+') {
                    let mut parts = bar.splitn(3, '-');
                    let count = parts.next().unwrap().parse()?;
                    let name = parts.next().unwrap_or_default();
                    let size = StandardRebar::ALL
                        .into_iter()
                        .find(|v| v.to_string().eq_ignore_ascii_case(name))
                        .ok_or_else(|| anyhow!("鉄筋径を確認してください"))?;
                    let bar = OpeningBar {
                        count,
                        size,
                        grade: parts.next().unwrap_or_default().to_ascii_uppercase(),
                    };
                    ensure!(
                        bar.tension_n().is_some(),
                        "鉄筋本数と材種を確認してください"
                    );
                    items.push(bar);
                }
            }
            groups.push(items);
        }
        if groups.len() == 1 {
            Ok(std::array::from_fn(|_| groups[0].clone()))
        } else {
            groups
                .try_into()
                .map_err(|_| anyhow!("共通値または4か所を入力してください"))
        }
    };
    Ok(OpeningReinforcement {
        double_layer: matches!(layer, "複層" | "2"),
        edges: group(e)?,
        diagonals: group(d)?,
        corner_bars: group(c)?,
    })
}

fn opening(
    model: &Model,
    w: &mut WallPlate,
    layout: &mut WallLayout,
    mode: usize,
    input: &str,
) -> Result<()> {
    ensure!(mode <= w.openings.len(), "開口がありません");
    layout
        .openings
        .resize(w.openings.len(), OpeningLayout::default());
    if input == "clear" {
        ensure!(mode > 0, "削除する開口を選択してください");
        w.openings.remove(mode - 1);
        layout.openings.remove(mode - 1);
        return Ok(());
    }
    let parts = input.split_whitespace().collect::<Vec<_>>();
    let (mark, raw) = match parts.as_slice() {
        [raw] => ("", *raw),
        [mark, raw] => (*mark, *raw),
        _ => bail!("開口符号と寸法を確認してください"),
    };
    let [x, z, width, height] = if !mark.is_empty() && raw.split(',').count() == 2 {
        let [x, z] = numbers(raw)?;
        let o = model
            .wall_layouts
            .iter()
            .find_map(|row| {
                let i = row.openings.iter().position(|a| a.mark == mark)?;
                model.wall_plate(row.id)?.openings.get(i)
            })
            .ok_or_else(|| anyhow!("開口符号 {mark} の初回は幅と高さも入力してください"))?;
        [x, z, o.width, o.height]
    } else {
        numbers(raw)?
    };
    let mut item = WallOpening {
        offset: Some([x, z]),
        width,
        height,
        reinforcement: None,
    };
    item.validate().map_err(anyhow::Error::msg)?;
    if mode == 0 {
        w.openings.push(item);
        layout.openings.push(OpeningLayout {
            mark: mark.into(),
            ..Default::default()
        });
    } else {
        item.reinforcement = w.openings[mode - 1].reinforcement.take();
        w.openings[mode - 1] = item;
        layout.openings[mode - 1].mark = mark.into();
    }
    Ok(())
}

pub fn edit(
    model: &Model,
    m: &Member,
    wall: &WallPlate,
    p: Property,
    mode: usize,
    flags: [bool; 8],
    input: &str,
) -> Result<Draft> {
    let mut w = wall.clone();
    let id = w.id;
    let before = model
        .wall_layout(id)
        .cloned()
        .unwrap_or_else(|| WallLayout::new(id));
    let mut layout = before.clone();
    let input = input.trim();
    match p {
        Pier => {
            let (story, name) = pier_layer(model, &w)?;
            let mut settings = model.stress_cfg.irregularity.clone();
            let description = match mode {
                0 => {
                    settings.opening_piers.remove(&story);
                    "認識のみ".to_owned()
                }
                1 => {
                    let [n_per_mm3] = numbers(input)?;
                    ensure!(n_per_mm3 > 0., "正の水平剛性を入力してください");
                    settings
                        .opening_piers
                        .insert(story, WallStiffnessBasis::UnitArea { n_per_mm3 });
                    format!("{n_per_mm3} N/mm³")
                }
                2 => {
                    let (id, v) = input
                        .split_once([',', '、'])
                        .ok_or_else(|| anyhow!("柱番号,倍率 を入力してください"))?;
                    let element = ElemId(id.trim().trim_start_matches('#').parse()?);
                    let [factor] = numbers(v)?;
                    ensure!(
                        factor >= 1.
                            && model
                                .element(element)
                                .and_then(|e| model.element_section(e))
                                .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Column)),
                        "基準柱と1以上の倍率を確認してください"
                    );
                    settings
                        .opening_piers
                        .insert(story, WallStiffnessBasis::Column { element, factor });
                    format!("柱 #{} × {factor}", element.0)
                }
                _ => bail!("層加算の方法を選択してください"),
            };
            let count = sepika_app::wall_input::check_pier_settings(model, story, &settings)
                .map_err(anyhow::Error::msg)?;
            ensure!(
                mode == 0 || count > 0,
                "この層に上下梁まで連続する開口間の方立壁がありません"
            );
            ensure!(
                settings != model.stress_cfg.irregularity,
                "変更はありません"
            );
            return Ok(Draft {
                ops: vec![Box::new(SetIrregularity(settings))],
                select: vec![m.key.clone()],
                text: format!(
                    "{name}層全体　方立壁 {count} 区間　{description}　偏心率・剛性率のみ"
                ),
                ..Default::default()
            });
        }
        Strip => {
            let g = model.wall_diagram(wall).map_err(anyhow::Error::msg)?;
            let h = g.height_mm;
            let rect = match mode {
                0 | 1 => {
                    let [x, width, height] = numbers(input)?;
                    ensure!(
                        height > 0. && height < h,
                        "高さは壁の全高未満の正値としてください"
                    );
                    if mode == 0 {
                        [x, 0., x + width, height]
                    } else {
                        [x, h - height, x + width, h]
                    }
                }
                2 => {
                    let [x, width] = numbers(input)?;
                    ensure!(
                        x > 0. && x + width < g.width_mm,
                        "方立壁は両側の柱から離してください"
                    );
                    [x, 0., x + width, h]
                }
                _ => bail!("壁の種類を選択してください"),
            };
            layout.rectangles_mm.push(rect);
        }
        Opening => opening(model, &mut w, &mut layout, mode, input)?,
        Slit => {
            w.slit = WallSlit {
                column_face: [flags[0], flags[1]],
                beam_face: [flags[2], flags[3]],
            };
            ensure!(
                !flags[..4].iter().all(|&v| v),
                "四辺の縁切りでは支持先がありません"
            );
        }
        Cuts => {
            ensure!(mode < w.openings.len(), "開口を選択してください");
            layout
                .openings
                .resize(w.openings.len(), OpeningLayout::default());
            layout.openings[mode].cuts = flags;
        }
        WallLoads => {
            let values = input
                .split_whitespace()
                .map(str::parse::<f64>)
                .collect::<Result<Vec<_>, _>>()?;
            ensure!(
                values.len() > w.loads.len()
                    && values.iter().all(|&v| v >= 0. && (v * 1000.).is_finite()),
                "開口部重量と既存の面荷重を非負で入力してください"
            );
            w.opening_height_uses_beam_tops = mode == 1;
            w.opening_weight = values[0] * 1000.;
            for (i, &v) in values[1..].iter().enumerate() {
                if i == w.loads.len() {
                    w.loads.push(AreaLoad {
                        kind: "仕上げ".into(),
                        value: 0.,
                    });
                }
                w.loads[i].value = v / 1000.;
            }
        }
        Weight => {
            w.self_weight_shares.clear();
            w.dl_support = match mode {
                0 => None,
                1 => Some(WallDlSupport::LowerBeam),
                2 => Some(WallDlSupport::UpperBeam),
                3 => Some(WallDlSupport::HeightMidpoint),
                4 => {
                    let order = weight_order(model, &w)?;
                    let shares = numbers::<4>(input)?;
                    ensure!(
                        shares.iter().all(|&v| v >= 0.)
                            && (shares.iter().sum::<f64>() - 100.).abs() < 1e-7,
                        "非負の負担率を合計100％で指定してください"
                    );
                    w.self_weight_shares = vec![0.; 4];
                    for (k, v) in order.into_iter().zip(shares) {
                        w.self_weight_shares[k] = v / 100.;
                    }
                    None
                }
                _ => bail!("支持先を選択してください"),
            };
        }
        Alignment => {
            layout.alignment = match mode {
                0 => WallAlignment::Center,
                1 => WallAlignment::Offset(numbers::<1>(input)?[0]),
                _ => WallAlignment::Face {
                    positive: mode == 2,
                },
            };
        }
        Bars => {
            let o = w
                .openings
                .get_mut(mode)
                .ok_or_else(|| anyhow!("開口を選択してください"))?;
            o.reinforcement = if input == "clear" {
                None
            } else {
                Some(Box::new(bars(input)?))
            };
        }
        Rectangles => {
            ensure!(!input.is_empty(), "雑壁の範囲を指定してください");
            layout.rectangles_mm.clear();
            if input != "clear" {
                for part in input.split_whitespace() {
                    let [x, z, width, height] = numbers(part)?;
                    layout.rectangles_mm.push([x, z, x + width, z + height]);
                }
            }
        }
        _ => unreachable!(),
    }
    ensure!(w != *wall || layout != before, "変更はありません");
    let mut candidate = model.clone();
    candidate.wall_plates[id.index()] = w.clone();
    candidate.put_wall_layout(layout.clone());
    candidate
        .validate_wall_plate_openings()
        .map_err(anyhow::Error::msg)?;
    if p == Weight && w.column_face_nodes(model).is_none() {
        let fields = fields(&candidate, &w, Weight, 0)?;
        if mode != 0 {
            sepika_app::wall_input::support_ratios(&candidate, &w).map_err(anyhow::Error::msg)?;
        }
        return Ok(Draft {
            lines: vec![
                w.boundary_coords(model)
                    .ok_or_else(|| anyhow!("支持境界が未設定です"))?,
            ],
            text: format!(
                "{}　{}　{}　{}",
                m.key, fields.labels[mode], fields.caption, fields.input
            ),
            select: vec![m.key.clone()],
            ops: vec![Box::new(SetWallInput { plate: w, layout })],
        });
    }
    let g = candidate.wall_diagram(&w).map_err(anyhow::Error::msg)?;
    ensure!(
        g.parts.iter().all(|part| part.connected.contains(&true)),
        "接続先のない壁が生じます。スリットと配置を確認してください"
    );
    let mut d = Draft {
        select: vec![m.key.clone()],
        ..Default::default()
    };
    for o in &w.openings {
        d.lines.push(g.rectangle(o.rect().unwrap()).to_vec());
    }
    if layout.rectangles_mm.is_empty() {
        d.lines.push(g.corners.to_vec());
    } else {
        for &r in &layout.rectangles_mm {
            d.lines.push(g.rectangle(r).to_vec());
        }
    }
    d.lines.extend(g.slits.iter().map(|s| s.to_vec()));
    let mut messages = vec![format!(
        "{}　{}　開口 {}　完全スリット {}　偏心 {:.1} mm",
        m.key,
        p.name(),
        w.openings.len(),
        g.slits.len(),
        g.offset_mm
    )];
    for part in &g.parts {
        messages.push(format!(
            "{}　軸基準 {:.3} m²　{}",
            part.name,
            part.area_mm2 / 1e6,
            connected(part.connected)
        ));
    }
    if p == WallLoads {
        messages.push(format!(
            "開口重量 {:.3} kN　仕上げ等 {:.3} kN/m²",
            w.opening_weight / 1000.,
            w.finish_intensity() * 1000.
        ));
    }
    {
        let support = sepika_app::wall_input::support_ratios(&candidate, &w);
        if p == Weight && mode != 0 {
            support.as_ref().map_err(|e| anyhow!("{e}"))?;
        }
        match support {
            Ok(ratios) => messages.push(ratio_text(&g, &ratios)),
            Err(e) => messages.push(format!("Error　{e}")),
        }
    }
    if let Err(e) = candidate.check_wall_layout_analysis() {
        messages.push(format!("Error　{e}"));
    }
    d.text = messages.join(" ／ ");
    d.ops.push(Box::new(SetWallInput { plate: w, layout }));
    Ok(d)
}

pub fn ratio_text(g: &WallDiagram, v: &[f64]) -> String {
    SIDES
        .iter()
        .zip(g.boundary_indices)
        .filter_map(|(name, i)| {
            v.get(i)
                .filter(|&&x| x > 0.)
                .map(|x| format!("{name} {:.1}％", x * 100.))
        })
        .collect::<Vec<_>>()
        .join("・")
}

pub fn connected(sides: [bool; 4]) -> String {
    SIDES
        .into_iter()
        .zip(sides)
        .filter_map(|(v, yes)| yes.then_some(v))
        .collect::<Vec<_>>()
        .join("・")
}
