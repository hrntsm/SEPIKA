use super::*;

#[derive(Default)]
pub struct Form {
    pub row: Option<usize>,
    pub mode: usize,
    pub continuity: usize,
    pub replace: bool,
    pub left: bool,
    pub section: Option<SectionId>,
    pub input: String,
    pub whole: bool,
}

fn beams(s: &State) -> Result<Vec<ElemId>> {
    ensure!(!s.selection.is_empty(), "支持大梁を選択してください");
    s.selection
        .iter()
        .map(|&i| {
            if let Some(SupportMemberId::Primary(id)) = s.project.members[i].support
                && s.project.model().is_girder(id)
            {
                return Ok(id);
            }
            bail!("支持大梁だけを選択してください")
        })
        .collect()
}

pub fn fields(s: &State, row: Option<usize>) -> Result<Form> {
    let model = s.project.model();
    let selected = s.selected.and_then(|i| s.project.members[i].edge);
    ensure!(
        row.is_some() || selected.is_none() || s.selection.len() == 1,
        "編集する張出し床板を1枚選択してください"
    );
    let row = row.or(selected);
    if let Some(index) = row {
        let r = model
            .edge_slabs
            .get(index)
            .ok_or_else(|| anyhow!("張出し床板がありません"))?;
        let (mode, left, plan) = match &r.plan {
            EdgePlan::Strip {
                profile_mm,
                left,
                balcony,
            } => (
                usize::from(*balcony),
                *left,
                profile_mm
                    .iter()
                    .map(|[x, d]| format!("{x}:{d}"))
                    .collect::<Vec<_>>()
                    .join(","),
            ),
            EdgePlan::Corner {
                sides_mm: [a, b], ..
            } => (2, false, format!("{a},{b}")),
        };
        let tip = match r.tip {
            EdgeTip::LineNPerMm(w) => w.to_string(),
            EdgeTip::Upstand {
                width_mm,
                height_mm,
            } => format!("{width_mm}x{height_mm}"),
        };
        return Ok(Form {
            row,
            mode,
            left,
            replace: r.replace_perimeter,
            section: Some(r.section),
            continuity: match r.continuity {
                EdgeContinuity::Auto => 0,
                EdgeContinuity::Confirmed => 1,
                EdgeContinuity::Disconnected => 2,
            },
            whole: false,
            input: format!(
                "{plan} {} {} {} {tip}",
                r.finish_n_mm2 * 1000.,
                r.frame_n_mm2 * 1000.,
                r.seismic_n_mm2 * 1000.
            ),
        });
    }
    beams(s)?;
    Ok(Form {
        section: model
            .sections
            .iter()
            .find(|sec| sec.slab_section_selectable())
            .map(|sec| sec.id),
        ..Default::default()
    })
}

pub fn edit(s: &State, form: &Form) -> Result<Draft> {
    let model = s.project.model();
    let mut rows = model.edge_slabs.clone();
    let mut targets = vec![];
    let ids: Vec<_> = if let Some(row) = form.row {
        let first = rows
            .get(row)
            .ok_or_else(|| anyhow!("編集対象を選択し直してください"))?;
        let group = first.group;
        if form.whole {
            ensure!(
                group.is_some() && form.mode == 1,
                "同時に配置したバルコニーを選択してください"
            );
            targets = rows
                .iter()
                .enumerate()
                .filter_map(|(i, r)| (r.group == group).then_some(i))
                .collect();
            targets.iter().map(|&i| rows[i].beam).collect()
        } else {
            targets.push(row);
            first.supports().collect()
        }
    } else {
        beams(s)?
    };
    if form.input == "clear" {
        let i = form
            .row
            .ok_or_else(|| anyhow!("解除する張出し床板を選択してください"))?;
        for &idx in targets.iter().rev() {
            rows.remove(idx);
        }
        return Ok(Draft {
            ops: vec![Box::new(SetEdgeSlabs(rows))],
            text: format!("CS{} を含む {} 枚を解除します", i + 1, targets.len()),
            ..Default::default()
        });
    }
    let section = form
        .section
        .ok_or_else(|| anyhow!("床板の断面を指定してください"))?;
    let parts: Vec<_> = form.input.split_whitespace().collect();
    let [geometry, finish, frame, seismic, tip] = parts[..] else {
        bail!("形状、仕上げ、大梁用積載、地震用積載、先端の5項目を入力してください")
    };
    let tip = if let Some((w, h)) = tip.split_once(['x', '×']) {
        EdgeTip::Upstand {
            width_mm: w.parse()?,
            height_mm: h.parse()?,
        }
    } else {
        EdgeTip::LineNPerMm(tip.parse()?)
    };
    let continuity = match form.continuity {
        0 => EdgeContinuity::Auto,
        1 => EdgeContinuity::Confirmed,
        _ => EdgeContinuity::Disconnected,
    };
    let corner = form.mode == 2;
    ensure!(
        !corner || ids.len() == 2,
        "出隅は直交する大梁を2本選択してください"
    );
    ensure!(
        form.row.is_none() || form.whole || corner == (ids.len() == 2),
        "支持梁を変更する場合はいったん解除してください"
    );
    let group = if form.mode == 1 && ids.len() > 1 {
        Some(
            rows.iter()
                .filter_map(|r| r.group)
                .max()
                .unwrap_or(0)
                .checked_add(1)
                .ok_or_else(|| anyhow!("バルコニーのグループ数が上限です"))?,
        )
    } else {
        None
    };
    let keep = form.whole && form.row.is_some() && geometry == "*";
    let continuous = if form.whole && !keep {
        ensure!(
            form.mode == 1,
            "一続きの支持区間はバルコニーを指定してください"
        );
        let length_mm = ids
            .iter()
            .map(|id| model.member_length(&model.elements[id.index()]))
            .sum();
        Some(
            SetEdgeSlabs::split_edge_profile(
                model,
                &ids,
                &profile(geometry, length_mm)?,
                form.left,
            )
            .map_err(anyhow::Error::msg)?,
        )
    } else {
        None
    };
    let mut changed = vec![];
    for (k, &beam) in ids
        .iter()
        .take(if corner { 1 } else { ids.len() })
        .enumerate()
    {
        let index = targets.get(k).copied();
        let plan = if keep {
            rows[targets[k]].plan.clone()
        } else if let Some(spans) = &continuous {
            spans
                .iter()
                .find(|(id, _)| *id == beam)
                .ok_or_else(|| anyhow!("支持区間がありません"))?
                .1
                .clone()
        } else if corner {
            let (x, y) = geometry
                .split_once(',')
                .ok_or_else(|| anyhow!("出隅の支持長は 3000,2000 の形式です"))?;
            EdgePlan::Corner {
                other: ids[1],
                sides_mm: [x.parse()?, y.parse()?],
            }
        } else {
            let profile_mm = profile(geometry, model.member_length(&model.elements[beam.index()]))?;
            EdgePlan::Strip {
                profile_mm,
                left: form.left,
                balcony: form.mode == 1,
            }
        };
        let slab = EdgeSlab {
            group: if form.mode == 1 {
                index.map_or(group, |i| rows[i].group)
            } else {
                None
            },
            beam,
            section,
            plan,
            continuity,
            tip,
            replace_perimeter: form.replace,
            finish_n_mm2: finish.parse::<f64>()? / 1000.,
            frame_n_mm2: frame.parse::<f64>()? / 1000.,
            seismic_n_mm2: seismic.parse::<f64>()? / 1000.,
        };
        if let Some(index) = index {
            rows[index] = slab;
            changed.push(index);
        } else {
            changed.push(rows.len());
            rows.push(slab);
        }
    }
    ensure!(rows != model.edge_slabs, "変更がありません");
    let mut candidate = model.clone();
    candidate.edge_slabs = rows;
    let shapes = candidate.resolve_edge_slabs().map_err(anyhow::Error::msg)?;
    let mut d = Draft::default();
    let mut messages = vec![];
    for i in changed {
        let shape = &shapes[i];
        let r = &candidate.edge_slabs[i];
        let mut outline = shape.outline.clone();
        outline.push(outline[0]);
        d.lines.push(outline);
        d.lines.push(shape.free_tip.clone());
        d.select.push(format!("CS{}", i + 1));
        messages.push(format!("CS{} {}", i + 1, r.name()));
        for support in &shape.supports {
            let [a, b] = support.range_mm;
            messages.push(format!("#{}　{a:.1}～{b:.1} mm", support.beam.0));
            let mut cursor = a.min(b);
            for [lo, hi] in &support.gaps_mm {
                if *lo > cursor {
                    messages.push(format!("内側連続 {cursor:.1}～{lo:.1} mm"))
                }
                cursor = *hi;
            }
            if cursor < a.max(b) {
                messages.push(format!("内側連続 {cursor:.1}～{:.1} mm", a.max(b)))
            }
            for [x, y] in &support.replaced_mm {
                messages.push(format!("外周スラブ置換 {x:.1}～{y:.1} mm"));
            }
            messages.extend(support.warnings().map(|w| format!("Warn　{w}")));
        }
    }
    d.text = messages.join(" ／ ");
    d.ops.push(Box::new(SetEdgeSlabs(candidate.edge_slabs)));
    Ok(d)
}

fn profile(geometry: &str, length_mm: f64) -> Result<Vec<[f64; 2]>> {
    if !geometry.contains(':') {
        let d = geometry.parse()?;
        return Ok(vec![[0., d], [length_mm, d]]);
    }
    geometry
        .split(',')
        .map(|pair| {
            let (x, d) = pair
                .split_once(':')
                .ok_or_else(|| anyhow!("i端からの距離:出をカンマで区切ります"))?;
            Ok([x.parse()?, d.parse()?])
        })
        .collect()
}

pub fn vertices(s: &State, row: Option<usize>, input: &str) -> Result<(ElemId, Vec<[f64; 2]>)> {
    let m = s.project.model();
    let beam = if let Some(i) = row {
        m.edge_slabs
            .get(i)
            .ok_or_else(|| anyhow!("床板を選択し直してください"))?
            .beam
    } else {
        let ids = beams(s)?;
        ensure!(ids.len() == 1, "支持梁を1本選択してください");
        ids[0]
    };
    let points = match input.split_whitespace().next() {
        None => vec![],
        Some(geometry) => profile(geometry, m.member_length(&m.elements[beam.index()]))?,
    };
    Ok((beam, points))
}

pub fn change_vertex(
    s: &State,
    row: Option<usize>,
    input: &str,
    left: bool,
    index: usize,
    point: Option<Coord>,
) -> Result<String> {
    let (id, mut points) = vertices(s, row, input)?;
    ensure!(index <= points.len(), "自由辺の頂点を選び直してください");
    if let Some(p) = point {
        let (a, b) = s
            .project
            .model()
            .support_member_axis(SupportMemberId::Primary(id))
            .ok_or_else(|| anyhow!("支持梁を特定できません"))?;
        let len = dist(a, b);
        let (dx, dy) = ((b[0] - a[0]) / len, (b[1] - a[1]) / len);
        let (u, v) = (p[0] - a[0], p[1] - a[1]);
        let x = u * dx + v * dy;
        let d = (dx * v - dy * u) * if left { 1. } else { -1. };
        ensure!(
            (-1e-6..=len + 1e-6).contains(&x) && d >= -1e-6,
            "選んだ張出し側・支持梁の範囲内で指定してください"
        );
        let next = [x.clamp(0., len), d.max(0.)];
        if index == points.len() {
            points.push(next)
        } else {
            points[index] = next
        }
        points.sort_by(|a, b| a[0].total_cmp(&b[0]));
        ensure!(
            points.windows(2).all(|p| p[0] != p[1]),
            "同じ頂点があります"
        );
    } else {
        ensure!(
            index < points.len() && points.len() > 2,
            "自由辺は2点以上必要です"
        );
        points.remove(index);
    }
    let geometry = points
        .iter()
        .map(|[x, d]| format!("{x}:{d}"))
        .collect::<Vec<_>>()
        .join(",");
    let rest = input
        .split_whitespace()
        .skip(1)
        .collect::<Vec<_>>()
        .join(" ");
    Ok(format!("{geometry} {rest}"))
}
