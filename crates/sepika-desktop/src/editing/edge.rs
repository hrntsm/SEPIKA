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
    let ids: Vec<_> = if let Some(row) = form.row {
        rows[row].supports().collect()
    } else {
        beams(s)?
    };
    if form.input == "clear" {
        let i = form
            .row
            .ok_or_else(|| anyhow!("解除する張出し床板を選択してください"))?;
        rows.remove(i);
        return Ok(Draft {
            ops: vec![Box::new(SetEdgeSlabs(rows))],
            text: format!("CS{} を解除します", i + 1),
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
        form.row.is_none() || corner == (ids.len() == 2),
        "支持梁を変更する場合はいったん解除してください"
    );
    let mut changed = vec![];
    for &beam in ids.iter().take(if corner { 1 } else { ids.len() }) {
        let plan = if corner {
            let (x, y) = geometry
                .split_once(',')
                .ok_or_else(|| anyhow!("出隅の支持長は 3000,2000 の形式です"))?;
            EdgePlan::Corner {
                other: ids[1],
                sides_mm: [x.parse()?, y.parse()?],
            }
        } else {
            let profile_mm = if geometry.contains(':') {
                geometry
                    .split(',')
                    .map(|pair| -> Result<_> {
                        let (x, d) = pair
                            .split_once(':')
                            .ok_or_else(|| anyhow!("i端からの距離:出をカンマで区切ります"))?;
                        Ok([x.parse()?, d.parse()?])
                    })
                    .collect::<Result<_>>()?
            } else {
                let d = geometry.parse::<f64>()?;
                vec![
                    [0., d],
                    [model.member_length(&model.elements[beam.index()]), d],
                ]
            };
            EdgePlan::Strip {
                profile_mm,
                left: form.left,
                balcony: form.mode == 1,
            }
        };
        let slab = EdgeSlab {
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
        if let Some(index) = form.row {
            ensure!(rows[index] != slab, "変更がありません");
            rows[index] = slab;
            changed.push(index);
        } else {
            changed.push(rows.len());
            rows.push(slab);
        }
    }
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
        d.select.push(format!("CS{}", i + 1));
        messages.push(format!("CS{} {}", i + 1, r.name()));
        for support in &shape.supports {
            let [a, b] = support.range_mm;
            messages.push(format!("#{}　{a:.1}～{b:.1} mm", support.beam.0));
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
