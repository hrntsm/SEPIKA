use super::*;

fn length(text: &str) -> Result<RunLength> {
    match text {
        "-" => Ok(RunLength::Unset),
        "全長" | "full" => Ok(RunLength::Full),
        _ => {
            let mm = text
                .parse::<f64>()
                .map_err(|_| anyhow!("全長または正の長さを mm で入力してください"))?;
            ensure!(
                mm.is_finite() && mm > 0.,
                "軸圧縮座屈長さは正の有限値を指定してください"
            );
            Ok(RunLength::DirectMm(mm))
        }
    }
}
fn lengths(input: &str) -> Result<[RunLength; 2]> {
    let parts = input
        .split([',', '、', ' '])
        .filter(|s| !s.is_empty())
        .collect::<Vec<_>>();
    match parts[..] {
        [] => Ok([RunLength::Unset; 2]),
        [strong, weak] => Ok([length(strong)?, length(weak)?]),
        _ => bail!("強軸,弱軸 の順に入力してください。例 full,4000"),
    }
}
fn label(v: Option<f64>) -> String {
    v.map_or_else(|| "全長".into(), |mm| format!("{mm} mm"))
}

pub fn details(s: &State) -> Vec<String> {
    let m = s.project.model();
    let Ok(ids) = transform::members(s) else {
        return vec![];
    };
    let mut all = std::collections::BTreeSet::new();
    let mut rows = vec![];
    for id in ids {
        if let Some(run) = m.girder_run(id) {
            if !all.contains(&id) {
                rows.push(format!(
                    "一本材　{} 本　全長 {:.1} mm",
                    run.members.len(),
                    run.length_mm(m)
                ));
                rows.push(format!(
                    "採用　強軸 {} ／ 弱軸 {}",
                    label(run.buckling_mm[0]),
                    label(run.buckling_mm[1])
                ));
            }
            all.extend(run.members.iter().copied());
        } else {
            all.insert(id);
        }
    }
    for id in all {
        let attr = m.steel_design_attrs.iter().find(|a| a.elem == id);
        let v = |x: Option<f64>| x.map_or_else(|| "未指定".into(), |mm| format!("{mm} mm"));
        rows.push(format!(
            "#{}　強軸 {} ／ 弱軸 {}",
            id.0,
            v(attr.and_then(|a| a.lk_y_direct)),
            v(attr.and_then(|a| a.lk_z_direct))
        ));
    }
    rows
}

pub fn preview(s: &State, separate: bool, input: &str) -> Result<Draft> {
    let m = s.project.model();
    let selection = transform::members(s)?;
    let first = *selection
        .first()
        .ok_or_else(|| anyhow!("大梁を選択してください"))?;
    let mut d = Draft::default();
    let ids = if separate {
        let run = m
            .girder_run(first)
            .ok_or_else(|| anyhow!("分離する一本材を選んでください"))?;
        ensure!(
            selection.iter().all(|id| run.members.contains(id)),
            "一本材を一組だけ選択してください"
        );
        d.ops.push(Box::new(EditGirderRun::Separate(first)));
        d.text = format!(
            "{} 本に分離し、各材の座屈長さ指定と端部断面に戻します",
            run.members.len()
        );
        run.members.clone()
    } else {
        let members = selection.into_iter().collect::<Vec<_>>();
        d.ops.push(Box::new(EditGirderRun::Join {
            members: members.clone(),
            lengths: lengths(input)?,
        }));
        members
    };
    let after = d.preview(&s.project)?;
    if let Some(run) = after.girder_run(first) {
        let [y, z] = run.buckling_mm;
        d.text = format!(
            "一本材　全長 {:.1} mm　強軸 {} ／ 弱軸 {}　解析 {} 本のまま",
            run.length_mm(&after),
            label(y),
            label(z),
            ids.len()
        );
    }
    for id in ids {
        let e = &m.elements[id.index()];
        d.lines.push(
            m.primary_frame_axis_end_positions(e)
                .map_err(anyhow::Error::msg)?
                .ok_or_else(|| anyhow!("実材軸がありません"))?
                .to_vec(),
        );
        d.select.push(format!("#{}", id.0));
    }
    Ok(d)
}
