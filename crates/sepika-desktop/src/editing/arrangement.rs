//! 通り芯と階を指定する範囲配置の入力、プレビュー。
use super::*;
#[cfg(test)]
use sepika_app::geometry::space_grid;

pub fn extend(p: &Project, input: &str, keep_existing: bool) -> Result<Draft> {
    let fields = input.split('/').map(str::trim).collect::<Vec<_>>();
    let [origin, x, y, levels, marks] = fields[..] else {
        bail!("原点X,Y / Xスパン / Yスパン / 下階,上階 / 柱符号,大梁符号 を指定してください")
    };
    let spans = |s: &str| -> Result<Vec<f64>> {
        s.split([',', '、'])
            .map(|v| {
                v.trim()
                    .parse()
                    .map_err(|_| anyhow!("スパンは mm で指定してください"))
            })
            .collect()
    };
    let pair = |s: &str| -> Result<[String; 2]> {
        s.split([',', '、'])
            .map(|v| v.trim().to_string())
            .collect::<Vec<_>>()
            .try_into()
            .map_err(|_| anyhow!("{} は2項目をカンマで区切ってください", s))
    };
    let m = p.model();
    let [lo, hi] = pair(levels)?;
    let floor = |name: String| -> Result<StoryId> {
        let mut matched = m.stories.iter().filter(|s| s.name == name);
        let result = matched
            .next()
            .ok_or_else(|| anyhow!("階名 {} がありません", name))?;
        ensure!(matched.next().is_none(), "階名 {} が重複しています", name);
        Ok(result.id)
    };
    let levels = [floor(lo)?, floor(hi)?];
    let x_spans_mm = spans(x)?;
    let y_spans_mm = spans(y)?;
    let marks = pair(marks)?;
    let label = format!("柱 {}・大梁 {}", marks[0], marks[1]);
    let (cmd, expected) = EditFrameMembers::extension(
        m,
        numbers(origin)?,
        x_spans_mm,
        y_spans_mm,
        levels,
        marks,
        keep_existing,
    )
    .map_err(anyhow::Error::msg)?;
    let mut draft = preview(p, cmd)?;
    draft.text = format!(
        "架構追加　{label}　{}　既存除外 {} 本",
        draft.text,
        expected - draft.lines.len()
    );
    Ok(draft)
}

fn preview(p: &Project, cmd: EditFrameMembers) -> Result<Draft> {
    let mut draft = Draft::default();
    draft.ops.push(Box::new(cmd));
    let after = draft.preview(p)?;
    let m = p.model();
    for e in &after.elements[m.elements.len()..] {
        draft.lines.push(
            e.nodes
                .iter()
                .map(|id| after.nodes[id.index()].coord)
                .collect(),
        );
        draft.select.push(format!("#{}", e.id.0));
    }
    draft.text = format!(
        "{} 本　新規節点 {} 点　新規支点なし",
        draft.lines.len(),
        after.nodes.len() - m.nodes.len()
    );
    Ok(draft)
}

pub fn direction(tool: Tool, mode: usize) -> Option<PlacementDirection> {
    use PlacementDirection::*;
    match (tool, mode) {
        (Tool::Column, 1) => Some(Columns),
        (Tool::Girder, 2) => Some(X),
        (Tool::Girder, 3) => Some(Y),
        (Tool::Girder, 4) => Some(Both),
        _ => None,
    }
}
pub fn range(
    s: &State,
    tool: Tool,
    mode: usize,
    corners_mm: [Coord; 2],
    section: Option<SectionId>,
) -> Result<Draft> {
    let direction = direction(tool, mode).ok_or_else(|| anyhow!("範囲配置を選択してください"))?;
    let mut draft = preview(
        &s.project,
        EditFrameMembers::Place {
            corners_mm,
            direction,
            section,
        },
    )?;
    draft.text = format!("{}　{}", tool.name(), draft.text);
    Ok(draft)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 既存の架構を保持して一スパンを追加し通り芯も元に戻す() {
        let mut p = frame("5000/3000/3200", 0).unwrap();
        let input = "5000,0 / 4000 / 3000 / 1F,2F / C1,G1";
        assert!(extend(&p, input, false).is_err());
        let d = extend(&p, input, true).unwrap();
        assert_eq!(d.lines.len(), 8);
        assert!(d.text.contains("既存除外 4 本"));
        assert_eq!(p.model().nodes.len(), 8);
        p.commit(d.ops, "架構追加").unwrap();
        let m = p.model();
        assert_eq!(m.nodes.len(), 12);
        assert_eq!(m.elements.len(), 20);
        assert_eq!(space_grid(m).x_lines[2].coord, 9000.);
        assert!(m.nodes[8..].iter().all(|n| n.restraint == Dof6Mask::FREE));
        assert!(extend(&p, "5000,0 / 2000 / 3000 / 1F,2F / C1,G1", true).is_err());
        assert!(extend(&p, "9000,0 / 2000 / 3000 / 1F,2F / C9,G1", true).is_err());
        p.history(false).unwrap();
        assert_eq!(space_grid(p.model()).x_lines.len(), 2);
        assert_eq!(p.model().nodes.len(), 8);
        p.history(true).unwrap();
        assert_eq!(p.model().elements.len(), 20);
    }
    #[test]
    fn 空の建物を保存して開き格子からの範囲配置を取り消せる() {
        let mut s = State::default();
        let mut p = frame("5000/3000/3200", 3).unwrap();
        let path = std::env::temp_dir().join(format!("sepika-empty-{}.ovika", std::process::id()));
        p.save(path.clone()).unwrap();
        s.load(Project::open(path.clone()).unwrap());
        std::fs::remove_file(path).unwrap();
        let m = s.project.model();
        assert!(m.nodes.is_empty() && m.elements.is_empty());
        assert!(
            m.axes
                .iter()
                .flat_map(|g| &g.axes)
                .all(|a| a.nodes.is_empty())
        );
        assert_eq!(space_grid(m).points().count(), 8);
        use crate::{
            scene::{Key, Sheet},
            state::Rect,
        };
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 1000.,
            h: 700.,
        };
        for view in [View::Plan, View::Elevation] {
            let sheet = Sheet::new(&s, Key::new(&s, view, rect, 0), 0);
            assert_eq!(sheet.sites.len(), 4, "{view:?}");
            assert!(sheet.notes.iter().any(|n| n.axis));
        }
        let draft = range(
            &s,
            Tool::Column,
            1,
            [[0., 0., 3200.], [5000., 3000., 3200.]],
            Some(SectionId(1)),
        )
        .unwrap();
        s.project.commit(draft.ops, "範囲").unwrap();
        let m = s.project.model();
        assert_eq!(m.elements.len(), 4);
        assert_eq!(m.nodes.len(), 8);
        assert!(m.nodes.iter().all(|n| n.restraint == Dof6Mask::FREE));
        assert!(
            m.axes
                .iter()
                .flat_map(|g| &g.axes)
                .all(|a| a.nodes.len() == 4)
        );
        s.project.history(false).unwrap();
        assert!(s.project.model().nodes.is_empty());
    }
    #[test]
    fn 逆順の対角点から二階分の柱と直交二方向の梁を独立配置し一括で戻す() {
        let mut s = State::default();
        s.load(frame("4000,5000/3000/3200,3000", 2).unwrap());
        let ends = [[9000., 3000., 6200.], [0., 0., 3200.]];
        let columns = range(&s, Tool::Column, 1, ends, Some(SectionId(1))).unwrap();
        assert_eq!(columns.lines.len(), 12);
        assert!(s.project.model().elements.is_empty());
        s.project.commit(columns.ops, "柱").unwrap();
        let beams = range(&s, Tool::Girder, 4, ends, Some(SectionId(0))).unwrap();
        assert_eq!(beams.lines.len(), 14);
        s.project.commit(beams.ops, "大梁").unwrap();
        assert_eq!(s.project.model().nodes.len(), 18);
        assert_eq!(s.project.model().elements.len(), 26);
        assert!(range(&s, Tool::Girder, 2, ends, None).is_err());
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().elements.len(), 12);
        s.project.history(true).unwrap();
        assert_eq!(s.project.model().elements.len(), 26);
    }
    #[test]
    fn 格子点外と下階のない柱を一括配置しない() {
        let mut s = State::default();
        s.load(frame("5000/3000/3200", 2).unwrap());
        assert!(
            range(
                &s,
                Tool::Girder,
                2,
                [[1., 0., 0.], [5000., 3000., 0.]],
                None
            )
            .is_err()
        );
        assert!(
            range(
                &s,
                Tool::Column,
                1,
                [[0., 0., 0.], [5000., 3000., 3200.]],
                None
            )
            .is_err()
        );
        assert!(s.project.model().elements.is_empty());
    }
}
