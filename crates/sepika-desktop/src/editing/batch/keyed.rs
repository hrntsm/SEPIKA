use super::*;

const HEADER: [&str; 5] = ["階", "符号", "断面位置", "部材番号", "割当断面"];
const POSITIONS: [&str; 3] = ["中央", "i端", "j端"];

fn key<'a>(m: &'a Model, stories: &[Option<StoryId>], id: ElemId) -> (&'a str, &'a str) {
    let member = &m.elements[id.index()];
    let story = m
        .input_member_story(member, stories)
        .and_then(|i| m.stories.get(i.index()))
        .map_or("", |v| v.name.as_str());
    let mark = m
        .element_section(member)
        .map_or("", |sec| sec.name.as_str());
    (story, mark)
}

impl Sheet {
    fn check_list(&self, s: &State) -> Result<()> {
        ensure!(self.page == Page::Sections, "断面割当表で実行してください");
        ensure!(
            self.revision == revision(s),
            "モデルが変更されました。表を開き直してください"
        );
        ensure!(!self.rows.is_empty(), "表示行がありません");
        Ok(())
    }

    pub fn keyed_tsv(&self, s: &State) -> Result<String> {
        self.check_list(s)?;
        let rect = self.grid.rect();
        let count = (rect.r1 - rect.r0 + 1).saturating_mul(rect.c1 - rect.c0 + 1);
        ensure!(
            count < grid::MAX_PASTE_CELLS / HEADER.len(),
            "見出しを含めて10万セルを超えています。選択範囲を絞ってください"
        );
        let m = s.project.model();
        let stories = m.node_stories();
        let mut out = HEADER.join("\t");
        for r in rect.r0..=rect.r1 {
            let Row::Member(id) = self.rows[r] else {
                bail!("部材を選択してください")
            };
            let (floor, mark) = key(m, &stories, id);
            ensure!(
                ![floor, mark].iter().any(|v| v.contains(['\t', '\r', '\n'])),
                "階名・符号にタブまたは改行を含む行はコピーできません"
            );
            for (col, position) in POSITIONS.iter().enumerate().take(rect.c1 + 1).skip(rect.c0) {
                out.push_str(&format!(
                    "\n{floor}\t{mark}\t{}\t#{}\t{}",
                    position,
                    id.0,
                    self.value(&s.project, r, col)
                ));
            }
        }
        Ok(out)
    }

    pub fn import_list(&mut self, s: &State, text: &str) -> Result<Draft> {
        self.changes.clear();
        self.check_list(s)?;
        let block = grid::parse_tsv(text);
        ensure!(
            block.first().is_some_and(|row| row == &HEADER),
            "見出しを含めて一覧コピーした5列を指定してください"
        );
        ensure!(
            block.len() <= grid::MAX_PASTE_CELLS / HEADER.len(),
            "10万セルを超えています"
        );
        let m = s.project.model();
        let stories = m.node_stories();
        let visible: BTreeMap<_, _> = self
            .rows
            .iter()
            .enumerate()
            .filter_map(|(r, row)| match row {
                Row::Member(id) => Some((*id, r)),
                _ => None,
            })
            .collect();
        let mut index = BTreeMap::new();
        // 絞り込みで同符号の部材が隠れても、番号なしの行を一意とみなさない。
        for e in &m.elements {
            if e.kind == ElementKind::Beam && e.nodes.len() == 2 {
                index
                    .entry(key(m, &stories, e.id))
                    .and_modify(|id| *id = None)
                    .or_insert(Some(e.id));
            }
        }
        let mut cells = BTreeMap::new();
        let mut changes = BTreeMap::<_, Vec<_>>::new();
        for (i, row) in block.iter().enumerate().skip(1) {
            let line = i + 1;
            let [floor, mark, pos, number, value] = row.as_slice() else {
                bail!("一覧 {line} 行　5列で指定してください")
            };
            let v = value.trim();
            if v.is_empty() {
                continue;
            }
            let col = POSITIONS
                .iter()
                .position(|&p| p == pos)
                .ok_or_else(|| anyhow!("一覧 {line} 行　断面位置は中央・i端・j端です"))?;
            let expected = (floor.as_str(), mark.as_str());
            let id = if number.is_empty() {
                ensure!(
                    !floor.is_empty() && !mark.is_empty(),
                    "一覧 {line} 行　階または符号が空のときは部材番号が必要です"
                );
                match index.get(&expected) {
                    Some(Some(id)) => *id,
                    Some(None) => bail!(
                        "一覧 {line} 行　{floor} {mark} は複数あります。部材番号を指定してください"
                    ),
                    None => bail!("一覧 {line} 行　該当する階・符号がありません"),
                }
            } else {
                let id = ElemId(
                    number
                        .strip_prefix('#')
                        .unwrap_or(number)
                        .parse()
                        .map_err(|_| anyhow!("一覧 {line} 行　部材番号を確認してください"))?,
                );
                ensure!(
                    m.element(id).is_some() && key(m, &stories, id) == expected,
                    "一覧 {line} 行　部材番号と階・符号が一致しません"
                );
                id
            };
            let r = *visible
                .get(&id)
                .ok_or_else(|| anyhow!("一覧 {line} 行　部材 #{} は表示対象外です", id.0))?;
            if let Some(old) = cells.insert((r, col), line) {
                bail!(
                    "一覧 {old} 行と {line} 行　部材 #{} の {pos} を重複指定しています",
                    id.0
                );
            }
            let sid = section(m, id, &stories, v).map_err(|e| anyhow!("一覧 {line} 行　{e}"))?;
            changes
                .entry(r)
                .or_default()
                .push((col, sid.map_or_else(|| "-".into(), |v| format!("#{}", v.0))));
        }
        self.preview_changes(s, changes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::Selection;

    fn fixture() -> (State, Sheet, ElemId, ElemId) {
        let mut s = State::default();
        let mut sheet = Sheet::default();
        sheet.reset(&s, Page::Sections, false);
        let m = s.project.model();
        let nodes = m.node_stories();
        let mut seen = BTreeMap::new();
        let (a, b) = m
            .elements
            .iter()
            .find_map(|e| {
                if !m.is_girder(e.id) {
                    return None;
                }
                seen.insert(key(m, &nodes, e.id), e.id).map(|a| (a, e.id))
            })
            .unwrap();
        let i = s
            .project
            .members
            .iter()
            .position(|v| v.element == Some(a.index()))
            .unwrap();
        s.select([i], Selection::Replace);
        sheet.reset(&s, Page::Sections, true);
        sheet.grid.select_all();
        (s, sheet, a, b)
    }

    #[test]
    fn 逆順の端部を同じ材へ取り込み空欄の中央を保ち一度で取り消す() {
        let (mut s, mut sheet, a, _) = fixture();
        let m = s.project.model();
        let sid = m.elements[a.index()].section.unwrap();
        let original = m.member_end_sections(a);
        let lines = grid::parse_tsv(&sheet.keyed_tsv(&s).unwrap());
        assert_eq!(lines.len(), 4);
        let mut values = vec![lines[0].join("\t")];
        for (i, position) in [(3, "j端"), (1, "中央"), (2, "i端")] {
            assert_eq!(lines[i][2], position);
            let mut row = lines[i].clone();
            row[4] = if i == 1 {
                String::new()
            } else {
                format!("#{}", sid.0)
            };
            values.push(row.join("\t"));
        }
        let draft = sheet.import_list(&s, &values.join("\r\n")).unwrap();
        assert_eq!(s.project.model().member_end_sections(a), original);
        assert_eq!(sheet.changes.len(), 2);
        s.project.commit(draft.ops, "一覧取込").unwrap();
        let m = s.project.model();
        assert_eq!(m.member_end_sections(a), [Some(sid); 2]);
        assert_eq!(m.elements[a.index()].section, Some(sid));
        assert!(sheet.import_list(&s, &values.join("\n")).is_err());
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().member_end_sections(a), original);
    }

    #[test]
    fn 階と符号が一意なら部材番号なしでも該当する端だけを変更する() {
        let (mut s, mut sheet, a, b) = fixture();
        let mut model = s.project.model().clone();
        let mut sec = model
            .element_section(&model.elements[a.index()])
            .unwrap()
            .clone();
        sec.id = SectionId(model.sections.len() as u32);
        sec.name = "GL独立".into();
        let new = sec.id;
        model.elements[a.index()].section = Some(new);
        model.sections.push(sec);
        assert!(s.project.session.load_model(model));
        s.project.refresh();
        sheet.reset(&s, Page::Sections, false);
        let m = s.project.model();
        let stories = m.node_stories();
        let (floor, mark) = key(m, &stories, a);
        let header = HEADER.join("\t");
        let draft = sheet
            .import_list(&s, &format!("{header}\n{floor}\t{mark}\tj端\t\tGL独立"))
            .unwrap();
        s.project.commit(draft.ops, "一覧取込").unwrap();
        assert_eq!(s.project.model().member_end_sections(a), [None, Some(new)]);
        assert_eq!(s.project.model().member_end_sections(b), [None, None]);
    }

    #[test]
    fn 非表示の同符号や重複と不正な行があれば全体を保留する() {
        let (s, mut sheet, a, b) = fixture();
        let before = revision(&s);
        let lines = grid::parse_tsv(&sheet.keyed_tsv(&s).unwrap());
        let mut first = lines[2].clone();
        first[4] = lines[1][4].clone();
        for (col, v) in [
            (3, String::new()),
            (3, format!("#{}", b.0)),
            (0, "不明階".into()),
            (1, "別符号".into()),
            (2, "右".into()),
            (4, "#99999".into()),
            (2, "i端".into()),
        ] {
            let mut other = first.clone();
            other[col] = v;
            let text = [lines[0].join("\t"), first.join("\t"), other.join("\t")].join("\n");
            assert!(sheet.import_list(&s, &text).is_err());
            assert_eq!(revision(&s), before);
            assert!(sheet.changes.is_empty());
            assert_eq!(s.project.model().member_end_sections(a), [None; 2]);
        }
    }
}
