use super::*;
use SpliceOrigin::*;

pub const GROUP: usize = 4;
pub const LABELS: [&str; 3] = ["i 端", "中央", "j 端"];

pub fn primary(p: &Project, m: &Member) -> Result<ElemId> {
    let Some(SupportMemberId::Primary(id)) = m.support else {
        bail!("主架構の部材を選択してください");
    };
    ensure!(
        matches!(m.kind, "大梁" | "柱")
            && p.section(m, 1)
                .and_then(|s| s.shape.as_ref())
                .is_some_and(SectionShape::is_steel),
        "鉄骨の大梁または柱を選択してください"
    );
    Ok(id)
}

fn selected_member(s: &State) -> Result<(&Member, ElemId)> {
    ensure!(
        s.selection.len() == 1,
        "鉄骨の大梁または柱を1本選択してください"
    );
    let m = &s.project.members[s.selection.first().copied().unwrap()];
    Ok((m, primary(&s.project, m)?))
}

fn inline(p: &Project, m: &Member, pos: usize) -> Option<usize> {
    if pos == 1 {
        return None;
    }
    let end = p.profile_ends(p.profile_member(m, pos))[pos / 2]?;
    p.model().girder_profiles[end.rule].shape.as_ref()?;
    Some(end.rule)
}

pub fn specification<'a>(p: &'a Project, m: &Member, pos: usize) -> Option<&'a str> {
    if let Some(rule) = inline(p, m, pos) {
        return p.model().girder_profiles[rule].splice.as_deref();
    }
    p.model()
        .splice_specification(p.profile_member(m, pos).sections[pos]?)
}

fn location(p: &Project, m: &Member, x_mm: f64) -> Result<usize, &'static str> {
    let (len_mm, x_mm) = if let Some(i) = m.element {
        let id = p.model().elements[i].id;
        let span = p.model().girder_profile_span(id, &p.profiles);
        (span.length_mm, span.start_mm + x_mm)
    } else {
        (dist(m.actual[0], m.actual[1]), x_mm)
    };
    let mut pos = 1;
    for side in 0..2 {
        let m = p.profile_member(m, side * 2);
        let end = p.profile_ends(m)[side];
        let d = if side == 0 { x_mm } else { len_mm - x_mm };
        let at = 2 * side;
        if d.abs() < 1e-6 {
            return Err("材端・相手側要確認");
        }
        let Some(end) = end else {
            if m.sections[at] != m.sections[1] {
                return Err("端部長未指定・要確認");
            }
            continue;
        };
        if d < end.origin_mm + end.constant_mm - 1e-6 {
            pos = at;
            break;
        }
        if d <= end.extent_mm() + 1e-6 {
            return Err("断面変化部・要確認");
        }
    }
    Ok(pos)
}

pub fn description(p: &Project, m: &Member, x_mm: f64) -> String {
    match location(p, m, x_mm) {
        Ok(pos) => format!(
            "{}　{}",
            LABELS[pos],
            specification(p, m, pos).unwrap_or("仕様未設定")
        ),
        Err(reason) => reason.into(),
    }
}

pub fn label<'a>(p: &'a Project, m: &Member, x_mm: f64) -> &'a str {
    match location(p, m, x_mm) {
        Ok(pos) => specification(p, m, pos)
            .and_then(|s| s.split_whitespace().next())
            .unwrap_or("未設定"),
        Err(_) => "要確認",
    }
}

fn encode(p: &SplicePosition) -> String {
    let key = match p.origin {
        I => "i",
        J => "j",
        FaceI => "fi",
        FaceJ => "fj",
        Center => "mid",
    };
    if p.offset_mm == 0. && p.origin == Center {
        key.to_string()
    } else {
        format!("{key}{}", p.offset_mm)
    }
}

fn parse(text: &str) -> Result<SplicePosition> {
    let token = text.to_ascii_lowercase();
    for (prefix, origin) in [
        ("fi", FaceI),
        ("fj", FaceJ),
        ("mid", Center),
        ("i", I),
        ("j", J),
    ] {
        if let Some(n) = token.strip_prefix(prefix) {
            let offset_mm = if n.is_empty() && origin == Center {
                0.
            } else {
                n.parse()
                    .map_err(|_| anyhow!("継手の距離を mm で入力してください　{text}"))?
            };
            return Ok(SplicePosition { origin, offset_mm });
        }
    }
    bail!("位置の例　i900 fi600 mid mid-300 fj600 j900")
}

fn column_group(s: &State) -> Result<Vec<(ElemId, bool, f64)>> {
    ensure!(
        s.selection.len() > 1,
        "上下に連続する柱を複数選択してください"
    );
    let mut cols = vec![];
    for &i in &s.selection {
        let m = &s.project.members[i];
        let id = primary(&s.project, m)?;
        ensure!(m.kind == "柱", "節の指定は柱だけを選択してください");
        let [a, b] = m.actual[..] else {
            bail!("柱の材軸を確認してください")
        };
        ensure!(a[2] != b[2], "柱の上下を確認できません");
        let rev = a[2] > b[2];
        let nodes = &s.project.model().elements[id.index()].nodes;
        cols.push((
            id,
            rev,
            dist(a, b),
            a[2].min(b[2]),
            nodes[rev as usize],
            nodes[(!rev) as usize],
        ));
    }
    cols.sort_by(|a, b| a.3.total_cmp(&b.3));
    ensure!(
        cols.windows(2).all(|w| w[0].5 == w[1].4),
        "節は同じ節点で上下に連続する柱を選択してください"
    );
    Ok(cols
        .into_iter()
        .map(|(id, rev, len, ..)| (id, rev, len))
        .collect())
}

pub fn fields(s: &State, mode: usize) -> Result<String> {
    let p = &s.project;
    if mode == GROUP {
        let mut start = 0.;
        let mut values = vec![];
        for (id, rev, len) in column_group(s)? {
            if let Some(row) = p.splice_mm.get(&id) {
                for &x in row.as_ref().map_err(|e| anyhow!("{e}"))? {
                    values.push((start + if rev { len - x } else { x }).to_string());
                }
            }
            start += len;
        }
        return Ok(values.join(" "));
    }
    let (m, id) = selected_member(s)?;
    if mode != 0 {
        return Ok(specification(p, m, mode - 1).unwrap_or_default().to_owned());
    }
    Ok(p.model()
        .member_splices
        .iter()
        .find(|r| r.elem == id)
        .map(|r| r.positions.iter().map(encode).collect::<Vec<_>>().join(" "))
        .unwrap_or_default())
}

pub fn edit(s: &State, mode: usize, text: &str) -> Result<Draft> {
    let p = &s.project;
    let model = p.model();
    let input = text.trim();
    let clear = matches!(input, "clear" | "解除");
    ensure!(!input.is_empty(), "継手の入力または解除を指定してください");
    let mut draft = Draft::default();
    if (1..=3).contains(&mode) {
        let (m, _) = selected_member(s)?;
        let pos = mode - 1;
        let m = p.profile_member(m, pos);
        let value = (!clear).then_some(input);
        ensure!(
            value != specification(p, m, pos),
            "継手仕様に変更がありません"
        );
        let target = inline(p, m, pos);
        let scope = if let Some(rule) = target {
            let mut rules = model.girder_profiles.clone();
            rules[rule].splice = value.map(str::to_owned);
            draft.ops.push(Box::new(SetGirderProfiles(rules)));
            "同じ端部指定を使う部材"
        } else {
            let id = m.sections[pos].ok_or_else(|| anyhow!("断面がありません"))?;
            let mut specs = model.section_splices.clone();
            specs.retain(|r| r.section != id);
            if let Some(v) = value {
                specs.push(SectionSplice {
                    section: id,
                    specification: v.to_owned(),
                });
            }
            draft.ops.push(Box::new(SetSectionSplices(specs)));
            "同じ登録断面を使う全階・全位置"
        };
        for other in &p.members {
            if !matches!(other.kind, "柱" | "大梁") {
                continue;
            }
            if (0..3).any(|j| {
                inline(p, other, j) == target
                    && (target.is_some() || m.sections[pos] == other.sections[j])
            }) {
                draft.lines.push(other.actual.clone());
            }
        }
        draft.text = format!(
            "{} {}　{}　継手 {}　{}（{} 本）",
            p.mark(m),
            LABELS[pos],
            p.size(m, pos),
            value.unwrap_or("解除"),
            scope,
            draft.lines.len()
        );
        draft.select.push(m.key.clone());
        return Ok(draft);
    }
    let mut rows = model.member_splices.clone();
    let mut changed: Vec<MemberSplices> = vec![];
    let parts = input
        .split(|c: char| c.is_whitespace() || c == ',')
        .filter(|v| !v.is_empty());
    if mode == GROUP {
        let cols = column_group(s)?;
        rows.retain(|r| !cols.iter().any(|c| c.0 == r.elem));
        if !clear {
            let total_mm: f64 = cols.iter().map(|c| c.2).sum();
            for token in parts {
                let mut d = token.parse::<f64>()?;
                ensure!(d.is_finite() && d >= 0., "節の下端からの距離は0以上です");
                ensure!(d <= total_mm, "節の長さを超えています");
                for &(id, rev, len) in &cols {
                    if d <= len {
                        let pos = SplicePosition {
                            origin: if rev { J } else { I },
                            offset_mm: d,
                        };
                        if let Some(r) = changed.iter_mut().find(|r| r.elem == id) {
                            r.positions.push(pos);
                        } else {
                            changed.push(MemberSplices {
                                elem: id,
                                positions: vec![pos],
                            });
                        }
                        break;
                    }
                    d -= len;
                }
            }
        }
    } else {
        let (_, id) = selected_member(s)?;
        rows.retain(|r| r.elem != id);
        if !clear {
            changed.push(MemberSplices {
                elem: id,
                positions: parts.map(parse).collect::<Result<_>>()?,
            });
        }
    }
    let count: usize = changed.iter().map(|r| r.positions.len()).sum();
    ensure!(clear || count > 0, "継手位置を入力してください");
    let mut summary = vec![];
    for (id, row) in model.splice_distances_mm(&changed) {
        let m = s
            .selection
            .iter()
            .map(|&i| &p.members[i])
            .find(|m| m.support == Some(SupportMemberId::Primary(id)))
            .unwrap();
        let [a, b] = m.actual[..] else {
            bail!("材軸を確認できません")
        };
        for x in row.map_err(anyhow::Error::msg)? {
            let at: Coord = std::array::from_fn(|k| a[k] + (b[k] - a[k]) * x / dist(a, b));
            draft.lines.push(vec![at]);
            summary.push(format!("#{} i+{x:.1}　{}", id.0, description(p, m, x)));
        }
    }
    let old_count = model.member_splices.len() - rows.len();
    ensure!(
        old_count != changed.len()
            || changed
                .iter()
                .any(|new| !model.member_splices.contains(new)),
        "継手位置に変更がありません"
    );
    rows.extend(changed);
    draft.text = format!(
        "選択 {} 本の継手位置を{}　{}",
        s.selection.len(),
        if clear {
            "解除".into()
        } else {
            format!("{count}か所に更新")
        },
        summary.join(" ／ ")
    );
    draft.select = s
        .selection
        .iter()
        .map(|&i| p.members[i].key.clone())
        .collect();
    draft.ops.push(Box::new(SetMemberSplices(rows)));
    Ok(draft)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        scene::{Key, Sheet},
        state::{Rect, Selection},
    };

    fn girder() -> (State, usize, ElemId) {
        let mut s = State::default();
        let i = s
            .project
            .members
            .iter()
            .position(|m| {
                m.kind == "大梁"
                    && s.project.story(m) == "3階"
                    && m.reference[0][0] == 6000.
                    && m.reference[1][0] == 15000.
            })
            .unwrap();
        let m = &s.project.members[i];
        let id = primary(&s.project, m).unwrap();
        s.set_level(m.story.unwrap().index());
        s.select([i], Selection::Replace);
        (s, i, id)
    }

    fn commit(s: &mut State, mode: usize, input: &str) {
        let draft = edit(s, mode, input).unwrap();
        s.project.commit(draft.ops, "継手").unwrap();
    }

    #[test]
    fn 柱面と中央と材端の継手を個別保存し仕様だけを断面で共有する() {
        let (mut s, i, id) = girder();
        let initial = s.project.model().calculation_model();
        commit(&mut s, 2, "SP1 M22 2x4");
        commit(&mut s, 0, "fi600 mid-300 j900");
        let m = &s.project.members[i];
        assert_eq!(
            s.project.splice_mm[&id].as_ref().unwrap(),
            &[800., 4200., 8100.]
        );
        assert_eq!(s.project.model().member_splices.len(), 1);
        assert!(initial.eq_ignoring_dofmap(&s.project.model().calculation_model()));
        assert_eq!(fields(&s, 0).unwrap(), "fi600 mid-300 j900");
        let mut copy = s.project.model().clone();
        let attrs = copy.take_elem_attrs(id);
        assert!(copy.member_splices.is_empty());
        copy.restore_elem_attrs(id, attrs);
        assert!(copy.eq_ignoring_dofmap(s.project.model()));
        copy.member_splices[0].elem = ElemId(u32::MAX);
        assert!(copy.validate_reference_ids().is_err());
        let other = s
            .project
            .members
            .iter()
            .find(|other| other.key != m.key && other.sections[1] == m.sections[1])
            .unwrap();
        assert_eq!(specification(&s.project, other, 1), Some("SP1 M22 2x4"));
        s.labels = true;
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 1400.,
            h: 800.,
        };
        let sheet = Sheet::new(&s, Key::new(&s, View::Plan, rect, 0), 0);
        assert_eq!(
            sheet
                .notes
                .iter()
                .filter(|n| n.member == Some(i) && n.name.contains("SP1"))
                .count(),
            3
        );
        let path = std::env::temp_dir().join(format!("sepika-splice-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let saved = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(saved.splice_mm, s.project.splice_mm);
        assert_eq!(
            saved
                .model()
                .splice_specification(saved.members[i].sections[1].unwrap()),
            Some("SP1 M22 2x4")
        );
        commit(&mut s, 0, "clear");
        assert!(s.project.splice_mm.is_empty());
        s.project.history(false).unwrap();
        assert_eq!(s.project.splice_mm, saved.splice_mm);
        s.project.history(true).unwrap();
        assert!(s.project.splice_mm.is_empty());
        assert_eq!(fields(&s, 2).unwrap(), "SP1 M22 2x4");
    }

    #[test]
    fn 同一点の重複や材外は確定させず節点を追加しない() {
        let (s, _, _) = girder();
        for input in [
            "fi600 i800",
            "mid j4500",
            "i9001",
            "mid-4501",
            "j-10",
            "iNaN",
            ",",
            "fj9000",
        ] {
            assert!(edit(&s, 0, input).is_err(), "{input}");
        }
        assert!(s.project.splice_mm.is_empty());
        assert_eq!(edit(&s, 0, "i0 mid j0").unwrap().lines.len(), 3);
    }

    #[test]
    fn ハンチの端部仕様と中央仕様を分け断面変化部の仕様を推定しない() {
        let (mut s, i, id) = girder();
        let ops = profile::edit(&s, 0, true, 0, "900 600 650,200,10,16,13")
            .unwrap()
            .0
            .ops;
        s.project.commit(ops, "ハンチ").unwrap();
        commit(&mut s, 1, "E1");
        commit(&mut s, 2, "C1");
        commit(&mut s, 0, "i800 i1100 i1400 mid");
        let m = &s.project.members[i];
        assert!(description(&s.project, m, 800.).contains("E1"));
        for x in [1100., 1400.] {
            assert!(description(&s.project, m, x).contains("要確認"));
        }
        assert!(description(&s.project, m, 4500.).contains("C1"));
        assert_eq!(s.project.segments(m).len(), 1);
        let result = s.project.session.ratio_preview_task()().unwrap();
        assert_eq!(result.long.members[&id].stations.len(), 3);
        let (draft, _) = profile::edit(&s, 0, true, 0, "1000 600 650,200,10,16,13").unwrap();
        s.project.commit(draft.ops, "端部長変更").unwrap();
        assert_eq!(fields(&s, 1).unwrap(), "E1");
        let (draft, _) = profile::edit(&s, 0, true, 0, "1000 600 700,200,10,16,13").unwrap();
        assert!(draft.text.contains("継手仕様も解除"));
        s.project.commit(draft.ops, "端部寸法変更").unwrap();
        assert_eq!(fields(&s, 1).unwrap(), "");
        assert_eq!(fields(&s, 2).unwrap(), "C1");
        s.project.history(false).unwrap();
        assert_eq!(fields(&s, 1).unwrap(), "E1");
    }

    #[test]
    fn 柱の節は選択順に依存せず下端から各階へ配分し一括で取り消せる() {
        let mut s = State::default();
        let a = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "柱")
            .unwrap();
        let base = &s.project.members[a];
        let b = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "柱" && m.reference[0] == base.reference[1])
            .unwrap();
        let span = dist(base.actual[0], base.actual[1]);
        s.select([b, a], Selection::Replace);
        assert!(edit(&s, GROUP, "900 900").is_err());
        assert!(edit(&s, GROUP, "100000").is_err());
        let input = format!("900 {}", span + 500.);
        commit(&mut s, GROUP, &input);
        assert_eq!(fields(&s, GROUP).unwrap(), input);
        assert_eq!(s.project.splice_mm.len(), 2);
        assert!(edit(&s, GROUP, "-1").is_err());
        s.project.history(false).unwrap();
        assert!(s.project.splice_mm.is_empty());
    }
}
