use super::*;

pub type Ends = [Option<ResolvedGirderEnd>; 2];
pub struct Preview {
    pub ends: Ends,
    pub rules: Vec<GirderEndProfile>,
}

fn length(text: &str) -> Result<ProfileLength> {
    let number = |part: &str| {
        part.parse::<f64>()
            .map_err(|_| anyhow!("長さは mm または比率で指定してください（入力値 {text}）"))
    };
    if let Some((n, d)) = text.split_once('/') {
        let d = number(d)?;
        ensure!(d.is_finite() && d > 0., "比率の分母は正の数です");
        Ok(ProfileLength::Ratio(number(n)? / d))
    } else if let Some(v) = text.strip_suffix('%') {
        Ok(ProfileLength::Ratio(number(v)? / 100.))
    } else {
        Ok(ProfileLength::Mm(number(text)?))
    }
}
fn input_length(value: ProfileLength) -> String {
    match value {
        ProfileLength::Mm(mm) => mm.to_string(),
        ProfileLength::Ratio(r) if r > 0. && (1. / r).fract() == 0. => format!("1/{}", 1. / r),
        ProfileLength::Ratio(r) if (100. * r) / 100. == r => format!("{}%", 100. * r),
        ProfileLength::Ratio(r) => format!("{r}/1"),
    }
}
fn target(s: &State, mode: usize) -> Result<(ElemId, StoryId, &str, Vec<GirderEnd>)> {
    ensure!(s.selection.len() == 1, "大梁を1本選択してください");
    let id = story_resize_member(s)
        .filter(|id| s.project.model().is_girder(*id))
        .ok_or_else(|| anyhow!("大梁を選択してください"))?;
    let m = &s.project.members[s.selected.unwrap()];
    let story = m.story.ok_or_else(|| anyhow!("所属階を確認できません"))?;
    let ends = match mode {
        0 => vec![GirderEnd::I],
        1 => vec![GirderEnd::J],
        2 => vec![GirderEnd::I, GirderEnd::J],
        n => {
            let axis = s
                .project
                .axes
                .get(n - 3)
                .ok_or_else(|| anyhow!("通りがありません"))?;
            ensure!(
                {
                    let model = s.project.model();
                    let [a, b] = if let Some(run) = model.girder_run(id) {
                        let outer = |i: usize, j: usize| {
                            model.nodes[model.elements[run.members[i].index()].nodes[j].index()]
                                .coord
                        };
                        [outer(0, 0), outer(run.members.len() - 1, 1)]
                    } else {
                        [m.reference[0], m.reference[1]]
                    };
                    axis.contains(a) != axis.contains(b)
                },
                "通り側を特定できません"
            );
            vec![GirderEnd::Axis(axis.name.clone())]
        }
    };
    Ok((id, story, s.project.mark(m), ends))
}

pub fn fields(s: &State, mode: usize) -> Result<(String, bool, usize)> {
    let (_, story, symbol, ends) = target(s, mode)?;
    let model = s.project.model();
    let mut existing = model
        .girder_profiles
        .iter()
        .filter(|r| r.story == story && r.symbol == symbol && ends.contains(&r.end));
    let Some(rule) = existing.next() else {
        return Ok((String::new(), false, 0));
    };
    if ends.len() == 2
        && existing.next().is_none_or(|other| {
            other.constant != rule.constant
                || other.haunch != rule.haunch
                || other.alignment != rule.alignment
                || other.from_face != rule.from_face
                || other.shape != rule.shape
        })
    {
        return Ok((String::new(), false, 0));
    }
    let mut text = format!(
        "{} {}",
        input_length(rule.constant),
        input_length(rule.haunch)
    );
    let alignment = match rule.alignment {
        ProfileAlignment::Top => 0,
        ProfileAlignment::Center => 1,
        ProfileAlignment::Bottom => 2,
        ProfileAlignment::OffsetMm(mm) => {
            text.push_str(&format!(" {mm}"));
            3
        }
    };
    if let Some(shape) = &rule.shape {
        text.push_str(&format!(" {}", shape_fields(Some(shape))?.1));
    }
    Ok((text, rule.from_face, alignment))
}

pub fn edit(
    s: &State,
    mode: usize,
    from_face: bool,
    alignment: usize,
    input: &str,
) -> Result<(Draft, Preview)> {
    let (id, story, symbol, ends) = target(s, mode)?;
    let p = &s.project;
    let m = &p.members[s.selected.unwrap()];
    let mut candidate = p.model().clone();
    let matches =
        |r: &GirderEndProfile| r.story == story && r.symbol == symbol && ends.contains(&r.end);
    let before = &candidate.girder_profiles;
    let mut rules: Vec<_> = before.iter().filter(|r| !matches(r)).cloned().collect();
    let remove = matches!(input.trim(), "clear" | "解除");
    if !remove {
        let mut fields = input.split_whitespace();
        let constant = length(
            fields
                .next()
                .filter(|v| *v != "…")
                .ok_or_else(|| anyhow!("端部断面長を指定してください"))?,
        )?;
        let haunch = length(
            fields
                .next()
                .filter(|v| *v != "…")
                .ok_or_else(|| anyhow!("ハンチ長を指定してください。なしは 0"))?,
        )?;
        let alignment = match alignment {
            0 => ProfileAlignment::Top,
            1 => ProfileAlignment::Center,
            2 => ProfileAlignment::Bottom,
            _ => ProfileAlignment::OffsetMm(
                fields
                    .next()
                    .ok_or_else(|| anyhow!("上向き正の偏心量を mm で指定してください"))?
                    .parse()
                    .map_err(|_| anyhow!("偏心量を mm で指定してください"))?,
            ),
        };
        let shape = fields
            .next()
            .map(|text| edited_shape(p.section(m, 1).unwrap(), text))
            .transpose()?;
        ensure!(
            fields.next().is_none(),
            "寸法はカンマ区切りで指定してください"
        );
        for end in ends.iter().cloned() {
            let splice = before
                .iter()
                .find(|r| matches(r) && r.end == end && r.shape == shape)
                .and_then(|r| r.splice.clone());
            rules.push(GirderEndProfile {
                splice,
                story,
                symbol: symbol.to_owned(),
                end,
                from_face,
                constant,
                haunch,
                alignment,
                shape: shape.clone(),
            });
        }
    }
    ensure!(
        before.len() != rules.len() || rules.iter().any(|r| !before.contains(r)),
        "条件に変更がありません"
    );
    candidate.girder_profiles = rules;
    let resolved = candidate
        .resolve_girder_profiles()
        .map_err(anyhow::Error::msg)?;
    let preview_ends = candidate.girder_profile_span(id, &resolved).ends;
    let rules = candidate.girder_profiles;
    let mut d = Draft::default();
    let affected = |elem| {
        let cuts = if remove {
            p.profiles.get(&elem)
        } else {
            resolved.get(&elem)
        };
        cuts.is_some_and(|pair| {
            pair.iter().flatten().any(|v| {
                matches(if remove {
                    &p.model().girder_profiles[v.rule]
                } else {
                    &rules[v.rule]
                })
            })
        })
    };
    for member in &p.members {
        if let Some(SupportMemberId::Primary(elem)) = member.support
            && affected(elem)
        {
            d.lines.push(member.actual.clone())
        }
    }
    ensure!(
        remove || !d.lines.is_empty(),
        "該当する端部がありません。通り側の指定が優先されます"
    );
    d.select.push(m.key.clone());
    d.text = format!(
        "{} {}　{} 本　{}　{}",
        p.story(m),
        symbol,
        d.lines.len(),
        if remove {
            "条件解除"
        } else {
            "端部条件を変更"
        },
        if resolved.is_empty() {
            ""
        } else {
            "自重は実形状・弾性剛性は中央断面"
        }
    );
    if p.model().girder_profiles.iter().any(|r| {
        matches(r)
            && r.splice.is_some()
            && !rules.iter().any(|new| {
                new.story == r.story
                    && new.symbol == r.symbol
                    && new.end == r.end
                    && new.splice == r.splice
            })
    }) {
        d.text
            .push_str("　端部寸法の変更により、その端部の継手仕様も解除します");
    }
    d.ops.push(Box::new(SetGirderProfiles(rules.clone())));
    Ok((
        d,
        Preview {
            ends: preview_ends,
            rules,
        },
    ))
}

pub fn levels(depth_mm: f64, center_mm: f64, alignment: ProfileAlignment) -> [f64; 2] {
    let top = match alignment {
        ProfileAlignment::Top => 0.,
        ProfileAlignment::Bottom => center_mm - depth_mm,
        ProfileAlignment::Center => (center_mm - depth_mm) * 0.5,
        ProfileAlignment::OffsetMm(mm) => (center_mm - depth_mm) * 0.5 - mm,
    };
    [top, top + depth_mm]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::Selection;

    fn sample() -> (State, usize, usize) {
        let mut s = State::default();
        let p = &s.project;
        let i = p
            .members
            .iter()
            .position(|m| {
                m.kind == "大梁"
                    && p.story(m) == "3階"
                    && m.reference[0][0] == 6000.
                    && m.reference[1][0] == 15000.
            })
            .unwrap();
        let axis = 3 + p.axes.iter().position(|a| a.name == "X2").unwrap();
        s.select([i], Selection::Replace);
        (s, i, axis)
    }

    #[test]
    fn 階複製は新しい階だけに通り側ハンチを作り取消と再読込で保持する() {
        let (mut s, i, axis) = sample();
        let source = s.project.members[i].story.unwrap();
        let (draft, _) = edit(&s, axis, true, 0, "900 600 650,200,10,16,13").unwrap();
        s.project.commit(draft.ops, "端部").unwrap();
        let dst = StoryId(s.project.model().stories.len() as u32);
        let add = levels::Form {
            field: levels::Field::Add,
            ..Default::default()
        };
        let draft = levels::edit(&s, &add, "新設階,60000,0").unwrap();
        s.project.commit(draft.ops, "階追加").unwrap();
        let op = StoryTransfer::new(
            source,
            vec![StoryId(1), dst],
            CopyModes {
                sections: CopyMode::Update,
                ..Default::default()
            },
        )
        .with_placement(true);
        let report = op.preview(s.project.model());
        assert!(report.rejection.is_none(), "{report:?}");
        assert!(
            report
                .details
                .iter()
                .any(|r| r.story == dst && r.item == "大梁端部・ハンチ")
        );
        assert_eq!(s.project.model().girder_profiles.len(), 1);
        s.project.commit(vec![Box::new(op)], "階複製").unwrap();
        let rules = &s.project.model().girder_profiles;
        assert_eq!(rules.len(), 2);
        assert_eq!(
            rules[1],
            GirderEndProfile {
                story: dst,
                ..rules[0].clone()
            }
        );
        assert_eq!(s.project.profiles.len(), 12);
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().girder_profiles.len(), 1);
        s.project.history(true).unwrap();
        let path =
            std::env::temp_dir().join(format!("sepika-profile-copy-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(p.profiles, s.project.profiles);
        assert_eq!(p.model().girder_profiles.len(), 2);
    }

    #[test]
    fn 通り指定は左右の大梁の柱面から測り保存と解除と再実行に対応する() {
        let (mut s, i, axis) = sample();
        let text = "900 600 650,200,10,16,13";
        let (draft, preview) = edit(&s, axis, true, 0, text).unwrap();
        assert_eq!(draft.lines.len(), 6);
        assert_eq!(preview.ends[0].unwrap().extent_mm(), 1700.);
        assert!(preview.ends[1].is_none());
        assert!(s.project.profiles.is_empty());
        s.project.commit(draft.ops, "端部").unwrap();
        assert_eq!(fields(&s, axis).unwrap(), (text.to_owned(), true, 0));
        let p = &mut s.project;
        assert_eq!(p.profiles.len(), 6);
        let mut counts = [0; 2];
        for m in &p.members {
            for (side, end) in p.profile_ends(m).into_iter().enumerate() {
                if let Some(e) = end {
                    assert_eq!(p.story(m), "3階");
                    assert_eq!(p.mark(m), "G1");
                    assert_eq!(m.reference[side][0], 6000.);
                    assert_eq!(e.origin_mm, 200.);
                    assert!(p.size(m, side * 2).contains("650"));
                    assert!(p.size(m, 1).contains("500"));
                    counts[side] += 1;
                }
            }
        }
        assert_eq!(counts, [3, 3]);
        assert!(
            p.model()
                .check_frame_analysis()
                .unwrap_err()
                .contains("変断面")
        );
        let id = ElemId(p.members[i].element.unwrap() as u32);
        let result = p.session.linear_preview_task("DL".into())().unwrap();
        assert_eq!(result.single.response.members[&id].len(), 1);
        let checks = p.session.ratio_preview_task()().unwrap();
        for period in [&checks.long, &checks.short] {
            assert!(period.failures.is_empty(), "{:?}", period.failures);
            let beam = &period.members[&id];
            assert_eq!(
                beam.stations.iter().map(|s| s.xi).collect::<Vec<_>>(),
                [0., 0.5, 1.]
            );
            assert!(beam.stations.iter().all(|s| s.peak.ratio.is_some()));
        }
        let path =
            std::env::temp_dir().join(format!("sepika-profile-{}.ovika", std::process::id()));
        p.save(path.clone()).unwrap();
        let loaded = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(loaded.model().girder_profiles, p.model().girder_profiles);
        assert_eq!(loaded.profiles, p.profiles);
        let (draft, preview) = edit(&s, axis, false, 0, "clear").unwrap();
        assert_eq!(preview.ends, [None; 2]);
        s.project.commit(draft.ops, "解除").unwrap();
        assert!(s.project.session.linear_preview_task("DL".into())().is_ok());
        s.project.history(false).unwrap();
        assert!(s.project.size(&s.project.members[i], 0).contains("650"));
        s.project.history(true).unwrap();
        assert!(s.project.profiles.is_empty());
    }

    #[test]
    fn 両端の比率は各スパンで展開し通り指定だけを優先する() {
        let (mut s, i, axis) = sample();
        let (d, pr) = edit(&s, 2, false, 3, "1/6 10% -25").unwrap();
        assert_eq!(d.lines.len(), 17);
        for e in pr.ends.map(Option::unwrap) {
            assert_eq!((e.constant_mm, e.haunch_mm), (1500., 900.));
        }
        s.project.commit(d.ops, "両端").unwrap();
        assert_eq!(
            fields(&s, 2).unwrap(),
            ("1/6 1/10 -25".to_owned(), false, 3)
        );
        assert_eq!(fields(&s, 1).unwrap().2, 3);
        let (d, pr) = edit(&s, axis, false, 2, "500 0").unwrap();
        assert_eq!(pr.ends[0].unwrap().extent_mm(), 500.);
        assert_eq!(pr.ends[1].unwrap().extent_mm(), 2400.);
        s.project.commit(d.ops, "通り指定").unwrap();
        let (d, _) = edit(&s, 0, false, 1, "450 200").unwrap();
        s.project.commit(d.ops, "i端").unwrap();
        let p = &s.project;
        assert_eq!(p.profile_ends(&p.members[i])[0].unwrap().extent_mm(), 500.);
        let short = p
            .members
            .iter()
            .find(|m| {
                p.story(m) == "3階"
                    && m.kind == "大梁"
                    && m.reference[0][0] == 15000.
                    && m.reference[1][0] == 21000.
            })
            .unwrap();
        let [a, b] = p.profile_ends(short).map(Option::unwrap);
        assert_eq!(a.extent_mm(), 650.);
        assert_eq!((b.constant_mm, b.haunch_mm), (1000., 600.));
        assert_eq!(
            p.model().girder_profiles[b.rule].alignment,
            ProfileAlignment::OffsetMm(-25.)
        );
    }

    #[test]
    fn 他スパンで中央が消える条件や不正な長さと寸法を確定させない() {
        let (s, _, _) = sample();
        for text in [
            "3000 0",
            "2900 200",
            "0 0",
            "100 -1",
            "NaN 1",
            "1/0 0",
            "10 101%",
            "900 200 100,100,10,80,13",
        ] {
            assert!(edit(&s, 2, false, 1, text).is_err(), "{text}");
        }
        assert!(edit(&s, 2, true, 1, "2800 0").is_err());
        assert!(edit(&s, 2, true, 1, "2799 0").is_ok());
        assert!(s.project.model().girder_profiles.is_empty());
    }

    #[test]
    fn 後から逆向きに配置した大梁にも通り側のみに反映する() {
        let mut s = State {
            project: frame("5000,6000 / 4000 / 3500", 2).unwrap(),
            ..Default::default()
        };
        let add = |p: &mut Project, x: f64| {
            let a = point_at(p.model(), [x, 0., 3500.]).unwrap();
            let b = point_at(p.model(), [5000., 0., 3500.]).unwrap();
            let d = line(p, Tool::Girder, a, b, Some(SectionId(0))).unwrap();
            p.commit(d.ops, "配置").unwrap();
        };
        add(&mut s.project, 0.);
        s.select([0], Selection::Replace);
        let axis = 3 + s.project.axes.iter().position(|a| a.name == "X2").unwrap();
        assert!(edit(&s, axis, true, 1, "300 200").is_err());
        let (d, _) = edit(&s, axis, false, 1, "300 200").unwrap();
        s.project.commit(d.ops, "通り指定").unwrap();
        add(&mut s.project, 11000.);
        assert_eq!(s.project.profiles.len(), 2);
        for m in &s.project.members {
            let [a, b] = s.project.profile_ends(m);
            assert_eq!(a, None);
            assert_eq!(b.unwrap().extent_mm(), 500.);
        }
    }

    #[test]
    fn 同一端に異なる通りの指定が重なる場合は変更前の条件を維持する() {
        let mut s = State {
            project: frame("5000 / 4000 / 3500", 2).unwrap(),
            ..Default::default()
        };
        let p = &mut s.project;
        let a = point_at(p.model(), [0., 0., 3500.]).unwrap();
        let b = point_at(p.model(), [5000., 4000., 3500.]).unwrap();
        let d = line(p, Tool::Girder, a, b, Some(SectionId(0))).unwrap();
        p.commit(d.ops, "斜めの大梁").unwrap();
        let axis = |name: &str| 3 + p.axes.iter().position(|a| a.name == name).unwrap();
        let (x, y) = (axis("X1"), axis("Y1"));
        s.select([0], Selection::Replace);
        let (d, _) = edit(&s, x, false, 0, "300 200").unwrap();
        s.project.commit(d.ops, "X1端").unwrap();
        let error = edit(&s, y, false, 0, "600 100").err().unwrap();
        assert!(error.to_string().contains("競合"));
        assert_eq!(s.project.model().girder_profiles.len(), 1);
    }
}
