use sepika_core::{
    ids::ElemId,
    model::{EdgePlan, EdgeSlab, Model, SupportMemberId},
};

pub struct SetEdgeSlabs(Vec<EdgeSlab>);

impl crate::EditCommand for SetEdgeSlabs {
    fn label(&self) -> &str {
        "張出し床板"
    }
    fn apply(&self, model: &mut Model) -> Box<dyn crate::EditCommand> {
        if self.0 == model.edge_slabs {
            return Box::new(crate::Noop);
        }
        if let Err(reason) = model.resolve_edge_slab_rows(&self.0) {
            return Box::new(crate::RejectedEdit(reason));
        }
        Box::new(Self(std::mem::replace(
            &mut model.edge_slabs,
            self.0.clone(),
        )))
    }
}

impl SetEdgeSlabs {
    pub fn rows(&self) -> &[EdgeSlab] {
        &self.0
    }

    /// 一括編集は同時に配置したバルコニーだけを保存順で返す。
    pub fn targets(m: &Model, row: usize, whole: bool) -> Result<Vec<usize>, String> {
        let slab = m
            .edge_slabs
            .get(row)
            .ok_or("編集対象を選択し直してください")?;
        if !whole {
            return Ok(vec![row]);
        }
        let group = slab
            .group
            .ok_or("同時に配置したバルコニーを選択してください")?;
        let mut targets = Vec::new();
        for (i, r) in m
            .edge_slabs
            .iter()
            .enumerate()
            .filter(|(_, r)| r.group == Some(group))
        {
            if !matches!(r.plan, EdgePlan::Strip { balcony: true, .. }) {
                return Err("バルコニー以外の床板がグループに含まれています".into());
            }
            targets.push(i);
        }
        Ok(targets)
    }

    pub fn remove(m: &Model, targets: &[usize]) -> Result<Self, String> {
        let mut remove = vec![false; m.edge_slabs.len()];
        for &i in targets {
            *remove.get_mut(i).ok_or("解除対象を選択し直してください")? = true;
        }
        let rows = m
            .edge_slabs
            .iter()
            .zip(remove)
            .filter(|(_, deleted)| !deleted)
            .map(|(r, _)| r.clone())
            .collect();
        Ok(Self(rows))
    }

    /// 対象が空なら新規配置。複数のバルコニーを同時に追加したときだけグループを発番する。
    pub fn change(
        m: &Model,
        mut targets: Vec<usize>,
        mut input: Vec<EdgeSlab>,
    ) -> Result<(Self, Vec<usize>), String> {
        let mut rows = m.edge_slabs.clone();
        let balcony = |r: &EdgeSlab| matches!(r.plan, EdgePlan::Strip { balcony: true, .. });
        if targets.is_empty() {
            let group = if input.len() > 1 && input.iter().all(balcony) {
                Some(
                    rows.iter()
                        .filter_map(|r| r.group)
                        .max()
                        .unwrap_or(0)
                        .checked_add(1)
                        .ok_or("バルコニーのグループ数が上限です")?,
                )
            } else {
                None
            };
            for r in &mut input {
                r.group = group;
            }
            targets.extend(rows.len()..rows.len() + input.len());
            rows.extend(input);
        } else {
            if targets.len() != input.len() {
                return Err("張出し床板の対象数と入力数が一致しません".into());
            }
            for (&i, mut r) in targets.iter().zip(input) {
                let old = rows.get_mut(i).ok_or("編集対象を選択し直してください")?;
                if !old.supports().eq(r.supports()) {
                    return Err("支持梁を変更する場合はいったん解除してください".into());
                }
                r.group = if balcony(&r) { old.group } else { None };
                *old = r;
            }
        }
        if rows == m.edge_slabs {
            return Err("変更がありません".into());
        }
        Ok((Self(rows), targets))
    }

    /// 一直線上で連続する大梁を先頭材の向きに並べ、自由辺を支持区間ごとに切り分ける。
    pub fn split_edge_profile(
        m: &Model,
        beams: &[ElemId],
        profile_mm: &[[f64; 2]],
        left: bool,
    ) -> Result<Vec<(ElemId, EdgePlan)>, String> {
        let axis = |id| {
            m.support_member_axis(SupportMemberId::Primary(id))
                .ok_or("支持梁がありません")
        };
        let (a, b) = axis(*beams.first().ok_or("支持梁を選択してください")?)?;
        let length = sepika_core::geom::vec3::dist(a, b);
        let (x, y) = ((b[0] - a[0]) / length, (b[1] - a[1]) / length);
        let project = |p: [f64; 3]| -> Result<f64, String> {
            let (u, v) = (p[0] - a[0], p[1] - a[1]);
            if (u * y - v * x).abs() > 1e-6 || (p[2] - a[2]).abs() > 1e-6 {
                return Err("一続きの自由辺には同一直線上の水平な大梁を選択してください".into());
            }
            Ok(x * u + y * v)
        };
        let mut spans = Vec::new();
        for &id in beams {
            let (p, q) = axis(id)?;
            let (i, j) = (project(p)?, project(q)?);
            spans.push((i.min(j), i.max(j), id, i > j));
        }
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        if spans.windows(2).any(|w| (w[0].1 - w[1].0).abs() > 1e-6) {
            return Err("支持梁の途中に隙間または重複があります".into());
        }
        let start = spans[0].0;
        let length_mm = spans.last().unwrap().1 - start;
        let p = profile_mm;
        if p.len() < 2
            || p.windows(2).any(|w| w[0][0] > w[1][0])
            || p.iter()
                .any(|[s, d]| !(0.0..=length_mm + 1e-6).contains(s) || !d.is_finite() || *d < 0.)
            || p[1..p.len() - 1].iter().any(|v| v[1] == 0.)
        {
            return Err(format!(
                "全支持長 {length_mm:.1} mm の範囲で自由辺の位置を昇順に指定してください"
            ));
        }
        let at = |s: f64| -> Result<[f64; 2], String> {
            let w = p
                .windows(2)
                .find(|w| w[0][0] <= s && s <= w[1][0])
                .ok_or("自由辺の区間外です")?;
            let [[u, d], [v, e]] = [w[0], w[1]];
            Ok([s, d + (e - d) * (s - u) / (v - u)])
        };
        let mut out = vec![];
        for (i, j, id, reverse) in spans {
            let (lo, hi) = (i - start, j - start);
            let u = lo.max(p[0][0]);
            let v = hi.min(p[p.len() - 1][0]);
            if u >= v {
                return Err(format!(
                    "#{} の支持区間がありません。対象梁を確認してください",
                    id.0
                ));
            }
            if p.windows(2)
                .any(|w| w[0][0] == w[1][0] && (w[0][0] == u || w[0][0] == v))
            {
                return Err("支持区間端の段差は先端荷重の伝達先を特定できません".into());
            }
            let mut local = vec![at(u)?];
            local.extend(p.iter().copied().filter(|q| q[0] > u && q[0] < v));
            local.push(at(v)?);
            if reverse {
                local.reverse()
            }
            let len = m.member_length(&m.elements[id.index()]);
            for point in &mut local {
                point[0] = if reverse {
                    hi - point[0]
                } else {
                    point[0] - lo
                }
                .clamp(0., len)
            }
            out.push((
                id,
                EdgePlan::Strip {
                    left: left ^ reverse,
                    balcony: true,
                    profile_mm: local,
                },
            ));
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::{
        ids::SectionId,
        model::{EdgeContinuity, EdgeTip},
    };

    fn balcony(beam: u32) -> EdgeSlab {
        EdgeSlab {
            group: None,
            beam: ElemId(beam),
            section: SectionId(0),
            plan: EdgePlan::Strip {
                left: true,
                balcony: true,
                profile_mm: vec![[0., 1000.], [4000., 1000.]],
            },
            finish_n_mm2: 0.,
            frame_n_mm2: 0.,
            seismic_n_mm2: 0.,
            tip: EdgeTip::LineNPerMm(0.),
            continuity: EdgeContinuity::Auto,
            replace_perimeter: false,
        }
    }

    #[test]
    fn 同時配置したバルコニーだけをまとめて編集し個別の解除もできる() {
        let mut m = Model::default();
        m.edge_slabs.push(balcony(0));
        let (placed, ids) = SetEdgeSlabs::change(&m, vec![], vec![balcony(1), balcony(2)]).unwrap();
        assert_eq!(ids, [1, 2]);
        m.edge_slabs = placed.0;
        assert!(SetEdgeSlabs::targets(&m, 0, true).is_err());
        assert_eq!(SetEdgeSlabs::targets(&m, 2, true).unwrap(), [1, 2]);
        let mut edited = balcony(2);
        edited.tip = EdgeTip::LineNPerMm(4.);
        let (single, _) = SetEdgeSlabs::change(&m, vec![2], vec![edited]).unwrap();
        m.edge_slabs = single.0;
        assert_eq!(SetEdgeSlabs::targets(&m, 1, true).unwrap(), [1, 2]);
        assert_eq!(m.edge_slabs[1].tip, EdgeTip::LineNPerMm(0.));
        assert!(SetEdgeSlabs::change(&m, vec![1], vec![balcony(2)]).is_err());
        let kept = SetEdgeSlabs::remove(&m, &[2, 0]).unwrap();
        assert_eq!(kept.rows(), &m.edge_slabs[1..2]);
        assert!(SetEdgeSlabs::remove(&m, &[3]).is_err());
        assert_eq!(m.edge_slabs.len(), 3);
    }
}
