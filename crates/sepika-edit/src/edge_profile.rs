use sepika_core::{
    ids::ElemId,
    model::{EdgePlan, Model, SupportMemberId},
};
impl crate::SetEdgeSlabs {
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
