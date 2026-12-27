use super::*;
use sepika_core::model::MemberLoadKind;

impl Report<'_> {
    pub(super) fn load_drawings(
        &self,
        c: &mut Chapter,
        cases: &[ReportLoad<'_>],
        plans: &[frames::Frame<'_>],
    ) {
        let mut number = 0;
        for (i, entry) in cases.iter().enumerate() {
            let l = entry.case;
            let Some(req) = entry.distribution else {
                if entry.requirement.is_none() {
                    c.note(format!(
                        "荷重 #{} {}　区分未指定。特殊荷重・土圧等への該当を要確認",
                        l.id.0, l.name
                    ));
                }
                continue;
            };
            let label = format!("荷重 #{} {}", l.id.0, l.name);
            let mut missing = Vec::new();
            for (j, n) in l.nodal.iter().enumerate() {
                if !plans.iter().any(|v| v.nodes.contains_key(&n.node)) {
                    missing.push(format!("節点 #{} 明細{}", n.node.0, j + 1));
                }
            }
            for (j, m) in l.member.iter().enumerate() {
                if !plans.iter().any(|v| v.members.contains_key(&m.elem)) {
                    missing.push(format!("部材 #{} 明細{}", m.elem.0, j + 1));
                }
            }
            if !missing.is_empty() || l.nodal.is_empty() && l.member.is_empty() {
                let reason = if missing.is_empty() {
                    "荷重明細なし".to_owned()
                } else {
                    format!("階・投影先なし　{}", missing.join("、"))
                };
                c.listing(req, None, &label, "荷重分布図", "図面未作成", reason)
                    .evidence_id = Some(format!("load-case-{i}"));
            }
            for v in plans {
                let mut f=Figure::new("loads",number+1,c,format!("{label}　{}",v.name),"current","生成時の入力。N は節点、M は載荷部材の識別位置。部材上の載荷範囲は明細の i 端距離を参照。鉛直材は両階に投影。");
                for (j, n) in l.nodal.iter().enumerate() {
                    if let Some(p) = v.nodes.get(&n.node) {
                        f.item(
                            Some(*p),
                            Ink::Positive,
                            format!("N{}", j + 1),
                            format!(
                                "節点 #{}　力 {} kN　モーメント {} kNm",
                                n.node.0,
                                display::vector(&n.values[..3], display::force),
                                display::vector(&n.values[3..], display::moment)
                            ),
                            Some(format!("load-case-{i}-node-{j}")),
                        );
                    }
                }
                for (j, m) in l.member.iter().enumerate() {
                    if let Some(points) = v.members.get(&m.elem) {
                        let force = match m.kind {
                            MemberLoadKind::Point { a, p } => {
                                format!("{a:.2} mm　{} kN", display::force(p))
                            }
                            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                                format!("{a:.2}～{b:.2} mm　{w1:.3}→{w2:.3} kN/m")
                            }
                        };
                        f.item(
                            Some(frames::center(points)),
                            Ink::Negative,
                            format!("M{}", j + 1),
                            format!("部材 #{}　方向 {:?}　{force}", m.elem.0, m.dir),
                            Some(format!("load-case-{i}-member-{j}")),
                        );
                    }
                }
                if !f.items.is_empty() {
                    v.draw(&mut f, self.model, false);
                    number += 1;
                    c.listed_figure(req, None, "荷重分布図", &f);
                    c.add_figure(f);
                }
            }
        }
    }
}
