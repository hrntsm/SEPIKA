use super::*;
use sepika_core::model::{LoadCaseKind, MemberLoadKind};

impl Report<'_> {
    pub(in crate::app::report) fn load_drawings(&self, c: &mut Chapter) {
        let (views, _) = frames::frames(self.model, &self.model.axes);
        let mut number = 0;
        for (i, l) in self.model.load_cases.iter().enumerate() {
            let req = match l.kind {
                LoadCaseKind::Live | LoadCaseKind::LiveSeismic => "C18",
                LoadCaseKind::Snow => "C20",
                LoadCaseKind::Wind => "C21",
                LoadCaseKind::Other => match self
                    .info
                    .load_bases
                    .get(&l.id.0)
                    .filter(|b| b.matches(l))
                    .map(|b| b.category.as_str())
                {
                    Some("特殊荷重") => "C24",
                    Some("土圧・水圧等") => "C23",
                    _ => {
                        c.note(format!(
                            "荷重 #{} {}　区分未指定。特殊荷重・土圧等への該当を要確認",
                            l.id.0, l.name
                        ));
                        continue;
                    }
                },
                _ => continue,
            };
            let label = format!("荷重 #{} {}", l.id.0, l.name);
            let mut missing = Vec::new();
            for (j, n) in l.nodal.iter().enumerate() {
                if !views
                    .iter()
                    .any(|v| v.plan && v.nodes.contains_key(&n.node))
                {
                    missing.push(format!("節点 #{} 明細{}", n.node.0, j + 1));
                }
            }
            for (j, m) in l.member.iter().enumerate() {
                if !views
                    .iter()
                    .any(|v| v.plan && v.members.contains_key(&m.elem))
                {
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
            for v in views.iter().filter(|v| v.plan) {
                let mut f=Figure::new("loads",number+1,c,format!("{label}　{}",v.name),"current","生成時の入力。N は節点、M は載荷部材の識別位置。部材上の載荷範囲は明細の i 端距離を参照。鉛直材は両階に投影。");
                let mut drawn = false;
                for (j, n) in l.nodal.iter().enumerate() {
                    if let Some(p) = v.nodes.get(&n.node) {
                        f.item(
                            Some(*p),
                            Ink::Positive,
                            format!("N{}", j + 1),
                            format!(
                                "節点 #{}　力 {:?} N　モーメント {:?} N·mm",
                                n.node.0,
                                &n.values[..3],
                                &n.values[3..]
                            ),
                            Some(format!("load-case-{i}-node-{j}")),
                        );
                        drawn = true;
                    }
                }
                for (j, m) in l.member.iter().enumerate() {
                    if let Some(points) = v.members.get(&m.elem) {
                        let force = match m.kind {
                            MemberLoadKind::Point { a, p } => format!("{a} mm　{p} N"),
                            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                                format!("{a}～{b} mm　{w1}→{w2} N/mm")
                            }
                        };
                        f.item(
                            Some(frames::center(points)),
                            Ink::Negative,
                            format!("M{}", j + 1),
                            format!("部材 #{}　方向 {:?}　{force}", m.elem.0, m.dir),
                            Some(format!("load-case-{i}-member-{j}")),
                        );
                        drawn = true;
                    }
                }
                if drawn {
                    v.draw(&mut f, self.model, false);
                    number += 1;
                    c.listed_figure(req, None, "荷重分布図", &f);
                    c.add_figure(f);
                }
            }
        }
    }
}
