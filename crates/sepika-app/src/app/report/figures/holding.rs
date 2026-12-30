use super::*;
use crate::app::calculation_records::HoldingRecord;
use sepika_core::ids::ElemId;
use sepika_job::holding::{HoldingEvidence, HoldingHistory, PointRecord};
use sepika_solver::{
    nonlinear::pushover::{HingeLevel, MechanismType},
    statics::analysis::SeismicDir,
};
use std::collections::BTreeMap;

impl From<&PointRecord> for Evaluation {
    fn from(p: &PointRecord) -> Self {
        Self {
            run_id: p.run_id.clone(),
            purpose: p.purpose,
            step: p.step,
        }
    }
}

impl HoldingRecord {
    pub(in crate::app::report) fn trace_id(&self, run: usize, step_index: usize) -> String {
        format!("t{:?}{:?}-{run}-{step_index}", self.direction, self.sign)
    }

    fn required_shear(&self, layer: usize, name: &str) -> Option<RequiredShear> {
        let e = self.details.evaluation.as_ref()?;
        let qun_n = match e.layers.iter().find(|l| l.layer == layer) {
            Some(l) => l.comparison.as_ref().ok()?.1.qun_n,
            None => {
                let story = self.details.noncollapsed.iter().find(|s| {
                    s.layer == layer
                        && s.direction == self.direction
                        && s.sign == self.sign
                        && s.run_id == e.ds.run_id
                        && s.step == e.ds.step
                })?;
                *story.design.as_ref().ok()?.qun_n.as_ref().ok()?
            }
        };
        (qun_n.is_finite() && qun_n > 0.).then(|| RequiredShear {
            layer,
            name: name.into(),
            qun_kn: sepika_core::units::to_display::force_kn(qun_n),
        })
    }

    pub(in crate::app::report) fn story_curves(&self, c: &mut Chapter, number: &mut usize) {
        let evaluation = self.details.evaluation.as_ref();
        let Some(history) = evaluation
            .and_then(|e| e.history.as_ref())
            .or(self.details.unevaluated.as_ref())
        else {
            return;
        };
        if history.layers.is_empty() || history.series.is_empty() {
            return;
        }
        *number += 1;
        let mut f = Figure::new(
            "holding",
            *number,
            c,
            format!(
                "各階の荷重変形関係　{:?}方向 {}　{}",
                self.direction,
                self.sign.label(),
                if evaluation.is_some() {
                    "確定応答"
                } else {
                    "評価点未選定"
                }
            ),
            &self.settings_id,
            if evaluation.is_none() {
                "両軸は絶対値　評価点未選定　欠測区間は接続しません"
            } else if history.series.len() > 1 {
                "両軸は絶対値　実線・丸はDs用、破線・四角はQu用。欠測区間は接続しません"
            } else {
                "両軸は絶対値　丸はDs用、四角はQu用の評価点。同一ステップでは重ねて表示"
            },
        );
        f.sources.clone_from(&self.sources);
        f.axes(
            HorizontalAxis::Number("代表節点の層間変位 (mm)"),
            "層せん断力 (kN)",
        );
        f.plot.as_mut().unwrap().absolute_response = Some(AbsoluteResponse {
            qun: history
                .layers
                .iter()
                .enumerate()
                .filter_map(|(i, (name, _))| self.required_shear(i, name))
                .collect(),
        });
        let points = evaluation
            .into_iter()
            .flat_map(|e| [("Ds", &e.ds), ("Qu", &e.capacity)])
            .collect::<Vec<_>>();
        f.evaluations = points.iter().map(|(_, p)| Evaluation::from(*p)).collect();
        for (i, run) in history.series.iter().enumerate() {
            if !run.missing_steps.is_empty() {
                f.gaps.push(format!(
                    "実行 {}　欠測 step {:?}",
                    run.run_id, run.missing_steps
                ));
            }
            let selected = points
                .iter()
                .filter(|(_, p)| p.run_id == run.run_id)
                .collect::<Vec<_>>();
            for (purpose, p) in &selected {
                if !run.steps.iter().any(|s| s.step == p.step) {
                    f.gaps
                        .push(format!("{purpose} step {} の応答は未記録", p.step));
                }
            }
            let index = |label: &str| {
                selected
                    .iter()
                    .find(|(purpose, _)| *purpose == label)
                    .and_then(|(_, p)| run.steps.iter().position(|s| s.step == p.step))
            };
            for (layer, (name, [bottom, top])) in history.layers.iter().enumerate() {
                let height_mm = top - bottom;
                let mut previous = None;
                f.plot.as_mut().unwrap().curves.push(StoryCurve {
                    layer,
                    name: name.clone(),
                    run_id: run.run_id.clone(),
                    start: f.items.len(),
                    count: run.steps.len(),
                    ds_index: index("Ds"),
                    qu_index: index("Qu"),
                });
                for (k, s) in run.steps.iter().enumerate() {
                    let xy = s
                        .stories
                        .get(layer)
                        .and_then(|v| {
                            Some([
                                v.angle_rad? * height_mm,
                                sepika_core::units::to_display::force_kn(v.shear_n?),
                            ])
                        })
                        .filter(|p| height_mm > 0. && p.iter().all(|v| v.is_finite()));
                    let marks = selected
                        .iter()
                        .filter(|(_, p)| p.step == s.step)
                        .map(|(label, _)| *label)
                        .collect::<Vec<_>>()
                        .join("・");
                    let detail = xy.map_or_else(
                        || "層の応答が未記録".to_owned(),
                        |[x, y]| {
                            format!(
                                "{} mm　{} kN　{marks}",
                                display::fixed(x.abs(), 3),
                                display::fixed(y.abs(), 2)
                            )
                        },
                    );
                    f.sample(
                        xy,
                        xy.is_some() && previous == Some(s.step),
                        !marks.is_empty(),
                        Ink::Story(layer),
                        (format!("{name} step {}", s.step), detail),
                        &self.trace_id(i, k),
                    );
                    previous = xy.and_then(|_| s.step.checked_add(1));
                }
            }
        }
        c.add_figure(f);
    }

    fn response_drawings(
        &self,
        c: &mut Chapter,
        history: &HoldingHistory,
        e: Option<&HoldingEvidence>,
        figure: &mut impl FnMut(&Chapter, String, &'static str) -> Figure,
    ) {
        let points = e
            .map(|e| vec![("Ds", &e.ds), ("Qu", &e.capacity)])
            .unwrap_or_default();
        for (i, run) in history.series.iter().enumerate() {
            let scope = if points.is_empty() {
                "確定履歴・評価点未選定".into()
            } else {
                points
                    .iter()
                    .filter(|(_, p)| p.run_id == run.run_id)
                    .map(|(name, p)| format!("{name} step {}", p.step))
                    .collect::<Vec<_>>()
                    .join(" ／ ")
            };
            for layer in std::iter::once(None).chain((0..history.layers.len()).map(Some)) {
                let (title, x, y) = if let Some(j) = layer {
                    (
                        format!("{}　層せん断力－層間変形角", history.layers[j].0),
                        HorizontalAxis::Drift("代表節点の層間変形角 (rad)"),
                        "層せん断力 (kN)",
                    )
                } else {
                    (
                        "荷重変形関係".into(),
                        HorizontalAxis::Number("屋上変位 (mm)"),
                        "ベースシア (kN)",
                    )
                };
                let mut f = figure(
                    c,
                    format!("{title}　{scope}"),
                    if points.is_empty() {
                        "両軸は絶対値　記録のない区間は接続しない"
                    } else {
                        "両軸は絶対値　◎ 評価点（Ds判定用・Qu比較用）　記録のない区間は接続しない"
                    },
                );
                f.axes(x, y);
                // ベースシアと最下層の層力が異なるモデルでは、屋上変位図に層のQunを転記しない。
                let reference_layer = layer.or_else(|| {
                    run.steps
                        .iter()
                        .all(|s| {
                            s.stories
                                .first()
                                .and_then(|v| v.shear_n)
                                .is_some_and(|q| (q - s.base_n).abs() <= 1e-8 * q.abs().max(1.))
                        })
                        .then_some(0)
                });
                let qun =
                    reference_layer.and_then(|j| self.required_shear(j, &history.layers.get(j)?.0));
                f.plot.as_mut().unwrap().absolute_response = Some(AbsoluteResponse {
                    qun: qun.into_iter().collect(),
                });
                f.evaluations = points
                    .iter()
                    .filter(|(_, p)| p.run_id == run.run_id)
                    .map(|(_, p)| Evaluation::from(*p))
                    .collect();
                if !run.missing_steps.is_empty() {
                    f.gaps
                        .push(format!("確定履歴の照合不能　step {:?}", run.missing_steps));
                }
                let mut previous = None;
                for (k, s) in run.steps.iter().enumerate() {
                    let marks = points
                        .iter()
                        .filter(|(_, p)| p.run_id == run.run_id && p.step == s.step)
                        .map(|(name, _)| *name)
                        .collect::<Vec<_>>()
                        .join("・");
                    let xy = match layer {
                        None => Some([s.roof_mm, s.base_n]),
                        Some(j) => s
                            .stories
                            .get(j)
                            .and_then(|v| Some([v.angle_rad?, v.shear_n?])),
                    }
                    .map(|[x, n]| [x, sepika_core::units::to_display::force_kn(n)]);
                    let detail = xy.map_or_else(
                        || "層の応答が未記録".into(),
                        |[u, v]| {
                            format!(
                                "{} {}　{y} {}",
                                x.label(),
                                x.format(u.abs(), |v| display::fixed(v, 3)),
                                display::fixed(v.abs(), 2)
                            )
                        },
                    );
                    let marked = !marks.is_empty();
                    let join = previous == Some(s.step) && xy.is_some();
                    f.sample(
                        xy,
                        join,
                        marked,
                        if marked { Ink::Brace } else { Ink::Positive },
                        (format!("step {} {marks}", s.step), detail),
                        &self.trace_id(i, k),
                    );
                    previous = xy.and_then(|_| s.step.checked_add(1));
                }
                for (name, p) in &points {
                    if p.run_id == run.run_id && !run.steps.iter().any(|s| s.step == p.step) {
                        f.gaps
                            .push(format!("{name} step {} の応答は未記録", p.step));
                    }
                }
                if layer.is_some() {
                    c.listed_figure("U13", Some(self.direction), "層せん断力－層間変形角", &f)
                        .evidence_id = Some(self.evidence_id.clone());
                }
                c.add_figure(f);
            }
        }
    }

    pub(in crate::app::report) fn holding_drawings(
        &self,
        c: &mut Chapter,
        e: Option<&HoldingEvidence>,
        number: &mut usize,
    ) {
        let label = format!(
            "{:?}方向 {}　{}",
            self.direction,
            self.sign.label(),
            if self.reason.is_some() {
                "採用保留"
            } else {
                "採用"
            }
        );
        let mut figure = |c: &Chapter, title: String, legend| {
            *number += 1;
            let mut f = Figure::new(
                "holding",
                *number,
                c,
                format!("{title}　{label}"),
                &self.settings_id,
                legend,
            );
            f.sources.clone_from(&self.sources);
            f
        };
        let Some(e) = e else {
            if let Some(history) = &self.details.unevaluated {
                self.response_drawings(c, history, None, &mut figure);
            }
            return;
        };
        let mut f = figure(
            c,
            "保有水平耐力 Qu・必要保有水平耐力 Qun".into(),
            "各層の評価点での比較　青 Qu　赤 Qu（耐力不足）　◎ Qun　判定は記録値",
        );
        f.axes(HorizontalAxis::Number("水平耐力 (kN)"), "層番号（下から）");
        f.evaluations = vec![(&e.ds).into(), (&e.capacity).into()];
        for (j, l) in e.layers.iter().enumerate() {
            let id = format!("comparison-{}-{j}", self.evidence_id);
            let layer = l.layer + 1;
            f.level(layer as f64);
            match &l.comparison {
                Ok((_, v)) => {
                    let [rs, re] = v.shape.ratios();
                    let state = if v.ok {
                        "必要耐力以上"
                    } else {
                        "耐力不足"
                    };
                    f.sample(
                        Some([
                            sepika_core::units::to_display::force_kn(v.qu_n),
                            layer as f64,
                        ]),
                        false,
                        false,
                        if v.ok { Ink::Pass } else { Ink::Fail },
                        (
                            format!("層{layer} Qu"),
                            format!("{} kN　{state}", display::force(v.qu_n)),
                        ),
                        &id,
                    );
                    f.sample(
                        Some([
                            sepika_core::units::to_display::force_kn(v.qun_n),
                            layer as f64,
                        ]),
                        true,
                        true,
                        Ink::Displaced,
                        (
                            format!("層{layer} Qun"),
                            format!(
                                "{} kN　Ds {}　Rs {rs}　Re {re}　Fes {}",
                                display::force(v.qun_n),
                                v.ds,
                                v.shape.fes()
                            ),
                        ),
                        &id,
                    );
                }
                Err(reason) => f.sample(
                    None,
                    false,
                    false,
                    Ink::Unknown,
                    (format!("層{layer}"), reason.clone()),
                    &id,
                ),
            }
        }
        c.listed_figure("U09", Some(self.direction), "Qu・Qun 比較図", &f)
            .evidence_id = Some(self.evidence_id.clone());
        c.add_figure(f);
        for (field, name, p) in [
            ("ds", "Ds判定用", &e.ds),
            ("capacity", "保有耐力比較用", &e.capacity),
        ] {
            let title = format!("外力分布図　{name} step {}", p.step);
            let target = format!("{field}-{}", self.evidence_id);
            if !p.forces.iter().any(Result::is_ok) {
                c.listing(
                    "U07",
                    Some(self.direction),
                    format!("{title}　{label}"),
                    "上層外力分布",
                    "図面未作成",
                    "層別外力の記録なし",
                )
                .evidence_id = Some(target);
                continue;
            }
            let mut f = figure(
                c,
                title,
                "各層の切断面より上の外力合計（符号付き）。各階への作用力とは異なります。",
            );
            f.axes(HorizontalAxis::Number("上層外力 (kN)"), "層番号（下から）");
            f.evaluations.push(p.into());
            let mut previous = None;
            for (j, v) in p.forces.iter().enumerate() {
                let Ok(force) = v else {
                    f.gaps.push(format!("記録 {}　外力未算定", j + 1));
                    previous = None;
                    continue;
                };
                let layer = force.layer + 1;
                f.level(layer as f64);
                f.sample(
                    Some([
                        sepika_core::units::to_display::force_kn(force.external_n),
                        layer as f64,
                    ]),
                    previous == Some(force.layer),
                    false,
                    Ink::Positive,
                    (
                        format!("層{layer}"),
                        format!(
                            "上層外力 {} kN　基準外力 {} kN",
                            display::force(force.external_n),
                            display::force(force.reference_n)
                        ),
                    ),
                    &format!("{target}-external-{j}"),
                );
                previous = Some(layer);
            }
            c.listed_figure("U07", Some(self.direction), "上層外力分布", &f)
                .evidence_id = Some(target);
            c.add_figure(f);
        }
        let Some(history) = &e.history else {
            for (id, element) in [
                ("U10", "Ds判定用の部材応力図・ヒンジ図"),
                ("U12", "保有耐力比較用の部材応力図・ヒンジ図"),
                ("U13", "層せん断力－層間変形角"),
            ] {
                c.listing(
                    id,
                    Some(self.direction),
                    &label,
                    element,
                    "図面未作成",
                    "履歴・評価時の部材座標が未記録",
                )
                .evidence_id = Some(self.evidence_id.clone());
            }
            return;
        };
        self.response_drawings(c, history, Some(e), &mut figure);
        let projection = Projection::new(history, self.direction);
        for (field, name, p) in [
            ("ds", "Ds判定用", &e.ds),
            ("capacity", "保有耐力比較用", &e.capacity),
        ] {
            let id = if field == "ds" { "U10" } else { "U12" };
            let target = format!("{field}-{}", self.evidence_id);
            let mut view = |c: &Chapter, title: &str, legend| {
                let mut f = figure(c, format!("{title}　{name} step {}", p.step), legend);
                f.evaluations.push(p.into());
                projection.draw(&mut f);
                f
            };
            for (i, axis) in ["N (kN)", "Qy (kN)", "Qz (kN)", "My (kNm)", "Mz (kNm)"]
                .iter()
                .enumerate()
            {
                let mut forces = view(c,&format!("部材応力図 {axis}"),"加力方向への全体投影（重なりあり）　N は圧縮正の代表値　Q・M は両端の最大絶対値");
                projection.forces(&mut forces, p, &target, i, axis);
                c.listed_figure(id, Some(self.direction), "部材応力図", &forces)
                    .evidence_id = Some(target.clone());
                c.add_figure(forces);
            }
            let mut hinges = view(
                c,
                "ヒンジ図",
                "加力方向への全体投影　ひび割れ・降伏・終局は当該ステップで記録したヒンジレベル",
            );
            projection.hinges(&mut hinges, p, &target);
            c.listed_figure(id, Some(self.direction), "ヒンジ図", &hinges)
                .evidence_id = Some(target.clone());
            c.add_figure(hinges);
            if field == "ds" {
                let mechanism = match e.ds_mechanism {
                    MechanismType::Overall => "全体崩壊".into(),
                    MechanismType::Partial => "部分崩壊".into(),
                    MechanismType::StoryCollapse { layer } => format!("層崩壊　第{}層", layer + 1),
                };
                let mut f = view(
                    c,
                    &format!("崩壊形図　{mechanism}"),
                    "Ds判定時の記録　加力方向への全体投影　層崩壊では該当層の上下 FL を示す",
                );
                if let MechanismType::StoryCollapse { layer } = e.ds_mechanism {
                    if let Some((_, levels)) = history.layers.get(layer) {
                        for (level, name) in levels.iter().zip(["下端 FL", "上端 FL"]) {
                            f.shapes.push(Shape::Grid(1, *level, name.into()));
                        }
                    }
                }
                f.item(
                    None,
                    Ink::Member,
                    "崩壊形".into(),
                    mechanism,
                    Some(target.clone()),
                );
                projection.hinges(&mut f, p, &target);
                c.listed_figure("U08", Some(self.direction), "崩壊形図", &f)
                    .evidence_id = Some(target.clone());
                c.add_figure(f);
            }
        }
    }
}

struct Projection(BTreeMap<ElemId, Vec<Point>>);

impl Projection {
    fn new(history: &HoldingHistory, dir: SeismicDir) -> Self {
        let axis = usize::from(dir == SeismicDir::Y);
        Self(
            history
                .members_mm
                .iter()
                .map(|(id, points)| (*id, points.iter().map(|v| [v[axis], v[2]]).collect()))
                .collect(),
        )
    }
    fn draw(&self, f: &mut Figure) {
        for points in self.0.values().filter(|v| v.len() >= 2) {
            f.path(points.clone(), Ink::Member);
        }
    }
    fn position(&self, id: ElemId, xi: f64) -> Option<Point> {
        let [a, b] = self.0.get(&id)?.as_slice() else {
            return None;
        };
        if a == b {
            return None;
        }
        Some([a[0] + (b[0] - a[0]) * xi, a[1] + (b[1] - a[1]) * xi])
    }
    fn forces(&self, f: &mut Figure, p: &PointRecord, target: &str, component: usize, axis: &str) {
        if p.members.is_empty() {
            f.gaps.push("評価点の部材応答なし".into());
        }
        for (j, m) in p.members.iter().enumerate() {
            let pos = self.position(m.elem, 0.5);
            if pos.is_none() {
                f.gaps.push(format!("部材 #{}　配置外", m.elem.0));
            }
            let prefix = if pos.is_none() { "配置外　" } else { "" };
            let value = [m.axial, m.shear_strong, m.shear_weak, m.m_weak, m.m_strong][component];
            let shown = display::component(component, value);
            f.item(
                pos,
                Ink::Positive,
                shown.clone(),
                format!("{prefix}部材 #{}　{axis}　{shown}", m.elem.0),
                Some(format!("{target}-member-{j}")),
            );
        }
    }
    fn hinges(&self, f: &mut Figure, p: &PointRecord, target: &str) {
        if p.hinges.is_empty() {
            f.item(
                None,
                Ink::Reference,
                "事象なし".into(),
                "このステップのヒンジ事象の記録なし".into(),
                Some(target.into()),
            );
        }
        for (j, h) in p.hinges.iter().enumerate() {
            let (name, ink) = match h.level {
                HingeLevel::Crack => ("ひび割れ", Ink::Positive),
                HingeLevel::Yield => ("降伏", Ink::Brace),
                HingeLevel::Ultimate => ("終局", Ink::Fail),
            };
            let pos = self.position(h.elem, h.pos);
            if pos.is_none() {
                f.gaps.push(format!("部材 #{}　ヒンジ配置外", h.elem.0));
            }
            let prefix = if pos.is_none() { "配置外　" } else { "" };
            f.item(
                pos,
                ink,
                name.into(),
                format!(
                    "{prefix}部材 #{}　ξ={}　塑性率 {}",
                    h.elem.0, h.pos, h.ductility
                ),
                Some(format!("{target}-hinge-{j}")),
            );
        }
    }
}
