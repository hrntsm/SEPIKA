use super::{
    column_range, height_reduction, verify_concrete_only_applicability, Panel, RcWallInput,
    WallCheckContext,
};
use crate::wall_check::{WallIssue, WallResult, WallSkipKind};
use crate::{CheckComponent, CheckKind, CheckResult};
use sepika_core::geom::vec3::{cross, dot, sub};
use sepika_core::ids::ElemId;
use sepika_core::model::{
    combined_opening_projection_mm, rc_wall_opening_assessment, wall_element_geometry,
    wall_is_seismic, ElementKind, Model, OpeningBar, WallElementGeometry, WallOpening,
    WallSideColumnBinding, WallSideColumnIndex, DIAPHRAGM_LEVEL_TOL_MM,
};
use sepika_core::section_shape::SectionShape;
use std::f64::consts::SQRT_2;

pub(super) fn excluded_neighbor(
    model: &Model,
    index: &WallSideColumnIndex,
    bindings: &[&WallSideColumnBinding],
) -> Option<ElemId> {
    for b in bindings {
        for other in index.bindings().iter().filter(|s| {
            s.column == b.column && s.wall != b.wall && dot(s.normal, b.normal).abs() > 1.0 - 1e-9
        }) {
            let Some(wall) = model.element(other.wall) else {
                continue;
            };
            if model
                .wall_attrs
                .iter()
                .any(|a| a.elem == other.wall && !a.slit.any() && !a.openings.is_empty())
                && !matches!(rc_wall_opening_assessment(wall,model),Ok(Some(a)) if a.meets_thresholds())
            {
                return Some(other.wall);
            }
        }
    }
    None
}

fn openings(model: &Model, id: ElemId) -> &[WallOpening] {
    model
        .wall_attrs
        .iter()
        .find(|a| a.elem == id)
        .map_or(&[], |a| &a.openings)
}

#[derive(Clone, Copy)]
struct Projection {
    width: f64,
    height: f64,
    nh: usize,
    nv: usize,
}

impl Projection {
    fn new(rects: &[[f64; 4]]) -> Self {
        let count = |d: usize| {
            let mut intervals: Vec<_> = rects.iter().map(|r| [r[d], r[d + 2]]).collect();
            intervals.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
            intervals.dedup();
            if intervals.windows(2).any(|p| p[1][0] < p[0][1]) {
                rects.len()
            } else {
                intervals.len()
            }
        };
        Self {
            width: combined_opening_projection_mm(rects, 0),
            height: combined_opening_projection_mm(rects, 1),
            nh: count(0),
            nv: count(1),
        }
    }
}

pub(super) struct Layout {
    pub(super) detail: String,
    all: Projection,
    h: f64,
    extra_row: bool,
}

fn rectangles(
    model: &Model,
    id: ElemId,
    g: &WallElementGeometry,
    axis: [f64; 3],
) -> Result<Vec<[f64; 4]>, WallIssue> {
    let forward = dot(axis, g.ex_bottom) > 0.0;
    let x = dot(
        axis,
        model
            .node(g.bottom[0])
            .ok_or_else(|| WallSkipKind::MissingInput.issue("壁始端不足"))?
            .coord,
    );
    openings(model, id)
        .iter()
        .map(|o| {
            let [a, z, b, t] = o.rect().ok_or_else(|| {
                WallSkipKind::MissingInput.issue("開口位置・寸法が不足しています")
            })?;
            Ok(if forward {
                [x + a, z, x + b, t]
            } else {
                [x - b, z, x - a, t]
            })
        })
        .collect()
}

fn horizontal_ranges(rects: &[[f64; 4]]) -> Vec<[f64; 2]> {
    let mut ranges: Vec<_> = rects.iter().map(|r| [r[0], r[2]]).collect();
    ranges.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    ranges
}

/// 無開口階でも、上下に続く壁に開口があれば開口の対応が成立しない。
pub(super) fn check_solid_storey(model: &Model, panels: &[Panel]) -> Result<(), WallIssue> {
    if !model.wall_attrs.iter().any(|a| !a.openings.is_empty()) {
        return Ok(());
    }
    let mut visited = std::collections::BTreeSet::new();
    let mut pending: Vec<_> = panels.iter().map(|p| p.id).collect();
    let axis = panels[0].geometry.ex_bottom;
    let normal = cross(axis, [0.0, 0.0, 1.0]);
    let tol = DIAPHRAGM_LEVEL_TOL_MM;
    let walls: Vec<_> = model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Wall)
        .filter_map(|e| Some((e, wall_element_geometry(e, model)?)))
        .filter(|(_, g)| dot(axis, g.ex_bottom).abs() >= 1.0 - 1e-9)
        .collect();
    while let Some(id) = pending.pop() {
        if !visited.insert(id) {
            continue;
        }
        let Some((_, g)) = walls.iter().find(|(e, _)| e.id == id) else {
            continue;
        };
        for (e, other) in &walls {
            if visited.contains(&e.id) {
                continue;
            }
            let (delta, width) = if (g.top_center[2] - other.bottom_center[2]).abs() <= tol {
                (
                    sub(g.top_center, other.bottom_center),
                    g.lw_top + other.lw_bottom,
                )
            } else if (g.bottom_center[2] - other.top_center[2]).abs() <= tol {
                (
                    sub(g.bottom_center, other.top_center),
                    g.lw_bottom + other.lw_top,
                )
            } else {
                continue;
            };
            if dot(normal, delta).abs() > tol || dot(axis, delta).abs() >= width / 2.0 - tol {
                continue;
            }
            if !openings(model, e.id).is_empty() {
                return Err(WallSkipKind::NotApplicable.issue(format!(
                    "無開口階と壁 ID {} の開口水平範囲が上下階で一致しません",
                    e.id.0
                )));
            }
            if wall_is_seismic(e, model) {
                pending.push(e.id);
            }
        }
    }
    Ok(())
}

type Storey = Vec<(ElemId, WallElementGeometry)>;

fn adjacent(model: &Model, row: &Storey, above: bool) -> Result<Storey, WallIssue> {
    let axis = row[0].1.ex_bottom;
    let normal = cross(axis, [0.0, 0.0, 1.0]);
    let origin = if above {
        row[0].1.top_center
    } else {
        row[0].1.bottom_center
    };
    let edge = |g: &WallElementGeometry| if above { g.top } else { g.bottom };
    let mut low = f64::INFINITY;
    let mut high = f64::NEG_INFINITY;
    for (_, g) in row {
        for n in edge(g) {
            let x = dot(axis, model.node(n).unwrap().coord);
            low = low.min(x);
            high = high.max(x);
        }
    }
    let tol = DIAPHRAGM_LEVEL_TOL_MM;
    let mut found = Vec::new();
    let mut matched = std::collections::BTreeSet::new();
    for wall in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Wall)
    {
        let Some(g) = wall_element_geometry(wall, model) else {
            continue;
        };
        let (near, center) = if above {
            (g.bottom, g.bottom_center)
        } else {
            (g.top, g.top_center)
        };
        let delta = sub(center, origin);
        if delta[2].abs() > tol
            || dot(normal, delta).abs() > tol
            || dot(axis, g.ex_bottom).abs() < 1.0 - 1e-9
        {
            continue;
        }
        let [x, y] = near.map(|n| dot(axis, model.node(n).unwrap().coord));
        if x.min(y) > high + tol || x.max(y) < low - tol {
            continue;
        }
        let paired = row
            .iter()
            .find(|(_, p)| edge(p) == near || edge(p) == [near[1], near[0]]);
        let Some((id, p)) = paired else {
            if x.min(y) < high - tol && x.max(y) > low + tol {
                return Err(WallSkipKind::InvalidInput.issue("上下階で外端・中柱が一致しません"));
            }
            if wall_is_seismic(wall, model) {
                found.push((wall.id, g));
            }
            continue;
        };
        if !matched.insert(*id)
            || !wall_is_seismic(wall, model)
            || g.h <= tol
            || (g.lw_bottom - g.lw_top).abs() > 1e-8 * g.lw_bottom
            || (dot(axis, sub(g.top_center, g.bottom_center))).abs() > 1e-8 * g.h
            || dot(normal, sub(g.top_center, g.bottom_center)).abs() > 1e-8 * g.h
        {
            return Err(
                WallSkipKind::NotApplicable.issue("上下階の連続壁の範囲・形状を確認できません")
            );
        }
        if horizontal_ranges(&rectangles(model, *id, p, axis)?)
            != horizontal_ranges(&rectangles(model, wall.id, &g, axis)?)
        {
            return Err(WallSkipKind::NotApplicable.issue(format!(
                "壁 ID {} と {} の開口水平範囲が上下階で一致しません",
                id.0, wall.id.0
            )));
        }
        found.push((wall.id, g));
    }
    if matched.is_empty() {
        return Ok(Vec::new());
    }
    if matched.len() != row.len()
        || found.len() != row.len()
        || found.iter().any(|(_, g)| (g.h - found[0].1.h).abs() > tol)
    {
        return Err(WallSkipKind::InvalidInput.issue("上下階で連続壁の外端・中柱が一致しません"));
    }
    Ok(found)
}

impl Layout {
    pub(super) fn resolve(
        context: &WallCheckContext<'_>,
        panels: &[Panel],
        input: &mut RcWallInput,
    ) -> Result<Self, WallIssue> {
        let model = context.model;
        let axis = panels[0].geometry.ex_bottom;
        let mut row = Vec::new();
        let mut descriptions = Vec::new();
        let mut rects = Vec::new();
        let mut height = None;
        for p in panels {
            let wall = model.element(p.id).unwrap();
            let g = wall_element_geometry(wall, model)
                .ok_or_else(|| WallSkipKind::MissingInput.issue("壁幾何不足"))?;
            if let Some(a) = rc_wall_opening_assessment(wall, model)? {
                if !a.meets_thresholds() || height.is_some_and(|h| h != a.standard.wall_height_mm) {
                    return Err(WallSkipKind::InvalidInput
                        .issue(format!("壁 ID {} の開口条件または階高が不整合です", p.id.0)));
                }
                height = Some(a.standard.wall_height_mm);
                descriptions.push(format!("壁 ID {} {}", p.id.0, a.description()));
            }
            rects.extend(rectangles(model, p.id, &g, axis)?);
            row.push((p.id, g));
        }
        let h = height.ok_or_else(|| WallSkipKind::InvalidInput.issue("開口の階高が未確定です"))?;
        let all = Projection::new(&rects);
        if all.width >= input.l || all.height >= h {
            return Err(
                WallSkipKind::InvalidInput.issue("開口投影後の残り長さ・高さが正となりません")
            );
        }
        let mut lower = adjacent(model, &row, false)?;
        let no_lower = lower.is_empty();
        while !lower.is_empty() {
            lower = adjacent(model, &lower, false)?;
        }
        let mut sum = all.height;
        let mut single = true;
        loop {
            let next = adjacent(model, &row, true)?;
            if next.is_empty() {
                break;
            }
            single = false;
            let mut upper = Vec::new();
            for (id, g) in &next {
                upper.extend(rectangles(model, *id, g, axis)?);
            }
            sum += combined_opening_projection_mm(&upper, 1);
            row = next;
        }
        let mut ratios = Vec::new();
        for p in panels {
            let (_, top) = row
                .iter()
                .find(|(_, g)| dot(axis, sub(g.top_center, p.geometry.bottom_center)).abs() < 1e-7)
                .ok_or_else(|| WallSkipKind::InvalidInput.issue("最上階の枠梁を特定できません"))?;
            ratios.push(height_reduction(
                model,
                &p.geometry,
                top.top,
                top.top_center,
                sum,
            )?);
        }
        let (r3, base) = ratios[0];
        if ratios
            .iter()
            .any(|&(r, b)| (r - r3).abs() > 1e-10 || b != base)
        {
            return Err(
                WallSkipKind::InvalidInput.issue("スパン間で上下枠の高さ基準が一致しません")
            );
        }
        let (r1, r2) = sepika_core::model::RcWallOpeningProjection {
            opening_width_mm: all.width,
            opening_height_mm: all.height,
            wall_length_mm: input.l,
            wall_height_mm: h,
        }
        .reduction_factors();
        input.opening_reduction = r1.min(r2).min(r3);
        let detail=format!("{}、全体投影 {:.1}×{:.1} mm、Σhop={sum:.1} mm、r1={r1:.6} r2={r2:.6} r3={r3:.6}、有効範囲・定着・壁筋の径と間隔等は設計者確認",descriptions.join("、"),all.width,all.height);
        Ok(Self {
            detail,
            all,
            h,
            extra_row: no_lower && (single || !base),
        })
    }
}

type Products = [Option<f64>; 2];

fn products(model: &Model, id: ElemId) -> Products {
    let wall = model.element(id).unwrap();
    let Some(SectionShape::RcWall {
        pwv_ratio,
        pwh_ratio,
        ..
    }) = model.element_section(wall).and_then(|s| s.shape.as_ref())
    else {
        return [None; 2];
    };
    let product = |ratio: Option<f64>, mat: Option<&sepika_core::model::Material>| {
        let ratio = ratio.filter(|p| p.is_finite() && *p >= 0.0)?;
        let mat = mat?;
        let (_, ft) = sepika_core::material_grade::rebar_tension_limits(&mat.name, 0.0)?;
        (mat.category == sepika_core::model::MaterialCategory::Rebar
            && mat.name.starts_with("SD")
            && mat.fy == Some(ft))
        .then_some(ratio * ft)
    };
    [
        product(*pwv_ratio, model.element_rebar_material(wall)),
        product(*pwh_ratio, model.element_shear_rebar_material(wall)),
    ]
}

#[derive(Default)]
struct Report {
    components: Vec<CheckComponent>,
    issues: Vec<WallIssue>,
    provisions: crate::rc::ProvisionCheck,
}

impl Report {
    fn compare(
        &mut self,
        kind: CheckKind,
        label: String,
        demand: f64,
        resistance: f64,
        unit: &str,
    ) {
        let detail = if unit.is_empty() {
            format!("{label} 下限={demand:.5} 指定={resistance:.5}")
        } else {
            format!("{label} 必要={demand:.2} {unit} 許容={resistance:.2} {unit}")
        };
        if !demand.is_finite() || !resistance.is_finite() || resistance < 0.0 {
            self.issues
                .push(WallSkipKind::InvalidInput.issue(format!("{label} の値が不正です")));
            return;
        }
        let ratio = if demand == 0.0 {
            0.0
        } else if resistance == 0.0 {
            self.provisions
                .errors
                .push(format!("{detail}、抵抗なし（不足）"));
            return;
        } else {
            demand / resistance
        };
        self.components.push(CheckComponent {
            section: None,
            kind,
            ratio,
            detail: format!("{detail} 検定比={ratio:.4}"),
        });
    }

    fn finish(self, outcome: WallResult) -> WallResult {
        let mut kind = outcome
            .as_ref()
            .err()
            .map_or(WallSkipKind::InvalidInput, |issue| issue.kind);
        if self
            .issues
            .iter()
            .any(|issue| issue.kind == WallSkipKind::MissingInput)
        {
            kind = WallSkipKind::MissingInput;
        }
        let mut row = match outcome {
            Ok(row) => row,
            Err(WallIssue { reason, .. }) => CheckResult {
                basis: "RC規準19条 開口補強".into(),
                detail: reason,
                components: vec![],
            },
        };
        let shear_missing = row.components.is_empty();
        row.components.extend(self.components);
        row.components.extend(self.provisions.provision_component());
        if !self.issues.is_empty() || shear_missing {
            row.detail.push_str(&format!(
                "、開口付き連続壁の未確認事項 {}",
                self.issues
                    .iter()
                    .map(|issue| issue.reason.as_str())
                    .collect::<Vec<_>>()
                    .join("、")
            ));
            if row.ok() {
                return Err(kind.issue(format!(
                    "{}、{}",
                    row.detail,
                    row.components
                        .iter()
                        .map(|c| c.detail.as_str())
                        .collect::<Vec<_>>()
                        .join("、")
                )));
            }
        }
        Ok(row)
    }
}

struct Scope {
    name: &'static str,
    q: f64,
    l: f64,
    projection: Projection,
    products: Products,
}

impl Layout {
    fn check_scope(&self, report: &mut Report, label: &str, o: &WallOpening, t: f64, scope: Scope) {
        let Scope {
            name,
            q,
            l,
            projection,
            products,
        } = scope;
        let Some(r) = &o.reinforcement else { return };
        let h = self.h;
        let net = [l - projection.width, h - projection.height];
        let divisors = [
            projection.nh + 1,
            projection.nv + usize::from(self.extra_row),
        ];
        let tension =
            |bars: &[OpeningBar]| bars.iter().filter_map(OpeningBar::tension_n).sum::<f64>();
        let moments = [o.height * q / 2.0, o.width * h / l * q / 2.0];
        for (corner, position) in ["左下", "右下", "左上", "右上"].iter().enumerate() {
            let prefix = format!("{label} {name} QD={q:.1} N {position}");
            let diagonal = tension(&r.diagonals[corner]);
            report.compare(
                CheckKind::Shear,
                format!("{prefix} (19.13)"),
                (o.width + o.height) * q / (2.0 * SQRT_2 * l),
                diagonal + tension(&r.corner_bars[corner]) / SQRT_2,
                "N",
            );
            for (d, edge) in [corner % 2, 2 + corner / 2].into_iter().enumerate() {
                let Some(product) = products[d] else { continue };
                let added = net[d] * (diagonal / SQRT_2 + tension(&r.edges[edge]));
                let wall = t * net[d].powi(2) * product / (4.0 * divisors[d] as f64);
                report.compare(
                    CheckKind::Bending,
                    format!(
                        "{prefix} (19.{}) {}辺 p・ft={product:.5} 分母係数={}",
                        14 + d,
                        ["左", "右", "下", "上"][edge],
                        divisors[d]
                    ),
                    moments[d],
                    added + wall,
                    "N·mm",
                );
            }
        }
    }

    pub(super) fn check(
        &self,
        context: &WallCheckContext<'_>,
        panels: &[Panel],
        input: &RcWallInput,
        end: usize,
        outcome: WallResult,
    ) -> WallResult {
        let mut report = Report::default();
        let model = context.model;
        let all_products = panels
            .iter()
            .map(|p| products(model, p.id))
            .fold([Some(f64::INFINITY); 2], |a, b| {
                [0, 1].map(|i| a[i].zip(b[i]).map(|(x, y)| x.min(y)))
            });
        for p in panels {
            let label = format!("壁 ID {}", p.id.0);
            let bars = products(model, p.id);
            if !p.span.ratio_confirmed || bars.contains(&None) {
                report.issues.push(WallSkipKind::InvalidInput.issue(format!(
                    "{label} の縦横筋比・材種または下限を確認できません"
                )));
            }
            if let Err(issue) = verify_concrete_only_applicability(model, &p.geometry, input.t) {
                report.issues.push(issue.prefixed(&format!("{label} ")));
            }
            let list = openings(model, p.id);
            let local = Projection::new(
                &list
                    .iter()
                    .filter_map(WallOpening::rect)
                    .collect::<Vec<_>>(),
            );
            let mut double = None;
            for (i, o) in list.iter().enumerate() {
                let label = format!("{label} 開口{}", i + 1);
                if let Err(reason) = check_columns(context, p, o, &mut report) {
                    report.issues.push(reason.prefixed(&format!("{label} ")));
                }
                let Some(r) = &o.reinforcement else {
                    report
                        .issues
                        .push(WallSkipKind::MissingInput.issue(format!("{label} の補強筋未入力")));
                    continue;
                };
                if let Err(reason) = o.validate() {
                    report
                        .issues
                        .push(WallSkipKind::InvalidInput.issue(format!("{label} {reason}")));
                    continue;
                }
                if input.t >= 200.0 && !r.double_layer {
                    report
                        .provisions
                        .errors
                        .push(format!("{label} 壁厚200 mm以上で単配筋"));
                }
                if double
                    .replace(r.double_layer)
                    .is_some_and(|v| v != r.double_layer)
                {
                    report.issues.push(
                        WallSkipKind::InvalidInput
                            .issue(format!("{label} 単配筋・複配筋の指定と壁厚が不整合")),
                    );
                }
                let count = if r.double_layer { 2 } else { 1 };
                for (side, edge) in r.edges.iter().enumerate() {
                    if edge.iter().any(|b| b.size.designation_number() < 13.0)
                        || edge.iter().map(|b| u64::from(b.count)).sum::<u64>() < count
                    {
                        report.provisions.errors.push(format!(
                            "{label} {}辺 {count}-D13以上を確認できません",
                            ["左", "右", "下", "上"][side]
                        ));
                    }
                }
                if input.long_term {
                    continue;
                }
                let total = p.span.total[end];
                let q = match (p.span.gravity_forces, context.safety) {
                    (Some(ql), Some(Ok(source))) => ql[end] + source.factor * (total - ql[end]),
                    (None, None) => total,
                    _ => {
                        report.issues.push(
                            WallSkipKind::MissingInput.issue(format!("{label} 長期成分不足")),
                        );
                        continue;
                    }
                };
                for scope in [
                    Scope {
                        name: "全体",
                        q: input.q_design.abs(),
                        l: input.l,
                        projection: self.all,
                        products: all_products,
                    },
                    Scope {
                        name: "スパン",
                        q: q.abs(),
                        l: p.span.input.l,
                        projection: local,
                        products: bars,
                    },
                ] {
                    self.check_scope(&mut report, &label, o, input.t, scope);
                }
            }
        }
        report.finish(outcome)
    }
}

fn check_columns(
    context: &WallCheckContext<'_>,
    panel: &Panel,
    o: &WallOpening,
    report: &mut Report,
) -> Result<(), WallIssue> {
    let model = context.model;
    let g = &panel.geometry;
    let [left, _, right, _] = o
        .rect()
        .ok_or_else(|| WallSkipKind::MissingInput.issue("開口位置不足"))?;
    for binding in context.side_columns.get().unwrap().wall_bindings(panel.id) {
        let column = model
            .element(binding.column)
            .ok_or_else(|| WallSkipKind::MissingInput.issue("柱不足"))?;
        let [a, b] = column_range(model, column, g.ex_bottom)?;
        let distance = if binding.side == 0 {
            left - b
        } else {
            g.lw_bottom + a - right
        };
        if distance < 0.0 {
            return Err(WallSkipKind::InvalidInput.issue("開口が側柱と重なります"));
        }
        if distance < 300.0 {
            let (_, _, pw) = super::column_properties(model, column, g.ex_bottom)?;
            report.compare(
                CheckKind::Provision,
                format!("近接柱 ID {} 距離 {distance:.1} mm 帯筋比", column.id.0),
                0.004,
                pw,
                "",
            );
        }
    }
    Ok(())
}
