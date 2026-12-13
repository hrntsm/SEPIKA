//! 層指標（二次設計チェック）とレポート文字列の生成。GUI 非依存。

use sepika_core::ids::StoryId;
use sepika_core::model::{Layer, LoadCaseKind, Model, StoryLevelKind, EX_CASE_NAME, EY_CASE_NAME};
use sepika_core::units::to_display::{force_kn, length_m};
use sepika_core::wall_expand::{expand_wall_elements, model_has_wall_plates_to_expand};
use sepika_design_jp::secondary::evaluate_story_eccentricity;
use sepika_design_jp::secondary::holding_capacity::{eccentricity_ratio, fes, stiffness_ratios};
use sepika_design_jp::secondary::stiffness_ratio::{max_story_drift, DriftTarget, MemberDrift};
use sepika_solver::statics::analysis::{
    seismic_layer_resultants, SeismicDir, SeismicLayerResultant,
};
use sepika_solver::statics::linear::StaticOnce;

use crate::app::{App, ResultsBundle, StaticCaseKey, StaticKey};

const STORY_DRIFT_LIMIT: f64 = 1.0 / 200.0;

fn check_csv_fields(check: &sepika_design_jp::CheckResult) -> (String, &'static str, String) {
    let evaluation = crate::app::evaluate_check(check);
    if evaluation.complete {
        let ratio = evaluation.valid_max.unwrap();
        (
            format!("{ratio:.4}"),
            if ratio <= 1.0 { "OK" } else { "NG" },
            check.basis.clone(),
        )
    } else {
        (
            evaluation
                .known_ng
                .map(|ratio| format!("{ratio:.4}"))
                .unwrap_or_else(|| "-".into()),
            if evaluation.known_ng.is_some() {
                "NG（未評価あり）"
            } else {
                "未評価"
            },
            format!("{} {}", crate::app::INVALID_CHECK_COMPONENTS, check.basis),
        )
    }
}

/// 層ごとの二次設計指標（層間変形角・剛性率・偏心率・Fes）。
#[derive(Clone, Debug)]
pub struct StoryMetric {
    pub name: String,
    pub above_ground: bool,
    /// 階高 `[mm]`
    pub height: f64,
    /// 最大角を与える対象。Ok(None)は対象なし、Errは未計算又は内部不整合。
    pub drift: Result<Option<StoryDrift>, String>,
    /// 最大角を確定するために別途照査が必要な壁端と理由。
    pub drift_separate_checks: Vec<String>,
    /// 1/200以下か。既知の超過を除き、比較に必要な情報が不足する場合はNone。
    pub drift_ok: Option<bool>,
    /// 剛性率 Rs。算定不能時は対象と理由。
    pub rs: Result<f64, String>,
    /// Rs ≥ 0.6 か（令82条の6）。算定不能時は `None`。
    pub rs_ok: Option<bool>,
    /// 偏心率 Re（加力方向）。算定不能時は対象と理由。
    pub re: Result<f64, String>,
    /// Re ≤ 0.15 か（令82条の6）。算定不能時は `None`。
    pub re_ok: Option<bool>,
    /// 単層・単一剛床の連成架構における、直交外力ゼロでの参考偏心率。
    pub re_reference: Option<f64>,
    /// 形状係数 Fes = Fs·Fe。Rs 又は Re が算定不能なら同じ理由を返す。
    pub fes: Result<f64, String>,
}

/// 柱または壁端の水平方向の変位差とFL間高さによる最大層間変形角。
#[derive(Clone, Debug)]
pub struct StoryDrift {
    pub member: MemberDrift,
    /// 上下階FL間高さ `[mm]`。
    pub height_mm: f64,
    /// 水平変位差の絶対値 / FL間高さ（無次元）。
    pub angle: f64,
}

/// 層指標に使用する方向別の地震静的結果とその入力の照合結果。
/// X/Y のいずれかがない場合は偏心率と Fes を算定できない。
#[derive(Default, Clone)]
struct StoryMetricsCtx<'a> {
    /// X 方向加力の弾性応力解析結果（剛心の精算 ki=Qi/δi 用）
    pub seismic_x: Option<&'a StaticOnce>,
    /// Y 方向加力の弾性応力解析結果（同上）
    pub seismic_y: Option<&'a StaticOnce>,
    /// 層間変形角・Rsに用いる選択方向の結果生成入力・計算契約の不整合。
    pub drift_error: Option<String>,
    /// Reに用いるX/Y結果の欠測、生成入力・計算契約の不整合。
    pub re_error: Option<String>,
}

/// 解析結果一式から `StoryMetricsCtx` を組み立てる。
fn metrics_ctx_from_results(results: Option<&ResultsBundle>) -> StoryMetricsCtx<'_> {
    let Some(r) = results else {
        return StoryMetricsCtx::default();
    };
    let find_seismic = |dir: SeismicDir| {
        r.statics
            .iter()
            .find(|(k, _)| *k == StaticCaseKey::Seismic(dir))
            .map(|(_, s)| s)
    };
    StoryMetricsCtx {
        seismic_x: find_seismic(SeismicDir::X),
        seismic_y: find_seismic(SeismicDir::Y),
        ..Default::default()
    }
}

pub(crate) fn is_above_ground(layer: &Layer) -> bool {
    !matches!(layer.level_kind, StoryLevelKind::Basement { .. })
}

fn story_stiffness_ratios(
    layers: &[Layer],
    dir: SeismicDir,
    seismic: Option<&StaticOnce>,
) -> Result<Vec<(StoryId, f64)>, String> {
    let parallel = seismic
        .ok_or_else(|| format!("地震静的 {dir:?} の解析結果がありません"))?
        .parallel_seismic
        .as_ref()
        .ok_or_else(|| format!("地震静的 {dir:?} の並進架構の解析結果がありません"))?
        .as_ref()
        .map_err(Clone::clone)?;
    let above_ground: Vec<_> = layers
        .iter()
        .filter(|layer| is_above_ground(layer))
        .collect();
    let heights: Vec<_> = above_ground.iter().map(|layer| layer.height).collect();
    let drifts = above_ground
        .iter()
        .map(|layer| {
            parallel
                .story_drifts
                .iter()
                .find(|(story, _)| *story == layer.top)
                .map(|(_, drift)| drift.abs())
                .ok_or_else(|| format!("{}: 並進架構の層間変位がありません", layer.name))
        })
        .collect::<Result<Vec<_>, _>>()?;
    Ok(above_ground
        .into_iter()
        .map(|layer| layer.top)
        .zip(stiffness_ratios(&heights, &drifts)?)
        .collect())
}

fn seismic_resultants(model: &Model, name: &str) -> Result<Vec<SeismicLayerResultant>, String> {
    let case = model
        .load_cases
        .iter()
        .find(|case| case.name == name && case.kind == LoadCaseKind::Seismic)
        .ok_or_else(|| format!("標準地震ケース {name} がありません"))?;
    Ok(seismic_layer_resultants(model, case))
}

fn resultant_coordinate_mm(rows: &[SeismicLayerResultant], story: StoryId) -> Result<f64, String> {
    let row = rows
        .iter()
        .find(|row| row.story_id == story)
        .ok_or("層の水平外力の合力位置がありません")?;
    row.resultant
        .as_ref()
        .map(|force| force.transverse_coordinate_m * 1000.0)
        .map_err(Clone::clone)
}

/// 階ごとの層間変形角 `[rad]`・Rs・Re・Fes を返す。階が未定義なら空となる。
/// Rs は対応方向、Re は X/Y 双方の有効な地震静的結果が必要。
/// Rs・Re・Fes の算定不能時は対象と理由を返し、対応する判定は `None` となる。
fn compute_story_metrics_with(
    model: &Model,
    dir: SeismicDir,
    ctx: &StoryMetricsCtx<'_>,
) -> Vec<StoryMetric> {
    let layers = model.layers();
    if layers.is_empty() {
        return Vec::new();
    }
    let d = match dir {
        SeismicDir::X => 0,
        SeismicDir::Y => 1,
    };

    let seismic = match dir {
        SeismicDir::X => ctx.seismic_x,
        SeismicDir::Y => ctx.seismic_y,
    };
    let metric_disp = seismic.map(|s| s.disp.as_slice()).unwrap_or(&[]);
    let rs_all = if let Some(reason) = &ctx.drift_error {
        Err(reason.clone())
    } else {
        story_stiffness_ratios(&layers, dir, seismic)
    };
    let re_inputs = if let Some(reason) = &ctx.re_error {
        Err(reason.clone())
    } else if let (Some(rx), Some(ry)) = (ctx.seismic_x, ctx.seismic_y) {
        seismic_resultants(model, EX_CASE_NAME).and_then(|load_x| {
            seismic_resultants(model, EY_CASE_NAME).map(|load_y| ([rx, ry], [load_x, load_y]))
        })
    } else {
        Err("偏心率に必要な X/Y 方向の地震静的解析結果がありません".into())
    };
    let can_evaluate = (seismic.is_some() && ctx.drift_error.is_none()) || re_inputs.is_ok();
    let expanded = (can_evaluate && model_has_wall_plates_to_expand(model))
        .then(|| expand_wall_elements(model).0);
    let evaluation_model = expanded.as_ref().unwrap_or(model);

    layers
        .iter()
        .map(|l| {
            let above_ground = is_above_ground(l);
            let (rs, re, re_reference) = if above_ground {
                let rs = rs_all
                    .as_ref()
                    .map_err(Clone::clone)
                    .and_then(|values| {
                        values
                            .iter()
                            .find(|(story, _)| *story == l.top)
                            .map(|(_, rs)| *rs)
                            .ok_or_else(|| "対応する層の剛性率がありません".into())
                    })
                    .map_err(|reason| format!("{} {:?}: Rs 算定不能: {reason}", l.name, dir));
                let eccentricity =
                    re_inputs
                        .as_ref()
                        .map_err(Clone::clone)
                        .and_then(|(ordinary, loads)| {
                            let center_x = resultant_coordinate_mm(&loads[1], l.top)?;
                            let center_y = resultant_coordinate_mm(&loads[0], l.top)?;
                            Ok(evaluate_story_eccentricity(
                                evaluation_model,
                                l.top,
                                *ordinary,
                                [center_x, center_y],
                            ))
                        });
                let reference = eccentricity
                    .as_ref()
                    .ok()
                    .and_then(|evaluation| evaluation.reference)
                    .map(|value| match dir {
                        SeismicDir::X => value.re_x,
                        SeismicDir::Y => value.re_y,
                    });
                let re = eccentricity
                    .and_then(|evaluation| evaluation.design)
                    .and_then(|ecc| match dir {
                        SeismicDir::X => eccentricity_ratio(ecc.ey, ecc.rex),
                        SeismicDir::Y => eccentricity_ratio(ecc.ex, ecc.rey),
                    })
                    .map_err(|reason| format!("{} {:?}: Re 算定不能: {reason}", l.name, dir));
                (rs, re, reference)
            } else {
                (Err("地階は対象外".into()), Err("地階は対象外".into()), None)
            };
            let fes = match (&rs, &re) {
                (Ok(rs), Ok(re)) => fes(*rs, *re),
                (Err(rs), Err(re)) => Err(format!("{rs} / {re}")),
                (Err(reason), _) | (_, Err(reason)) => Err(reason.clone()),
            };
            let rs_ok = rs.as_ref().ok().map(|rs| *rs >= 0.6);
            let re_ok = re.as_ref().ok().map(|re| *re <= 0.15);
            let mut drift_separate_checks = Vec::new();
            let drift = if let Some(reason) = &ctx.drift_error {
                Err(format!("内部不整合: {reason}"))
            } else if seismic.is_none() {
                Err(format!("未計算: 地震静的 {dir:?} の解析結果がありません"))
            } else if !l.height.is_finite() || l.height <= 0.0 {
                Err("内部不整合: FL間高さが正の有限値ではありません".into())
            } else {
                max_story_drift(evaluation_model, metric_disp, d, l.top)
                    .and_then(|result| {
                        drift_separate_checks = result.separate_checks;
                        result
                            .maximum
                            .map(|member| {
                                let angle = member.drift / l.height;
                                if !angle.is_finite() {
                                    return Err(format!(
                                        "{}の層間変形角が非有限です",
                                        drift_target_text(&member.target)
                                    ));
                                }
                                Ok(StoryDrift {
                                    member,
                                    height_mm: l.height,
                                    angle,
                                })
                            })
                            .transpose()
                    })
                    .map_err(|reason| format!("内部不整合: {reason}"))
            };
            let drift_ok = drift.as_ref().ok().and_then(|v| v.as_ref()).and_then(|v| {
                let within_limit = v.angle <= STORY_DRIFT_LIMIT;
                (!within_limit || drift_separate_checks.is_empty()).then_some(within_limit)
            });
            StoryMetric {
                name: l.name.clone(),
                above_ground,
                height: l.height,
                drift,
                drift_separate_checks,
                drift_ok,
                rs,
                rs_ok,
                re,
                re_ok,
                re_reference,
                fes,
            }
        })
        .collect()
}

/// Rsと層間変形角は選択方向、ReはX/Yの生成入力と計算契約を照合して集計する。
pub fn seismic_story_metrics(app: &App) -> Vec<StoryMetric> {
    seismic_story_metrics_for_dir(app, app.core.analysis_cfg.seismic_dir)
}

/// 入力と計算契約を照合した指定方向の層指標。階未定義なら空となる。
pub fn seismic_story_metrics_for_dir(app: &App, dir: SeismicDir) -> Vec<StoryMetric> {
    compute_story_metrics_with(&app.core.model, dir, &checked_seismic_context(app, dir))
}

fn checked_seismic_context(app: &App, dir: SeismicDir) -> StoryMetricsCtx<'_> {
    use crate::app::ResultInputKey;
    let mut ctx = metrics_ctx_from_results(app.core.scoped.results.as_ref());
    let seismic_error = |direction, result: Option<&StaticOnce>| {
        if result.is_none() {
            Some(format!("地震静的 {direction:?} の解析結果がありません"))
        } else {
            app.require_result_input(ResultInputKey::Static(StaticCaseKey::Seismic(direction)))
                .err()
                .map(|reason| format!("地震静的 {direction:?}: {reason}"))
        }
    };
    let x_error = seismic_error(SeismicDir::X, ctx.seismic_x);
    let y_error = seismic_error(SeismicDir::Y, ctx.seismic_y);
    ctx.drift_error = match dir {
        SeismicDir::X => ctx.seismic_x.and(x_error.clone()),
        SeismicDir::Y => ctx.seismic_y.and(y_error.clone()),
    };
    let reasons: Vec<_> = [x_error, y_error].into_iter().flatten().collect();
    ctx.re_error = (!reasons.is_empty()).then(|| reasons.join(" / "));
    ctx
}

fn principal_axis_for_report(app: &App) -> Option<f64> {
    let ctx = checked_seismic_context(app, SeismicDir::X);
    if ctx.re_error.is_some() {
        return None;
    }
    let model = &app.core.model;
    let [ex, ey] = sepika_solver::statics::analysis::standard_seismic_cases(model).ok()??;
    let forces = |case: &sepika_core::model::LoadCase, axis: usize| {
        let mut p = vec![0.0; model.nodes.len()];
        for load in &case.nodal {
            p[load.node.index()] += load.values[axis];
        }
        p
    };
    let p = forces(ex, 0);
    if p != forces(ey, 1) || p.iter().any(|v| !v.is_finite()) {
        return None;
    }
    Some(
        sepika_design_jp::secondary::principal_axis::principal_axis_from_results(
            model,
            &p,
            ctx.seismic_x?,
            ctx.seismic_y?,
        ),
    )
}

pub(crate) fn seismic_wall_shares(
    app: &App,
    dir: SeismicDir,
) -> Result<&[sepika_solver::statics::linear::StoryWallShare], String> {
    let result = app
        .core
        .scoped
        .results
        .as_ref()
        .and_then(|bundle| bundle.seismic(dir))
        .ok_or_else(|| "標準地震ケースの解析結果がありません".to_string())?;
    app.require_result_input(crate::app::ResultInputKey::Static(StaticCaseKey::Seismic(
        dir,
    )))?;
    if result.wall_shares.is_empty() {
        return Err(
            "耐力壁負担割合の計算記録がありません。標準地震ケースを再解析してください".into(),
        );
    }
    Ok(&result.wall_shares)
}

pub(crate) fn drift_cells(m: &StoryMetric) -> [String; 6] {
    let separate_check = (!m.drift_separate_checks.is_empty())
        .then(|| format!("別途照査: {}", m.drift_separate_checks.join(" / ")));
    match &m.drift {
        Ok(Some(value)) => [
            separate_check.unwrap_or_else(|| "算定済み".into()),
            drift_target_text(&value.member.target),
            format!("x={:.3}; y={:.3}", value.member.pos[0], value.member.pos[1]),
            format!("{:.3}", value.member.drift),
            format!("{:.9}", value.angle),
            m.drift_ok
                .map(|ok| {
                    if m.above_ground {
                        metric_verdict_text_bool(ok)
                    } else if ok {
                        "参考: 1/200以内".into()
                    } else {
                        "参考: 1/200超過".into()
                    }
                })
                .unwrap_or_else(|| "比較なし".into()),
        ],
        Ok(None) => [
            separate_check.unwrap_or_else(|| "対象なし".into()),
            String::new(),
            String::new(),
            String::new(),
            String::new(),
            "比較なし".into(),
        ],
        Err(reason) => [
            reason.clone(),
            String::new(),
            String::new(),
            String::new(),
            String::new(),
            "比較なし".into(),
        ],
    }
}

fn drift_target_text(target: &DriftTarget) -> String {
    match target {
        DriftTarget::Column(column) => format!("柱{}", column.0),
        DriftTarget::WallEdge { wall, plate, edge } => match plate {
            Some(plate) => format!("壁要素{} 壁版{} 端{}", wall.0, plate.0, edge + 1),
            None => format!("壁要素{} 端{}", wall.0, edge + 1),
        },
    }
}

fn metric_verdict_text_bool(ok: bool) -> String {
    if ok {
        "OK".into()
    } else {
        "NG".into()
    }
}

fn csv_cell(value: &str) -> String {
    format!("\"{}\"", value.replace('"', "\"\""))
}

pub(crate) fn metric_value_text(value: &Result<f64, String>) -> String {
    match value {
        Ok(value) => format!("{value:.3}"),
        Err(reason) => format!("算定不能: {}", reason.replace(',', ";").replace('\n', " ")),
    }
}

pub(crate) fn story_design_metric_text(m: &StoryMetric, value: &Result<f64, String>) -> String {
    if m.above_ground {
        metric_value_text(value)
    } else {
        "対象外（地階）".into()
    }
}

pub(crate) fn reference_eccentricity_text(reference: Option<f64>) -> String {
    reference
        .map(|value| format!("{value:.3}"))
        .unwrap_or_default()
}

pub(crate) fn metric_verdict_text(value: Option<bool>) -> &'static str {
    match value {
        Some(true) => "OK",
        Some(false) => "NG",
        None => "判定なし",
    }
}

/// 解析・検定結果を CSV テキストにまとめる（レポートタブの出力）。
pub fn build_report_csv(app: &App) -> String {
    let mut out = String::new();
    let model = &app.core.model;

    out.push_str("# SEPIKA レポート\n");
    out.push_str("\n[モデル概要]\n");
    out.push_str(&format!(
        "節点数,{}\n部材数,{}\n断面数,{}\n材料数,{}\n荷重ケース数,{}\n階数,{}\n",
        model.nodes.len(),
        model.elements.len(),
        model.sections.len(),
        model.materials.len(),
        model.load_cases.len(),
        model.stories.len()
    ));

    if !model.stories.is_empty() {
        out.push_str("\n[階]\n階,標高[mm],地震重量[kN]\n");
        for s in &model.stories {
            out.push_str(&format!(
                "{},{},{:.2}\n",
                s.name,
                s.fl_mm()
                    .map(|v| format!("{v:.0}"))
                    .unwrap_or_else(|| "未設定".into()),
                force_kn(s.seismic_weight.unwrap_or(0.0))
            ));
        }
    }

    {
        let (floors, walls) = model.unset_plate_assignment_regions();
        if !floors.is_empty() || !walls.is_empty() {
            let list = |ids: &[u32]| {
                ids.iter()
                    .map(|id| format!("R{id}"))
                    .collect::<Vec<_>>()
                    .join(";")
            };
            let floors_list: Vec<u32> = floors.iter().map(|id| id.0).collect();
            let walls_list: Vec<u32> = walls.iter().map(|id| id.0).collect();
            out.push_str("\n[未設定の割当領域]\n");
            out.push_str(&format!("床板 未設定件数,{}\n", floors.len()));
            out.push_str(&format!("床板 対象ID,{}\n", list(&floors_list)));
            out.push_str(&format!("壁版 未設定件数,{}\n", walls.len()));
            out.push_str(&format!("壁版 対象ID,{}\n", list(&walls_list)));
            out.push_str("備考,未設定の領域は床荷重・躯体自重と壁の剛性が解析に入らず応力・変形を過小評価し得ます\n");
        }
    }

    if let Some(reason) = &app.core.scoped.result_contract_notice {
        out.push_str(&format!(
            "\n[計算契約]\n結果状態,利用不可\n理由,{}\n",
            reason.replace(',', ";").replace('\n', " ")
        ));
    }
    for reason in model.story_level_diagnostics() {
        out.push_str(&format!("層間変形角 算定不能,{}\n", csv_cell(&reason)));
    }
    {
        let metrics = seismic_story_metrics(app);
        if !metrics.is_empty() {
            out.push_str("\n[層指標(二次設計)]\n階,ケース,方向,FL間高さ[mm],状態・理由,支配部材・端,上端位置[mm],層間変位[mm],層間変形角,1/200との比較,剛性率Rs,Rs判定,偏心率Re,Re判定,偏心率Re（参考・直交外力ゼロ）,Fes\n");
            for m in &metrics {
                let [state, id, pos, delta, angle, comparison] = drift_cells(m);
                out.push_str(&format!(
                    "{},地震静的,{:?},{:.3},{},{},{},{},{},{},{},{},{},{},{},{}\n",
                    csv_cell(&m.name),
                    app.core.analysis_cfg.seismic_dir,
                    m.height,
                    csv_cell(&state),
                    id,
                    csv_cell(&pos),
                    delta,
                    angle,
                    csv_cell(&comparison),
                    story_design_metric_text(m, &m.rs),
                    metric_verdict_text(m.rs_ok),
                    story_design_metric_text(m, &m.re),
                    metric_verdict_text(m.re_ok),
                    reference_eccentricity_text(m.re_reference),
                    story_design_metric_text(m, &m.fes)
                ));
            }
            for m in metrics.iter().filter(|m| m.above_ground) {
                if let Err(reason) = &m.fes {
                    out.push_str(&format!(
                        "必要保有水平耐力・合否,算定不能,{}\n",
                        reason.replace(',', ";").replace('\n', " ")
                    ));
                }
            }
        }
    }

    let mut has_noncollapsed_ds = false;
    if app.uses_first_collapse_ds() {
        match app.noncollapsed_story_design_ds() {
            Ok(stories) if !stories.is_empty() => {
                has_noncollapsed_ds = stories.iter().any(|story| story.design.is_ok());
                out.push_str("\n[非崩壊階の設計用Ds・必要保有水平耐力]\n");
                out.push_str(&format!(
                    "注意,{}\n",
                    csv_cell(crate::app::NoncollapsedStoryDs::CAUTION)
                ));
                for story in stories {
                    out.push_str(&format!("{}\n", csv_cell(&story.description())));
                }
            }
            Err(reason) => out.push_str(&format!(
                "非崩壊階の設計用Ds,未算定,{}\n",
                csv_cell(&reason)
            )),
            _ => {}
        }
    }
    let shortfalls = app.target_capacity_shortfalls();
    for line in &shortfalls {
        out.push_str(&format!("許容変形量での比較,{}\n", csv_cell(line)));
    }
    let mut holding_reasons = app.holding_adoption_unavailable_reasons();
    if let Some(reason) = app.holding_ds_conditions_unavailable_reason() {
        holding_reasons.push(reason);
    }
    if !holding_reasons.is_empty() {
        let label = if has_noncollapsed_ds || !shortfalls.is_empty() {
            "建物全体の合否"
        } else {
            "必要保有水平耐力・合否"
        };
        out.push_str(&format!(
            "\n{label},算定不能,{}\n",
            csv_cell(&holding_reasons.join("\n"))
        ));
    }
    let bonds = app.rc_bond_report();
    if !bonds.is_empty() {
        out.push_str("\n[RC梁・柱の付着照査と設計採用]\n");
        out.push_str("注意,付着による採用保留がある範囲では、以下の解析評価点のQu・層切断面力は参考値です。\n");
        for line in bonds {
            out.push_str(&format!("{}\n", csv_cell(&line)));
        }
    }
    let rc_columns = app.rc_column_holding_report();
    if !rc_columns.is_empty() {
        out.push_str("\n[RC柱の部材種別・保証設計]\n照査結果\n");
        for line in rc_columns {
            out.push_str(&format!("{}\n", csv_cell(&line)));
        }
    }
    let joints = app.rc_joint_ds_report();
    if !joints.is_empty() {
        out.push_str("\n[RC柱梁接合部の保証設計（Ds算定時）]\n照査結果\n");
        for line in joints {
            out.push_str(&format!("{}\n", csv_cell(&line)));
        }
    }
    let Some(results) = &app.core.scoped.results else {
        out.push_str("\n(解析結果なし)\n");
        return out;
    };

    if !model.stories.is_empty()
        || [SeismicDir::X, SeismicDir::Y]
            .into_iter()
            .any(|dir| results.seismic(dir).is_some())
    {
        out.push_str(
            "\n[耐力壁負担割合（一次設計）]\nケース,層,切断面SL[mm],Ai層せん断力[kN],壁側せん断力[kN],負担割合[%],未算定理由\n",
        );
        for (dir, case) in [(SeismicDir::X, "EX"), (SeismicDir::Y, "EY")] {
            match seismic_wall_shares(app, dir) {
                Ok(rows) => {
                    for row in rows {
                        let name = csv_cell(&row.layer_name);
                        let sl = row.bottom_sl_mm;
                        match &row.result {
                            Ok(share) => out.push_str(&format!(
                                "{case},{name},{sl:.3},{:.3},{:.3},{:.3},\n",
                                force_kn(share.total_n),
                                force_kn(share.wall_n),
                                100.0 * share.ratio
                            )),
                            Err(reason) => out.push_str(&format!(
                                "{case},{name},{sl:.3},,,,{}\n",
                                csv_cell(reason)
                            )),
                        }
                    }
                }
                Err(reason) => out.push_str(&format!("{case},,,,,,{}\n", csv_cell(&reason))),
            }
        }
    }

    if let Some(modal) = &results.modal {
        out.push_str("\n[固有値解析]\n次数,周期[s],有効質量比X,有効質量比Y\n");
        for (i, t) in modal.period.iter().enumerate() {
            let em = modal.effective_mass.get(i).copied().unwrap_or([0.0; 3]);
            out.push_str(&format!("{},{:.4},{:.3},{:.3}\n", i + 1, t, em[0], em[1]));
        }
    }

    for (key, st) in &results.statics {
        let label = match key {
            StaticCaseKey::User(lc_id) => model
                .load_cases
                .iter()
                .find(|c| c.id == *lc_id)
                .map(|c| format!("LC {} {}", lc_id.0, c.name))
                .unwrap_or_else(|| format!("LC {}", lc_id.0)),
            StaticCaseKey::Seismic(SeismicDir::X) => "地震静的 X".to_string(),
            StaticCaseKey::Seismic(SeismicDir::Y) => "地震静的 Y".to_string(),
        };
        let max_d = st
            .disp
            .iter()
            .flat_map(|u| u[..3].iter())
            .fold(0.0f64, |m, v| m.max(v.abs()));
        out.push_str(&format!(
            "\n[静的解析: {}]\n最大変位[mm],{:.4}\n",
            label, max_d
        ));
    }

    if let Some(theta) = principal_axis_for_report(app) {
        out.push_str(&format!(
            "\n[主軸の計算]\n主軸角Θ[deg],{:.3}\n",
            theta.to_degrees()
        ));
    }

    {
        use sepika_core::load_combo::{LoadAction, LoadDuration};
        let (target, key, name, terms) = match app.core.scoped.last_static {
            Some(StaticKey::Combo(index)) => {
                let name = results
                    .combos
                    .get(index)
                    .map(|(name, _)| name.as_str())
                    .unwrap_or("");
                let matches: Vec<_> = model
                    .combinations
                    .iter()
                    .filter(|c| c.name == name)
                    .collect();
                let terms = if matches.len() == 1 {
                    matches[0].terms.clone()
                } else {
                    vec![]
                };
                ("保存組合せ", format!("combo:{index}"), name, terms)
            }
            Some(StaticKey::Case(key)) => {
                let id = match key {
                    StaticCaseKey::User(id) => Some(id),
                    StaticCaseKey::Seismic(dir) => app.seismic_case_id(dir),
                };
                let case = id.and_then(|id| model.load_cases.iter().find(|c| c.id == id));
                (
                    "単独ケース",
                    id.map(|id| format!("case:{}", id.0))
                        .unwrap_or_else(|| format!("{key:?}")),
                    case.map(|c| c.name.as_str()).unwrap_or(""),
                    id.map(|id| vec![(id, 1.0)]).unwrap_or_default(),
                )
            }
            None => ("未選択", String::new(), "", vec![]),
        };
        let state = app.selected_design_load_state();
        let (duration, action, diagnostic) = match &state {
            Ok(state) => (
                match state.duration {
                    LoadDuration::Long => "長期",
                    LoadDuration::Short => "短期",
                },
                match state.action {
                    LoadAction::Gravity => "常時",
                    LoadAction::Snow => "積雪",
                    LoadAction::Wind => "風",
                    LoadAction::Seismic => "地震",
                },
                if state.combination {
                    "荷重状態判定済み（法的条件未確認）".to_owned()
                } else {
                    "法令組合せ未検定".to_owned()
                },
            ),
            Err(reason) => ("未判定", "未判定", reason.clone()),
        };
        out.push_str("\n[検定荷重状態]\n対象種別,対象キー,名称,継続時間,作用,判定\n");
        out.push_str(&format!(
            "{},{},{},{},{},{}\n",
            target,
            key,
            csv_cell(name),
            duration,
            action,
            csv_cell(&diagnostic)
        ));
        out.push_str("法的全条件,未確認\n");
        out.push_str(if app.require_design_input().is_err() {
            "結果状態,要再計算（モデル編集前の検定結果）\n"
        } else if app.core.scoped.last_static.is_none() {
            "結果状態,未選択\n"
        } else {
            "結果状態,計算済み\n"
        });
        out.push_str("\n[検定荷重項]\nケースID,名称,種別,係数\n");
        for (id, factor) in terms {
            let case = model.load_cases.iter().find(|c| c.id == id);
            out.push_str(&format!(
                "{},{},{},{}\n",
                id.0,
                csv_cell(case.map(|c| c.name.as_str()).unwrap_or("参照欠落")),
                case.map(|c| format!("{:?}", c.kind))
                    .unwrap_or_else(|| "未判定".into()),
                factor
            ));
        }
        let selected_scope = if state
            .as_ref()
            .is_ok_and(|s| s.duration == LoadDuration::Long && s.action == LoadAction::Gravity)
        {
            "固定＋用途別積載の独立略算（選択termsは未適用）"
        } else {
            "選択短期等は未検定（積雪・風・地震・任意組合せ）"
        };
        out.push_str("\n[小梁・床検定範囲]\n対象,対象荷重,継続時間,選択荷重状態の適用\n");
        out.push_str(&format!(
            "小梁,固定＋小梁用積載,長期略算,{}\n床,固定＋床用積載,長期略算,{}\n",
            selected_scope, selected_scope
        ));
    }

    let design_available = app.require_design_input().is_ok();
    if !design_available {
        out.push_str("\n[検定結果状態]\n利用不可,検定の生成入力が欠落または不一致です。検定を再実行してください\n");
    }
    if design_available && !results.member_checks.is_empty() {
        out.push_str("\n[部材検定]\n部材,位置,検定比,判定,根拠,検定断面,照査範囲\n");
        let labels = crate::app::CheckPositionLabels::new(&app.core.model);
        for m in &results.member_checks {
            for p in &m.positions {
                let name = labels.name(m.elem, p.xi).unwrap_or("");
                let common_scope = sepika_design_jp::MEMBER_TORSION_CHECK_SCOPE;
                let scope = crate::app::steel_route_two_member_scope(&p.outcome).map_or_else(
                    || common_scope.to_owned(),
                    |route| csv_cell(&format!("{common_scope}。{route}")),
                );
                match &p.outcome {
                    sepika_design_jp::CheckOutcome::Checked(cr) => {
                        let (ratio, status, basis) = check_csv_fields(cr);
                        out.push_str(&format!(
                            "{},{:.3},{},{},{},{name},{scope}\n",
                            m.elem.0,
                            p.xi,
                            ratio,
                            status,
                            basis.replace(',', ";")
                        ));
                    }
                    sepika_design_jp::CheckOutcome::Skipped { reason } => {
                        out.push_str(&format!(
                            "{},{:.3},-,検定不能,{},{name},{scope}\n",
                            m.elem.0,
                            p.xi,
                            reason.replace(',', ";").replace(['\n', '\r'], " ")
                        ));
                    }
                }
            }
        }
    }

    if design_available && !results.wall_checks.is_empty() {
        out.push_str(if app.require_design_input().is_err() {
            "\n[耐震壁結果状態]\n要再計算,モデル編集前の検定結果です\n"
        } else {
            "\n[耐震壁結果状態]\n計算済み\n"
        });
        let summary = crate::app::displayed_wall_summary(&results.wall_checks);
        let wall_checks = crate::app::displayed_wall_checks(&results.wall_checks);
        out.push_str("\n[耐震壁検定集計]\n壁枚数,検定件数,合格,NG,未検定,対象外,最大検定比\n");
        out.push_str(&format!(
            "{},{},{},{},{},{},{}\n",
            summary.n_walls,
            summary.n_checks,
            summary.n_ok,
            summary.n_ng,
            summary.n_skipped,
            summary.n_outside,
            summary
                .max_ratio
                .map(|r| format!("{r:.4}"))
                .unwrap_or_default()
        ));
        out.push_str("\n[耐震壁種別集計]\n種別,壁枚数,合格,NG,未検定,対象外\n");
        for kind in [
            sepika_design_jp::wall_check::WallCheckKind::AllowableShear,
            sepika_design_jp::wall_check::WallCheckKind::SafetyShear,
            sepika_design_jp::wall_check::WallCheckKind::AllowableFlexure,
            sepika_design_jp::wall_check::WallCheckKind::UltimateShear,
            sepika_design_jp::wall_check::WallCheckKind::UltimateFlexure,
            sepika_design_jp::wall_check::WallCheckKind::ReferenceSkeleton,
        ] {
            let s = sepika_design_jp::wall_check::WallCheckSummary::for_kind(
                wall_checks.as_ref(),
                kind,
            );
            if s.n_checks == 0 && s.n_outside == 0 {
                continue;
            }
            out.push_str(&format!(
                "{},{},{},{},{},{}\n",
                kind.label(),
                s.n_walls,
                s.n_ok,
                s.n_ng,
                s.n_skipped,
                s.n_outside
            ));
        }
        out.push_str("\n[耐震壁検定]\n壁版,生成要素,case,種別,検定比,判定,理由区分,根拠\n");
        for check in &results.wall_checks {
            let (ratio, status, reason) = match &check.outcome {
                sepika_design_jp::CheckOutcome::Checked(cr) => {
                    let (ratio, status, mut reason) = check_csv_fields(cr);
                    for detail in std::iter::once(cr.detail.as_str())
                        .chain(
                            cr.components
                                .iter()
                                .map(|component| component.detail.as_str()),
                        )
                        .filter(|detail| !detail.is_empty())
                    {
                        reason.push_str(" / ");
                        reason.push_str(detail);
                    }
                    (ratio, status, reason)
                }
                sepika_design_jp::CheckOutcome::Skipped { reason } => (
                    String::new(),
                    if check.seismic_target {
                        "未検定"
                    } else {
                        "対象外"
                    },
                    reason.clone(),
                ),
            };
            out.push_str(&format!(
                "{},{},{},{},{},{},{},{}\n",
                check.plate.map(|id| id.0.to_string()).unwrap_or_default(),
                check.elem.map(|id| id.0.to_string()).unwrap_or_default(),
                csv_cell(&check.case),
                check.kind.label(),
                ratio,
                status,
                check
                    .skip_kind
                    .map(|r| format!("{r:?}"))
                    .unwrap_or_default(),
                csv_cell(&reason)
            ));
        }
    }

    if !results.joint_checks.is_empty() {
        out.push_str("\n[接合部検定]\n節点,種別,検定比,判定,根拠,照査範囲\n");
        for j in &results.joint_checks {
            if !design_available
                && (matches!(j.outcome, sepika_design_jp::CheckOutcome::Checked(_))
                    || j.is_hoop_recommendation())
            {
                continue;
            }
            let scope =
                csv_cell(crate::app::steel_route_two_member_scope(&j.outcome).unwrap_or(""));
            match &j.outcome {
                sepika_design_jp::CheckOutcome::Checked(cr) => {
                    let (ratio, status, basis) = check_csv_fields(cr);
                    let status = if j.is_reference() && matches!(status, "OK" | "NG") {
                        "参考"
                    } else {
                        status
                    };
                    out.push_str(&format!(
                        "{},{},{},{},{},{scope}\n",
                        j.node.0,
                        j.label.replace(',', ";"),
                        ratio,
                        status,
                        basis.replace(',', ";")
                    ));
                }
                sepika_design_jp::CheckOutcome::Skipped { reason } => {
                    let status = if j.is_hoop_recommendation() {
                        "算定値"
                    } else {
                        "検定不能"
                    };
                    out.push_str(&format!(
                        "{},{},-,{status},{},{scope}\n",
                        j.node.0,
                        j.label.replace(',', ";"),
                        reason.replace([',', '\n', '\r'], " ")
                    ));
                }
            }
        }
    }

    if let Some(po) = app.displayed_pushover() {
        let holding = app
            .current_latest_holding_run()
            .and_then(|run| app.earlier_other_collapse_for_run(run));
        push_pushover_report(&mut out, model, po, "", holding);
    }
    for input in &results.holding_evaluations {
        let case = format!(
            "{:?} {:?}",
            input.point.direction, input.conditions.push_sign
        );
        let label = if crate::app::rc_wall_shear_limit_reason(&input.run).is_some() {
            "目的別参照run"
        } else {
            "目的別採用run"
        };
        out.push_str(&format!(
            "\n[{label} {:?} {case}]\n解析条件,{}\n",
            input.point.purpose,
            csv_cell(&pushover_conditions_text(&input.conditions))
        ));
        if !app.holding_evaluation_is_current(input) {
            out.push_str("集計不能,目的別採用runの生成入力が現在モデルと不一致\n");
            continue;
        }
        for (label, value) in holding_evaluation_rows(
            model,
            &input.run,
            app.earlier_other_collapse_for_run(&input.run),
        ) {
            out.push_str(&format!("{},{}\n", csv_cell(&label), csv_cell(&value)));
        }
    }

    if let Some(th) = &results.time_history {
        let peak = th
            .history
            .node_disp
            .iter()
            .fold(0.0f64, |m, v| m.max(v.abs()));
        out.push_str(&format!(
            "\n[時刻歴応答]\nステップ数,{}\n記録節点最大変位[mm],{:.4}\n",
            th.time.len(),
            peak
        ));
        if let Some(recording) = &th.recording {
            push_story_response_table(&mut out, model, "X", &recording.story_x);
            push_story_response_table(&mut out, model, "Y", &recording.story_y);
        }
    }

    out
}

fn push_pushover_report(
    out: &mut String,
    model: &Model,
    po: &sepika_solver::nonlinear::pushover::PushoverResult,
    case_suffix: &str,
    holding: Result<Option<&crate::app::OtherCollapseConfirmation>, String>,
) {
    let sign = po.wall_run.as_ref().map(|run| run.sign);
    out.push_str(&format!(
        "\n[増分解析{case_suffix}]\n加力符号,{}\n終了理由,{}\n解析経過の最大ベースシア[kN],{:.2}\nヒンジ数,{}\n",
        sign.map_or_else(|| "未記録".into(), |sign| format!("{sign:?}")),
        csv_cell(&po.termination.describe()),
        force_kn(po.qu),
        po.hinges.len()
    ));
    let shear_rows = member_shear_rows(po);
    if !shear_rows.is_empty() {
        out.push_str(&format!("\n[線材のせん断応答{case_suffix}]\n項目,値\n"));
        for (label, value) in shear_rows {
            out.push_str(&format!("{},{}\n", csv_cell(&label), csv_cell(&value)));
        }
    }
    if !po.steel_limit_checks.is_empty() {
        out.push_str(&format!(
            "\n[鋼部材の耐力・塑性回転の照査{case_suffix}]\n項目,値\n"
        ));
        for (label, value) in steel_member_limit_rows(po, None) {
            out.push_str(&format!("{},{}\n", csv_cell(&label), csv_cell(&value)));
        }
    }
    out.push_str(&format!(
        "\n[壁単体 確定step応答{case_suffix}]\n項目,値または未記録理由\n"
    ));
    for (label, value) in wall_response_rows(model, po, holding) {
        out.push_str(&format!("{},{}\n", csv_cell(&label), csv_cell(&value)));
    }
    let layers = model.layers();
    out.push_str("step,頂部変位[mm],ベースシア[kN]");
    for layer in &layers {
        let name = &layer.name;
        out.push_str(&format!(",{name} 層間変位[mm],{name} 層せん断力[kN]"));
    }
    out.push('\n');
    for p in &po.capacity_curve {
        out.push_str(&format!(
            "{},{:.3},{:.2}",
            p.step,
            p.roof_disp,
            force_kn(p.base_shear)
        ));
        for i in 0..layers.len() {
            let drift = p.story_drift.get(i).copied().unwrap_or(0.0);
            let shear = force_kn(p.story_shear.get(i).copied().unwrap_or(0.0));
            out.push_str(&format!(",{drift:.3},{shear:.2}"));
        }
        out.push('\n');
    }
}

/// 時刻歴応答の層応答分布（層せん断力・層せん断力係数・階加速度・階速度・階変位の
/// 各層最大値）を CSV へ追記する（1 方向分）。値は `StoryResponse::peak_*`
/// （全ステップ更新・間引きなしのピーク、中-4）を表示単位（kN・gal・m/s）へ
/// 換算する（フレーム記録からの `story_absmax` は record_every の間引きの合間に
/// 生じたピークを取りこぼすため使わない）。
fn push_story_response_table(
    out: &mut String,
    model: &Model,
    dir_label: &str,
    story: &sepika_solver::dynamic::timehistory::StoryResponse,
) {
    use crate::story_response::{mm_s2_to_gal, mm_s_to_m_s, n_to_kn};

    let n = story.stories.len();
    if n == 0 {
        return;
    }
    let shear = &story.peak_story_shear;
    let accel = &story.peak_floor_accel;
    let vel = &story.peak_floor_vel;
    let disp = &story.peak_floor_disp;

    let model_story_names: Vec<(sepika_core::ids::StoryId, String)> = model
        .stories
        .iter()
        .map(|s| (s.id, s.name.clone()))
        .collect();
    let names = crate::story_response::story_display_names(&model_story_names, &story.stories);

    out.push_str(&format!(
        "\n[時刻歴応答 層応答分布({}方向)]\n階,層せん断力[kN],層せん断力係数,階加速度[gal],階速度[m/s],階変位[mm]\n",
        dir_label
    ));
    for i in 0..n {
        let name = names.get(i).cloned().unwrap_or_default();
        let coeff = story.peak_shear_coeff.get(i).copied().unwrap_or(0.0);
        out.push_str(&format!(
            "{},{:.2},{:.4},{:.1},{:.4},{:.2}\n",
            name,
            n_to_kn(shear.get(i).copied().unwrap_or(0.0)),
            coeff,
            mm_s2_to_gal(accel.get(i).copied().unwrap_or(0.0)),
            mm_s_to_m_s(vel.get(i).copied().unwrap_or(0.0)),
            disp.get(i).copied().unwrap_or(0.0)
        ));
    }
}

/// 準備計算の結果（[`crate::app::PreparationResult`]）を CSV 文字列に整形する
/// （GUI 非依存）。建物概要・階の分布・地震力(Ai分布)・剛域・断面性能・
/// 幅厚比・部材剛性・荷重集計の各セクションを出力する。
/// 準備計算が未実行なら空文字列を返す。
pub fn build_preparation_csv(app: &App) -> String {
    use crate::app::{
        ai_mode_label, load_case_kind_label, member_kind_label, member_rank_label,
        soil_class_label, steel_member_use_label, story_level_kind_label, story_structure_label,
        zone_source_label,
    };

    let Some(p) = app.core.scoped.preparation.as_ref() else {
        return String::new();
    };
    let kn = force_kn;
    let mut out = String::new();

    out.push_str("# SEPIKA 準備計算\n");
    out.push_str("\n[建物概要]\n");
    let s = &p.summary;
    out.push_str(&format!(
        "節点数,{}\n部材数,{}\n支点数,{}\n階数,{}\n剛床数,{}\n\
         地盤面GL[mm],{:.0}\n建物高さh[m],{:.3}\n鉄骨造高さ比α,{:.4}\n\
         地震用重量ΣW[kN],{:.2}\n",
        s.n_nodes,
        s.n_elements,
        s.n_supports,
        s.n_stories,
        s.n_diaphragms,
        s.ground_elevation,
        length_m(s.height_mm),
        s.steel_height_ratio,
        kn(s.total_seismic_weight),
    ));
    out.push_str(&format!(
        "整合性チェック エラー,{}\n整合性チェック 警告,{}\n",
        p.diag_errors, p.diag_warnings
    ));

    if !p.stories.is_empty() {
        out.push_str(
            "\n[階の分布]\n階,床レベル[mm],階高[mm],節点数,剛床数,地震用重量Wi[kN],累積ΣWj[kN],構造,種別\n",
        );
        for r in p.stories.iter().rev() {
            out.push_str(&format!(
                "{},{:.0},{:.0},{},{},{:.2},{:.2},{},{}\n",
                r.name,
                r.elevation,
                r.height,
                r.n_nodes,
                r.n_diaphragms,
                kn(r.weight),
                kn(r.cumulative_weight),
                story_structure_label(r.structure),
                story_level_kind_label(r.level_kind),
            ));
        }
    }

    match (&p.seismic, &p.seismic_note) {
        (Some(sm), _) => {
            out.push_str("\n[地震力 (Ai分布)]\n");
            out.push_str(&format!(
                "設計用固有周期T[s],{:.4}\nTの算定法,{}\n地盤種別,{}\nTc[s],{:.2}\n\
                 振動特性係数Rt,{:.4}\n地域係数Z,{:.2}\n標準せん断力係数C0,{:.3}\n\
                 基部せん断力Q1[kN],{:.2}\n",
                sm.t,
                ai_mode_label(sm.t_mode),
                soil_class_label(sm.soil),
                sm.tc,
                sm.rt,
                sm.z,
                sm.c0,
                kn(sm.base_shear),
            ));
            out.push_str("階,Wi[kN],ΣWj[kN],αi,Ai,Ci,Qi[kN],Pi[kN],種別\n");
            for r in sm.rows.iter().rev() {
                out.push_str(&format!(
                    "{},{:.2},{:.2},{:.4},{:.4},{:.5},{:.2},{:.2},{}\n",
                    r.name,
                    kn(r.weight),
                    kn(r.cumulative_weight),
                    r.alpha,
                    r.ai,
                    r.ci,
                    kn(r.qi),
                    kn(r.pi),
                    story_level_kind_label(r.level_kind),
                ));
            }
        }
        (None, Some(note)) => {
            out.push_str(&format!("\n[地震力 (Ai分布)]\n算定不可,{}\n", note));
        }
        (None, None) => {}
    }

    out.push_str(&format!(
        "\n[剛域]\n剛域・危険断面位置を持つ部材数,{}\n梁要素数,{}\n",
        p.rigid_zones.len(),
        p.rigid_zone_candidates
    ));
    if !p.rigid_zones.is_empty() {
        out.push_str(
            "部材ID,種別,節点i,節点j,材長L[mm],λi[mm],λi出所,λj[mm],λj出所,可とう長L'[mm],フェースi[mm],フェースj[mm],剛域比\n",
        );
        for r in &p.rigid_zones {
            out.push_str(&format!(
                "{},{},{},{},{:.1},{:.1},{},{:.1},{},{:.1},{:.1},{:.1},{:.4}\n",
                r.elem.0,
                member_kind_label(r.kind),
                r.node_i.0,
                r.node_j.0,
                r.length,
                r.zone_i,
                zone_source_label(r.source_i),
                r.zone_j,
                zone_source_label(r.source_j),
                r.clear_length,
                r.face_i,
                r.face_j,
                r.ratio,
            ));
        }
    }

    if !p.sections.is_empty() {
        out.push_str(
            "\n[断面性能]\n断面ID,断面,形状,部材数,D[mm],B[mm],A[mm2],Iy[mm4],Iz[mm4],J[mm4],Asy[mm2],Asz[mm2],iy[mm],iz[mm],材料,E[N/mm2],未算定理由\n",
        );
        for r in &p.sections {
            out.push_str(&format!(
                "{},{},{},{},{:.1},{:.1},{},{},{},{},{:.1},{:.1},{},{},{},{},{}\n",
                r.section.0,
                r.name,
                r.shape_label.as_deref().unwrap_or("数値直入力"),
                r.n_elements,
                r.depth,
                r.width,
                r.area
                    .map(|v| format!("{v:.1}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.iy.map(|v| format!("{v:.4e}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.iz.map(|v| format!("{v:.4e}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.j.map(|v| format!("{v:.4e}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.as_y,
                r.as_z,
                r.ry.map(|v| format!("{v:.2}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.rz.map(|v| format!("{v:.2}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.material.as_deref().unwrap_or(""),
                r.young.map(|e| format!("{:.0}", e)).unwrap_or_default(),
                r.unavailable_reason.as_deref().unwrap_or(""),
            ));
        }
    }

    if !p.width_thickness.is_empty() {
        out.push_str(
            "\n[幅厚比・部材ランク]\n断面ID,断面,用途,材料,部材数,最大幅厚比,ランク,未算定理由\n",
        );
        for r in &p.width_thickness {
            out.push_str(&format!(
                "{},{},{},{},{},{},{},{}\n",
                r.section.0,
                r.section_name,
                steel_member_use_label(r.member_use),
                r.material,
                r.n_elements,
                r.max_ratio.map(|v| format!("{:.2}", v)).unwrap_or_default(),
                r.rank.map(member_rank_label).unwrap_or("判定不可"),
                r.reason.as_deref().unwrap_or(""),
            ));
        }
    }

    if !p.member_stiffness.is_empty() {
        out.push_str(&format!(
            "\n[部材剛性の割増し]\n該当部材数,{}\n梁要素数,{}\n",
            p.member_stiffness.len(),
            p.member_stiffness_candidates
        ));
        out.push_str(
            "部材ID,種別,断面,材料,スラブ単独増大率,壁上下梁の軸倍率,曲げ軸,壁梁一体断面,元A[mm2],元I[mm4],実効A[mm2],実効I[mm4],総増大率\n",
        );
        for r in &p.member_stiffness {
            out.push_str(&format!(
                "{},{},{},{},{:.4},{:.1},{},{},{:.1},{:.4e},{},{},{}\n",
                r.elem.0,
                member_kind_label(r.kind),
                r.section_name,
                r.material,
                r.slab_factor,
                r.wall_girder_axial_factor,
                r.inertia_label(),
                if r.wall_composite { "あり" } else { "なし" },
                r.section_area,
                r.section_inertia,
                r.effective_area
                    .map(|v| format!("{v:.1}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.effective_inertia
                    .map(|v| format!("{v:.4e}"))
                    .unwrap_or_else(|| "未算定".into()),
                r.effective_inertia
                    .filter(|_| r.section_inertia > 0.0)
                    .map(|v| format!("{:.4}", v / r.section_inertia))
                    .unwrap_or_default(),
            ));
        }
    }

    if !p.beam_upstands.is_empty() {
        out.push_str("\n[梁の床板嵩上げ]\n梁,床板ID,材料ID,側,始端[mm],終端[mm],幅[mm],始端空き[mm],終端空き[mm],体積[m³],設計重量[kN],物理質量[t],物理質量相当重量[kN],設計単位重量[kN/m³],物理密度[t/m³]\n");
        for s in &p.beam_upstands {
            let beam = match s.beam {
                sepika_core::model::SupportMemberId::Primary(id) => format!("大梁 {}", id.0),
                sepika_core::model::SupportMemberId::Secondary(id) => format!("小梁 {}", id.0),
            };
            out.push_str(&format!(
                "{},{},{},{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.9},{:.6},{:.9},{:.6},{:.9},{:.9}\n",
                beam,
                s.slab.0,
                s.material.0,
                if s.side == 0 { "左" } else { "右" },
                s.interval_mm[0],
                s.interval_mm[1],
                s.width_mm,
                s.gap_mm[0],
                s.gap_mm[1],
                s.volume_mm3 / 1e9,
                kn(s.design_weight_n),
                s.physical_mass_t,
                kn(s.mass_equivalent_weight_n),
                s.design_unit_weight_n_per_mm3 / 1e-6,
                s.physical_density_t_per_mm3 / 1e-9
            ));
        }
    }
    if !p.girder_self_weights.is_empty() {
        out.push_str("\n[矩形RC大梁自重（仕上げ・付加重量を除く）]\n部材ID,梁本体[kN],床板重複控除[kN],嵩上げ加算[kN],合計[kN]\n");
        for w in &p.girder_self_weights {
            let upstand: f64 = p
                .beam_upstands
                .iter()
                .filter(|s| s.beam == sepika_core::model::SupportMemberId::Primary(w.element))
                .map(|s| s.design_weight_n)
                .sum();
            out.push_str(&format!(
                "{},{:.2},{:.2},{:.2},{:.2}\n",
                w.element.0,
                kn(w.body_weight_n),
                kn(w.slab_overlap_weight_n),
                kn(upstand),
                kn(w.body_weight_n - w.slab_overlap_weight_n + upstand)
            ));
        }
    }
    if !p.load_cases.is_empty() {
        out.push_str(
            "\n[荷重集計]\n荷重ケース,種別,節点荷重数,部材荷重数,ΣFx[kN],ΣFy[kN],ΣFz[kN]\n",
        );
        for r in &p.load_cases {
            out.push_str(&format!(
                "{},{},{},{},{:.2},{:.2},{:.2}\n",
                r.name,
                load_case_kind_label(r.kind),
                r.n_nodal,
                r.n_member,
                kn(r.sum_force[0]),
                kn(r.sum_force[1]),
                kn(r.sum_force[2]),
            ));
        }
    }

    out
}

/// ResultsBundle が空でないか（レポートに載せる内容があるか）。
pub fn has_report_content(results: &Option<ResultsBundle>) -> bool {
    results
        .as_ref()
        .map(|r| {
            !r.statics.is_empty()
                || r.modal.is_some()
                || r.pushover_x.is_some()
                || r.pushover_y.is_some()
                || r.time_history.is_some()
                || r.lumped.is_some()
        })
        .unwrap_or(false)
}

pub(crate) fn member_shear_rows(
    po: &sepika_solver::nonlinear::pushover::PushoverResult,
) -> Vec<(String, String)> {
    let name =
        |at_i: bool, is_rc: bool| (if at_i { "i" } else { "j" }, if is_rc { "RC" } else { "S" });
    let mut rows = Vec::new();
    for event in &po.shear_yields {
        let Some(detail) = event.detail else { continue };
        let (end, material) = name(detail.at_i, detail.is_rc);
        let direction = match detail.governing_axis {
            Some(0) => "局所y",
            Some(1) => "局所z",
            _ => "局所y・z",
        };
        let limit = if detail.is_rc { "Qu" } else { "Qy" };
        let state = if detail.exactly_at_limit {
            "到達"
        } else {
            "初回超過"
        };
        rows.push((
            format!(
                "{material}部材 {} 可撓部{end}端 {direction} step {}",
                event.elem.0, event.step
            ),
            format!(
                "{limit}{state}  局所y成分={:.3} kN  局所z成分={:.3} kN  {limit}={:.3} kN",
                force_kn(detail.shear_n[0]),
                force_kn(detail.shear_n[1]),
                force_kn(detail.limit_n),
            ),
        ));
    }
    for diagnostic in &po.shear_diagnostics {
        let material = if diagnostic.is_rc { "RC" } else { "S" };
        rows.push((
            format!(
                "{material}部材 {} {} step {}",
                diagnostic.elem.0,
                diagnostic.location(),
                diagnostic.step
            ),
            format!("せん断適用範囲外 ({})", diagnostic.reason),
        ));
    }
    if let Some(reason) = po
        .capacity_curve
        .last()
        .and_then(|last| po.member_design_unavailable_at(last.step))
    {
        rows.push(("保有水平耐力評価の制限".into(), reason));
    }
    if let Some(reason) = &po.steel_design_issue {
        rows.push(("保有水平耐力評価の制限".into(), reason.clone()));
    }
    rows
}

pub(crate) fn steel_member_limit_rows(
    po: &sepika_solver::nonlinear::pushover::PushoverResult,
    step: Option<u32>,
) -> Vec<(String, String)> {
    po.steel_limit_checks
        .iter()
        .filter(|record| step.is_none_or(|step| step == record.step))
        .map(|record| {
            let check = &record.check;
            let interval = check
                .interval_mm
                .map_or(String::new(), |[i, j]| format!("（{i:.1}–{j:.1} mm）"));
            let label = format!("部材ID {} step {}{interval}", check.member.0, record.step);
            let mut value = format!("{} {}", check.kind.label(), check.detail);
            if let Some(ratio) = check.ratio {
                value.push_str(&format!(" 判定比 {ratio:.3}"));
            }
            (label, value)
        })
        .collect()
}

pub(crate) fn wall_response_rows(
    model: &Model,
    po: &sepika_solver::nonlinear::pushover::PushoverResult,
    holding: Result<Option<&crate::app::OtherCollapseConfirmation>, String>,
) -> Vec<(String, String)> {
    use sepika_solver::nonlinear::pushover::wall_response::WallUnavailableReason;
    let mut rows = holding_evaluation_rows(model, po, holding);
    let Some(records) = &po.wall_history else {
        rows.push((
            "壁応答".into(),
            WallUnavailableReason::LegacyNotRecorded
                .description()
                .into(),
        ));
        return rows;
    };
    if let Some(run) = &po.wall_run {
        rows.push(("壁解析run".into(), run.run_id.clone()));
        rows.push((
            "入力世代".into(),
            if run.input_generation.is_some() {
                "記録あり".into()
            } else {
                WallUnavailableReason::InputIdentityNotRecorded
                    .description()
                    .into()
            },
        ));
    } else {
        rows.push((
            "壁解析run・入力世代".into(),
            WallUnavailableReason::InputIdentityNotRecorded
                .description()
                .into(),
        ));
    }
    for record in records {
        let prefix = format!(
            "step {} 壁要素 {} 壁版 {} 壁単体",
            record.step,
            record.elem.0,
            record
                .plate
                .map(|id| id.0.to_string())
                .unwrap_or_else(|| "対応未記録".into())
        );
        let r = match po.wall_response_at(record.elem, record.step) {
            Ok(response) => response,
            Err(reason) => {
                rows.push((prefix, reason.description().into()));
                continue;
            }
        };
        rows.push((
            format!("{prefix} 正規化節点/面内軸/仮想壁柱軸"),
            format!(
                "{:?} / {:?} / {:?}",
                r.nodes, r.inplane_axis, r.virtual_column_axes
            ),
        ));
        for (name, value) in [
            ("Qw[N]", r.qw_n),
            ("Qdir[N]", r.qdir_n),
            ("H[mm]", r.height_mm),
            ("Δw[mm]", r.delta_wall_mm),
            ("R_wall[rad]", r.chord_rotation_rad),
        ] {
            rows.push((format!("{prefix} {name}"), value.to_string()));
        }
        for (name, result) in [
            ("下辺", &r.bottom),
            ("上辺", &r.top),
            ("釣合い残差", &r.equilibrium_residual),
        ] {
            rows.push((
                format!("{prefix} {name} O[mm]/F[N]/M_O[Nmm]"),
                format!(
                    "{:?} / {:?} / {:?}",
                    result.origin_mm, result.force_n, result.moment_nmm
                ),
            ));
        }
        rows.push((
            format!("{prefix} γ_wall"),
            r.material_shear_strain
                .map(|v| v.to_string())
                .unwrap_or_else(|| {
                    r.material_shear_unavailable
                        .unwrap_or(WallUnavailableReason::MaterialShearNotRecovered)
                        .description()
                        .into()
                }),
        ));
        rows.push((
            format!("{prefix} 線材イベント"),
            r.line_events_unavailable
                .unwrap_or(WallUnavailableReason::LineEventsNotApplicable)
                .description()
                .into(),
        ));
        if let Some(mf) = &r.virtual_column {
            for (pos, f) in &mf.at {
                rows.push((
                    format!("{prefix} 仮想壁柱 位置{pos} N引張正/Qy/Qz/Mx/My/Mz[N・Nmm]"),
                    format!("{:?}", f),
                ));
            }
        } else {
            rows.push((
                format!("{prefix} 仮想壁柱"),
                r.virtual_column_unavailable
                    .unwrap_or(WallUnavailableReason::VirtualColumnNotRecorded)
                    .description()
                    .into(),
            ));
        }
    }
    rows
}

fn holding_evaluation_rows(
    model: &Model,
    po: &sepika_solver::nonlinear::pushover::PushoverResult,
    holding: Result<Option<&crate::app::OtherCollapseConfirmation>, String>,
) -> Vec<(String, String)> {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    use sepika_solver::nonlinear::pushover::PushoverTermination;
    let mut rows = vec![("増分解析終了理由".into(), format!("{:?}", po.termination))];
    match holding {
        Ok(earlier) => rows.extend(rc_wall_shear_failure_rows(model, po, earlier)),
        Err(reason) => {
            rows.push(("Ds・保有耐力の評価は保留".into(), reason));
            return rows;
        }
    }
    if crate::app::rc_wall_shear_limit_reason(po).is_some() {
        return rows;
    }
    let above_ground_indices: Vec<_> = model
        .layers()
        .iter()
        .filter(|layer| is_above_ground(layer))
        .map(|layer| layer.index)
        .collect();
    let has_wall_break = po.has_brittle_break()
        || po.rc_wall_shear_break().is_some()
        || matches!(po.termination, PushoverTermination::RcWallShearBreak { .. });
    for (purpose, point, label) in [
        (EvaluationPurpose::Ds, &po.ds_evaluation, "Ds判定"),
        (
            EvaluationPurpose::HoldingCapacity,
            &po.capacity_evaluation,
            "保有耐力比較",
        ),
    ] {
        if purpose == EvaluationPurpose::HoldingCapacity {
            match po.target_qu_step(model) {
                Err(reason) => {
                    rows.push((label.into(), reason));
                    continue;
                }
                Ok(Some(step)) if point.as_ref().is_some_and(|p| p.step != step) => {
                    rows.push((
                        label.into(),
                        format!(
                            "Qu未算定。許容変形量内の評価点step {step}と指定点が一致しません。"
                        ),
                    ));
                    continue;
                }
                _ => {}
            }
        }
        let Some(point) = point else {
            rows.push((label.into(), "目的別評価点が未指定".into()));
            continue;
        };
        rows.push((
            if has_wall_break {
                format!("{label}指定点（参考）")
            } else {
                format!("{label}採用点")
            },
            format!(
                "run={} direction={:?} step={} generation_sha256={} reason={}",
                point.run_id,
                point.direction,
                point.step,
                input_generation_hash(&point.input_generation),
                point.selection_reason
            ),
        ));
        let mut weights = point.member_capacities_n.clone();
        if !weights.is_empty() {
            let ids = App::holding_rank_member_ids(model);
            weights.retain(|(id, _)| ids.contains(id));
        }
        rows.push((format!("{label} 群耐力重み[N]"), format!("{weights:?}")));
        if has_wall_break {
            continue;
        }
        match po.evaluate_stories_in_layers(point, purpose, &above_ground_indices) {
            Ok(stories) => {
                for s in stories {
                    rows.push((format!("{label} 層{} 符号付き層切断面力[N]", s.layer+1), format!("Qu={} Wall={} Brace={} Frame={} βu={} 上層外力={} 基準外力={} 上側支持抵抗={} 残差={} 許容差={}", s.qu_n, s.wall_n, s.brace_n, s.frame_n, s.beta_u, s.external_n, s.reference_n, s.support_n, s.residual_n, s.tolerance_n)));
                }
            }
            Err(reason) => rows.push((format!("{label}集計不能"), reason)),
        }
    }
    rows
}

pub(crate) fn rc_wall_shear_failure_rows(
    model: &Model,
    run: &sepika_solver::nonlinear::pushover::PushoverResult,
    earlier_other: Option<&crate::app::OtherCollapseConfirmation>,
) -> Vec<(String, String)> {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    use sepika_solver::nonlinear::pushover::PushoverTermination;
    let purpose = EvaluationPurpose::Ds;
    let mut rows: Vec<_> = run
        .rc_wall_shear
        .iter()
        .flat_map(|history| &history.issues)
        .map(|(id, reason)| {
            (
                format!("RC耐力壁 ID {} せん断終局照査保留", id.0),
                reason.clone(),
            )
        })
        .collect();
    if let Some(reason) = crate::app::rc_wall_shear_limit_reason(run) {
        rows.push(("Ds・保有耐力の評価は保留".into(), reason));
        return rows;
    }
    let mut reported_layers = Vec::new();
    if run.has_brittle_break() {
        let Some(record) = run.confirmed_history.as_ref().and_then(|h| h.last()) else {
            rows.push(("指定RC梁・柱のQu保留".into(), "確定履歴がありません".into()));
            return rows;
        };
        let evaluation_model = crate::app::holding_analysis_model(model);
        let event = match sepika_job::brittle::brittle_qu(&evaluation_model, run, record.direction)
        {
            Ok(Some(event)) => event,
            Err(reason) => {
                rows.push(("指定RC梁・柱のQu保留".into(), reason));
                return rows;
            }
            Ok(None) => return rows,
        };
        let selection = &model.stress_cfg.rc_brittle
            [sepika_solver::nonlinear::pushover::brittle_index(record.direction, record.sign)];
        rows.push((
            "RC梁・柱のせん断破壊".into(),
            format!(
                "run={} 方向={:?} 符号={:?} step={} 指定範囲の根拠={}",
                record.run_id, record.direction, record.sign, event.step, selection.coverage
            ),
        ));
        for item in selection
            .members
            .iter()
            .filter(|m| event.members.contains(&m.elem))
        {
            rows.push((
                format!("脆性部材 ID {} 層{}", item.elem.0, item.layer + 1),
                item.basis.clone(),
            ));
        }
        let earlier = earlier_other.is_some_and(|other| other.point.step < event.step);
        let reference = earlier || event.restriction.is_some();
        if let Some(reason) = event.restriction {
            rows.push(("指定RC梁・柱の設計採用保留".into(), reason));
        }
        if let Some(other) = earlier_other {
            rows.push(("別途確認した崩壊形".into(), other.describe()));
        } else {
            rows.push((
                "指定RC梁・柱のDs連携保留".into(),
                "同時点の崩壊形が未確認です".into(),
            ));
        }
        for (layer, force) in event.forces_n {
            let label = if reference {
                "参考層せん断力"
            } else {
                "Qu"
            };
            rows.push((
                format!("層{} 指定RC部材破壊時の{label}", layer + 1),
                format!(
                    "{label}={:.3} kN 符号付き層切断面力={:.3} kN",
                    force_kn(force.abs()),
                    force_kn(force)
                ),
            ));
            reported_layers.push(layer);
        }
        if reference && !earlier {
            if let Some(wall) = run.rc_wall_shear_break() {
                for id in &wall.walls {
                    rows.push((
                        format!("RC耐力壁 ID {} 壁脚せん断終局の到達参考", id.0),
                        format!("指定RC部材と同じ step {} で到達", wall.step),
                    ));
                }
            }
            return rows;
        }
    }
    let earlier_other =
        earlier_other.filter(|other| other.point.step as usize + 1 < run.steps.len());
    if let Some(other) = earlier_other {
        rows.push(("採用する先行崩壊".into(), other.describe()));
        for layer in model.layers().iter().filter(|layer| is_above_ground(layer)) {
            let index = layer.index;
            let (label, force_label) = if other.includes_layer(index) {
                ("別途確認した先行崩壊時のQu・βu", "Qu")
            } else {
                ("先行崩壊時の非崩壊階の参考層せん断力とβu", "参考層せん断力")
            };
            let value = match run.evaluate_stories_in_layers(&other.point, purpose, &[index]) {
                Ok(forces) => {
                    let force = &forces[0];
                    format!(
                        "{force_label}={:.3} kN βu={:.6} 符号付き層切断面力={:.3} kN",
                        force_kn(force.qu_n.abs()),
                        force.beta_u,
                        force_kn(force.qu_n)
                    )
                }
                Err(reason) => reason,
            };
            rows.push((format!("層{} {label}", index + 1), value));
        }
    }
    if run.rc_wall_shear_break().is_none()
        && !matches!(
            run.termination,
            PushoverTermination::RcWallShearBreak { .. }
        )
    {
        return rows;
    }
    let model = crate::app::holding_analysis_model(model);
    let (failure, reference_only) = match run.validated_rc_wall_shear_break(&model) {
        Ok(Some(failure)) => (failure, earlier_other.is_some()),
        Ok(None) => return rows,
        Err(reason) => match run.validated_rc_wall_shear_break_reference(&model) {
            Ok(Some(failure)) => {
                rows.push(("RC耐力壁せん断終局の到達参考".into(), reason));
                (failure, true)
            }
            _ => {
                rows.push(("RC耐力壁せん断破壊時点は未確定".into(), reason));
                return rows;
            }
        },
    };
    let point = match crate::app::rc_wall_failure_evaluation_point(run, failure, purpose) {
        Ok(point) => point,
        Err(reason) => {
            rows.push(("RC耐力壁せん断破壊時点は未確定".into(), reason));
            return rows;
        }
    };
    let sign = run.wall_run.as_ref().expect("確定点のrunを検証済み").sign;
    rows.push((
        if reference_only {
            "RC耐力壁せん断終局の到達参考時点".into()
        } else {
            "RC耐力壁せん断破壊時点".into()
        },
        format!(
            "run={} 方向={:?} 加力={sign:?} step={}",
            point.run_id, point.direction, point.step
        ),
    ));
    if earlier_other.is_none() && !run.has_brittle_break() {
        rows.push((
            "先行する他の崩壊形".into(),
            "他の崩壊形が同じrunで先行する場合は、別途照査した根拠と確定stepを登録してください"
                .into(),
        ));
    }
    for &wall in &failure.walls {
        let check = run
            .validated_rc_wall_shear_at(&model, wall, point.step)
            .expect("破壊した壁のrunとstepを検証済み")
            .expect("破壊した壁の照査を検証済み");
        rows.push((
            if reference_only {
                format!("RC耐力壁 ID {} 壁脚せん断終局の到達参考", wall.0)
            } else {
                format!("RC耐力壁 ID {} 壁脚せん断破壊", wall.0)
            },
            format!(
                "層{} 壁脚Q={:.3} kN Qwsu={:.3} kN",
                check.layer + 1,
                force_kn(check.shear_n),
                force_kn(check.ultimate_n)
            ),
        ));
    }
    let indices: Vec<_> = model
        .layers()
        .iter()
        .filter(|layer| is_above_ground(layer) || failure.layers.contains(&layer.index))
        .map(|layer| layer.index)
        .collect();
    for layer in indices {
        if reported_layers.contains(&layer) {
            continue;
        }
        let failed = failure.layers.contains(&layer);
        let label = if earlier_other.is_some() {
            format!("層{} 後行する壁せん断終局の参考値", layer + 1)
        } else if reference_only {
            format!("層{} せん断終局の到達参考値", layer + 1)
        } else if failed {
            format!("層{} せん断破壊時のQu・βu", layer + 1)
        } else {
            format!("層{} 非崩壊階の参考層せん断力とβu", layer + 1)
        };
        let value = match run.evaluate_stories_in_layers(&point, purpose, &[layer]) {
            Ok(forces) => {
                let force = &forces[0];
                format!(
                    "{}={:.3} kN βu={:.6} 符号付き層切断面力={:.3} kN",
                    if failed && !reference_only {
                        "Qu"
                    } else {
                        "参考層せん断力"
                    },
                    force_kn(force.qu_n.abs()),
                    force.beta_u,
                    force_kn(force.qu_n)
                )
            }
            Err(reason) => reason,
        };
        rows.push((label, value));
    }
    rows
}

pub(crate) fn pushover_conditions_text(cfg: &sepika_job::AnalysisSettings) -> String {
    format!("Ai={:?}, Z={}, C0={}, 地盤={:?}, 加力符号={:?}, 基準分割数={}, 目標変位={:?} mm, 目標層間角={:?}, 長期載荷={}, 塑性率={:?}",
        cfg.ai_mode, cfg.z, cfg.c0, cfg.soil, cfg.push_sign, cfg.push_steps,
        cfg.push_use_max_disp.then_some(cfg.push_max_disp),
        cfg.push_use_drift_angle.then_some(1.0/cfg.push_drift_denom), cfg.push_apply_long_term, cfg.ductility_method)
}

pub(crate) fn input_generation_hash(input: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    format!("{:x}", Sha256::digest(input))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn incomplete_check_app(ratios: &[f64]) -> App {
        use crate::app::{JointCheck, MemberChecks, PositionCheck};
        use sepika_core::ids::{ElemId, NodeId, WallPlateId};
        use sepika_design_jp::wall_check::{WallCheck, WallCheckKind};
        use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
        let outcome = CheckOutcome::Checked(CheckResult {
            basis: "入力に対応する検定根拠".into(),
            detail: String::new(),
            components: ratios
                .iter()
                .map(|ratio| CheckComponent {
                    kind: CheckKind::AxialBending,
                    ratio: *ratio,
                    detail: String::new(),
                })
                .collect(),
        });
        let mut app = App::default();
        assert!(app.load_model(crate::sample::portal_frame()));
        app.core.scoped.results = Some(ResultsBundle {
            member_checks: vec![MemberChecks {
                elem: ElemId(0),
                positions: vec![PositionCheck {
                    xi: 0.5,
                    outcome: outcome.clone(),
                }],
            }],
            joint_checks: vec![JointCheck {
                node: NodeId(0),
                label: "接合部".into(),
                outcome: outcome.clone(),
            }],
            wall_checks: vec![WallCheck {
                plate: Some(WallPlateId(0)),
                elem: None,
                node: None,
                case: "ケース".into(),
                kind: WallCheckKind::AllowableShear,
                shear_method: None,
                seismic_target: true,
                skip_kind: None,
                outcome,
                reference_skeleton: None,
            }],
            ..Default::default()
        });
        app.certify_design_fixture();
        assert!(app.require_design_input().is_ok());
        app
    }

    #[test]
    fn incomplete_checks_csv_preserves_unrated_reasons_and_known_ng() {
        for ratios in [
            vec![],
            vec![f64::NAN],
            vec![f64::INFINITY],
            vec![f64::NEG_INFINITY],
            vec![-0.5],
            vec![0.4, f64::NAN],
            vec![1.25, f64::NAN],
        ] {
            let csv = build_report_csv(&incomplete_check_app(&ratios));
            assert!(!csv.contains(",OK,"), "{ratios:?}: {csv}");
            assert_eq!(
                csv.matches(crate::app::INVALID_CHECK_COMPONENTS).count(),
                3,
                "{csv}"
            );
            assert!(csv.contains("入力に対応する検定根拠"));
            if ratios.first() == Some(&1.25) {
                assert_eq!(csv.matches("1.2500,NG（未評価あり）").count(), 3, "{csv}");
                assert!(csv.contains("1,1,0,1,1,0,1.2500"), "{csv}");
                assert!(csv.contains("許容せん断,1,0,1,1,0"), "{csv}");
            } else {
                assert!(csv.contains("1,1,0,0,1,0,\n"), "{csv}");
                assert!(csv.contains("許容せん断,1,0,0,1,0"), "{csv}");
            }
        }
        for (ratio, status) in [(0.0, "OK"), (0.5, "OK"), (1.0, "OK"), (1.25, "NG")] {
            let csv = build_report_csv(&incomplete_check_app(&[ratio]));
            assert_eq!(
                csv.matches(&format!("{ratio:.4},{status},")).count(),
                3,
                "{csv}"
            );
            assert!(!csv.contains(crate::app::INVALID_CHECK_COMPONENTS));
        }
    }

    #[cfg(feature = "gui")]
    #[test]
    fn incomplete_checks_inspector_renders_unrated_reasons_and_known_ng() {
        for (ratios, expected) in [
            (vec![], "未評価:"),
            (vec![f64::NAN], "未評価:"),
            (vec![f64::INFINITY], "未評価:"),
            (vec![f64::NEG_INFINITY], "未評価:"),
            (vec![-0.5], "未評価:"),
            (vec![0.4, f64::NAN], "未評価:"),
            (vec![1.25, f64::NAN], "中央 検定比=1.250 NG（未評価あり）"),
            (vec![0.0], "中央 検定比=0.000"),
            (vec![0.5], "中央 検定比=0.500"),
            (vec![1.0], "中央 検定比=1.000"),
            (vec![1.25], "中央 検定比=1.250 超過"),
        ] {
            let mut app = incomplete_check_app(&ratios);
            app.select_member(sepika_core::ids::ElemId(0));
            let output = egui::Context::default().run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(2000.0, 10000.0),
                    )),
                    ..Default::default()
                },
                |ui| app.inspector_panel(ui),
            );
            let text = output
                .shapes
                .iter()
                .filter_map(|shape| match &shape.shape {
                    egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
                    _ => None,
                })
                .collect::<Vec<_>>()
                .join("\n");
            assert!(text.contains(expected), "{ratios:?}: {text}");
            if ratios.is_empty() || ratios.iter().any(|r| !r.is_finite() || *r < 0.0) {
                assert!(
                    text.contains(crate::app::INVALID_CHECK_COMPONENTS),
                    "{text}"
                );
                assert!(!text.contains("中央 検定比=0."), "{text}");
            } else {
                assert!(
                    !text.contains(crate::app::INVALID_CHECK_COMPONENTS),
                    "{text}"
                );
            }
        }
    }

    fn metrics_810_app(long_term: bool) -> App {
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.load_cases.push(sepika_core::model::LoadCase {
            origin: Default::default(),
            id: sepika_core::ids::LoadCaseId(2),
            name: "P0".into(),
            kind: sepika_core::model::LoadCaseKind::Live,
            nodal: vec![],
            member: vec![],
        });
        model
            .combinations
            .push(sepika_core::model::LoadCombination {
                name: "G+P".into(),
                terms: vec![
                    (sepika_core::ids::LoadCaseId(0), 1.0),
                    (sepika_core::ids::LoadCaseId(2), 1.0),
                ],
            });
        app.load_model(model);
        app.generate_stories_action();
        if long_term {
            app.run_combination(0);
        }
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.core.analysis_cfg.seismic_dir = SeismicDir::X;
        app
    }

    #[test]
    fn 主軸角は両方向の地震静的結果の入力が一致する間だけ出力する() {
        let mut app = metrics_810_app(false);
        assert!(build_report_csv(&app).contains("主軸角Θ[deg]"));
        app.core.analysis_cfg.c0 = 0.3;
        assert!(!build_report_csv(&app).contains("主軸角Θ[deg]"));
        app.run_seismic(SeismicDir::X);
        assert!(!build_report_csv(&app).contains("主軸角Θ[deg]"));
        app.run_seismic(SeismicDir::Y);
        assert!(build_report_csv(&app).contains("主軸角Θ[deg]"));
    }

    #[test]
    fn metrics_810_directional_missing_and_unknown_inputs_only_disable_dependencies() {
        use crate::app::ResultInputKey;
        for direction in [SeismicDir::X, SeismicDir::Y] {
            for failure in ["欠測", "識別欠落", "入力不一致"] {
                let mut app = metrics_810_app(false);
                let results = app.core.scoped.results.as_mut().unwrap();
                if failure == "欠測" {
                    results
                        .statics
                        .retain(|(key, _)| *key != StaticCaseKey::Seismic(direction));
                } else if failure == "識別欠落" {
                    results.input_records.retain(|(key, _)| {
                        *key != ResultInputKey::Static(StaticCaseKey::Seismic(direction))
                    });
                } else {
                    results
                        .input_records
                        .iter_mut()
                        .find(|(key, _)| {
                            *key == ResultInputKey::Static(StaticCaseKey::Seismic(direction))
                        })
                        .unwrap()
                        .1
                        .push(0);
                }
                let m = seismic_story_metrics(&app).remove(0);
                assert_eq!(m.rs_ok.is_none(), direction == SeismicDir::X);
                assert_eq!(m.drift_ok.is_none(), direction == SeismicDir::X);
                assert_eq!(m.re_ok, None);
                let reason = m.re.as_ref().unwrap_err();
                assert!(
                    reason.contains(&format!("地震静的 {direction:?}")),
                    "{reason}"
                );
                assert!(
                    reason.contains(match failure {
                        "欠測" => "ありません",
                        "識別欠落" => "入力識別情報",
                        _ => "一致しません",
                    }),
                    "{reason}"
                );
                assert!(m.fes.is_err());
                let csv = build_report_csv(&app);
                assert!(csv.contains(reason));
            }
        }
    }

    #[test]
    fn story_metrics_use_ai_loads_independently_of_a_saved_gravity_result() {
        use crate::app::ResultInputKey;
        for unknown in [false, true] {
            let mut app = metrics_810_app(true);
            let expected = seismic_story_metrics(&app).remove(0);
            assert!(expected.re.is_ok());
            let results = app.core.scoped.results.as_mut().unwrap();
            let name = results.combos[0].0.clone();
            assert!(sepika_core::load_combo::is_gravity_combination(
                &name,
                &app.core.model
            ));
            let key = ResultInputKey::Combo(name.clone());
            if unknown {
                results.input_records.retain(|(saved, _)| *saved != key);
            } else {
                results
                    .input_records
                    .iter_mut()
                    .find(|(saved, _)| *saved == key)
                    .unwrap()
                    .1
                    .push(0);
            }
            let m = seismic_story_metrics(&app).remove(0);
            assert_eq!(m.rs, Ok(1.0));
            assert!(m.drift.is_ok());
            assert_eq!(m.re, expected.re);
            assert_eq!(m.fes, expected.fes);
        }
    }

    #[test]
    fn metrics_810_current_results_ignore_unrelated_settings_and_reject_related_edits() {
        for long_term in [false, true] {
            let mut app = metrics_810_app(long_term);
            let results = app.core.scoped.results.as_mut().unwrap();
            results
                .combos
                .push(("無関係な組合せ".into(), results.statics[0].1.clone()));
            app.core.analysis_cfg.push_steps += 1;
            app.core.analysis_cfg.push_max_disp += 1.0;
            for dir in [SeismicDir::X, SeismicDir::Y] {
                app.core.analysis_cfg.seismic_dir = dir;
                let m = seismic_story_metrics(&app).remove(0);
                assert_eq!((m.rs, m.fes), (Ok(1.0), Ok(1.0)));
                assert!(m.re.unwrap().abs() < 1e-12);
            }
            app.core.analysis_cfg.c0 += 0.1;
            let m = seismic_story_metrics(&app).remove(0);
            assert!(m.rs.as_ref().unwrap_err().contains("計算設定"));
            assert!(m.re.as_ref().unwrap_err().contains("計算設定"));
            assert_eq!((m.rs_ok, m.re_ok), (None, None));
            assert!(m.fes.is_err());
        }
    }

    #[test]
    fn metrics_810_unknown_or_incompatible_contract_has_no_values_or_verdicts() {
        use sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION;
        for version in [
            None,
            Some(ANALYSIS_CONTRACT_VERSION - 1),
            Some(ANALYSIS_CONTRACT_VERSION + 1),
        ] {
            let mut app = metrics_810_app(false);
            app.core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .analysis_contract_version = version;
            let m = seismic_story_metrics(&app).remove(0);
            assert_eq!((m.rs_ok, m.re_ok), (None, None));
            assert!(m.rs.as_ref().unwrap_err().contains("地震静的 X"));
            let reason = m.re.as_ref().unwrap_err();
            assert!(reason.contains("地震静的 X"));
            assert!(reason.contains("地震静的 Y"));
            assert!(reason.contains("保存版="));
            assert!(m.fes.is_err());
            assert!(build_report_csv(&app).contains(&reason.replace(',', ";")));
        }
    }

    fn drift_result(model: &Model, dir: SeismicDir, response: &StaticOnce) -> StoryMetric {
        let ctx = StoryMetricsCtx {
            seismic_x: (dir == SeismicDir::X).then_some(response),
            seismic_y: (dir == SeismicDir::Y).then_some(response),
            ..Default::default()
        };
        compute_story_metrics_with(model, dir, &ctx).remove(0)
    }

    fn drift_fixture() -> (Model, StaticOnce) {
        let mut model = crate::sample::portal_frame();
        model.stories[1].elevation = Some(3000.0);
        for node in &mut model.nodes[2..] {
            node.coord[2] = 3000.0;
        }
        (
            model,
            StaticOnce {
                story_shears: None,
                story_rigidity: Vec::new(),
                wall_shares: Vec::new(),
                parallel_seismic: None,
                disp: vec![[0.0; 6]; 4],
                member_forces: vec![],
                panel_moments: vec![],
                girder_column_face_forces: Vec::new(),
                rc_column_face_forces: Vec::new(),
                steel_panel_column_face_forces: Vec::new(),
                column_end_axial_forces: Vec::new(),
                column_end_horizontal_forces: Vec::new(),
            },
        )
    }

    #[test]
    fn drift_490_signed_directions_common_height_and_controlling_column() {
        let (model, mut response) = drift_fixture();
        for (dir, d) in [(SeismicDir::X, 0), (SeismicDir::Y, 1)] {
            for sign in [-1.0, 1.0] {
                response.disp[2][d] = sign * 18.0;
                response.disp[3][d] = sign * 10.0;
                let m = drift_result(&model, dir, &response);
                let v = m.drift.unwrap().unwrap();
                assert_eq!(
                    v.member.target,
                    DriftTarget::Column(sepika_core::ids::ElemId(0))
                );
                assert_eq!(v.member.pos, [0.0, 0.0]);
                assert_eq!(v.member.drift, 18.0);
                assert_eq!(v.height_mm, 3000.0);
                assert_eq!(v.angle, 0.006);
                assert_eq!(m.drift_ok, Some(false));
                response.disp[2][d] = sign * 15.0;
                assert_eq!(drift_result(&model, dir, &response).drift_ok, Some(true));
                response.disp[2][d] = sign * 20.0;
                response.disp[3][d] = sign * 18.0;
                let v = drift_result(&model, dir, &response).drift.unwrap().unwrap();
                assert_eq!(
                    v.member.target,
                    DriftTarget::Column(sepika_core::ids::ElemId(0))
                );
                assert_eq!(v.angle, 1.0 / 150.0);
            }
        }
    }

    #[test]
    fn incomplete_wall_drift_keeps_known_exceedance_and_withholds_clear_result() {
        use sepika_core::ids::ElemId;
        use sepika_core::model::ElementKind;

        let (mut model, mut response) = drift_fixture();
        let mut wall = model.elements[0].clone();
        wall.id = ElemId(3);
        wall.kind = ElementKind::Wall;
        wall.section = None;
        model.elements.push(wall);
        for (drift, comparison, verdict) in [(15.0, "比較なし", None), (18.0, "NG", Some(false))]
        {
            response.disp[2][0] = drift;
            let metric = drift_result(&model, SeismicDir::X, &response);
            let [state, target, _, delta, _, comparison_text] = drift_cells(&metric);
            assert!(
                state.contains("別途照査") && state.contains("壁要素3"),
                "{state}"
            );
            assert_eq!(target, "柱0");
            assert_eq!(delta, format!("{drift:.3}"));
            assert_eq!(comparison_text, comparison);
            assert_eq!(metric.drift_ok, verdict);
        }
    }

    #[test]
    fn drift_490_sl_displacements_use_fl_height_for_sloped_split_column() {
        use sepika_core::ids::{ElemId, NodeId};
        let (mut model, mut response) = drift_fixture();
        model.stories[0].elevation = Some(3500.0);
        model.stories[0].sl_offset_mm = Some(-500.0);
        model.stories[1].elevation = Some(7000.0);
        model.stories[1].sl_offset_mm = Some(-600.0);
        for (i, node) in model.nodes.iter_mut().enumerate() {
            node.coord[2] = if i < 2 { 3000.0 } else { 6400.0 };
        }
        model.elements.retain(|e| e.id.0 < 2);
        model.nodes[2].coord[0] = 1000.0;
        let mut middle = model.nodes[2].clone();
        middle.id = NodeId(4);
        middle.coord = [500.0, 0.0, 4700.0];
        model.nodes.push(middle);
        let mut segment = model.elements[0].clone();
        segment.id = ElemId(3);
        segment.nodes = [NodeId(4), NodeId(2)].into_iter().collect();
        model.elements[0].nodes = [NodeId(0), NodeId(4)].into_iter().collect();
        model.elements.push(segment);
        response.disp.push([999.0; 6]);
        response.disp[2][0] = 18.0;
        response.disp[3][0] = 10.0;
        for top_sl in [6400.0, 6300.0] {
            model.stories[1].sl_offset_mm = Some(top_sl - 7000.0);
            model.nodes[2].coord[2] = top_sl;
            model.nodes[3].coord[2] = top_sl;
            let v = drift_result(&model, SeismicDir::X, &response)
                .drift
                .unwrap()
                .unwrap();
            assert_eq!(v.member.target, DriftTarget::Column(ElemId(3)));
            assert_eq!(v.member.pos, [1000.0, 0.0]);
            assert_eq!(v.member.drift, 18.0);
            assert_eq!(v.height_mm, 3500.0);
            assert_eq!(v.angle, 18.0 / 3500.0);
        }
    }

    #[test]
    fn drift_1607_solved_frame_reports_an_ambiguous_column_in_the_layer_and_csv() {
        use sepika_core::ids::{ElemId, NodeId};

        let mut app = App::default();
        for split_mm in [1500.0, 2999.5, 0.5] {
            let (mut model, _) = drift_fixture();
            model.stories[1].elevation = Some(3500.0);
            model.stories[1].sl_offset_mm = Some(-500.0);
            let mut middle = model.nodes[2].clone();
            middle.id = NodeId(4);
            middle.coord[2] = split_mm;
            model.nodes.push(middle);
            let mut segment = model.elements[0].clone();
            segment.id = ElemId(3);
            segment.nodes = [NodeId(4), NodeId(2)].into_iter().collect();
            model.elements[0].nodes[1] = NodeId(4);
            model.elements.push(segment);
            assert!(app.load_model(model));
            app.generate_stories_action();
            app.run_seismic(SeismicDir::X);
            app.run_seismic(SeismicDir::Y);
            assert!(
                app.core.scoped.last_error.is_none(),
                "{split_mm}: {:?}",
                app.core.scoped.last_error
            );
            app.core.analysis_cfg.seismic_dir = SeismicDir::X;
            let results = app.core.scoped.results.as_ref().unwrap();
            let (_, response) = results
                .statics
                .iter()
                .find(|(key, _)| *key == StaticCaseKey::Seismic(SeismicDir::X))
                .unwrap();
            assert!(response.disp[2][0].is_finite());
            assert!(response.disp[4][0].is_finite());
            let metric = seismic_story_metrics(&app).remove(0);
            let csv = build_report_csv(&app);
            if split_mm == 1500.0 {
                let value = metric.drift.as_ref().unwrap().as_ref().unwrap();
                assert_eq!(value.height_mm, 3500.0);
                let a = response.disp[2][0].abs();
                let b = response.disp[3][0].abs();
                let (expected_id, expected_drift) = if a > b { (3, a) } else { (1, b) };
                assert_eq!(
                    value.member.target,
                    DriftTarget::Column(ElemId(expected_id))
                );
                assert_eq!(value.member.drift, expected_drift);
                assert!(expected_drift > 0.0);
                assert_eq!(value.angle, expected_drift / 3500.0);
                assert!(metric.drift_ok.is_some());
                assert!(csv.contains(&format!(
                    "地震静的,X,3500.000,\"算定済み\",柱{expected_id},"
                )));
            } else {
                let reason = metric.drift.as_ref().unwrap_err();
                let boundary = if split_mm == 2999.5 {
                    "上階SLの柱3"
                } else {
                    "下階SLの柱0"
                };
                assert!(reason.contains(boundary), "{reason}");
                assert!(reason.contains("一意に特定できません"), "{reason}");
                assert_eq!(metric.drift_ok, None);
                let [state, id, pos, delta, angle, comparison] = drift_cells(&metric);
                assert_eq!(state, *reason);
                assert_eq!(
                    [id, pos, delta, angle].map(|cell| cell.is_empty()),
                    [true; 4]
                );
                assert_eq!(comparison, "比較なし");
                assert!(csv.contains(&format!(
                    "地震静的,X,3500.000,\"{reason}\",,\"\",,,\"比較なし\","
                )));
            }
        }
    }

    #[test]
    fn drift_490_nonbranching_column_need_not_be_monotone_in_height() {
        use sepika_core::ids::{ElemId, NodeId};
        let (mut model, mut response) = drift_fixture();
        model.elements.retain(|e| e.id.0 == 0);
        for (id, coord) in [(4, [300.0, 0.0, 1800.0]), (5, [600.0, 0.0, 2000.0])] {
            let mut middle = model.nodes[2].clone();
            middle.id = NodeId(id);
            middle.coord = coord;
            model.nodes.push(middle);
            response.disp.push([999.0; 6]);
        }
        model.elements[0].nodes = [NodeId(2), NodeId(4)].into_iter().collect();
        for (id, nodes) in [(3, [NodeId(4), NodeId(5)]), (4, [NodeId(5), NodeId(0)])] {
            let mut segment = model.elements[0].clone();
            segment.id = ElemId(id);
            segment.nodes = nodes.into_iter().collect();
            model.elements.push(segment);
        }
        response.disp[2][0] = -18.0;
        let v = drift_result(&model, SeismicDir::X, &response)
            .drift
            .unwrap()
            .unwrap();
        assert_eq!(v.member.target, DriftTarget::Column(ElemId(0)));
        assert_eq!(v.member.drift, 18.0);
        assert_eq!(v.angle, 0.006);
    }

    #[test]
    fn drift_stops_at_an_interior_branch_without_excluding_other_columns() {
        use sepika_core::ids::{ElemId, NodeId, StoryId};
        use sepika_core::model::ElementKind;

        let (mut model, mut response) = drift_fixture();
        for (id, original, coord) in [
            (4, 2, [300.0, 0.0, 1800.0]),
            (5, 2, [600.0, 0.0, 2000.0]),
            (6, 1, [0.0, 6000.0, 0.0]),
            (7, 3, [0.0, 6000.0, 3000.0]),
        ] {
            let mut node = model.nodes[original].clone();
            node.id = NodeId(id);
            node.coord = coord;
            model.nodes.push(node);
            response.disp.push([0.0; 6]);
        }
        for node in &mut model.nodes {
            node.story = match node.coord[2] {
                0.0 => Some(StoryId(0)),
                3000.0 => Some(StoryId(1)),
                _ => None,
            };
        }
        model.elements[0].nodes = [NodeId(2), NodeId(4)].into_iter().collect();
        for (id, nodes) in [(3, [4, 5]), (4, [5, 0]), (5, [6, 7])] {
            let mut segment = model.elements[0].clone();
            segment.id = ElemId(id);
            segment.nodes = nodes.map(NodeId).into_iter().collect();
            model.elements.push(segment);
        }
        let [x, y] = [0, 1].map(|axis| {
            let mut result = response.clone();
            for (node, value) in [(2, 18.0), (3, 10.0), (7, 10.0)] {
                result.disp[node][axis] = value;
            }
            result
        });
        let ctx = StoryMetricsCtx {
            seismic_x: Some(&x),
            seismic_y: Some(&y),
            ..Default::default()
        };
        let metric =
            |model: &Model| compute_story_metrics_with(model, SeismicDir::X, &ctx).remove(0);
        let kind = ElementKind::Beam;
        model.elements[3].kind = kind;
        let evaluated = metric(&model);
        let drift = evaluated.drift.unwrap().unwrap();
        assert_eq!(drift.member.target, DriftTarget::Column(ElemId(0)));
        assert_eq!(drift.angle, 18.0 / 3000.0);

        model.elements[4].nodes = [NodeId(4), NodeId(0)].into_iter().collect();
        for branch_height_mm in [1000.0, -1000.0, 3500.0] {
            model.nodes[5].coord[2] = branch_height_mm;
            let kind = ElementKind::Beam;
            model.elements[3].kind = kind;
            let evaluated = metric(&model);
            let drift = evaluated.drift.unwrap().unwrap();
            assert_ne!(drift.member.target, DriftTarget::Column(ElemId(0)));
            assert_eq!(drift.angle, 10.0 / 3000.0);
        }
    }

    #[test]
    fn story_drift_excludes_a_top_branch_outside_its_layer() {
        use sepika_core::ids::{ElemId, NodeId, StoryId};
        use sepika_core::model::Story;

        let (mut model, mut response) = drift_fixture();
        model.stories = [-3000.0, 0.0, 3000.0]
            .into_iter()
            .enumerate()
            .map(|(i, z)| Story::new(StoryId(i as u32), format!("{}F", i + 1), Some(z), Some(0.0)))
            .collect();
        for (id, original, coord) in [
            (4, 0, [1000.0, 0.0, -3000.0]),
            (5, 1, [6000.0, 0.0, -3000.0]),
            (6, 1, [0.0, 6000.0, 0.0]),
            (7, 3, [0.0, 6000.0, 3000.0]),
            (8, 2, [1000.0, 0.0, 1500.0]),
        ] {
            let mut node = model.nodes[original].clone();
            node.id = NodeId(id);
            node.coord = coord;
            model.nodes.push(node);
            response.disp.push([0.0; 6]);
        }
        for node in &mut model.nodes {
            node.story = match node.coord[2] {
                -3000.0 => Some(StoryId(0)),
                0.0 => Some(StoryId(1)),
                3000.0 => Some(StoryId(2)),
                _ => None,
            };
        }
        for (id, nodes) in [(3, [6, 7]), (4, [4, 0]), (5, [5, 1])] {
            let mut elem = model.elements[0].clone();
            elem.id = ElemId(id);
            elem.nodes = nodes.map(NodeId).into_iter().collect();
            model.elements.push(elem);
        }
        let [x, y] = [0, 1].map(|axis| {
            let mut result = response.clone();
            for (node, value) in [
                (0, 4.0),
                (1, 4.0),
                (6, 4.0),
                (2, 18.0),
                (3, 10.0),
                (7, 10.0),
            ] {
                result.disp[node][axis] = value;
            }
            result
        });
        let ctx = StoryMetricsCtx {
            seismic_x: Some(&x),
            seismic_y: Some(&y),
            ..Default::default()
        };
        let metric = |model: &Model| {
            compute_story_metrics_with(model, SeismicDir::X, &ctx)
                .pop()
                .unwrap()
        };
        let mut excluded_branch = model.elements[0].clone();
        excluded_branch.id = ElemId(6);
        model.elements.push(excluded_branch);
        for branch_end in [4, 8] {
            model.elements[6].nodes = [NodeId(2), NodeId(branch_end)].into_iter().collect();
            let evaluated = metric(&model);
            assert_eq!(evaluated.drift.unwrap().unwrap().angle, 6.0 / 3000.0);
        }
    }

    #[test]
    fn drift_490_zero_absent_missing_and_nonfinite_are_distinct() {
        let (mut model, mut response) = drift_fixture();
        let zero = drift_result(&model, SeismicDir::X, &response);
        assert_eq!(zero.drift.as_ref().unwrap().as_ref().unwrap().angle, 0.0);
        assert_eq!(zero.drift_ok, Some(true));
        response.disp.truncate(3);
        let m = drift_result(&model, SeismicDir::X, &response);
        assert!(m.drift.unwrap_err().contains("節点3"));
        assert_eq!(m.drift_ok, None);
        response.disp.push([f64::NAN; 6]);
        assert!(drift_result(&model, SeismicDir::X, &response)
            .drift
            .is_err());
        model.elements.clear();
        let m = drift_result(&model, SeismicDir::X, &response);
        assert!(m.drift.unwrap().is_none());
        assert_eq!(m.drift_ok, None);
        let m = compute_story_metrics_with(&model, SeismicDir::Y, &StoryMetricsCtx::default())
            .remove(0);
        assert!(m.drift.unwrap_err().contains("未計算"));
    }

    #[test]
    fn drift_490_app_and_csv_share_case_direction_provenance_and_reason() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        app.run_seismic(SeismicDir::X);
        assert!(app.core.scoped.last_error.is_none());
        let st = &mut app.core.scoped.results.as_mut().unwrap().statics[0].1;
        st.disp[2][0] = 18.0;
        st.disp[3][0] = 10.0;
        app.core.analysis_cfg.seismic_dir = SeismicDir::X;
        let mut other_case = app.core.scoped.results.as_ref().unwrap().statics[0]
            .1
            .clone();
        other_case.disp.fill([999.0; 6]);
        let user_case = StaticCaseKey::User(sepika_core::ids::LoadCaseId(0));
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .statics
            .push((user_case, other_case));
        app.core.scoped.last_static = Some(StaticKey::Case(user_case));
        let metric = seismic_story_metrics(&app).remove(0);
        assert_eq!(
            metric
                .drift
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .member
                .drift,
            18.0
        );
        let cells = drift_cells(&metric);
        let csv = build_report_csv(&app);
        assert!(csv.contains("地震静的,X,3500.000"));
        for cell in &cells {
            assert!(csv.contains(cell), "{cell}: {csv}");
        }
        app.core.analysis_cfg.seismic_dir = SeismicDir::Y;
        let m = seismic_story_metrics(&app).remove(0);
        assert!(m.drift.unwrap_err().contains("地震静的 Y"));
        assert!(build_report_csv(&app).contains("未計算: 地震静的 Y"));
        app.core.analysis_cfg.seismic_dir = SeismicDir::X;
        app.core.model.nodes[2].coord[0] += 10.0;
        let m = seismic_story_metrics(&app).remove(0);
        assert!(m.drift.as_ref().unwrap_err().contains("不整合"));
        assert!(build_report_csv(&app).contains(m.drift.as_ref().unwrap_err()));
        app.core.model.stories[1].elevation = Some(f64::NAN);
        assert!(seismic_story_metrics(&app).is_empty());
        assert!(build_report_csv(&app).contains("層間変形角 算定不能"));
    }

    #[test]
    fn story_metric_dependencies_separate_ordinary_and_parallel_displacements() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        assert!(app.core.scoped.last_error.is_none());
        let results = app.core.scoped.results.as_ref().unwrap();
        let ctx = metrics_ctx_from_results(Some(results));
        let normal = compute_story_metrics_with(&app.core.model, SeismicDir::X, &ctx);
        assert_eq!(normal[0].rs, Ok(1.0));
        assert_eq!(normal[0].re, Ok(0.0));
        assert_eq!(normal[0].fes, Ok(1.0));
        let absent =
            compute_story_metrics_with(&app.core.model, SeismicDir::X, &StoryMetricsCtx::default());
        assert!(absent[0].re.as_ref().unwrap_err().contains("X/Y 方向"));
        assert_eq!(absent[0].re_ok, None);
        assert!(absent[0].fes.is_err());

        let mut missing = ctx.seismic_x.unwrap().clone();
        missing.disp.truncate(1);
        let missing_ctx = StoryMetricsCtx {
            seismic_x: Some(&missing),
            ..ctx.clone()
        };
        let ordinary_missing =
            compute_story_metrics_with(&app.core.model, SeismicDir::X, &missing_ctx);
        assert!(ordinary_missing[0].drift.is_err());
        assert_eq!(ordinary_missing[0].rs, normal[0].rs);
        assert_eq!(ordinary_missing[0].re, normal[0].re);

        let mut missing = ctx.seismic_x.unwrap().clone();
        missing.parallel_seismic = None;
        let missing_ctx = StoryMetricsCtx {
            seismic_x: Some(&missing),
            ..ctx.clone()
        };
        let invalid = compute_story_metrics_with(&app.core.model, SeismicDir::X, &missing_ctx);
        assert!(invalid[0].drift.is_ok());
        assert!(invalid[0].rs.is_err());
        assert!(invalid[0].re.is_err());
        assert_eq!(invalid[0].rs_ok, None);
        assert_eq!(invalid[0].re_ok, None);
        assert!(invalid[0].fes.is_err());

        let mut model = app.core.model.clone();
        model.stories[1].elevation = Some(f64::NAN);
        let invalid = compute_story_metrics_with(&model, SeismicDir::X, &ctx);
        assert!(invalid.is_empty());
        assert!(!model.story_level_diagnostics().is_empty());
    }

    #[test]
    fn test_report_and_metrics_from_sample_flow() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        app.run_seismic(SeismicDir::X);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );

        let ctx = metrics_ctx_from_results(app.core.scoped.results.as_ref());
        let metrics = compute_story_metrics_with(&app.core.model, SeismicDir::X, &ctx);
        assert_eq!(metrics.len(), 1);
        assert!(
            metrics[0]
                .drift
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .member
                .drift
                > 0.0
        );
        assert!(*metrics[0].rs.as_ref().unwrap() > 0.0);

        let csv = build_report_csv(&app);
        assert!(csv.contains("[モデル概要]"));
        assert!(csv.contains("[層指標(二次設計)]"));
        assert!(csv.contains("[部材検定]"));
        assert!(csv.lines().any(|line| line.ends_with(",照査範囲")));
        assert!(csv
            .lines()
            .any(|line| line.ends_with(",材軸ねじりとそれを含む組合せは検定対象外")));
        assert!(csv.contains("[接合部検定]"), "{csv}");
        assert!(
            csv.lines().any(|line| line.contains("仕口パネル（S）")
                && line.contains("上下に柱が1本ずつある標準形式の対象外")),
            "{csv}"
        );
        assert!(!csv.contains("[数量積算"));
    }

    /// 未設定の割当領域があるとき、CSV レポートに件数と対象 ID を記載する。
    #[test]
    fn test_report_csv_records_unset_assignment_regions() {
        use sepika_core::ids::{ElemId, NodeId};
        use sepika_core::model::{
            ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node,
        };
        let mut app = App::default();
        let mut model = Model::default();
        for (i, (x, y)) in [(0.0, 0.0), (4000.0, 0.0), (4000.0, 4000.0), (0.0, 4000.0)]
            .into_iter()
            .enumerate()
        {
            model.nodes.push(Node {
                id: NodeId(i as u32),
                coord: [x, y, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            });
        }
        for (i, (a, b)) in [(0u32, 1u32), (1, 2), (2, 3), (3, 0)]
            .into_iter()
            .enumerate()
        {
            model.elements.push(ElementData {
                id: ElemId(i as u32),
                kind: ElementKind::Beam,
                nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
                section: None,
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            });
        }
        model.rebuild_floor_assignment_regions();
        app.core.model = model;
        let csv = build_report_csv(&app);
        assert!(csv.contains("[未設定の割当領域]"), "{csv}");
        assert!(csv.contains("床板 未設定件数,1"), "{csv}");
        assert!(csv.contains("床板 対象ID,R0"), "{csv}");
    }

    #[test]
    fn test_report_without_results() {
        let app = App::default();
        let csv = build_report_csv(&app);
        assert!(csv.contains("解析結果なし"));
        assert!(!has_report_content(&app.core.scoped.results));
    }
    #[test]
    fn panel_505_csv_keeps_incomplete_and_checked_planes_separate() {
        use crate::app::{JointCheck, ResultsBundle};
        use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
        let mut app = App::default();
        let results = ResultsBundle {
            joint_checks: vec![
                JointCheck {
                    node: sepika_core::ids::NodeId(0),
                    label: "パネルゾーン(S) X-Z".into(),
                    outcome: CheckOutcome::Skipped {
                        reason: "接合部 ID 0 db=580/480 上位置差=50 下位置差=-50 段違い".into(),
                    },
                },
                JointCheck {
                    node: sepika_core::ids::NodeId(0),
                    label: "パネルゾーン(S) Y-Z".into(),
                    outcome: CheckOutcome::Checked(CheckResult {
                        basis: "標準形式".into(),
                        detail: String::new(),
                        components: vec![CheckComponent {
                            kind: CheckKind::Shear,
                            ratio: 0.5,
                            detail: String::new(),
                        }],
                    }),
                },
            ],
            ..Default::default()
        };
        app.core.scoped.results = Some(results);
        app.certify_design_fixture();
        let csv = build_report_csv(&app);
        assert!(csv.contains("パネルゾーン(S) X-Z,-,検定不能,接合部 ID 0"));
        assert!(csv.contains("上位置差=50 下位置差=-50"));
        assert!(csv.contains("パネルゾーン(S) Y-Z,0.5000,OK,標準形式"));
    }
}
