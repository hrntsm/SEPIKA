//! 方向別の地震応答に基づく層指標と主軸角。

use super::evaluate_story_eccentricity;
use super::holding_capacity::{stiffness_ratios, StoryShape};
use super::stiffness_ratio::{max_story_drift, DriftTarget, MemberDrift};
use sepika_core::ids::StoryId;
use sepika_core::model::{Layer, LoadCaseKind, Model, StoryLevelKind, EX_CASE_NAME, EY_CASE_NAME};
use sepika_core::wall_expand::with_wall_elements;
use sepika_solver::statics::analysis::{
    seismic_layer_resultants, SeismicDir, SeismicLayerResultant,
};
use sepika_solver::statics::linear::StaticOnce;

const STORY_DRIFT_LIMIT: f64 = 1.0 / 200.0;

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
    pub shape: Result<StoryShape, String>,
}

impl StoryMetric {
    pub fn fes(&self) -> Result<f64, String> {
        self.shape
            .as_ref()
            .map(|shape| shape.fes())
            .map_err(Clone::clone)
    }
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
pub struct StoryMetricsCtx<'a> {
    /// X 方向加力の弾性応力解析結果（剛心の精算 ki=Qi/δi 用）
    pub seismic_x: Option<&'a StaticOnce>,
    /// Y 方向加力の弾性応力解析結果（同上）
    pub seismic_y: Option<&'a StaticOnce>,
    /// 層間変形角・Rsに用いる選択方向の結果生成入力・計算契約の不整合。
    pub drift_error: Option<String>,
    /// Reに用いるX/Y結果の欠測、生成入力・計算契約の不整合。
    pub re_error: Option<String>,
}

pub fn is_above_ground(layer: &Layer) -> bool {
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
pub fn compute_story_metrics(
    response: super::story_rigidity::FloorResponse,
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
    let expanded = can_evaluate.then(|| with_wall_elements(model));
    let evaluation_model = expanded.as_deref().unwrap_or(model);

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
                                response,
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
                        SeismicDir::X => ecc.re_x,
                        SeismicDir::Y => ecc.re_y,
                    })
                    .map_err(|reason| format!("{} {:?}: Re 算定不能: {reason}", l.name, dir));
                (rs, re, reference)
            } else {
                (Err("地階は対象外".into()), Err("地階は対象外".into()), None)
            };
            let shape = match (&rs, &re) {
                (Ok(rs), Ok(re)) => StoryShape::new(*rs, *re),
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
                shape,
            }
        })
        .collect()
}

/// X/Y の標準地震力の分布が一致し、有効な両方向の応答がある場合の主軸角 [rad]。
pub fn seismic_principal_axis(model: &Model, ctx: &StoryMetricsCtx<'_>) -> Option<f64> {
    if ctx.re_error.is_some() {
        return None;
    }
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
    Some(super::principal_axis::principal_axis_from_results(
        model,
        &p,
        ctx.seismic_x?,
        ctx.seismic_y?,
    ))
}

pub fn drift_target_text(target: &DriftTarget) -> String {
    match target {
        DriftTarget::Column(column) => format!("柱{}", column.0),
        DriftTarget::WallEdge { wall, plate, edge } => match plate {
            Some(plate) => format!("壁要素{} 壁版{} 端{}", wall.0, plate.0, edge + 1),
            None => format!("壁要素{} 端{}", wall.0, edge + 1),
        },
    }
}
