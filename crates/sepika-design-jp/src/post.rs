//! 鋼製間柱の独立した許容応力度検定。力・長さは N-mm 系。

use crate::{CheckKind, CheckOutcome, DesignCtx, LoadTerm, MemberForcesAt, MemberKind};
use sepika_core::load_combo::effective_combination_terms;
use sepika_core::model::{BeamSupport, LoadCaseKind, LoadPurpose, Model, SecondaryMember};
use sepika_load::floor::response::{
    beam_response, projected_beam_response, BeamResponse, Polynomial, SectionForces,
};

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostPositionResult {
    pub position: f64,
    pub forces: PostSectionForces,
    pub check: CheckOutcome,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostSectionForces {
    pub pos: f64,
    pub n: f64,
    pub qy: f64,
    pub qz: f64,
    pub mx: f64,
    pub my: f64,
    pub mz: f64,
}

/// 軸力が未算定の指定断面で確認できた局部横荷重による断面力。非有限の成分は None。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostLateralSection {
    pub position_mm: f64,
    pub mz_n_mm: Option<f64>,
    pub my_n_mm: Option<f64>,
    pub qy_n: Option<f64>,
    pub qz_n: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostDisplacement {
    /// 強軸・弱軸方向の絶対最大変位 `[mm]`。
    pub axes_mm: [Option<f64>; 2],
    /// 二方向の同位置合成による絶対最大変位 `[mm]`。
    pub resultant_mm: Option<f64>,
}

impl PostDisplacement {
    /// スパン \[mm\] に対する合成最大変位の比。非有限値は返さない。
    pub fn relative(&self, span_mm: f64) -> Option<f64> {
        let ratio = crate::floor::deflection_span_ratio(self.resultant_mm?, span_mm);
        ratio.is_finite().then_some(ratio)
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostCombinationResult {
    pub name: String,
    pub short_term: bool,
    pub positions: Vec<PostPositionResult>,
    /// 鉛直端部反力 `[N]`。始端、終端の順。
    pub gravity_reactions: Option<[f64; 2]>,
    /// 鉛直反力と強軸方向の横反力を同時に受ける接合。未指定時は None。
    pub bolts: Option<crate::floor_bolt::BeamBoltResult>,
    pub deflection_ratio: Option<f64>,
    pub reasons: Vec<String>,
    /// 全体X/Y方向の横反力 `[N]`。始端、終端の順。
    pub lateral_reactions: Option<[[f64; 2]; 2]>,
    /// 強軸・弱軸の固定端曲げ `[N mm]`。始端、終端の順。
    pub support_moments: Option<[[f64; 2]; 2]>,
    pub displacement: Option<PostDisplacement>,
    /// 検定比の数値が未算定でも、たわみの限界超過を確定できたか。
    #[serde(default)]
    pub deflection_limit_exceeded_without_ratio: bool,
    /// 組合せ断面力とは別に表示する横断面力。検定と最大断面力の集計には使わない。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub lateral_sections: Vec<PostLateralSection>,
}

impl PostCombinationResult {
    fn record_lateral_sections(
        &mut self,
        span_mm: f64,
        [strong, weak]: [Option<[SectionForces; 4]>; 2],
        first: usize,
    ) {
        let Some(sections) = strong.as_ref().or(weak.as_ref()) else {
            return;
        };
        let finite = |v: f64| v.is_finite().then_some(v);
        self.lateral_sections = sections
            .iter()
            .enumerate()
            .skip(first)
            .map(|(i, section)| PostLateralSection {
                position_mm: section.t * span_mm,
                mz_n_mm: strong.as_ref().and_then(|s| finite(s[i].moment)),
                my_n_mm: weak.as_ref().and_then(|s| finite(s[i].moment)),
                qy_n: strong.as_ref().and_then(|s| finite(s[i].shear)),
                qz_n: weak.as_ref().and_then(|s| finite(s[i].shear)),
            })
            .collect();
        self.lateral_sections.dedup();
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostDesignResult {
    pub support: BeamSupport,
    pub check_bolts: bool,
    pub combinations: Vec<PostCombinationResult>,
    pub reasons: Vec<String>,
}
impl PostDesignResult {
    pub fn ratio(&self) -> f64 {
        self.evaluated_ratio().unwrap_or(0.0).max(0.0)
    }

    /// たわみ・断面・指定した端部接合の評価済み最大比。評価済み項目がなければ None。
    pub fn evaluated_ratio(&self) -> Option<f64> {
        self.combinations
            .iter()
            .flat_map(|c| {
                c.positions
                    .iter()
                    .filter_map(|p| match &p.check {
                        CheckOutcome::Checked(r) => Some(r.ratio()),
                        _ => None,
                    })
                    .chain(c.deflection_ratio)
                    .chain(c.bolts.as_ref().and_then(|b| b.max_ratio()))
            })
            .reduce(f64::max)
    }

    /// 必要な組合せと検定位置が揃う場合の総合判定。
    pub fn verdict(&self) -> Option<bool> {
        if !self.complete() {
            return None;
        }
        self.evaluated_ratio().and_then(crate::ratio_verdict)
    }

    pub fn complete(&self) -> bool {
        self.reasons.is_empty()
            && !self.combinations.is_empty()
            && self.combinations.iter().all(|c| {
                c.reasons.is_empty()
                    && (!self.check_bolts || c.bolts.as_ref().is_some_and(|b| b.complete()))
                    && c.deflection_ratio.is_some()
                    && !c.positions.is_empty()
                    && c.positions.iter().all(|p| {
                        matches!(&p.check, CheckOutcome::Checked(r) if r.components.iter().any(|c| c.kind == CheckKind::AxialBending))
                    })
            })
    }
}

fn squared_norm(first: &Polynomial, second: &Polynomial) -> Polynomial {
    let scale = first
        .0
        .iter()
        .chain(&second.0)
        .map(|v| v.abs())
        .fold(0.0, f64::max);
    if scale == 0.0 {
        return Polynomial::constant(0.0);
    }
    // 極値位置だけを求めるため、二乗があふれない共通尺度を使える。
    let first = Polynomial(first.0.iter().map(|v| v / scale).collect());
    let second = Polynomial(second.0.iter().map(|v| v / scale).collect());
    first.multiply(&first).add(&second.multiply(&second))
}

fn resultant_displacement(y: &BeamResponse, z: &BeamResponse) -> Result<f64, String> {
    let mut knots = vec![0.0, 1.0];
    for response in [y, z] {
        knots.extend(response.intervals.iter().flat_map(|i| i.range));
    }
    knots.sort_by(f64::total_cmp);
    knots.dedup();
    let mut resultant_mm = 0.0_f64;
    for w in knots.windows(2) {
        let range = [w[0], w[1]];
        let ([dy, dz], exponent) = y
            .interval_from(w[0])
            .paired_displacement_on(z.interval_from(w[0]), range);
        let squared = squared_norm(&dy, &dz);
        for t in squared
            .extrema_positions(0.0, 1.0)
            .ok_or("応答・検定の評価位置を有限値で算定できません")?
        {
            let delta = libm::ldexp(dy.value(t).hypot(dz.value(t)), exponent);
            if !delta.is_finite() {
                return Err("同位置合成変位を有限値で算定できません".into());
            }
            resultant_mm = resultant_mm.max(delta);
        }
    }
    Ok(resultant_mm)
}

/// 保存組合せごとに、既存の鉛直荷重伝達を一度だけ取り込んで検定する。
pub fn design_post(model: &Model, sm: &SecondaryMember) -> PostDesignResult {
    let input = model.post_design_inputs.iter().find(|i| i.member == sm.id);
    let mut result = PostDesignResult {
        support: input.map(|i| i.lateral_support).unwrap_or_default(),
        check_bolts: input.is_some_and(|i| i.web_bolts.is_some()),
        combinations: Vec::new(),
        reasons: Vec::new(),
    };
    if let Err(reason) = model.validate_secondary_primary_overlap(sm) {
        result.reasons.push(reason);
        return result;
    }
    let Some(input) = input else {
        result.reasons.push("間柱検定条件が未設定です".into());
        return result;
    };
    if !model
        .wall_regions
        .iter()
        .any(|r| r.posts.iter().any(|p| p.id == sm.id))
    {
        result.reasons.push("壁領域に所属していません".into());
    }
    if sm.is_detached() {
        result.reasons.push("支持先が未解決です".into());
    }
    if sm.is_cantilever() && input.lateral_support != BeamSupport::FixedStart {
        result
            .reasons
            .push("片持ち配置の横支持は、支持アンカーがある始端固定のみ設定できます".into());
    }
    let Some((a, b, l)) = model.secondary_member_axis(sm) else {
        result.reasons.push("材軸長さが未確定です".into());
        return result;
    };
    if (b[0] - a[0]).hypot(b[1] - a[1]) > 1e-6 {
        result.reasons.push("鉛直な間柱のみ対応しています".into());
    }
    let Some(sec) = sm.section.and_then(|id| model.section(id)) else {
        result.reasons.push("断面が未設定です".into());
        return result;
    };
    if let Err(reason) = sec.require_use(sepika_core::model::FrameSectionUse::Post) {
        result.reasons.push(reason);
        return result;
    }
    let Some(mat) = model.secondary_material(sm) else {
        result.reasons.push("材料が未設定です".into());
        return result;
    };
    let valid_shape = mat.category == sepika_core::model::MaterialCategory::Steel
        && match &sec.shape {
            Some(sepika_core::section_shape::SectionShape::SteelH { .. }) => true,
            Some(sepika_core::section_shape::SectionShape::SteelBox {
                thick,
                horizontal_thick,
                ..
            }) => thick == horizontal_thick,
            _ => false,
        };
    if !valid_shape {
        result
            .reasons
            .push("断面検定の対象は寸法が確定したH形鋼・等厚角形鋼管です".into());
    }
    let angle = input.strong_direction_deg.filter(|v| v.is_finite());
    if angle.is_none() {
        result
            .reasons
            .push("断面の強軸方向が未設定または不正です".into());
        return result;
    }
    let theta = angle.unwrap().to_radians();
    let strong = [theta.cos(), theta.sin()];
    let weak = [-strong[1], strong[0]];
    let lk = input
        .buckling_lengths_mm
        .filter(|v| v.iter().all(|v| v.is_finite() && *v > 0.0));
    let lb = input
        .lateral_buckling_length_mm
        .filter(|v| v.is_finite() && *v > 0.0);
    if lk.is_none() {
        result
            .reasons
            .push("強軸・弱軸の軸圧縮座屈長さが未設定または不正です".into());
    }
    if lb.is_none() {
        result
            .reasons
            .push("横補剛間隔が未設定または不正です".into());
    }
    if input.combinations.is_empty() {
        result
            .reasons
            .push("検定対象の荷重組合せが未設定です".into());
    }
    for &(idx, short) in &input.combinations {
        let Some(combo) = model.combinations.get(idx) else {
            result
                .reasons
                .push("検定対象の荷重組合せが存在しません".into());
            continue;
        };
        let mut c = PostCombinationResult {
            name: combo.name.clone(),
            short_term: short,
            positions: Vec::new(),
            lateral_sections: Vec::new(),
            gravity_reactions: None,
            bolts: None,
            lateral_reactions: None,
            support_moments: None,
            displacement: None,
            deflection_ratio: None,
            deflection_limit_exceeded_without_ratio: false,
            reasons: Vec::new(),
        };
        let terms = match effective_combination_terms(combo, &model.load_cases) {
            Ok(terms) => terms,
            Err(reason) => {
                c.reasons.push(reason);
                result.combinations.push(c);
                continue;
            }
        };
        let mut gravity = Vec::new();
        let mut gravity_reactions = [0.0; 2];
        let mut gravity_valid = true;
        let mut lateral = [Vec::new(), Vec::new()];
        let mut lateral_valid = true;
        let mut has_lateral = false;
        for (case_id, factor) in terms {
            if factor == 0.0 {
                continue;
            }
            let case = model
                .load_cases
                .iter()
                .find(|c| c.id == case_id)
                .expect("組合せで参照するケースは検証済み");
            if matches!(
                case.kind,
                LoadCaseKind::Dead | LoadCaseKind::Live | LoadCaseKind::LiveSeismic
            ) {
                if model
                    .load_cases
                    .iter()
                    .filter(|c| c.kind == case.kind)
                    .count()
                    != 1
                {
                    c.reasons.push(
                        "同種の鉛直荷重ケースが複数あり既存自動伝達の所属を確定できません".into(),
                    );
                    gravity_valid = false;
                } else {
                    let transfer = sepika_load::cascade::solve_for_design(
                        model,
                        |s| match case.kind {
                            LoadCaseKind::Dead => model.slab_dead_intensity(s),
                            LoadCaseKind::Live => {
                                model.slab_intensity(s, LoadPurpose::Frame)
                                    - model.slab_dead_intensity(s)
                            }
                            LoadCaseKind::LiveSeismic => {
                                model.slab_intensity(s, LoadPurpose::Seismic)
                                    - model.slab_dead_intensity(s)
                            }
                            _ => 0.0,
                        },
                        case.kind == LoadCaseKind::Dead,
                    );
                    match transfer {
                        Ok(t) if t.member_support_error(sm.id).is_some() => {
                            let reason = t.member_support_error(sm.id).unwrap();
                            c.reasons.push(format!("鉛直荷重伝達: {reason}"));
                            gravity_valid = false;
                        }
                        Ok(t) => {
                            if !t.cyclic.is_empty()
                                || !t.invalid_end_shares.is_empty()
                                || !t.unresolved.is_empty()
                            {
                                c.reasons.push(
                                    "鉛直荷重伝達に循環・負担率未設定・支持先未解決があります"
                                        .into(),
                                );
                                if t.has_incomplete_dependency(sm.id) {
                                    gravity_valid = false;
                                    c.reasons.push("間柱への鉛直荷重伝達が未確定です".into());
                                }
                            }
                            if let Some(entry) = t.members.get(&sm.id) {
                                gravity.extend(
                                    entry.member_loads.iter().map(|load| load.scaled(factor)),
                                );
                                for (combined, reaction) in
                                    gravity_reactions.iter_mut().zip(entry.reactions)
                                {
                                    *combined += reaction * factor;
                                }
                            } else {
                                c.reasons.push("間柱の鉛直荷重伝達が未解決です".into());
                                gravity_valid = false;
                            }
                        }
                        Err(e) => {
                            c.reasons.push(format!("鉛直荷重伝達: {e}"));
                            gravity_valid = false;
                        }
                    }
                }
            }
            for load in input
                .lateral_loads
                .iter()
                .filter(|load| load.case == case_id)
            {
                if !load.direction.iter().all(|v| v.is_finite())
                    || (load.direction[0].hypot(load.direction[1]) - 1.0).abs() > 1e-8
                {
                    c.reasons
                        .push("局部横荷重の方向は単位ベクトルが必要です".into());
                    lateral_valid = false;
                    continue;
                }
                has_lateral = true;
                for (axis, d) in [strong, weak].iter().enumerate() {
                    let projection = load.direction[0] * d[0] + load.direction[1] * d[1];
                    lateral[axis].push((&load.load, factor, projection));
                }
            }
        }
        if !has_lateral {
            c.reasons
                .push("局部横荷重が未設定です。風・地震の横荷重に対して未検定です".into());
        }
        if gravity_valid {
            if gravity_reactions.iter().all(|v| v.is_finite()) {
                c.gravity_reactions = Some(gravity_reactions);
            } else {
                c.reasons
                    .push("鉛直端部反力を有限値で算定できません".into());
            }
        }
        let evaluated = (|| -> Result<(), String> {
            if !lateral_valid {
                return Ok(());
            }
            let [(y, strong_mm), (z, weak_mm)] =
                [("強軸", &lateral[0], sec.iy), ("弱軸", &lateral[1], sec.iz)].map(
                    |(axis, loads, inertia)| {
                        let response = match projected_beam_response(
                            loads.iter().copied(),
                            l,
                            mat.young * inertia,
                            input.lateral_support,
                        ) {
                            Ok(response) => response,
                            Err(reason) => {
                                c.reasons
                                    .push(format!("{axis}方向の局部横荷重応答: {reason}"));
                                return (None, None);
                            }
                        };
                        let delta = match response.maximum_abs_displacement_mm() {
                            Ok(delta) => Some(delta),
                            Err(reason) => {
                                c.reasons.push(format!(
                                    "{axis}方向の局部横荷重の変位が未算定です（{reason}）"
                                ));
                                None
                            }
                        };
                        (Some(response), delta)
                    },
                );
            let axes_mm = [strong_mm, weak_mm];
            let resultant_mm = match (&y, &z, axes_mm) {
                (_, _, [Some(delta), Some(0.0)] | [Some(0.0), Some(delta)]) => Some(delta),
                (Some(y), Some(z), [Some(_), Some(_)]) => match resultant_displacement(y, z) {
                    Ok(delta) => Some(delta),
                    Err(reason) => {
                        c.reasons.push(format!("合成変位が未算定です（{reason}）"));
                        None
                    }
                },
                _ => None,
            };
            if axes_mm.iter().any(Option::is_some) {
                c.displacement = Some(PostDisplacement {
                    axes_mm,
                    resultant_mm,
                });
            }
            if let Some(delta) = resultant_mm {
                let relative_displacement = crate::floor::deflection_span_ratio(delta, l);
                match input
                    .deflection_limit_denom
                    .filter(|d| d.is_finite() && *d > 0.0)
                {
                    Some(d) => {
                        let ratio = relative_displacement * d;
                        if ratio.is_finite() {
                            c.deflection_ratio = Some(ratio);
                        } else {
                            c.deflection_limit_exceeded_without_ratio = delta > l / d;
                            let reason = if relative_displacement.is_finite() {
                                "たわみ検定比の乗算で非有限値が発生しました"
                            } else {
                                "たわみの材長比（δ/L）の除算で非有限値が発生しました"
                            };
                            c.reasons.push(reason.into());
                        }
                    }
                    None => c
                        .reasons
                        .push("たわみ限界が未設定または不正のため、変位のみ算定しています".into()),
                }
            }

            if let (Some(bolts), Some(gravity_n), Some(strong_response)) =
                (&input.web_bolts, c.gravity_reactions, &y)
            {
                let sign = (b[2] - a[2]).signum();
                let mut joint = crate::floor_bolt::check_bolt_group(
                    &sec.name,
                    bolts,
                    [-sign * gravity_n[0], sign * gravity_n[1]],
                    strong_response.reactions,
                    [true, !sm.is_cantilever()],
                    if short {
                        LoadTerm::Short
                    } else {
                        LoadTerm::Long
                    },
                );
                if input.lateral_support != BeamSupport::Pinned {
                    joint.reasons.push(
                        "間柱の固定端曲げの伝達は別途照査が必要です。せん断比は参考値です".into(),
                    );
                }
                if z.as_ref().is_some_and(|weak| {
                    weak.reactions
                        .iter()
                        .zip(strong_response.reactions)
                        .any(|(&qz_n, qy_n)| {
                            !crate::member_design_check::steel_roundoff(qz_n, qy_n.abs())
                        })
                }) {
                    c.reasons.push("間柱の弱軸方向の接合部は別途照査してください。ボルト検定は強軸方向の接合面内のみです".into());
                }
                c.bolts = Some(joint);
            }
            let (Some(y), Some(z)) = (&y, &z) else {
                let sections =
                    [y.as_ref(), z.as_ref()].map(|axis| axis.map(BeamResponse::design_sections));
                c.record_lateral_sections(l, sections, 0);
                if c.gravity_reactions.is_some() && !c.lateral_sections.is_empty() {
                    c.reasons.push(
                        "一方向の局部横荷重応答が未算定のため、軸力を算定していません".into(),
                    );
                }
                return Ok(());
            };
            let mut lateral_reactions = [[0.0; 2]; 2];
            let mut support_moments = [[0.0; 2]; 2];
            for (k, (reaction, moment)) in lateral_reactions
                .iter_mut()
                .zip(&mut support_moments)
                .enumerate()
            {
                *reaction = [
                    y.reactions[k] * strong[0] + z.reactions[k] * weak[0],
                    y.reactions[k] * strong[1] + z.reactions[k] * weak[1],
                ];
                *moment = [y.support_moments[k], z.support_moments[k]];
            }
            if lateral_reactions.iter().flatten().all(|v| v.is_finite()) {
                c.lateral_reactions = Some(lateral_reactions);
            } else {
                c.reasons
                    .push("局部横荷重の横反力の計算で非有限値が発生しました".into());
            }
            if support_moments.iter().flatten().all(|v| v.is_finite()) {
                c.support_moments = Some(support_moments);
            } else {
                c.reasons
                    .push("局部横荷重の固定端曲げの計算で非有限値が発生しました".into());
            }
            let lateral_sections = [y.design_sections(), z.design_sections()];
            let gravity_response = c.gravity_reactions.and_then(|reactions| {
                match beam_response(&gravity, l, 1.0, BeamSupport::Pinned) {
                    Ok(response) => Some((reactions, response)),
                    Err(reason) => {
                        c.reasons.push(format!("鉛直荷重応答: {reason}"));
                        None
                    }
                }
            });
            let Some((gravity_reactions, g)) = gravity_response else {
                c.record_lateral_sections(l, lateral_sections.map(Some), 0);
                return Ok(());
            };
            let ctx = DesignCtx {
                box_shear_area: model.stress_cfg.box_shear_area,
                steel_shear_combination: model.stress_cfg.steel_shear_combination,
                kind: MemberKind::Column,
                term: if short {
                    LoadTerm::Short
                } else {
                    LoadTerm::Long
                },
                length: lb.unwrap_or(l),
                lk_y: lk.map(|v| v[0]),
                lk_z: lk.map(|v| v[1]),
                ..Default::default()
            };
            let f = crate::material_strength::section_steel_f(sec, Some(mat));
            let allow = if valid_shape {
                let zero = MemberForcesAt::from_available(0.0, [Some(0.0); 6]);
                match crate::steel::SteelDesign
                    .check_secondary_post(&zero, sec, mat, &ctx)
                    .0
                {
                    CheckOutcome::Skipped { reason } => Err(reason),
                    CheckOutcome::Checked(_) => f.and_then(|f| {
                        crate::steel::column_allowables(
                            sec,
                            mat,
                            &ctx,
                            f,
                            crate::material_strength::steel_ft(f, ctx.term),
                            Some((ctx.length, None)),
                            false,
                        )
                        .map(|_| ())
                    }),
                }
            } else {
                Err("断面形式・座屈条件が未確定です".into())
            };
            for (index, gi) in g.design_sections().into_iter().enumerate() {
                let [yi, zi] = lateral_sections.each_ref().map(|s| s[index]);
                let t = gi.t;
                let axial_n = (gi.cumulative_load - gravity_reactions[0]) * (b[2] - a[2]).signum();
                if !axial_n.is_finite() {
                    c.record_lateral_sections(l, lateral_sections.map(Some), index);
                    return Err("間柱の軸力を有限値で算定できません".into());
                }
                let forces = PostSectionForces {
                    pos: t,
                    n: axial_n,
                    mz: yi.moment,
                    mx: 0.0,
                    my: zi.moment,
                    qy: yi.shear,
                    qz: zi.shear,
                };
                if c.positions.last().is_some_and(|p| p.forces == forces) {
                    continue;
                }
                let section_forces = MemberForcesAt::from_local(
                    t,
                    [
                        forces.n, forces.qy, forces.qz, forces.mx, forces.my, forces.mz,
                    ],
                )
                .map_err(|_| "間柱の断面力を有限値で算定できません")?;
                let mut check =
                    if let Err(reason) = &allow {
                        CheckOutcome::Skipped {
                            reason: reason.clone(),
                        }
                    } else {
                        let (mut check, incomplete) = crate::steel::SteelDesign
                            .check_secondary_post(&section_forces, sec, mat, &ctx);
                        if let Some(reason) = incomplete {
                            if !c.reasons.contains(&reason) {
                                c.reasons.push(reason);
                            }
                        }
                        if lk.is_none() || lb.is_none() {
                            if let CheckOutcome::Checked(r) = &mut check {
                                r.components.retain(|c| c.kind == CheckKind::Shear);
                                if r.components.is_empty() {
                                    check = CheckOutcome::Skipped {
                                        reason: "座屈条件が不足しています".into(),
                                    };
                                }
                            }
                        }
                        check
                    };
                if let CheckOutcome::Checked(r) = &mut check {
                    r.components.retain(|component| {
                        if component.ratio.is_finite() {
                            return true;
                        }
                        let reason = format!(
                            "{}の検定比の計算で非有限値が発生しました",
                            component.kind.label()
                        );
                        if !c.reasons.contains(&reason) {
                            c.reasons.push(reason);
                        }
                        false
                    });
                    if r.components.is_empty() {
                        check = CheckOutcome::Skipped {
                            reason: "断面検定比の計算で非有限値が発生しました".into(),
                        };
                    }
                }
                let row = PostPositionResult {
                    position: t * l,
                    forces,
                    check,
                };
                if let Some(previous) = c
                    .positions
                    .last_mut()
                    .filter(|previous| previous.position == row.position)
                {
                    let replace = match (&previous.check, &row.check) {
                        (CheckOutcome::Checked(a), CheckOutcome::Checked(b)) => {
                            b.ratio() > a.ratio()
                        }
                        (CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }) => {
                            if !c.reasons.contains(reason) {
                                c.reasons.push(reason.clone());
                            }
                            result.ratio() <= 1.0
                        }
                        (CheckOutcome::Skipped { reason }, CheckOutcome::Checked(result)) => {
                            if !c.reasons.contains(reason) {
                                c.reasons.push(reason.clone());
                            }
                            result.ratio() > 1.0
                        }
                        (CheckOutcome::Skipped { .. }, CheckOutcome::Skipped { reason }) => {
                            if !c.reasons.contains(reason) {
                                c.reasons.push(reason.clone());
                            }
                            false
                        }
                    };
                    if replace {
                        *previous = row;
                    }
                } else {
                    c.positions.push(row);
                }
            }
            Ok(())
        })();
        if let Err(reason) = evaluated {
            c.reasons.push(reason);
        }
        result.combinations.push(c);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::model::MemberLoadKind;
    mod fixture {
        include!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../sepika-core/tests/support/steel_secondary_post_model.rs"
        ));
    }
    fn run(m: &Model) -> PostDesignResult {
        design_post(m, m.posts().next().unwrap())
    }
    #[test]
    fn post_bolt_shear_combines_gravity_and_strong_axis_at_the_same_end() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].terms = vec![(dead, 1.)];
        m.post_design_inputs[0].combinations = vec![(0, false), (0, true)];
        m.post_design_inputs[0].web_bolts = Some(sepika_core::model::SecondaryBoltConnection {
            bolt: sepika_core::model::HighStrengthBolt::F8TGalvanized,
            count: 1,
            ..Default::default()
        });
        let r = run(&m);
        assert!(r.complete(), "{r:?}");
        let long = r.combinations[0].bolts.as_ref().unwrap();
        assert!((long.axial_n[0] + 1070.112).abs() < 1e-6);
        assert!((long.resultant_n(0).unwrap() - 3185.144).abs() < 0.01);
        assert!((long.resultant_n(1).unwrap() - 3000.).abs() < 1e-6);
        assert_eq!(long.qa_n, Some(35400.));
        assert_eq!(r.combinations[1].bolts.as_ref().unwrap().qa_n, Some(53200.));
        assert_eq!(r.evaluated_ratio(), long.max_ratio());
        m.wall_regions[0].posts[0].gravity_end_shares = Some([0., 1.]);
        let r = run(&m);
        let tension = r.combinations[0].bolts.as_ref().unwrap();
        assert!((tension.axial_n[1] - 1070.112).abs() < 1e-6);
        assert_eq!(tension.max_ratio(), long.max_ratio());
        m.post_design_inputs[0].lateral_loads[0].direction = [0., 1.];
        let weak = run(&m);
        let c = &weak.combinations[0];
        assert!(!weak.complete());
        assert!(c.reasons.iter().any(|s| s.contains("弱軸方向の接合部")));
        assert!((c.bolts.as_ref().unwrap().resultant_n(1).unwrap() - 1070.112).abs() < 1e-6);
        m.post_design_inputs[0].strong_direction_deg = Some(90.);
        let rotated = run(&m);
        assert!(rotated.complete(), "{rotated:?}");
        assert_eq!(
            rotated.combinations[0].bolts.as_ref().unwrap().ratios,
            tension.ratios
        );
        m.post_design_inputs[0].web_bolts.as_mut().unwrap().count = 0;
        let invalid = run(&m);
        assert!(!invalid.complete());
        assert!(invalid.combinations[0]
            .bolts
            .as_ref()
            .unwrap()
            .max_ratio()
            .is_none());
    }
    #[test]
    fn three_metre_box_combines_gravity_and_lateral_at_same_position() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].terms = vec![(dead, 1.0)];
        let r = run(&m);
        assert!(r.complete(), "{r:?}");
        assert!(r.ratio().is_finite());
        assert!(r.evaluated_ratio().is_some());
        assert_eq!(r.verdict(), Some(true));
        let c = &r.combinations[0];
        assert!(c.reasons.is_empty());
        assert!(c.lateral_sections.is_empty());
        assert_eq!(c.positions[0].forces.qy, 3000.);
        assert_eq!(c.positions[2].forces.qy, -3000.);

        let gravity = c.gravity_reactions.unwrap();
        assert!((gravity[0] - 1070.112).abs() < 1e-6);
        assert_eq!(gravity[1], 0.0);
        let reactions = c.lateral_reactions.unwrap();
        assert!((reactions[0][0] - 3000.0).abs() < 1e-9);
        assert!((reactions[1][0] - 3000.0).abs() < 1e-9);
        // A=4544 mm²、Iy=23,060,138.6667 mm⁴、Z=230,601.386667 mm³。
        // 自重=78.5e-6×4544=0.356704 N/mm、中央N=-535.056 N。
        let center = c
            .positions
            .iter()
            .find(|p| (p.position - 1500.0).abs() < 1e-7)
            .unwrap();
        assert!((center.forces.mz - 2.25e6).abs() < 1e-7);
        assert!((center.forces.n + 535.056).abs() < 1e-6);
        let CheckOutcome::Checked(check) = &center.check else {
            panic!()
        };
        assert!(
            (check
                .components
                .iter()
                .find(|c| c.kind == CheckKind::AxialBending)
                .unwrap()
                .ratio
                - 0.06331187630168549)
                .abs()
                < 1e-12
        );
        assert!(
            (c.displacement.as_ref().unwrap().resultant_mm.unwrap() - 0.4462086848252602).abs()
                < 1e-5
        );
        let displacement = c.displacement.as_ref().unwrap();
        assert!((displacement.relative(3000.0).unwrap() - 0.0001487362283).abs() < 1e-8);
        assert_eq!(displacement.relative(0.0), None);
        for factors in [[f64::MAX, -f64::MAX, 1.0], [f64::MAX, 1.0, -f64::MAX]] {
            m.combinations[0].terms = factors.into_iter().map(|f| (dead, f)).collect();
            assert_eq!(run(&m), r);
        }
    }

    #[test]
    fn invalid_combination_coefficient_has_named_reason_and_no_response() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].name = "係数異常の組合せ".into();
        for (factors, reason) in [
            (vec![1.0, f64::INFINITY], "荷重組合せ係数が非有限"),
            (vec![f64::MAX, f64::MAX], "荷重組合せ係数の合計が非有限"),
        ] {
            m.combinations[0].terms = factors.into_iter().map(|f| (dead, f)).collect();
            let r = run(&m);
            let c = &r.combinations[0];
            assert_eq!(c.name, "係数異常の組合せ");
            assert!(c.reasons.iter().any(|r| r.contains(reason)), "{c:?}");
            assert!(c.gravity_reactions.is_none());
            assert!(c.lateral_reactions.is_none());
            assert!(c.support_moments.is_none());
            assert!(c.displacement.is_none());
            assert!(c.positions.is_empty());
            assert!(c.deflection_ratio.is_none());
            assert!(!r.complete());
        }
    }

    #[test]
    fn off_center_point_load_does_not_govern_the_post_bending_check() {
        let mut m = fixture::steel_post_model();
        let load = &mut m.post_design_inputs[0].lateral_loads[0];
        m.load_cases[load.case.index()].kind = LoadCaseKind::Other;
        m.combinations[0].terms = vec![(load.case, 1.0)];
        load.load = MemberLoadKind::Point {
            a: 750.0,
            p: 80_000.0,
        };
        let r = run(&m);
        let c = &r.combinations[0];
        assert_eq!(
            c.positions.iter().map(|p| p.position).collect::<Vec<_>>(),
            [0.0, 1500.0, 3000.0]
        );
        assert_eq!(
            c.lateral_reactions,
            Some([[60_000.0, 0.0], [20_000.0, 0.0]])
        );
        let center = &c.positions[1];
        assert_eq!(center.forces.n, 0.0);
        assert!((center.forces.mz - 30.0e6).abs() < 1e-7);
        assert!((center.forces.qy + 20_000.0).abs() < 1e-8);
        let CheckOutcome::Checked(check) = &center.check else {
            panic!("{:?}", center.check);
        };
        // 荷重点では45 kN·m。許容曲げは Z=230601.3867 mm³、Fb=235/1.5 N/mm²。
        let allowable_moment = 230_601.386_666_666_66 * (235.0 / 1.5);
        assert!(45.0e6 > allowable_moment);
        assert!(
            (check
                .components
                .iter()
                .find(|c| c.kind == CheckKind::AxialBending)
                .unwrap()
                .ratio
                - 30.0e6 / allowable_moment)
                .abs()
                < 1e-12
        );
        assert!(check.ratio() <= 1.0);
        assert!(r.ratio() < 1.0);
    }

    #[test]
    fn excessive_slenderness_is_retained_at_design_sections() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].terms = vec![(dead, 1.0)];
        m.post_design_inputs[0].buckling_lengths_mm = Some([1e160; 2]);
        let r = run(&m);
        let c = &r.combinations[0];
        assert!(!r.complete());

        let start = c.positions.iter().find(|p| p.position == 0.0).unwrap();
        assert!((start.forces.n + 1070.112).abs() < 1e-6);
        let CheckOutcome::Checked(start_check) = &start.check else {
            panic!("{:?}", start.check);
        };
        let slenderness = start_check
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Provision)
            .unwrap()
            .ratio;
        assert!((slenderness / 1.2243241899999748e156 - 1.0).abs() < 1e-12);
        assert_eq!(r.ratio(), slenderness);

        let end = c.positions.iter().find(|p| p.position == 3000.0).unwrap();
        assert_eq!(end.forces.n, 0.0);
        assert!((end.forces.qy + 3000.0).abs() < 1e-9);
        let CheckOutcome::Checked(end_check) = &end.check else {
            panic!("{:?}", end.check);
        };
        assert!(end_check
            .components
            .iter()
            .any(|c| c.kind == CheckKind::Shear));
    }

    #[test]
    fn nonfinite_lateral_response_keeps_gravity_reactions() {
        let mut m = fixture::steel_post_model();
        m.combinations[0].name = "横荷重積分の組合せ".into();
        m.post_design_inputs[0].lateral_loads[0].load = MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1e305,
            w2: 1e305,
        };
        let r = run(&m);
        let c = &r.combinations[0];
        assert_eq!(c.name, "横荷重積分の組合せ");
        assert!(
            c.reasons
                .iter()
                .any(|r| r.contains("局部横荷重の横反力の計算で非有限値")),
            "{c:?}"
        );
        let gravity = c.gravity_reactions.unwrap();
        assert!((gravity[0] - 1070.112).abs() < 1e-6);
        assert_eq!(gravity[1], 0.0);
        assert!(c.lateral_reactions.is_none());
        assert!(c.support_moments.is_none());
        let displacement = c.displacement.as_ref().unwrap();
        assert_eq!(displacement.axes_mm, [None, Some(0.0)]);
        assert!(displacement.resultant_mm.is_none());
        assert!(c.positions.is_empty());
        assert!(c.deflection_ratio.is_none());
        assert!(!r.complete());
    }

    #[test]
    fn nonfinite_gravity_reaction_keeps_lateral_response_and_other_combination() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        let lateral_case = m
            .load_cases
            .iter()
            .find(|case| case.kind == LoadCaseKind::Seismic)
            .unwrap()
            .id;
        m.post_design_inputs[0].lateral_loads[0].case = lateral_case;
        m.combinations[0].terms = vec![(dead, 1.0), (lateral_case, 1.0)];
        let expected = run(&m);
        m.combinations.push(sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "鉛直端部反力の組合せ".into(),
            terms: vec![(dead, 1e307), (lateral_case, 1.0)],
        });
        m.post_design_inputs[0]
            .combinations
            .push((m.combinations.len() - 1, false));
        let r = run(&m);
        let c = &r.combinations[1];
        assert_eq!(c.name, "鉛直端部反力の組合せ");
        assert!(
            c.reasons
                .iter()
                .any(|r| r.contains("鉛直端部反力を有限値で算定できません")),
            "{c:?}"
        );
        assert!(c.gravity_reactions.is_none());
        assert_eq!(
            c.lateral_reactions,
            expected.combinations[0].lateral_reactions
        );
        assert_eq!(c.support_moments, expected.combinations[0].support_moments);
        assert_eq!(c.displacement, expected.combinations[0].displacement);
        assert!(c.positions.is_empty());
        let [start, center, end] = c.lateral_sections.as_slice() else {
            panic!("{c:?}");
        };
        assert_eq!(
            [start.position_mm, center.position_mm, end.position_mm],
            [0., 1500., 3000.]
        );
        assert_eq!([start.qy_n, end.qy_n], [Some(3000.), Some(-3000.)]);
        assert_eq!(center.mz_n_mm, Some(2_250_000.));
        assert_eq!(center.my_n_mm, Some(0.));
        assert_eq!(center.qz_n, Some(0.));
        assert_eq!(
            c.deflection_ratio,
            expected.combinations[0].deflection_ratio
        );
        assert!(!r.complete());
        assert_eq!(r.combinations[0], expected.combinations[0]);
        assert_eq!(r.ratio(), expected.ratio());

        m.wall_regions[0].posts[0].gravity_end_shares = Some([0.5, 0.5]);
        m.combinations.last_mut().unwrap().terms[0].1 = 2e305;
        let overflow = run(&m);
        let partial = &overflow.combinations[1];
        assert!(partial.gravity_reactions.is_some());
        assert!(partial
            .reasons
            .iter()
            .any(|s| s.contains("軸力を有限値で算定できません")));
        assert_eq!(partial.positions.len() + partial.lateral_sections.len(), 3);
        assert_eq!(
            partial.lateral_sections,
            c.lateral_sections[partial.positions.len()..]
        );
    }

    #[test]
    fn one_lateral_response_keeps_its_sections_with_or_without_gravity_reactions() {
        let mut m = fixture::steel_post_model();
        let input = &mut m.post_design_inputs[0];
        let mut oversized = input.lateral_loads[0].clone();
        let lateral_case = m
            .load_cases
            .iter()
            .find(|case| case.kind == LoadCaseKind::Seismic)
            .unwrap()
            .id;
        m.combinations[0].terms = vec![(oversized.case, 1e307), (lateral_case, 1.)];
        oversized.load = MemberLoadKind::Distributed {
            a: 0.,
            b: 3000.,
            w1: 20.,
            w2: 20.,
        };
        oversized.direction = [0., 1.];
        input.lateral_loads[0].case = lateral_case;
        input.lateral_loads.push(oversized);
        for (axis, reason) in [
            (0, "弱軸方向の局部横荷重応答"),
            (1, "強軸方向の局部横荷重応答"),
        ] {
            let r = run(&m);
            let c = &r.combinations[0];
            assert!(c.reasons.iter().any(|r| r.contains(reason)));
            assert!(c.gravity_reactions.is_none() && c.positions.is_empty());
            let [start, center, end] = c.lateral_sections.as_slice() else {
                panic!("{c:?}");
            };
            assert_eq!([start.qy_n, start.qz_n][axis], Some(3000.));
            assert_eq!([end.qy_n, end.qz_n][axis], Some(-3000.));
            assert_eq!([center.mz_n_mm, center.my_n_mm][axis], Some(2_250_000.));
            assert_eq!([center.mz_n_mm, center.my_n_mm][1 - axis], None);
            assert_eq!([start.qy_n, start.qz_n][1 - axis], None);
            for load in &mut m.post_design_inputs[0].lateral_loads {
                load.direction.swap(0, 1);
            }
        }

        m.wall_regions[0].posts[0].gravity_end_shares = Some([0.5, 0.5]);
        m.combinations[0].terms[0].1 = 2e305;
        m.post_design_inputs[0].lateral_loads[1].load = MemberLoadKind::Distributed {
            a: 0.,
            b: 3000.,
            w1: 1e3,
            w2: 1e3,
        };
        let r = run(&m);
        let c = &r.combinations[0];
        assert!(c.gravity_reactions.is_some() && c.positions.is_empty());
        assert!(c
            .reasons
            .iter()
            .any(|s| s.contains("軸力を算定していません")));
        assert_eq!(c.lateral_sections[1].mz_n_mm, Some(2_250_000.));
        assert_eq!(c.lateral_sections[1].my_n_mm, None);
    }

    #[test]
    fn nonfinite_fixed_end_moment_keeps_lateral_reactions() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].name = "固定端曲げの組合せ".into();
        m.combinations[0].terms = vec![(dead, 1.0)];
        let input = &mut m.post_design_inputs[0];
        input.lateral_support = BeamSupport::FixedStart;
        input.lateral_loads[0].load = MemberLoadKind::Point {
            a: 3000.0,
            p: 1e306,
        };
        let r = run(&m);
        let c = &r.combinations[0];
        assert_eq!(c.name, "固定端曲げの組合せ");
        assert_eq!(c.lateral_reactions, Some([[1e306, 0.0], [0.0, 0.0]]));
        assert!(c.support_moments.is_none());
        assert!(c
            .reasons
            .iter()
            .any(|r| r.contains("固定端曲げの計算で非有限値")));
        assert!(!r.complete());
    }

    #[test]
    fn unrelated_invalid_gravity_shares_keep_post_reactions_and_forces() {
        let mut m = fixture::steel_post_model();
        let expected = run(&m);
        let mut separate_post = m.wall_regions[0].posts[0].clone();
        separate_post.id = m.alloc_secondary_member_id();
        separate_post.gravity_end_shares = None;
        let sepika_core::model::SecondaryMemberEnds::Supported(anchors) = &mut separate_post.ends
        else {
            panic!();
        };
        for anchor in anchors {
            anchor.position = 0.75;
        }
        m.wall_regions[0].posts.push(separate_post);
        let r = run(&m);
        let c = &r.combinations[0];
        assert!(c.reasons.iter().any(|r| r.contains("負担率未設定")));
        assert!(!r.complete());
        assert_eq!(
            c.gravity_reactions,
            expected.combinations[0].gravity_reactions
        );
        assert_eq!(c.positions, expected.combinations[0].positions);
    }

    #[test]
    fn invalid_gravity_shares_on_geometric_support_path_leave_gravity_unavailable() {
        use sepika_core::model::SecondaryMemberEnds;

        let mut m = fixture::steel_post_model();
        let mut supported_post = m.wall_regions[0].posts[0].clone();
        supported_post.id = m.alloc_secondary_member_id();
        supported_post.ends =
            SecondaryMemberEnds::Detached([[5.0, 0.0, 1500.0], [5.0, 0.0, 3000.0]]);
        m.wall_regions[0].posts.push(supported_post);

        let baseline = run(&m);
        let c = &baseline.combinations[0];
        let gravity = c.gravity_reactions.unwrap();
        assert!((gravity[0] - 1605.168).abs() < 1e-6);
        assert_eq!(gravity[1], 0.0);
        assert!(!c.positions.is_empty());

        m.wall_regions[0].posts[1].gravity_end_shares = None;
        let r = run(&m);
        let c = &r.combinations[0];
        assert!(c.gravity_reactions.is_none());
        assert!(c.positions.is_empty());
        assert_eq!(c.lateral_sections[1].mz_n_mm, Some(2_250_000.));
        assert!(c
            .reasons
            .iter()
            .any(|reason| reason.contains("間柱への鉛直荷重伝達が未確定")));
        assert_eq!(
            c.lateral_reactions,
            baseline.combinations[0].lateral_reactions
        );

        let lateral = &mut m.post_design_inputs[0].lateral_loads[0];
        lateral.direction = [0., 1.];
        lateral.load = MemberLoadKind::Point { a: 1500., p: 6000. };
        let point = run(&m);
        let [_, left, right, _] = point.combinations[0].lateral_sections.as_slice() else {
            panic!("{point:?}");
        };
        assert_eq!([left.qz_n, right.qz_n], [Some(3000.), Some(-3000.)]);
        assert_eq!(left.my_n_mm, Some(4_500_000.));
    }

    #[test]
    fn tiny_stiffness_keeps_finite_displacement_when_polynomial_coefficients_overflow() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].terms = vec![(dead, 1.0)];
        m.materials[0].young = 2.05e-303;
        let r = run(&m);
        let c = &r.combinations[0];
        let displacement = c.displacement.as_ref().unwrap();
        let strong_mm = displacement.axes_mm[0].unwrap();
        assert!((strong_mm / 4.462_086_848_252_602e307 - 1.0).abs() < 1e-12);
        assert_eq!(displacement.axes_mm[1], Some(0.0));
        assert_eq!(displacement.resultant_mm, Some(strong_mm));
        assert!((c.deflection_ratio.unwrap() / 3.718_405_706_877_168e306 - 1.0).abs() < 1e-12);
        assert_eq!(c.lateral_reactions, Some([[3000.0, 0.0]; 2]));
    }

    #[test]
    fn cantilever_keeps_finite_tip_displacement_with_widely_separated_loads() {
        let mut m = fixture::steel_post_model();
        let input = &mut m.post_design_inputs[0];
        input.lateral_support = BeamSupport::FixedStart;
        let mut tip = input.lateral_loads[0].clone();
        tip.load = MemberLoadKind::Point {
            a: 3000.0,
            p: 1e160,
        };
        input.lateral_loads[0].load = MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1e-180,
            w2: 1e-180,
        };
        input.lateral_loads.push(tip);
        let r = run(&m);
        let d = r.combinations[0].displacement.as_ref().unwrap();
        assert!((d.axes_mm[0].unwrap() / 1.903_823_721_921_110_4e157 - 1.0).abs() < 1e-12);
        assert_eq!(d.resultant_mm, d.axes_mm[0]);
    }

    #[test]
    fn subnormal_lateral_loads_keep_finite_deflection_and_support_forces() {
        let mut m = fixture::steel_post_model();
        m.materials[0].young = 2.05e-303;
        let p_n = f64::from_bits(1);
        m.post_design_inputs[0].lateral_support = BeamSupport::FixedStart;
        m.post_design_inputs[0].lateral_loads[0].load = MemberLoadKind::Point { a: 3000.0, p: p_n };
        let r = run(&m);
        let c = &r.combinations[0];
        let d = c.displacement.as_ref().unwrap();
        assert!((d.axes_mm[0].unwrap() / 9.406_138_967_388_391e-19 - 1.0).abs() < 1e-12);
        assert_eq!(d.resultant_mm, d.axes_mm[0]);
        assert_eq!(c.lateral_reactions, Some([[p_n, 0.0], [0.0, 0.0]]));
        assert_eq!(c.support_moments, Some([[-3000.0 * p_n, 0.0], [0.0, 0.0]]));

        let w_n_per_mm = f64::from_bits(1);
        m.post_design_inputs[0].lateral_support = BeamSupport::Pinned;
        m.post_design_inputs[0].lateral_loads[0].load = MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: w_n_per_mm,
            w2: w_n_per_mm,
        };
        let r = run(&m);
        let c = &r.combinations[0];
        let d = c.displacement.as_ref().unwrap();
        assert!((d.axes_mm[0].unwrap() / 1.102_281_910_240_827e-16 - 1.0).abs() < 1e-12);
        assert_eq!(d.resultant_mm, d.axes_mm[0]);
        assert_eq!(c.lateral_reactions, Some([[1500.0 * w_n_per_mm, 0.0]; 2]));
    }

    #[test]
    fn near_support_point_load_keeps_the_finite_tip_deflection() {
        let mut m = fixture::steel_post_model();
        m.materials[0].young = 2.05e-303;
        m.post_design_inputs[0].lateral_support = BeamSupport::FixedStart;
        m.post_design_inputs[0].lateral_loads[0].load = MemberLoadKind::Point {
            a: 0.00003,
            p: f64::MIN_POSITIVE,
        };
        let r = run(&m);
        let d = r.combinations[0].displacement.as_ref().unwrap();
        assert!((d.axes_mm[0].unwrap() / 6.354_222_571_098_079e-19 - 1.0).abs() < 1e-12);
        assert_eq!(d.resultant_mm, d.axes_mm[0]);
    }

    #[test]
    fn load_at_fixed_end_keeps_tip_displacement_and_transfers_to_bolts() {
        let mut m = fixture::steel_post_model();
        m.materials[0].young = 2.05e-303;
        let input = &mut m.post_design_inputs[0];
        input.lateral_support = BeamSupport::FixedEnd;
        input.web_bolts = Some(sepika_core::model::SecondaryBoltConnection {
            count: 2,
            ..Default::default()
        });
        let mut on_support = input.lateral_loads[0].clone();
        on_support.load = MemberLoadKind::Point { a: 3000.0, p: 1.0 };
        input.lateral_loads.push(on_support);
        input.lateral_loads[0].load = MemberLoadKind::Point {
            a: 0.0,
            p: f64::from_bits(1),
        };
        let r = run(&m);
        let c = &r.combinations[0];
        let d = c.displacement.as_ref().unwrap();
        assert!((d.axes_mm[0].unwrap() / 9.406_138_967_388_391e-19 - 1.0).abs() < 1e-12);
        assert_eq!(d.resultant_mm, d.axes_mm[0]);
        assert_eq!(c.lateral_reactions, Some([[0.0; 2], [1.0, 0.0]]));
        assert_eq!(c.bolts.as_ref().unwrap().resultant_n(1), Some(1.0));
    }

    #[test]
    fn subnormal_point_load_preserves_both_projections_before_integration() {
        let mut m = fixture::steel_post_model();
        m.materials[0].young = 2.05e-303;
        let input = &mut m.post_design_inputs[0];
        input.lateral_support = BeamSupport::FixedStart;
        input.lateral_loads[0].direction = [0.96, 0.28];
        input.lateral_loads[0].load = MemberLoadKind::Point {
            a: 3000.0,
            p: f64::from_bits(1),
        };
        let r = run(&m);
        let d = r.combinations[0].displacement.as_ref().unwrap();
        assert!((d.axes_mm[0].unwrap() / 9.029_893_408_692_856e-19 - 1.0).abs() < 1e-12);
        assert!((d.axes_mm[1].unwrap() / 8.013_935_926_828_067e-19 - 1.0).abs() < 1e-12);
        assert!((d.resultant_mm.unwrap() / 1.207_319_941_074_694_4e-18 - 1.0).abs() < 1e-12);
    }

    #[test]
    fn biaxial_displacement_retains_finite_components_when_only_the_resultant_overflows() {
        let mut m = fixture::steel_post_model();
        m.combinations[0].name = "二方向の横荷重".into();
        m.post_design_inputs[0].lateral_loads[0].direction = [0.96, 0.28];
        m.materials[0].young = 2.05e-303;
        let r = run(&m);
        let d = r.combinations[0].displacement.as_ref().unwrap();
        assert!((d.resultant_mm.unwrap() / 5.727_287_731_321_115e307 - 1.0).abs() < 1e-12);

        m.materials[0].young = 6e-304;
        let r = run(&m);
        let c = &r.combinations[0];
        let d = c.displacement.as_ref().unwrap();
        assert!((d.axes_mm[0].unwrap() / 1.463_564_486_226_853_4e308 - 1.0).abs() < 1e-12);
        assert!((d.axes_mm[1].unwrap() / 1.298_898_169_286_462_2e308 - 1.0).abs() < 1e-12);
        assert!(d.resultant_mm.is_none());
        assert!(c.deflection_ratio.is_none());
        assert_eq!(c.name, "二方向の横荷重");
        assert!(c
            .reasons
            .iter()
            .any(|reason| reason.contains("合成変位が未算定")));
        assert!(!r.complete());
    }

    #[test]
    fn displacement_overflow_keeps_finite_reactions_and_moment() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].terms = vec![(dead, 1.0)];
        m.materials[0].young = 2.05e-304;
        let r = run(&m);
        let c = &r.combinations[0];
        let gravity = c.gravity_reactions.unwrap();
        assert!((gravity[0] - 1070.112).abs() < 1e-6);
        assert_eq!(gravity[1], 0.0);
        assert_eq!(c.lateral_reactions, Some([[3000.0, 0.0]; 2]));
        assert_eq!(c.support_moments, Some([[0.0; 2]; 2]));
        let displacement = c.displacement.as_ref().unwrap();
        assert_eq!(displacement.axes_mm, [None, Some(0.0)]);
        assert!(displacement.resultant_mm.is_none());
        assert!(c.deflection_ratio.is_none());
        assert!(c
            .reasons
            .iter()
            .any(|reason| reason.contains("変位が未算定")));
        let center = c
            .positions
            .iter()
            .find(|p| (p.position - 1500.0).abs() < 1e-7)
            .unwrap();
        assert!((center.forces.mz - 2_250_000.0).abs() < 1e-7);
        assert!(!r.complete());
    }

    #[test]
    fn nonfinite_weak_axis_displacement_keeps_finite_strong_axis_displacement() {
        let mut m = fixture::steel_post_model();
        m.materials[0].young = 1.025e-303;
        m.post_design_inputs[0].lateral_loads[0].direction = [0.01, 0.9999_f64.sqrt()];
        let r = run(&m);
        let c = &r.combinations[0];
        let displacement = c.displacement.as_ref().unwrap();
        let strong_mm = displacement.axes_mm[0].unwrap();
        assert!((strong_mm / 8.924_173_696_505_203e305 - 1.0).abs() < 1e-12);
        assert!(displacement.axes_mm[1].is_none());
        assert!(displacement.resultant_mm.is_none());
        assert!(c.deflection_ratio.is_none());
        assert!(c
            .reasons
            .iter()
            .any(|reason| reason.contains("弱軸方向の局部横荷重の変位が未算定")));
        assert!(!r.complete());
    }

    #[test]
    fn invalid_weak_axis_stiffness_keeps_strong_axis_displacement() {
        let mut m = fixture::steel_post_model();
        m.sections[0].iz = 0.0;
        m.post_design_inputs[0].web_bolts = Some(sepika_core::model::SecondaryBoltConnection {
            count: 2,
            ..Default::default()
        });
        let r = run(&m);
        let c = &r.combinations[0];
        let displacement = c.displacement.as_ref().unwrap();
        assert!((displacement.axes_mm[0].unwrap() - 0.4462086848252602).abs() < 1e-5);
        assert!(displacement.axes_mm[1].is_none());
        assert!(displacement.resultant_mm.is_none());
        assert!(c.lateral_reactions.is_none());
        assert!(c.support_moments.is_none());
        assert!(c.positions.is_empty());
        assert!(c.bolts.as_ref().unwrap().complete());
        assert_eq!(c.lateral_sections[0].qy_n, Some(3000.));
        assert_eq!(c.lateral_sections[0].qz_n, None);
        assert!(c
            .reasons
            .iter()
            .any(|reason| reason.contains("弱軸方向の局部横荷重応答")));
        assert!(!r.complete());

        m.sections[0].iy = 0.;
        assert!(run(&m).combinations[0].lateral_sections.is_empty());
    }

    #[test]
    fn large_finite_responses_keep_available_section_checks() {
        let mut m = fixture::steel_post_model();
        let dead = m.post_design_inputs[0].lateral_loads[0].case;
        m.combinations[0].terms = vec![(dead, 1.0)];
        for w in [1e153, 1e155] {
            m.post_design_inputs[0].lateral_loads[0].load = MemberLoadKind::Distributed {
                a: 0.0,
                b: 3000.0,
                w1: w,
                w2: w,
            };
            let r = run(&m);
            let c = &r.combinations[0];
            assert!(r.complete());
            assert!(r.ratio().is_finite());
            let reactions = c.lateral_reactions.unwrap();
            assert!((reactions[0][0] / w - 1500.0).abs() < 1e-8);
            assert!((reactions[1][0] / w - 1500.0).abs() < 1e-8);
            assert!(
                (c.displacement.as_ref().unwrap().resultant_mm.unwrap() / w - 0.2231043424126301)
                    .abs()
                    < 1e-10
            );
            assert!((c.deflection_ratio.unwrap() / w - 0.01859202853438584).abs() < 1e-10);
            let center = c
                .positions
                .iter()
                .find(|p| (p.position - 1500.0).abs() < 1e-7)
                .unwrap();
            assert!((center.forces.mz / w - 1_125_000.0).abs() < 1e-8);
            let CheckOutcome::Checked(check) = &center.check else {
                panic!("{:?}", center.check);
            };
            assert!(check
                .components
                .iter()
                .any(|c| c.kind == CheckKind::AxialBending));
            assert!(check.components.iter().all(|c| c.ratio.is_finite()));
            assert!(check.components.iter().any(|c| c.kind == CheckKind::Shear));
        }
    }
    #[test]
    fn gravity_shares_reverse_compression_and_tension_without_changing_transverse_support() {
        let mut m = fixture::steel_post_model();
        let before = run(&m);
        m.wall_regions[0].posts[0].gravity_end_shares = Some([0.0, 1.0]);
        let after = run(&m);
        assert!(after.complete());
        assert!(before.combinations[0]
            .positions
            .iter()
            .any(|p| p.forces.n < -1000.0));
        assert!(after.combinations[0]
            .positions
            .iter()
            .any(|p| p.forces.n > 1000.0));
        assert_eq!(before.support, after.support);
        assert_eq!(
            before.combinations[0].lateral_reactions,
            after.combinations[0].lateral_reactions
        );
    }
    #[test]
    fn orientation_cantilever_limit_and_missing_conditions() {
        let mut m = fixture::steel_post_model();
        let base = run(&m);
        m.post_design_inputs[0].strong_direction_deg = Some(90.0);
        let rotated = run(&m);
        assert!(rotated.combinations[0]
            .positions
            .iter()
            .any(|p| p.forces.my.abs() > 2e6));
        assert!(
            rotated.combinations[0]
                .displacement
                .as_ref()
                .unwrap()
                .resultant_mm
                .unwrap()
                > base.combinations[0]
                    .displacement
                    .as_ref()
                    .unwrap()
                    .resultant_mm
                    .unwrap()
        );
        m.post_design_inputs[0].lateral_support = BeamSupport::FixedStart;
        let cant = run(&m);
        assert!((cant.combinations[0].support_moments.unwrap()[0][1].abs() - 9e6).abs() < 1e-6);
        m.post_design_inputs[0].deflection_limit_denom = None;
        let missing = run(&m);
        assert!(!missing.complete());
        assert!(
            missing.combinations[0]
                .displacement
                .as_ref()
                .unwrap()
                .resultant_mm
                .unwrap()
                > 0.0
        );
        assert!(missing.combinations[0].deflection_ratio.is_none());
        m.post_design_inputs[0].buckling_lengths_mm = None;
        let missing = run(&m);
        assert!(!missing.complete());
        assert!(missing.combinations[0].positions.iter().all(|p| {
            matches!(&p.check, CheckOutcome::Skipped { reason } if reason.contains("座屈条件"))
            || matches!(&p.check,CheckOutcome::Checked(r) if r.components.iter().all(|c|c.kind==CheckKind::Shear))
        }));
    }
    #[test]
    fn simultaneous_two_direction_displacement_uses_vector_at_same_position() {
        let mut m = fixture::steel_post_model();
        let one = run(&m).combinations[0]
            .displacement
            .as_ref()
            .unwrap()
            .axes_mm[0]
            .unwrap();
        let iy = m.sections[0].iy;
        let iz = m.sections[0].iz;
        let mut load = m.post_design_inputs[0].lateral_loads[0].clone();
        load.direction = [0.0, 1.0];
        load.load = MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 2.0 * iz / iy,
            w2: 2.0 * iz / iy,
        };
        m.post_design_inputs[0].lateral_loads.push(load);
        let r = run(&m);
        assert!(
            (r.combinations[0]
                .displacement
                .as_ref()
                .unwrap()
                .resultant_mm
                .unwrap()
                - one * 2.0_f64.sqrt())
            .abs()
                < 1e-8
        );
    }
    #[test]
    fn absent_and_invalid_box_radius_are_reasoned_unchecked_not_panics() {
        for radius in [None, Some(1.0)] {
            let mut m = fixture::steel_post_model();
            if let Some(sepika_core::section_shape::SectionShape::SteelBox { corner_r, .. }) =
                &mut m.sections[0].shape
            {
                *corner_r = radius;
            }
            let r = run(&m);
            assert!(!r.complete());
            assert!(r.combinations[0].positions.iter().all(
                |p| matches!(&p.check,CheckOutcome::Skipped{reason} if reason.contains("半径"))
            ));
        }
    }
    #[test]
    fn short_term_and_ratio_crossing_one_use_selected_combination() {
        let mut m = fixture::steel_post_model();
        m.combinations[0].terms = vec![(sepika_core::ids::LoadCaseId(1), 1.0)];
        m.post_design_inputs[0].lateral_loads[0].case = sepika_core::ids::LoadCaseId(1);
        m.post_design_inputs[0].deflection_limit_denom = Some(1.0);
        // BOXの長期ft=156.6666667、Z=230601.386667。w=8Zft/L²で曲げ比1。
        let w = 32.112785698765435;
        for (factor, ok) in [(0.999, true), (1.001, false)] {
            m.post_design_inputs[0].lateral_loads[0].load = MemberLoadKind::Distributed {
                a: 0.0,
                b: 3000.0,
                w1: w * factor,
                w2: w * factor,
            };
            let r = run(&m);
            assert!(r.complete());
            assert_eq!(r.ratio() <= 1.0, ok, "{}", r.ratio());
        }
        let long = run(&m);
        m.post_design_inputs[0].combinations[0].1 = true;
        let short = run(&m);
        assert!((long.ratio() / short.ratio() - 1.5).abs() < 1e-8);
    }

    #[test]
    fn resultant_displacement_combines_axes_with_different_load_boundaries() {
        let l = 4000.0_f64;
        let ei = 2.0e12;
        let y = beam_response(
            &[MemberLoadKind::Distributed {
                a: 0.0,
                b: l,
                w1: 2.0,
                w2: 2.0,
            }],
            l,
            ei,
            BeamSupport::Pinned,
        )
        .unwrap();
        let z = beam_response(
            &[
                MemberLoadKind::Point {
                    a: l / 4.0,
                    p: 3000.0,
                },
                MemberLoadKind::Point {
                    a: 3.0 * l / 4.0,
                    p: 3000.0,
                },
            ],
            l,
            ei,
            BeamSupport::Pinned,
        )
        .unwrap();
        // 対称な両荷重の最大たわみは中央。同位置の閉形式から合成値を得る。
        let uniform_mm = 5.0 * 2.0 * l.powi(4) / (384.0 * ei);
        let point_pair_mm = 11.0 * 3000.0 * l.powi(3) / (384.0 * ei);
        let expected = uniform_mm.hypot(point_pair_mm);
        assert!((resultant_displacement(&y, &z).unwrap() - expected).abs() < 1e-10);
    }

    #[test]
    fn tiny_uniaxial_load_keeps_nonzero_resultant_displacement() {
        let mut model = fixture::steel_post_model();
        let input = &mut model.post_design_inputs[0];
        let load_case = input.lateral_loads[0].case;
        input.lateral_loads[0].load = MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1e-180,
            w2: 1e-180,
        };
        model.combinations[0].terms = vec![(load_case, 1.0)];

        let result = run(&model);
        let displacement = result.combinations[0].displacement.as_ref().unwrap();
        let expected_mm = 2.231_043_424_126_302e-181;
        let strong_mm = displacement.axes_mm[0].unwrap();
        let resultant_mm = displacement.resultant_mm.unwrap();
        assert!((strong_mm / expected_mm - 1.0).abs() < 1e-12);
        assert_eq!(displacement.axes_mm[1], Some(0.0));
        assert!((resultant_mm / expected_mm - 1.0).abs() < 1e-12);
    }

    #[test]
    fn deflection_ratio_overflow_preserves_confirmed_limit_exceedance() {
        let mut m = fixture::steel_post_model();
        let input = &mut m.post_design_inputs[0];
        input.lateral_loads[0].load = MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 2e5,
            w2: 2e5,
        };
        input.deflection_limit_denom = Some(f64::MAX);
        let r = run(&m);
        let c = &r.combinations[0];
        let delta = c.displacement.as_ref().unwrap().resultant_mm.unwrap();
        assert!((delta / 3000.0 - 14.87362282750867).abs() < 1e-8);
        assert!(c.deflection_ratio.is_none());
        assert!(c.deflection_limit_exceeded_without_ratio);
        assert!(c
            .reasons
            .iter()
            .any(|r| r.contains("たわみ検定比の乗算で非有限値")));
        assert!(r.ratio().is_finite());
        assert!(!r.complete());

        m.post_design_inputs[0].deflection_limit_denom = Some(1.0);
        let baseline = run(&m);
        let c = &baseline.combinations[0];
        assert_eq!(c.deflection_ratio, Some(delta / 3000.0));
        assert!(!c.deflection_limit_exceeded_without_ratio);
        assert!(baseline.complete());
    }

    #[test]
    fn deflection_span_division_overflow_preserves_confirmed_limit_exceedance() {
        let mut m = fixture::steel_post_model();
        m.nodes[2].coord[2] = 0.001;
        m.nodes[3].coord[2] = 0.001;
        m.materials[0].young = 1e-190;
        let input = &mut m.post_design_inputs[0];
        let dead = input.lateral_loads[0].case;
        input.lateral_support = BeamSupport::FixedStart;
        input.lateral_loads[0].load = MemberLoadKind::Point { a: 0.001, p: 1e134 };
        input.deflection_limit_denom = Some(250.0);
        m.combinations[0].terms = vec![(dead, 1.0)];

        let r = run(&m);
        let c = &r.combinations[0];
        let delta = c.displacement.as_ref().unwrap().resultant_mm.unwrap();
        assert!((delta / 1.4454957888660281e307 - 1.0).abs() < 1e-12);
        assert!(c.deflection_ratio.is_none());
        assert!(c.deflection_limit_exceeded_without_ratio);
        assert!(c
            .reasons
            .iter()
            .any(|r| r.contains("材長比（δ/L）の除算で非有限値")));
        assert!(!r.complete());
    }
    #[test]
    fn h_section_axial_and_lateral_buckling_lengths_are_independent_of_span() {
        let mut m = fixture::steel_post_model();
        let mut sec = crate::steel::test_support::h_section(200.0, 100.0, 6.0, 8.0);
        sec.material = Some(sepika_core::ids::MaterialId(0));
        sec.frame_use = Some(sepika_core::model::FrameSectionUse::Post);
        m.sections[0] = sec;
        let base = run(&m);
        m.post_design_inputs[0].lateral_buckling_length_mm = Some(10000.0);
        let lateral = run(&m);
        assert!(lateral.ratio() > base.ratio());
        assert_eq!(
            base.combinations[0].displacement,
            lateral.combinations[0].displacement
        );
        m.post_design_inputs[0].lateral_buckling_length_mm = Some(3000.0);
        m.post_design_inputs[0].buckling_lengths_mm = Some([3000.0, 6000.0]);
        let axial = run(&m);
        assert!(axial.ratio() > base.ratio());
        assert_eq!(
            base.combinations[0].displacement,
            axial.combinations[0].displacement
        );
    }
    #[test]
    fn incoming_secondary_reaction_is_counted_once_and_changes_axial_force_at_its_position() {
        use sepika_core::{ids::*, model::*};
        let mut m = fixture::steel_post_model();
        let mut beam = m.sections[1].clone();
        beam.id = SectionId(3);
        beam.name = "B1".into();
        beam.frame_use = Some(FrameSectionUse::Beam);
        m.sections.push(beam);
        let joint = NodeId(4);
        let mut node = m.nodes[1].clone();
        node.id = joint;
        node.coord[2] = 1500.0;
        m.nodes.push(node);
        let mut upper = m.elements[3].clone();
        upper.id = ElemId(4);
        upper.nodes[0] = joint;
        m.elements[3].nodes[1] = joint;
        m.elements.push(upper);
        m.unassigned_beams.push(SecondaryMember {
            id: SecondaryMemberId(1),
            kind: SecondaryMemberKind::Beam,
            section: Some(SectionId(3)),
            ends: SecondaryMemberEnds::Supported([
                SecondaryMemberAnchor {
                    support: SupportMemberId::Secondary(SecondaryMemberId(0)),
                    position: 0.5,
                },
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(3)),
                    position: 1.0,
                },
            ]),
            name: "架け側".into(),
            ..Default::default()
        });
        m.next_secondary_member_id = 2;
        m.post_design_inputs[0].lateral_loads[0].load = MemberLoadKind::Point {
            a: 1500.0,
            p: 6000.0,
        };
        let r = run(&m);
        assert!(r.complete());
        let c = &r.combinations[0];
        // 鉄骨線重量0.356704 N/mm、架け側の面間自重区間800 mmの半分142.6816 Nを受ける。
        let reactions = c
            .gravity_reactions
            .unwrap_or_else(|| panic!("{:?}", c.reasons));
        assert!((reactions.iter().sum::<f64>() - 1212.7936).abs() < 1e-6);
        let [start, center, end] = c.positions.as_slice() else {
            panic!("{:?}", c.positions);
        };
        assert_eq!(
            [start.position, center.position, end.position],
            [0.0, 1500.0, 3000.0]
        );
        assert!((center.forces.qy.abs() - 3000.0).abs() < 1e-9);
        assert!((center.forces.mz - 4.5e6).abs() < 1e-7);
        let support = SupportMemberId::Secondary(SecondaryMemberId(0));
        assert_eq!(
            sepika_core::face_distance::wall_support_face(&m, support, [1.0, 0.0, 0.0]),
            Ok(100.0)
        );
        m.post_design_inputs[0].strong_direction_deg = Some(90.0);
        assert!(
            (sepika_core::face_distance::wall_support_face(&m, support, [1.0, 0.0, 0.0]).unwrap()
                - 50.0)
                .abs()
                < 1e-8
        );
        let rotated = run(&m);
        assert!(rotated.complete());
        assert!(
            (rotated.combinations[0]
                .gravity_reactions
                .unwrap()
                .iter()
                .sum::<f64>()
                - 1229.29116)
                .abs()
                < 1e-6
        );
    }
}
