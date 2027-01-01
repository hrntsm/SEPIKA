//! 梁降伏型十字形接合部のDs算定時の保証設計。

use super::*;
use sepika_core::material_grade::{
    material_strength_factor_main_rebar, rc_standard_deformed_rebar_fy,
    rebar_material_strength_issue,
};
use sepika_core::section_shape::RebarSize;
use sepika_element::behavior::RcBeamEndState;
use sepika_solver::nonlinear::pushover::{HingeEvent, HingeLevel, MemberHistory, ShearYieldEvent};
use std::collections::{HashMap, HashSet};

/// 梁降伏型の設計用せん断力に用いる応力割増し係数の下限。
pub const RC_JOINT_MIN_ALPHA: f64 = 1.1;

/// 同一構面・加力方向の梁降伏型十字形接合部。力の単位は N。
#[derive(Debug)]
pub struct RcJointDsCheck {
    pub alpha: f64,
    /// 上端引張の梁、下端引張の梁の順。
    pub beams: [ElemId; 2],
    pub beam_yield_steps: [u32; 2],
    pub tension_n: [f64; 2],
    pub column_shear_n: f64,
    pub demand_n: f64,
    pub strength_n: f64,
    pub width_mm: f64,
    pub hoop: String,
    pub diameter_failures: Vec<String>,
}

impl RcJointDsCheck {
    /// 接合部の面内せん断検定比。通し筋径の判定は含まない。
    pub fn shear_ratio(&self) -> f64 {
        self.demand_n / self.strength_n
    }

    /// 接合部の面内せん断と通し筋径の両方を満たすか。
    pub fn passed(&self) -> bool {
        self.demand_n <= self.strength_n && self.diameter_failures.is_empty()
    }
}

fn main_bar_strength(
    model: &Model,
    elem: &ElementData,
    size: RebarSize,
) -> Result<(f64, f64), String> {
    let mat = model
        .element_rebar_material(elem)
        .ok_or_else(|| format!("部材 ID {} の主筋材料が未指定です", elem.id.0))?;
    let fy = rc_standard_deformed_rebar_fy(mat, size).ok_or_else(|| {
        format!(
            "部材 ID {} の主筋材種・規格降伏点・呼び名が不明です",
            elem.id.0
        )
    })?;
    if let Some(reason) = rebar_material_strength_issue(mat) {
        return Err(reason);
    }
    Ok((fy, fy * material_strength_factor_main_rebar(mat)))
}

fn through_bar_limit(
    fy: f64,
    elem: &ElementData,
    size: RebarSize,
    fc: f64,
    opposing_depth_mm: f64,
    beam_hinge: bool,
    failures: &mut Vec<String>,
) {
    let required = fy / (3.6 * (1.5 + 0.1 * fc));
    let actual = opposing_depth_mm / size.designation_or_diameter_mm();
    if actual < required || (beam_hinge && roundoff_equal(actual, required)) {
        let (member, op) = if beam_hinge {
            ("梁", ">")
        } else {
            ("柱", "≧")
        };
        failures.push(format!(
            "{member} ID {} 通し筋 {size} D/d={actual:.6}（必要 {op} {required:.6}）NG",
            elem.id.0
        ));
    }
}

struct BeamFaceCapacity {
    fy_mpa: f64,
    moment_nmm: f64,
    tension_n: f64,
}

/// RC矩形梁の実柱面で引張降伏を照合するための略算耐力 [N·mm]。局所上端引張は true。
/// 材料・配筋・引張鉄筋比が適用外なら理由を返す。降伏先行やスラブ筋の寄与は別途確認する。
pub fn rc_beam_face_capacity(
    model: &Model,
    elem: &ElementData,
    local_top: bool,
) -> Result<f64, String> {
    Ok(beam_face_capacity(model, elem, local_top)?.moment_nmm)
}

fn beam_face_capacity(
    model: &Model,
    elem: &ElementData,
    local_top: bool,
) -> Result<BeamFaceCapacity, String> {
    let Some(SectionShape::RcBeamRect { b, d, rebar }) =
        model.element_section(elem).and_then(|s| s.shape.as_ref())
    else {
        return Err("RC矩形梁の断面を確認できません".into());
    };
    if !model.element_material(elem).is_some_and(|mat| {
        mat.is_standard_concrete() && mat.fc.is_some_and(|fc| (18.0..=60.0).contains(&fc))
    }) {
        return Err("梁の曲げ耐力に用いる普通コンクリートの強度を確認できません".into());
    }
    rebar
        .validate(*b, *d)
        .map_err(|err| format!("梁の実配筋の幾何が不整合です（{err}）"))?;
    let (fy_mpa, strength_mpa) = main_bar_strength(model, elem, rebar.main_dia)?;
    let steel = rebar.bending_steel(*d, local_top).tension;
    let pt = steel.area_mm2 / (b * steel.effective_depth_mm);
    if !pt.is_finite() || pt <= 0.0 || pt >= 0.02 || roundoff_equal(pt, 0.02) {
        return Err("対象側の引張鉄筋比が0を超え2%未満の適用範囲にありません".into());
    }
    let tension_n = steel.area_mm2 * strength_mpa;
    let moment_nmm =
        sepika_section::rc_capacity::rc_beam_yield_moment_nmm(tension_n, steel.effective_depth_mm);
    if !moment_nmm.is_finite() || moment_nmm <= 0.0 || tension_n <= 0.0 {
        return Err("梁端の曲げ耐力・主筋引張力を確認できません".into());
    }
    Ok(BeamFaceCapacity {
        fy_mpa,
        moment_nmm,
        tension_n,
    })
}

struct BeamAction {
    capacity: BeamFaceCapacity,
    position_mm: f64,
    center_moment_nmm: f64,
}

fn beam_action(
    model: &Model,
    adjacency: &NodeAdjacency,
    beam: &Beam<'_>,
    top: bool,
) -> Result<BeamAction, String> {
    let demand = BeamDemand::new(model, adjacency, beam, true)?;
    if demand.material_end {
        return Err("梁の両端で実柱面を確定できません".into());
    }
    if demand.slab || crate::rc::beam_slab_unassigned(model, beam.elem) {
        return Err("スラブ筋の寄与があるか、寄与なしを確認できません".into());
    }
    let assigned =
        model.member_at_position(beam.elem, sepika_core::model::MemberPosition::end(beam.end));
    let capacity = beam_face_capacity(model, &assigned, top == beam.top_is_local_top)?;
    let [i, j] = sepika_core::face_distance::girder_column_faces(model, beam.elem, adjacency)
        .ok_or("大梁の実柱面が不明です")?;
    let positions_mm = [i?.position_mm, j?.position_mm];
    let clear_mm = positions_mm[1] - positions_mm[0];
    let center_moment_nmm = capacity.moment_nmm * demand.center_span_mm / clear_mm;
    if !center_moment_nmm.is_finite() || center_moment_nmm <= 0.0 {
        return Err("柱心位置に換算した梁端の曲げ耐力を確認できません".into());
    }
    Ok(BeamAction {
        capacity,
        position_mm: positions_mm[beam.end],
        center_moment_nmm,
    })
}

/// 採用したDs点までの曲げ・せん断降伏履歴。部材応答は同一run・符号・確定ステップのものを用いる。
pub struct RcJointDsHistory<'a> {
    pub step: u32,
    pub hinges: &'a [HingeEvent],
    pub shear_yields: &'a [ShearYieldEvent],
    pub member_history: &'a [MemberHistory],
    pub confirmed: &'a HashSet<ElemId>,
}

struct YieldHistory<'a> {
    steps: HashMap<(ElemId, usize), Vec<u32>>,
    members: HashMap<ElemId, Option<&'a MemberHistory>>,
    shear: HashSet<ElemId>,
}

impl<'a> YieldHistory<'a> {
    fn new(history: &RcJointDsHistory<'a>) -> Self {
        let mut steps = HashMap::<_, Vec<u32>>::new();
        for h in history.hinges {
            if h.step <= history.step
                && matches!(h.level, HingeLevel::Yield | HingeLevel::Ultimate)
                && (h.pos == 0.0 || h.pos == 1.0)
            {
                steps
                    .entry((h.elem, h.pos as usize))
                    .or_default()
                    .push(h.step);
            }
        }
        for events in steps.values_mut() {
            events.sort_unstable();
            events.dedup();
        }
        let mut members = HashMap::new();
        for member in history.member_history {
            members
                .entry(member.elem)
                .and_modify(|entry| *entry = None)
                .or_insert(Some(member));
        }
        let shear = history
            .shear_yields
            .iter()
            .filter(|s| s.step <= history.step)
            .map(|s| s.elem)
            .collect();
        Self {
            steps,
            members,
            shear,
        }
    }

    fn beam_yield(&self, beam: &Beam<'_>, top: bool, action: &BeamAction) -> Result<u32, String> {
        let id = beam.elem.id;
        let steps = self
            .steps
            .get(&(id, beam.end))
            .ok_or("Ds算定時までに接合端の曲げ降伏を確認できません")?;
        let history = self
            .members
            .get(&id)
            .copied()
            .flatten()
            .ok_or("梁端の曲げ履歴を特定できません")?;
        let local_top = top == beam.top_is_local_top;
        let yielded = first_face_yield(
            history,
            beam.end,
            action.position_mm,
            local_top,
            steps,
            action.capacity.moment_nmm,
        )?
        .ok_or("Ds算定時までに実柱面で対象側の強軸曲げ耐力到達と全主筋の引張降伏を同時に確認できません")?;
        // 可撓端のヒンジが逆向きや弱軸の機構なら、実柱面で後に対象側が降伏しても採用できない。
        for &step in steps.iter().take_while(|&&s| s <= yielded) {
            let record = &history.records[step as usize];
            let (weak, strong) = if beam.end == 0 {
                (record.my_i, -record.mz_i)
            } else {
                (record.my_j, record.mz_j)
            };
            let signed = if local_top { -strong } else { strong };
            if !weak.is_finite() || !signed.is_finite() || signed <= weak.abs() {
                return Err("可撓端で対象の引張側の強軸曲げ降伏を確認できません".into());
            }
        }
        Ok(yielded)
    }
}

/// RC梁の指定した確定ステップで、実柱面の強軸曲げが対象側の耐力 [N·mm] に達し、全主筋が引張降伏したか。
/// 端は i=0、j=1、位置は実材軸の i 端からの距離 \[mm\]、引張側は局所上端が true。
/// 初期からの履歴に欠落や圧縮限界、逆側先行がある場合や、引張側・強軸を特定できない場合は理由を返す。
pub fn rc_beam_face_yield(
    history: &MemberHistory,
    end: usize,
    position_mm: f64,
    local_top: bool,
    step: u32,
    moment_nmm: f64,
) -> Result<bool, String> {
    Ok(first_face_yield(history, end, position_mm, local_top, &[step], moment_nmm)?.is_some())
}

fn first_face_yield(
    history: &MemberHistory,
    end: usize,
    position_mm: f64,
    local_top: bool,
    steps: &[u32],
    moment_nmm: f64,
) -> Result<Option<u32>, String> {
    if end > 1 || !position_mm.is_finite() || position_mm < 0.0 {
        return Err("梁の実柱面の位置を特定できません".into());
    }
    if !moment_nmm.is_finite() || moment_nmm <= 0.0 {
        return Err("対象側の強軸曲げ耐力が正の有限値ではありません".into());
    }
    let target = if local_top {
        RcBeamEndState::TopYield
    } else {
        RcBeamEndState::BottomYield
    };
    let mut checked = 0;
    for &step in steps {
        let records = history
            .records
            .get(checked..=step as usize)
            .ok_or("実柱面の降伏時までの曲げ履歴が不足しています")?;
        for (offset, record) in records.iter().enumerate() {
            let expected = checked + offset;
            let face =
                record.rc_beam_faces[end].map_err(|reason| format!("step {expected}：{reason}"))?;
            if face.step as usize != expected || face.position_mm != position_mm {
                return Err(format!(
                    "実柱面の位置または履歴の順序が一致しません（step {expected}）"
                ));
            }
            if ![face.n, face.my, face.mz].into_iter().all(f64::is_finite) {
                return Err("実柱面の軸力・二軸曲げを確認できません".into());
            }
            match face.state {
                RcBeamEndState::Unavailable => {
                    return Err("実柱面の断面応答がなく、引張主筋の降伏先行を確認できません".into())
                }
                RcBeamEndState::CompressionLimit => {
                    return Err(
                        "実柱面の圧縮縁が先行または同時に圧縮強度時ひずみに達しました".into(),
                    )
                }
                RcBeamEndState::BeforeYield => {}
                side if side == target => {}
                _ => return Err("実柱面で反対側の主筋が先に引張降伏しています".into()),
            }
            let signed = if local_top { -face.mz } else { face.mz };
            if (face.step == step || face.state == target) && signed <= face.my.abs() {
                return Err("実柱面で対象の引張側での強軸曲げ降伏を確認できません".into());
            }
            if face.step == step && face.state == target && signed >= moment_nmm {
                return Ok(Some(step));
            }
        }
        checked = step as usize + 1;
    }
    Ok(None)
}

/// 水平加力の単位ベクトルに平行な構面を節点別に照査する。
/// 加力方向の負側の梁を上端引張、正側を下端引張とし、成立しない場合は理由を返す。
pub fn rc_joint_ds_checks(
    model: &Model,
    direction: [f64; 3],
    alpha: f64,
    history: &RcJointDsHistory<'_>,
) -> Vec<(NodeId, Result<RcJointDsCheck, String>)> {
    let adjacency = NodeAdjacency::primary_frame(model);
    let yields = YieldHistory::new(history);
    let perimeter = sepika_core::model::perimeter_slabs(model);
    model
        .nodes
        .iter()
        .filter_map(|node| {
            let nid = node.id;
            let (cols, girders) = joint_members(model, &adjacency, nid)?;
            let result = (|| {
                if !alpha.is_finite() || alpha < RC_JOINT_MIN_ALPHA {
                    return Err("接合部の応力割増し係数αには1.1以上の有限値が必要です".into());
                }
                if cols.len() != 2 || connected_wall_or_brace(model, nid) {
                    return Err("上下柱を持つ純ラーメンの十字形接合部に限ります".into());
                }
                let mut columns = cols
                    .iter()
                    .map(|elem| resolve_column(model, elem, nid))
                    .collect::<Result<Vec<_>, _>>()?;
                columns.sort_by_key(|col| col.above);
                confirm_column_geometry(&columns)?;
                let first = &columns[0];
                let axis = first
                    .axes
                    .iter()
                    .position(|&v| parallel(v, direction))
                    .ok_or("加力方向に平行な柱の主軸を確認できません")?;
                let mut beams = Vec::new();
                let mut top_mm = None;
                for elem in girders {
                    let beam = resolve_beam(model, elem, nid, first)?;
                    if !roundoff_equal(beam.width_edges_mm[0] + beam.width_edges_mm[1], 0.0)
                        || !roundoff_equal(
                            dot(elem.end_offsets_mm[beam.end], first.axes[beam.axis]),
                            0.0,
                        )
                    {
                        return Err("偏心のない柱梁接合部に限ります".into());
                    }
                    if top_mm.is_some_and(|top| !roundoff_equal(top, beam.elevation_edges_mm[1])) {
                        return Err("接合部で梁上端がそろっていません".into());
                    }
                    top_mm = Some(beam.elevation_edges_mm[1]);
                    if beam.width_mm > first.sizes_mm[1 - beam.axis] {
                        return Err("梁幅が柱幅を超え、帯筋の有効脚を確認できません".into());
                    }
                    if beam.axis == axis {
                        beams.push(beam);
                    }
                }
                let [a, b] = beams.as_slice() else {
                    return Err("加力構面の左右に大梁が一本ずつ必要です".into());
                };
                if a.positive_side == b.positive_side {
                    return Err("加力構面の両側に対向する梁がありません".into());
                }
                let [left, right] = if a.positive_side == (dot(direction, first.axes[axis]) > 0.0) {
                    [b, a]
                } else {
                    [a, b]
                };
                if perimeter
                    .as_ref()
                    .map_err(|err| err.to_string())?
                    .iter()
                    .any(|s| s.beam == left.elem.id || s.beam == right.elem.id)
                {
                    return Err("外周スラブ筋の寄与なしを確認できません".into());
                }
                let ids = [
                    columns[0].elem.id,
                    columns[1].elem.id,
                    left.elem.id,
                    right.elem.id,
                ];
                if !ids.iter().all(|id| history.confirmed.contains(id)) {
                    return Err("Ds採用点の上下柱・左右梁の確定応答が不足しています".into());
                }
                if ids.iter().any(|id| yields.shear.contains(id)) {
                    return Err("Ds算定時までに接続部材にせん断降伏が生じています".into());
                }
                check_plane(model, &adjacency, &columns, [left, right], alpha, &yields)
            })();
            Some((nid, result))
        })
        .collect()
}

fn check_plane(
    model: &Model,
    adjacency: &NodeAdjacency,
    columns: &[Column<'_>],
    beams: [&Beam<'_>; 2],
    alpha: f64,
    history: &YieldHistory<'_>,
) -> Result<RcJointDsCheck, String> {
    let axis = beams[0].axis;
    let depth = columns[0].sizes_mm[axis];
    let half_width = columns[0].sizes_mm[1 - axis] / 2.0;
    let concrete = joint_concrete(model, columns)?;
    let fc = concrete.fc_n_mm2;
    if concrete.class != ConcreteClass::Normal || !(18.0..=60.0).contains(&fc) {
        return Err("接合部は普通コンクリートFc18～60に限ります".into());
    }
    let mut diameter_failures = Vec::new();
    let min_depth = beams[0].depth_mm.min(beams[1].depth_mm);
    for col in columns {
        let Some(SectionShape::RcColumnRect { rebar, .. }) = model
            .member_section_at(col.elem, sepika_core::model::MemberPosition::end(col.end))
            .and_then(|s| s.shape.as_ref())
        else {
            return Err("柱主筋を確認できません".into());
        };
        if rebar.is_unset()
            || !matches!(
                col.elem.end_cond[col.end],
                sepika_core::model::EndCondition::Fixed
            )
        {
            return Err("上下柱の主筋または接合端の剛接を確認できません".into());
        }
        let (fy_mpa, _) = main_bar_strength(
            model,
            &model.member_at_position(col.elem, sepika_core::model::MemberPosition::end(col.end)),
            rebar.main_dia,
        )?;
        through_bar_limit(
            fy_mpa,
            col.elem,
            rebar.main_dia,
            fc,
            min_depth,
            false,
            &mut diameter_failures,
        );
    }
    let hoop = hoop_layout(model, columns)?;
    let mut width_mm = f64::INFINITY;
    let mut tension_n = [0.0; 2];
    let mut beam_yield_steps = [0; 2];
    let mut moment_nmm = 0.0;
    for (i, beam) in beams.iter().enumerate() {
        let width = effective_joint_width(beam.width_edges_mm, [-half_width, half_width], depth)
            .ok_or("柱梁接合部の有効幅を確定できません")?;
        width_mm = width_mm.min(width);
        let action = beam_action(model, adjacency, beam, i == 0)
            .map_err(|reason| format!("梁 ID {} {reason}", beam.elem.id.0))?;
        through_bar_limit(
            action.capacity.fy_mpa,
            beam.elem,
            beam.rebar.main_dia,
            fc,
            depth,
            true,
            &mut diameter_failures,
        );
        beam_yield_steps[i] = history
            .beam_yield(beam, i == 0, &action)
            .map_err(|reason| format!("梁 ID {} {reason}", beam.elem.id.0))?;
        tension_n[i] = action.capacity.tension_n;
        moment_nmm += action.center_moment_nmm;
    }
    let both_yielded = beam_yield_steps[0].max(beam_yield_steps[1]);
    if columns.iter().any(|col| {
        history
            .steps
            .get(&(col.elem.id, col.end))
            .and_then(|steps| steps.first())
            .is_some_and(|&step| step <= both_yielded)
    }) {
        return Err("柱が先行または同時に降伏し、両梁の先行降伏を確認できません".into());
    }
    let column_shear_n = moment_nmm / joint_height(columns)?;
    let demand_n = alpha * (tension_n[0] + tension_n[1] - column_shear_n);
    if !column_shear_n.is_finite()
        || column_shear_n <= 0.0
        || !demand_n.is_finite()
        || demand_n <= 0.0
    {
        return Err("柱せん断力の控除後に正の設計用せん断力が成立しません".into());
    }
    let (strength_n, _) =
        joint_allowable_shear(JointShape::Cross, fc, concrete.class, width_mm, depth)
            .ok_or("接合部のせん断終局強度を確認できません")?;
    Ok(RcJointDsCheck {
        alpha,
        beam_yield_steps,
        beams: beams.map(|b| b.elem.id),
        tension_n,
        column_shear_n,
        demand_n,
        strength_n,
        width_mm,
        hoop,
        diameter_failures,
    })
}
