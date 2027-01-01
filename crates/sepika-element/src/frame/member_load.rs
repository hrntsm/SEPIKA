//! 部材（梁）スパン荷重の等価節点力と固定端内力を計算する。
//!
//! ローカル 12 自由度の並びは i 端 [N, Vy, Vz, Mx, My, Mz] = index 0..6、j 端 = index 6..12。

use crate::transform::LocalFrame;
use sepika_core::geom::vec3;
use sepika_core::model::{MemberLoad, MemberLoadKind, RigidZone};

mod section_extrema;
pub use section_extrema::{
    FrameForceExtrema, FrameForceInterval, FrameForceProfile, InnerSectionForceError,
};
mod shear_span;
mod strong_bending;
pub(super) use shear_span::ShearSpan;
pub use strong_bending::{
    frame_static_strong_bending, frame_strong_bending_intervals, frame_strong_bending_span,
    frame_strong_bending_span_mm, girder_bending_intervals, quadratic_roots,
    verified_frame_section_response, verified_frame_strong_section_response,
    verified_girder_section_response, verify_frame_bending_stations_mm, FrameStaticBendingError,
    FrameStaticBendingSection, FrameStaticStrongBending, FrameStrongBendingPeak,
    FrameStrongBendingSpan,
};

/// 材軸長 \[mm\] と実効部材荷重から、記録と検定位置の全候補が同じ切断側（荷重点では左極限）かを確認する。
/// 正味の跳びを挟む場合、または位置不明で近接する跳びを除けない場合はエラー。
pub fn confirm_frame_recorded_section_cut<'a>(
    frame: &LocalFrame,
    length_mm: f64,
    rigid_zone: &RigidZone,
    xi: f64,
    loads: impl Iterator<Item = (f64, &'a MemberLoad)> + Clone,
) -> Result<(), &'static str> {
    if !(0.0..=1.0).contains(&xi) {
        return Err("部材断面位置は有限の全長比0以上1以下が必要です");
    }
    let x_mm = xi * length_mm;
    let fixed_positions = [(0.0, 0.0), (0.5, 0.5 * length_mm), (1.0, length_mm)]
        .into_iter()
        .chain(rigid_zone.face_stations(length_mm).into_iter().flatten());
    let mut bounds_mm = None;
    let mut visit = |position, distance_mm| {
        if position == xi {
            let [min_mm, max_mm] = bounds_mm.unwrap_or([x_mm; 2]);
            bounds_mm = Some([min_mm.min(distance_mm), max_mm.max(distance_mm)]);
        }
    };
    for (position, distance_mm) in fixed_positions {
        visit(position, distance_mm);
    }
    if bounds_mm == Some([x_mm; 2]) {
        return Ok(());
    }
    let tol_mm = 32.0 * f64::EPSILON * length_mm.max(1.0);
    let could_change_side = |a| match bounds_mm {
        // 左極限を使うため、最大位置そのものの荷重もまだ通過していない。
        Some([min_mm, max_mm]) => min_mm <= a && a < max_mm,
        None => (a - x_mm).abs() <= tol_mm,
    };
    let mut points = Vec::new();
    for (factor, load) in loads.clone() {
        let MemberLoadKind::Point { a, p } = load.kind else {
            continue;
        };
        if factor != 0.0 && p != 0.0 && could_change_side(a) && !points.contains(&a) {
            if strong_bending::has_nonzero_point_jump(frame, a, loads.clone())? {
                return Err("集中部材荷重と評価位置の位置関係から断面力の切断側を確定できません");
            }
            points.push(a);
        }
    }
    Ok(())
}

/// i端側の断面力 [N, N·mm] から、同じ実距離 \[mm\] における集中荷重のj端側の値を求める。
/// 正味の跳びがなければNone。不明な成分は数値で補わない。
pub fn frame_point_load_right_forces<'a>(
    frame: &LocalFrame,
    position_mm: f64,
    loads: impl Iterator<Item = (f64, &'a MemberLoad)>,
    left: [Option<f64>; 6],
) -> Result<Option<[Option<f64>; 6]>, &'static str> {
    strong_bending::point_load_right_forces(frame, position_mm, loads, left)
}

#[derive(Clone, Copy, Debug)]
enum Comp {
    Point { a: f64, p: f64 },
    Dist { a: f64, b: f64, w1: f64, w2: f64 },
}

/// 検証済みの作用方向を局所 x・y・z 成分へ変換し、計算精度を下回る成分をゼロにする。
pub fn member_load_direction_in_frame(direction: [f64; 3], frame: &LocalFrame) -> [f64; 3] {
    let norm = vec3::norm(direction);
    if norm < 1e-12 {
        return [0.0; 3];
    }
    let unit = direction.map(|value| value / norm);
    frame.rot.map(|axis| {
        let component = vec3::dot(unit, axis);
        if component.abs() < 1e-15 {
            0.0
        } else {
            component
        }
    })
}

fn wall_couples(load: &MemberLoad, frame: &LocalFrame) -> [Option<Comp>; 3] {
    let arm = frame.rot.map(|axis| vec3::dot(axis, load.wall_arm_mm));
    resolve_components(
        load,
        vec3::cross(arm, member_load_direction_in_frame(load.dir, frame)),
    )
}

fn resolve(load: &MemberLoad, frame: &LocalFrame) -> [Option<Comp>; 3] {
    resolve_components(load, member_load_direction_in_frame(load.dir, frame))
}

fn resolve_components(load: &MemberLoad, direction: [f64; 3]) -> [Option<Comp>; 3] {
    direction.map(|component| {
        if component == 0.0 {
            return None;
        }
        Some(match load.kind {
            MemberLoadKind::Point { a, p } => Comp::Point {
                a,
                p: p * component,
            },
            MemberLoadKind::Distributed { a, b, w1, w2 } => Comp::Dist {
                a,
                b,
                w1: w1 * component,
                w2: w2 * component,
            },
        })
    })
}

fn gauss_dist<F: Fn(f64) -> f64>(a: f64, b: f64, w1: f64, w2: f64, f: F) -> f64 {
    if b == a {
        return 0.0;
    }
    const G: [f64; 3] = [-0.7745966692414834, 0.0, 0.7745966692414834];
    const W: [f64; 3] = [0.5555555555555556, 0.8888888888888888, 0.5555555555555556];
    let mid = 0.5 * (a + b);
    let half = 0.5 * (b - a);
    let mut s = 0.0;
    for k in 0..3 {
        let x = mid + half * G[k];
        let t = 0.5 * (1.0 + G[k]);
        let w = w1 * (1.0 - t) + w2 * t;
        s += W[k] * w * f(x);
    }
    s * half
}

/// 元の全長荷重と、可撓端・剛域節点の局所12自由度荷重 [N, N·mm] を保持する。
#[derive(Clone, Debug)]
pub struct FrameDeadLoadMap {
    loads: Vec<MemberLoad>,
    frame: LocalFrame,
    length_mm: f64,
    arms_mm: [[f64; 2]; 2],
    flex_load: [f64; 12],
    rigid_node_load: [f64; 12],
}

impl FrameDeadLoadMap {
    /// 接続を縮約した節点残差と、可撓端の実断面力をそれぞれ復元する。
    pub(crate) fn response(
        self,
        raw: [f64; 12],
        residual: [f64; 12],
    ) -> Result<crate::behavior::LoadedFrameResponse, String> {
        let gf = std::array::from_fn(|i| raw[i] - self.flex_load[i]);
        let node = super::rigid_arm::to_node_force_by_axis(&gf, self.arms_mm);
        let physical = std::array::from_fn(|i| node[i] - self.rigid_node_load[i]);
        let global = self.frame.rotate_to_global(&physical);
        if residual
            .iter()
            .chain(&gf)
            .chain(&physical)
            .chain(&global)
            .any(|v| !v.is_finite())
        {
            return Err("荷重込み端力が非有限です".into());
        }
        Ok(crate::behavior::LoadedFrameResponse {
            nodal_residual: crate::behavior::LocalVec {
                data: smallvec::SmallVec::from_slice(&residual),
            },
            physical_frame_end_force_global: global,
            flex_face_force_local: gf,
            section: LoadedFrameSection::new(self, physical),
        })
    }

    /// 解決済み剛域長 `[mm]` と全長座標の荷重を受け取る。フェイス上の集中荷重は可撓側に属する。
    /// 曲げは Hermite 形状関数で換算する。不正入力・非有限な計算結果はエラーを返す。
    pub fn new(
        loads: &[MemberLoad],
        frame: &LocalFrame,
        length_mm: f64,
        li_mm: f64,
        lj_mm: f64,
    ) -> Result<Self, String> {
        Self::with_shear_factors(loads, frame, length_mm, [[li_mm, lj_mm]; 2], [0.0; 2])
    }

    pub(super) fn full_span(
        loads: &[MemberLoad],
        frame: &LocalFrame,
        length_mm: f64,
        arms_mm: [[f64; 2]; 2],
        phi: [f64; 2],
    ) -> Result<Self, String> {
        let mut map = Self::with_shear_factors(loads, frame, length_mm, [[0.; 2]; 2], phi)?;
        // 解放回転と剛性は可撓端の自由度なので、全長で求めた節点荷重を可撓端に逆移送する。
        map.flex_load = crate::frame::rigid_arm::to_node_force_by_axis(
            &map.flex_load,
            crate::frame::rigid_arm::inverse(arms_mm),
        );
        map.arms_mm = arms_mm;
        Ok(map)
    }

    pub(super) fn with_shear_factors(
        loads: &[MemberLoad],
        frame: &LocalFrame,
        length_mm: f64,
        arms_mm: [[f64; 2]; 2],
        phi: [f64; 2],
    ) -> Result<Self, String> {
        if !length_mm.is_finite()
            || length_mm <= 0.0
            || arms_mm.iter().any(|[i, j]| {
                !i.is_finite() || !j.is_finite() || *i < 0. || *j < 0. || length_mm - i - j <= 0.
            })
            || phi.iter().any(|&p| !p.is_finite() || p < 0.0)
            || !frame.rot.iter().flatten().all(|v| v.is_finite())
        {
            return Err("部材荷重の全長・解決済み剛域長・せん断特性・局所座標系が不正です".into());
        }
        let mut map = Self {
            loads: loads.to_vec(),
            frame: *frame,
            length_mm,
            arms_mm,
            flex_load: [0.0; 12],
            rigid_node_load: [0.0; 12],
        };
        for load in loads {
            load.validate_direction()
                .map_err(|reason| format!("部材 {:?}: {reason}", load.elem))?;
            let valid = match load.kind {
                MemberLoadKind::Point { a, p } => {
                    a.is_finite() && p.is_finite() && a >= 0.0 && a <= length_mm
                }
                MemberLoadKind::Distributed { a, b, w1, w2 } => {
                    [a, b, w1, w2].iter().all(|v| v.is_finite())
                        && a >= 0.0
                        && b <= length_mm
                        && b > a
                }
            };
            if !valid {
                return Err(format!(
                    "部材 {:?}: 部材荷重の位置・区間・強度が不正です",
                    load.elem
                ));
            }
            if load.wall_arm_mm != [0.; 3] {
                add_wall_couples(
                    &mut map.flex_load,
                    &mut map.rigid_node_load,
                    load,
                    frame,
                    length_mm,
                    arms_mm,
                    phi,
                );
            }
            for (axis, comp) in resolve(load, frame).into_iter().enumerate() {
                let Some(comp) = comp else { continue };
                let [li_mm, lj_mm] = match axis {
                    0 if arms_mm[0] != arms_mm[1] => [0.; 2],
                    2 => arms_mm[1],
                    _ => arms_mm[0],
                };
                let face_j = length_mm - lj_mm;
                let flex_length = length_mm - li_mm - lj_mm;
                match comp {
                    Comp::Point { a, p } => {
                        if a < li_mm {
                            add_rigid_load(&mut map.rigid_node_load, axis, comp, 0, 0.0);
                        } else if a > face_j {
                            add_rigid_load(&mut map.rigid_node_load, axis, comp, 6, length_mm);
                        } else {
                            add_flex_load(
                                &mut map.flex_load,
                                axis,
                                &Comp::Point { a: a - li_mm, p },
                                flex_length,
                                phi,
                            );
                        }
                    }
                    Comp::Dist { a, b, w1, w2 } => {
                        for (lo, hi, rigid_end) in [
                            (0.0, li_mm, Some((0, 0.0))),
                            (li_mm, face_j, None),
                            (face_j, length_mm, Some((6, length_mm))),
                        ] {
                            let Some([start, end, w1, w2]) = clip_distributed(a, b, w1, w2, lo, hi)
                            else {
                                continue;
                            };
                            if let Some((base, origin)) = rigid_end {
                                add_rigid_load(
                                    &mut map.rigid_node_load,
                                    axis,
                                    Comp::Dist {
                                        a: start,
                                        b: end,
                                        w1,
                                        w2,
                                    },
                                    base,
                                    origin,
                                );
                            } else {
                                add_flex_load(
                                    &mut map.flex_load,
                                    axis,
                                    &Comp::Dist {
                                        a: start - li_mm,
                                        b: end - li_mm,
                                        w1,
                                        w2,
                                    },
                                    flex_length,
                                    phi,
                                );
                            }
                        }
                    }
                }
            }
        }
        if !map
            .flex_load
            .iter()
            .chain(&map.rigid_node_load)
            .all(|v| v.is_finite())
        {
            return Err("部材荷重の可撓端・剛域節点荷重が非有限です".into());
        }
        Ok(map)
    }

    /// 可撓端局所12自由度の等価荷重 [N, N·mm]。
    pub fn flex_load(&self) -> &[f64; 12] {
        &self.flex_load
    }

    /// 剛域の実荷重を節点へ移した局所12自由度荷重 [N, N·mm]。
    pub fn rigid_node_load(&self) -> &[f64; 12] {
        &self.rigid_node_load
    }

    /// 分割前の全長座標の荷重。
    pub fn loads(&self) -> &[MemberLoad] {
        &self.loads
    }

    /// 入力荷重の投影に使用した初期局所座標系。
    pub fn frame(&self) -> &LocalFrame {
        &self.frame
    }

    /// 節点間の全長 `[mm]`。
    pub fn length_mm(&self) -> f64 {
        self.length_mm
    }

    /// 局所 y 方向の解決済み剛域長 (i端, j端) `[mm]`。
    pub fn rigid_lengths_mm(&self) -> (f64, f64) {
        self.arms_mm[0].into()
    }
}

/// 元材 i 端からの取付位置と、局所断面力の j 端側から i 端側を引いた差。順に Mx・My・Mz。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MomentJump {
    pub x_mm: f64,
    pub delta_nmm: [f64; 3],
}

/// 全長座標の実荷重と元節点端力から断面力 [N, Nmm] を回復する。
#[derive(Clone, Debug)]
pub struct LoadedFrameSection {
    map: FrameDeadLoadMap,
    node_force_local: [f64; 12],
    moment_jumps: Vec<MomentJump>,
}

/// 強軸せん断を評価する内法区間に模擬支点を置けない理由。
#[derive(Clone, Debug)]
pub enum StrongSpanIssue {
    ExteriorLoadTransfer,
    Unconfirmed(String),
}

impl std::fmt::Display for StrongSpanIssue {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::ExteriorLoadTransfer => formatter.write_str(
                "QD1用Q0を算定できません。内法外の部材荷重から内法への伝達を確認できません",
            ),
            Self::Unconfirmed(reason) => formatter.write_str(reason),
        }
    }
}

pub struct InwardFrameEndForces {
    /// i/j順の材軸力 \[N\]。圧縮を正とする。
    pub axial: Result<[f64; 2], String>,
    /// i/j順の端側から部材内部に作用する全体水平力 \[N\]。各端はX/Y順。
    pub horizontal: Result<[[f64; 2]; 2], String>,
}

impl LoadedFrameSection {
    pub(crate) fn strong_bending_profile(&self) -> Option<FrameForceProfile> {
        // 分布偶力があると Qy だけから Mz の変化を積分できない。
        if self.map.loads.iter().any(|load| {
            load.wall_arm_mm != [0.; 3] && wall_couples(load, &self.map.frame)[2].is_some()
        }) {
            return None;
        }
        let (i, j) = self.map.rigid_lengths_mm();
        let l = self.length_mm();
        self.section_force_profile_mm([i, l - j], l)
            .ok()
            .map(|(profile, _)| profile)
    }

    pub(crate) fn new(map: FrameDeadLoadMap, node_force_local: [f64; 12]) -> Self {
        Self {
            map,
            node_force_local,
            moment_jumps: Vec::new(),
        }
    }

    /// 部材荷重を持たないとき true。
    pub fn is_unloaded(&self) -> bool {
        self.map.loads.is_empty() && self.moment_jumps.is_empty()
    }

    /// 実材軸に沿う両節点端力の最大圧縮成分 \[N\]。引張のみは0、非有限なら `None`。
    pub fn max_nodal_end_compression_n(&self) -> Option<f64> {
        let [i, j] = [self.node_force_local[0], -self.node_force_local[6]];
        (i.is_finite() && j.is_finite()).then(|| 0.0_f64.max(i).max(j))
    }

    /// 部材荷重の元節点における等価並進力を全体系 `[N]` で返す。
    pub fn applied_nodal_forces_global(&self) -> [[f64; 3]; 2] {
        let flex =
            crate::frame::rigid_arm::to_node_force_by_axis(self.map.flex_load(), self.map.arms_mm);
        let local = std::array::from_fn(|i| flex[i] + self.map.rigid_node_load()[i]);
        let global = self.map.frame().rotate_to_global(&local);
        std::array::from_fn(|end| std::array::from_fn(|d| global[end * 6 + d]))
    }

    /// i/j各端の直内側の材軸力・全体水平力 \[N\] を返す。非有限な応答は種類ごとにエラー。
    /// 材端に作用する集中部材荷重を同じ端側の切片に含める。
    pub fn inward_end_forces(&self) -> InwardFrameEndForces {
        let mut local = self.node_force_local;
        // 材端の節点力は、等価節点力を差し引いた値。端を含む切片にはその端の実荷重が作用する。
        for load in &self.map.loads {
            let MemberLoadKind::Point { a, .. } = load.kind else {
                continue;
            };
            let end = if a == 0.0 {
                0
            } else if a == self.map.length_mm {
                6
            } else {
                continue;
            };
            for (axis, comp) in resolve(load, self.map.frame()).into_iter().enumerate() {
                if let Some(Comp::Point { p, .. }) = comp {
                    local[end + axis] += p;
                }
            }
        }
        let axial = [local[0], -local[6]];
        let global = self.map.frame().rotate_to_global(&local);
        let horizontal = [[global[0], global[1]], [global[6], global[7]]];
        InwardFrameEndForces {
            axial: if axial.iter().all(|value| value.is_finite()) {
                Ok(axial)
            } else {
                Err("部材端の軸力が非有限です".into())
            },
            horizontal: if horizontal.iter().flatten().all(|value| value.is_finite()) {
                Ok(horizontal)
            } else {
                Err("部材端の水平力が非有限です".into())
            },
        }
    }

    /// 水平切断面の上側へ作用する部材荷重の全体並進合力 `[N]`。切断位置の集中荷重は断面力の左極限に合わせる。
    pub fn applied_force_above_elevation(
        &self,
        z_i: f64,
        z_j: f64,
        z: f64,
    ) -> Result<[f64; 3], String> {
        if ![z_i, z_j, z].iter().all(|value| value.is_finite()) {
            return Err("部材荷重の切断高さが非有限です".into());
        }
        let dz = z_j - z_i;
        let x = if dz == 0.0 {
            0.0
        } else {
            (z - z_i) / dz * self.map.length_mm
        };
        let mut force = [0.0; 3];
        for load in &self.map.loads {
            let magnitude = match load.kind {
                MemberLoadKind::Point { a, p } => {
                    if (dz > 0.0 && a >= x) || (dz < 0.0 && a < x) || (dz == 0.0 && z_i > z) {
                        p
                    } else {
                        0.0
                    }
                }
                MemberLoadKind::Distributed { a, b, w1, w2 } => {
                    let (lo, hi) = if dz > 0.0 {
                        (a.max(x).min(b), b)
                    } else if dz < 0.0 {
                        (a, b.min(x).max(a))
                    } else if z_i > z {
                        (a, b)
                    } else {
                        (a, a)
                    };
                    comp_resultant(&Comp::Dist { a, b, w1, w2 }, lo, hi)
                }
            };
            let norm = sepika_core::geom::vec3::norm(load.dir);
            for (d, value) in force.iter_mut().enumerate() {
                *value += magnitude * load.dir[d] / norm;
            }
        }
        if force.iter().any(|value| !value.is_finite()) {
            return Err("壁側柱の切断片荷重が非有限です".into());
        }
        Ok(force)
    }

    /// 同じ部材荷重と指定の両実材端Mz [N·mm] に釣り合うQy・Mzを返す。
    /// Mzはi/j順。支持境界は実材軸の全長区間。
    pub fn with_strong_end_moments(&self, [mi_nmm, mj_nmm]: [f64; 2]) -> Result<Self, String> {
        let length_mm = self.map.length_mm();
        let mut response = self.clone();
        response.node_force_local[1] = 0.0;
        response.node_force_local[5] = -mi_nmm;
        let qy_n = (mj_nmm - response.at_mm(length_mm)?[5]) / length_mm;
        if ![mi_nmm, mj_nmm, qy_n].into_iter().all(f64::is_finite) {
            return Err("両実材端の曲げと部材荷重に釣り合うせん断力を確認できません".into());
        }
        response.node_force_local[1] = qy_n;
        Ok(response)
    }

    /// 長期部材荷重から内法を基準とする単純梁応答と、内法両端の最大絶対せん断力 \[N\] を返す。
    /// 伝達を確認できない内法外の強軸せん断成分は理由付きの未算定。
    pub fn simple_strong_span(&self, [lo, hi]: [f64; 2]) -> Result<(Self, f64), StrongSpanIssue> {
        if !(0.0 <= lo && lo < hi && hi <= self.map.length_mm) {
            return Err(StrongSpanIssue::Unconfirmed(
                "QD1用Q0の支点位置が実材軸上の正の区間を構成しません".into(),
            ));
        }
        self.verify_load_projections()
            .map_err(StrongSpanIssue::Unconfirmed)?;
        let loads = strong_span_loads(&self.map.loads, self.frame(), [lo, hi])?;
        let map = FrameDeadLoadMap::new(&loads, self.frame(), hi - lo, 0.0, 0.0)
            .map_err(StrongSpanIssue::Unconfirmed)?;
        let mut simple = LoadedFrameSection::new(map, [0.0; 12]);
        for jump in &self.moment_jumps {
            if jump.delta_nmm[2] == 0.0 {
                continue;
            }
            if !(lo < jump.x_mm && jump.x_mm < hi) {
                return Err(StrongSpanIssue::ExteriorLoadTransfer);
            }
            simple.moment_jumps.push(MomentJump {
                x_mm: jump.x_mm - lo,
                delta_nmm: [0., 0., jump.delta_nmm[2]],
            });
        }
        let simple = simple
            .with_strong_end_moments([0.0; 2])
            .map_err(StrongSpanIssue::Unconfirmed)?;
        let i = simple.forces_at_mm(0.0, true)[1];
        let j = simple
            .at_mm(hi - lo)
            .map_err(StrongSpanIssue::Unconfirmed)?[1];
        if !i.is_finite() {
            return Err(StrongSpanIssue::Unconfirmed("QD1用Q0が非有限です".into()));
        }
        Ok((simple, i.abs().max(j.abs())))
    }

    /// i端からの全長比xi∈`[0,1]`における`[N,Qy,Qz,Mx,My,Mz]`。集中荷重位置では左極限を返す。
    pub fn at(&self, xi: f64) -> Result<[f64; 6], String> {
        if !xi.is_finite() || !(0.0..=1.0).contains(&xi) {
            return Err("部材断面位置は有限の全長比0以上1以下が必要です".into());
        }
        self.at_mm(xi * self.map.length_mm)
    }

    /// この応答を算定した材軸の全長 [mm]。
    #[doc(hidden)]
    pub fn length_mm(&self) -> f64 {
        self.map.length_mm()
    }

    /// 記録位置 ξ の切断側を、検定位置の幾何と同時点の荷重で確認する。
    /// 荷重点と評価断面の実距離が一致する記録は左極限。
    pub fn confirm_recorded_section_cut(
        &self,
        xi: f64,
        rigid_zone: &RigidZone,
    ) -> Result<(), &'static str> {
        confirm_frame_recorded_section_cut(
            self.frame(),
            self.map.length_mm,
            rigid_zone,
            xi,
            self.map.loads.iter().map(|load| (1.0, load)),
        )
    }

    /// 実材軸i端からの距離 \[mm\] に非零の集中荷重または伝達モーメントがあるか。近傍は含まない。
    pub fn has_point_load_at(&self, position_mm: f64) -> bool {
        self.moment_jumps
            .iter()
            .any(|j| j.x_mm == position_mm && j.delta_nmm != [0.; 3])
            || self.map.loads.iter().any(|load| {
                matches!(load.kind, MemberLoadKind::Point { a, p }
                if p != 0.0 && a == position_mm)
            })
    }

    /// 実材軸i端からの距離 `[mm]` を指定して `[N,Qy,Qz,Mx,My,Mz]` を返す。
    /// 範囲外、回収座標の長さの不一致、非零集中荷重と同じ位置はエラー。
    pub fn at_continuous_section_mm(
        &self,
        position_mm: f64,
        length_mm: f64,
    ) -> Result<[f64; 6], String> {
        self.check_axis_length(length_mm)?;
        if !position_mm.is_finite() || !(0.0..=self.map.length_mm).contains(&position_mm) {
            return Err("実柱面が部材荷重応答の全長区間外です".into());
        }
        if self.has_point_load_at(position_mm) {
            return Err(
                "実柱面に非零の集中部材荷重が作用し、断面力の切断側を一意に決められません".into(),
            );
        }
        self.at_mm(position_mm)
    }

    /// 大梁の実柱面の指定した側の断面力 `[N,Qy,Qz,Mx,My,Mz]` [N, N·mm]。
    /// 検定位置と材軸長は \[mm\]。`right` が真ならj端側。
    pub fn at_girder_check_end_mm(
        &self,
        position_mm: f64,
        length_mm: f64,
        right: bool,
    ) -> Result<[f64; 6], String> {
        let mut result = [0.0; 6];
        for (output, value) in
            result
                .iter_mut()
                .zip(self.at_section_face_mm(position_mm, length_mm, right)?)
        {
            *output = value?;
        }
        Ok(result)
    }

    /// 指定端（i=0、j=1）の強軸と弱軸で可撓端位置が異なるか。
    pub fn has_distinct_bending_faces(&self, end: usize) -> bool {
        self.map.arms_mm[0][end] != self.map.arms_mm[1][end]
    }

    /// 指定端（i=0、j=1）の強軸（真）または弱軸の可撓端から部材内側の
    /// 同一断面の [N（引張正、N）, My, Mz（N·mm）] を返す。
    pub fn bending_face_nm(&self, end: usize, axis_z: bool) -> Result<[f64; 3], String> {
        let arm_mm = self.map.arms_mm[usize::from(!axis_z)][end];
        let length_mm = self.map.length_mm;
        let x_mm = if end == 0 { arm_mm } else { length_mm - arm_mm };
        let [n, _, _, _, my, mz] = self.at_section_face_mm(x_mm, length_mm, end == 0)?;
        Ok([n?, my?, mz?])
    }

    /// 実材軸i端からの距離・全長 \[mm\] を指定して `[N,Qy,Qz,Mx,My,Mz]` を返す。
    /// `right` が真ならj端側。材軸長が不一致または位置が範囲外なら全体が失敗。
    pub fn at_section_face_mm(
        &self,
        position_mm: f64,
        length_mm: f64,
        right: bool,
    ) -> Result<[Result<f64, String>; 6], String> {
        self.check_axis_length(length_mm)?;
        if !position_mm.is_finite() || !(0.0..=self.map.length_mm).contains(&position_mm) {
            return Err("実材端面が部材荷重応答の範囲外です".into());
        }
        Ok(self.forces_at_mm(position_mm, right).map(|value| {
            if !value.is_finite() {
                Err("荷重込み断面力が非有限です".into())
            } else {
                Ok(value)
            }
        }))
    }

    fn check_axis_length(&self, length_mm: f64) -> Result<(), String> {
        let tol_mm = 32.0 * f64::EPSILON * self.map.length_mm.max(1.0);
        if !length_mm.is_finite() || (length_mm - self.map.length_mm).abs() > tol_mm {
            return Err("実材軸長が部材荷重応答の全長と一致しません".into());
        }
        Ok(())
    }

    fn at_mm(&self, x: f64) -> Result<[f64; 6], String> {
        let result = self.forces_at_mm(x, false);
        if result.iter().any(|v| !v.is_finite()) {
            return Err("荷重込み断面力が非有限です".into());
        }
        Ok(result)
    }

    fn forces_at_mm(&self, x: f64, right: bool) -> [f64; 6] {
        let mut force = [0.0; 3];
        let mut moment = [0.0; 3];
        let mut couples = [0.; 3];
        for load in &self.map.loads {
            if load.wall_arm_mm != [0.; 3] {
                for (sum, comp) in couples.iter_mut().zip(wall_couples(load, &self.map.frame)) {
                    if let Some(c) = comp {
                        *sum += comp_resultant(&c, 0., x);
                    }
                }
            }
            for (axis, comp) in resolve(load, &self.map.frame).into_iter().enumerate() {
                match comp {
                    Some(Comp::Point { a, p }) if a < x || right && a == x => {
                        force[axis] += p;
                        moment[axis] += p * (x - a);
                    }
                    Some(comp @ Comp::Dist { a, .. }) if a < x => {
                        force[axis] += comp_resultant(&comp, 0.0, x);
                        moment[axis] += comp_moment(&comp, 0.0, x, x);
                    }
                    _ => {}
                }
            }
        }
        let g = &self.node_force_local;
        let mut result = [
            -g[0] - force[0],
            g[1] + force[1],
            g[2] + force[2],
            -g[3] - couples[0],
            -g[4] - g[2] * x - moment[2] - couples[1],
            -g[5] + g[1] * x + moment[1] - couples[2],
        ];
        for jump in &self.moment_jumps {
            if jump.x_mm < x || (right && jump.x_mm == x) {
                for (m, delta) in result[3..].iter_mut().zip(jump.delta_nmm) {
                    *m += delta;
                }
            }
        }
        result
    }

    /// 指定された全長比の順で荷重込み断面力を返す。
    pub fn recover(&self, positions: &[f64]) -> Result<crate::frame::beam::MemberForces, String> {
        let at = positions
            .iter()
            .map(|&xi| self.at(xi).map(|force| (xi, force)))
            .collect::<Result<_, _>>()?;
        Ok(crate::frame::beam::MemberForces { at })
    }
}

fn strong_span_loads(
    loads: &[MemberLoad],
    frame: &LocalFrame,
    [lo, hi]: [f64; 2],
) -> Result<Vec<MemberLoad>, StrongSpanIssue> {
    use num_rational::BigRational;
    use num_traits::Zero;

    let rational = |value| {
        BigRational::from_float(value)
            .ok_or_else(|| StrongSpanIssue::Unconfirmed("内法外の部材荷重が非有限です".into()))
    };
    let mut translated = Vec::new();
    let mut exterior_points = std::collections::HashMap::<u64, BigRational>::new();
    let mut exterior_distributions = Vec::new();
    let mut edges = vec![lo, hi];
    for load in loads {
        let [_, Some(strong), _] = resolve(load, frame) else {
            continue;
        };
        let kind = match (&load.kind, strong) {
            (&MemberLoadKind::Point { a, p }, Comp::Point { p: projected, .. }) if p != 0.0 => {
                if a < lo || a > hi {
                    let key = if a == 0.0 { 0 } else { a.to_bits() };
                    *exterior_points.entry(key).or_default() += rational(projected)?;
                    continue;
                }
                MemberLoadKind::Point { a: a - lo, p }
            }
            (
                &MemberLoadKind::Distributed { a, b, w1, w2 },
                Comp::Dist {
                    w1: projected_start,
                    w2: projected_end,
                    ..
                },
            ) if w1 != 0.0 || w2 != 0.0 => {
                if a < lo || b > hi {
                    exterior_distributions.push((
                        a,
                        b,
                        rational(projected_start)?,
                        rational(projected_end)?,
                    ));
                    edges.extend([a, b]);
                }
                let start = a.max(lo);
                let end = b.min(hi);
                if start >= end {
                    continue;
                }
                MemberLoadKind::Distributed {
                    a: start - lo,
                    b: end - lo,
                    w1: distributed_intensity(a, b, w1, w2, start),
                    w2: distributed_intensity(a, b, w1, w2, end),
                }
            }
            _ => continue,
        };
        let mut local_load = load.clone();
        local_load.kind = kind;
        translated.push(local_load);
    }
    if exterior_points.values().any(|p| !p.is_zero()) {
        return Err(StrongSpanIssue::ExteriorLoadTransfer);
    }
    edges.sort_by(f64::total_cmp);
    edges.dedup();
    for pair in edges
        .windows(2)
        .filter(|pair| pair[1] <= lo || pair[0] >= hi)
    {
        let [start_mm, end_mm] = [pair[0], pair[1]];
        let [start, end] = [rational(start_mm)?, rational(end_mm)?];
        let mut ends = [BigRational::zero(), BigRational::zero()];
        // 区間の正味荷重が丸めでゼロに見える場合に伝達確認を省かない。
        for (a, b, w1, w2) in exterior_distributions
            .iter()
            .filter(|(a, b, _, _)| *a <= start_mm && end_mm <= *b)
        {
            let (a, b) = (rational(*a)?, rational(*b)?);
            let slope = (w2 - w1) / (&b - &a);
            ends[0] += w1 + &slope * (&start - &a);
            ends[1] += w1 + &slope * (&end - &a);
        }
        if ends.iter().any(|value| !value.is_zero()) {
            return Err(StrongSpanIssue::ExteriorLoadTransfer);
        }
    }
    Ok(translated)
}

fn add_wall_couples(
    q: &mut [f64; 12],
    rigid: &mut [f64; 12],
    load: &MemberLoad,
    frame: &LocalFrame,
    length_mm: f64,
    arms_mm: [[f64; 2]; 2],
    phi: [f64; 2],
) {
    for (axis, c) in wall_couples(load, frame).into_iter().enumerate() {
        let Some(c) = c else { continue };
        if axis == 0 {
            let mut ends = [0.; 12];
            add_axial_consistent(&mut ends, &c, length_mm);
            q[3] += ends[0];
            q[9] += ends[6];
            continue;
        }
        let (plane, dofs, sign) = if axis == 2 {
            (0, [1, 5, 7, 11], 1.)
        } else {
            (1, [2, 4, 8, 10], -1.)
        };
        let [i, j] = arms_mm[plane];
        let end = length_mm - j;
        let flex_mm = end - i;
        let Comp::Dist { a, b, w1, w2 } = c else {
            continue;
        };
        rigid[3 + axis] += comp_resultant(&c, 0., i);
        rigid[9 + axis] += comp_resultant(&c, end, length_mm);
        if let Some([a, b, w1, w2]) = clip_distributed(a, b, w1, w2, i, end) {
            for (k, dof) in dofs.into_iter().enumerate() {
                let factor = if k % 2 == 0 { sign } else { 1. };
                q[dof] += factor
                    * gauss_dist(a, b, w1, w2, |x| {
                        super::prismatic::timoshenko_shape_functions(
                            (x - i) / flex_mm,
                            flex_mm,
                            phi[plane],
                        )
                        .1[k]
                    });
            }
        }
    }
}

fn add_flex_load(q: &mut [f64; 12], axis: usize, comp: &Comp, length: f64, phi: [f64; 2]) {
    if axis == 0 {
        add_axial_consistent(q, comp, length);
    } else {
        add_bending_consistent(q, comp, length, axis, phi[axis - 1]);
    }
}

fn add_rigid_load(q: &mut [f64; 12], axis: usize, comp: Comp, base: usize, origin: f64) {
    let (force, moment) = match comp {
        Comp::Point { a, p } => (p, (a - origin) * p),
        Comp::Dist { a, b, .. } => (
            comp_resultant(&comp, a, b),
            -comp_moment(&comp, a, b, origin),
        ),
    };
    q[base + axis] += force;
    match axis {
        1 => q[base + 5] += moment,
        2 => q[base + 4] -= moment,
        _ => {}
    }
}

/// スパン荷重を材端へ配る方式。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SpanLoadTransfer {
    #[default]
    Consistent,
    StaticallyEquivalent,
}

/// 部材の全スパン荷重に対する等価節点力ベクトル（local 12）。
pub fn consistent_load_local(
    loads: &[MemberLoad],
    frame: &LocalFrame,
    length: f64,
    transfer: SpanLoadTransfer,
) -> [f64; 12] {
    let l = length.max(1e-9);
    let mut q = [0.0; 12];
    for load in loads {
        if load.wall_arm_mm != [0.; 3] {
            add_wall_couples(&mut q, &mut [0.; 12], load, frame, l, [[0.; 2]; 2], [0.; 2]);
        }
        let comps = resolve(load, frame);
        for (axis, comp) in comps.iter().enumerate() {
            let Some(comp) = comp else { continue };
            match (axis, transfer) {
                (0, _) => add_axial_consistent(&mut q, comp, l),
                (_, SpanLoadTransfer::Consistent) => {
                    add_bending_consistent(&mut q, comp, l, axis, 0.0)
                }
                (_, SpanLoadTransfer::StaticallyEquivalent) => {
                    add_bending_static(&mut q, comp, l, axis)
                }
            }
        }
    }
    q
}

/// q[0]=N_i, q[6]=N_j。
fn add_axial_consistent(q: &mut [f64; 12], comp: &Comp, l: f64) {
    match *comp {
        Comp::Point { a, p } => {
            let xi = (a / l).clamp(0.0, 1.0);
            q[0] += p * (1.0 - xi);
            q[6] += p * xi;
        }
        Comp::Dist { a, b, w1, w2 } => {
            q[0] += gauss_dist(a, b, w1, w2, |s| 1.0 - s / l);
            q[6] += gauss_dist(a, b, w1, w2, |s| s / l);
        }
    }
}

/// 曲げ面（plane=1: y面 → Vy,Mz / plane=2: z面 → Vz,My）。
fn add_bending_consistent(q: &mut [f64; 12], comp: &Comp, l: f64, plane: usize, phi: f64) {
    let (dofs, msign) = if plane == 1 {
        ([1, 5, 7, 11], 1.0)
    } else {
        ([2, 4, 8, 10], -1.0)
    };
    let shape = |xi| super::prismatic::timoshenko_shape_functions(xi, l, phi).0;
    let forces = match *comp {
        Comp::Point { a, p } => shape((a / l).clamp(0.0, 1.0)).map(|n| p * n),
        Comp::Dist { a, b, w1, w2 } => {
            std::array::from_fn(|i| gauss_dist(a, b, w1, w2, |x| shape(x / l)[i]))
        }
    };
    for (i, (dof, force)) in dofs.into_iter().zip(forces).enumerate() {
        q[dof] += if i % 2 == 0 { force } else { msign * force };
    }
}

/// 曲げ面成分を材端モーメント無しで両端へ配る。
fn add_bending_static(q: &mut [f64; 12], comp: &Comp, l: f64, plane: usize) {
    let (iv, jv) = if plane == 1 { (1usize, 7usize) } else { (2, 8) };
    let (r_i, r_j) = match *comp {
        Comp::Point { a, p } => {
            let xi = (a / l).clamp(0.0, 1.0);
            (p * (1.0 - xi), p * xi)
        }
        Comp::Dist { a, b, .. } => {
            if b <= a {
                return;
            }
            (
                comp_moment(comp, a, b, l) / l,
                -comp_moment(comp, a, b, 0.0) / l,
            )
        }
    };
    q[iv] += r_i;
    q[jv] += r_j;
}

fn comp_resultant(comp: &Comp, lo: f64, hi: f64) -> f64 {
    if hi <= lo {
        return 0.0;
    }
    match *comp {
        Comp::Point { a, p } => {
            if a >= lo && a < hi {
                p
            } else {
                0.0
            }
        }
        Comp::Dist { a, b, w1, w2 } => {
            let Some([l, h, wl, wh]) = clip_distributed(a, b, w1, w2, lo, hi) else {
                return 0.0;
            };
            distributed_resultant(h - l, wl, wh)
        }
    }
}

/// 分布荷重と区間の共通部分の両端位置 \[mm\] と強度 [N/mm]。幅がなければ None。
pub fn clip_distributed(a: f64, b: f64, w1: f64, w2: f64, lo: f64, hi: f64) -> Option<[f64; 4]> {
    let start = lo.max(a);
    let end = hi.min(b);
    (start < end).then(|| {
        [
            start,
            end,
            distributed_intensity(a, b, w1, w2, start),
            distributed_intensity(a, b, w1, w2, end),
        ]
    })
}

fn distributed_resultant(width_mm: f64, wl: f64, wh: f64) -> f64 {
    width_mm * (wl * 0.5 + wh * 0.5)
}

fn distributed_intensity(a: f64, b: f64, w1: f64, w2: f64, x: f64) -> f64 {
    w1 * ((b - x) / (b - a)) + w2 * ((x - a) / (b - a))
}

fn comp_moment(comp: &Comp, lo: f64, hi: f64, xref: f64) -> f64 {
    if hi <= lo {
        return 0.0;
    }
    match *comp {
        Comp::Point { a, p } => {
            if a >= lo && a < hi {
                p * (xref - a)
            } else {
                0.0
            }
        }
        Comp::Dist { a, b, w1, w2 } => {
            let Some([l, h, wl, wh]) = clip_distributed(a, b, w1, w2, lo, hi) else {
                return 0.0;
            };
            let width = h - l;
            let resultant = distributed_resultant(width, wl, wh);
            if (xref - l).abs() <= (xref - h).abs() {
                (xref - l) * resultant - width * (width * (wl / 6.0 + wh / 3.0))
            } else {
                (xref - h) * resultant + width * (width * (wl / 3.0 + wh / 6.0))
            }
        }
    }
}

/// 断面 xi（i 端からの正規化位置 0..1）における固定端内力を
/// local 内力 [N, Qy, Qz, Mx, My, Mz] で返す。
///
/// `transfer` が [`SpanLoadTransfer::StaticallyEquivalent`] の場合、
/// 曲げ・せん断・ねじりの固定端内力は零を返し、軸力成分のみを返す。
pub fn fixed_internal_local(
    loads: &[MemberLoad],
    frame: &LocalFrame,
    length: f64,
    xi: f64,
    transfer: SpanLoadTransfer,
) -> [f64; 6] {
    let l = length.max(1e-9);
    let x = xi * l;
    let xr = (1.0 - xi) * l;
    let q = consistent_load_local(loads, frame, l, transfer);
    let ff = q.map(|v| -v);

    let mut comps_x: Vec<Comp> = Vec::new();
    let mut comps_y: Vec<Comp> = Vec::new();
    let mut comps_z: Vec<Comp> = Vec::new();
    for load in loads {
        let r = resolve(load, frame);
        if let Some(c) = r[0] {
            comps_x.push(c);
        }
        if let Some(c) = r[1] {
            comps_y.push(c);
        }
        if let Some(c) = r[2] {
            comps_z.push(c);
        }
    }
    let res_i = |comps: &[Comp]| comps.iter().map(|c| comp_resultant(c, 0.0, x)).sum::<f64>();
    let mom_i = |comps: &[Comp]| comps.iter().map(|c| comp_moment(c, 0.0, x, x)).sum::<f64>();
    let mom_jx = |comps: &[Comp]| comps.iter().map(|c| comp_moment(c, x, l, x)).sum::<f64>();

    let sy_i = res_i(&comps_y);
    let sz_i = res_i(&comps_z);

    let mut f = [0.0; 6];
    f[0] = -ff[0] - res_i(&comps_x);
    if transfer == SpanLoadTransfer::StaticallyEquivalent {
        return f;
    }
    f[1] = ff[1] + sy_i;
    f[2] = ff[2] + sz_i;

    if xi < 0.5 {
        f[3] = -ff[3];
        f[5] = -ff[5] + ff[1] * x + mom_i(&comps_y);
        f[4] = -ff[4] - ff[2] * x - mom_i(&comps_z);
    } else {
        f[3] = ff[9];
        f[5] = ff[11] + ff[7] * xr - mom_jx(&comps_y);
        f[4] = ff[10] - ff[8] * xr + mom_jx(&comps_z);
    }
    f
}

/// モデルの剛域設定・局所軸・材端解放に従う、節点変位ゼロの梁CMQ応答 [N, N·mm]。
/// 荷重・材端幾何が不正、または線材の荷重応答を取得できない場合はエラー。
pub fn cmq_with_rigid_zone(
    model: &sepika_core::model::Model,
    data: &sepika_core::model::ElementData,
    loads: &[MemberLoad],
) -> Result<crate::behavior::LoadedFrameResponse, String> {
    if data.nodes.len() != 2 || !matches!(data.kind, sepika_core::model::ElementKind::Beam) {
        return Err("CMQは2節点梁要素に限ります".into());
    }
    if let Some(reason) = crate::factory::wall_side_column_input_issue(data, model, None) {
        return Err(reason);
    }
    crate::frame::beam::BeamElement::try_new(data, model)?;
    if sepika_core::panel_zone::is_horizontal_or_vertical_member(model, data)
        && sepika_core::panel_zone::member_orientation(model, data).is_some()
    {
        for &node in &data.nodes {
            if model.elements.iter().any(|element| {
                element.kind == sepika_core::model::ElementKind::PanelZone
                    && element.nodes.first() == Some(&node)
            }) {
                sepika_core::panel_zone::resolve_explicit_panel_analysis_joint(
                    model,
                    node,
                    &model.elements,
                )
                .map_err(|reason| reason.to_string())?;
            }
        }
    }
    let behavior = crate::factory::build_behavior(data, model);
    behavior
        .frame_load_response(&vec![0.0; behavior.n_dof()], loads)?
        .ok_or_else(|| "対象要素は梁の荷重応答を持ちません".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::ElemId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    fn canonical_frame() -> LocalFrame {
        LocalFrame {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }

    #[test]
    fn recorded_cut_uses_known_face_instead_of_nearby_point_load() {
        let length_mm = 8_000.0;
        let face_i_mm = 2_001.0_f64;
        let joint_mm = face_i_mm.next_down();
        let xi = face_i_mm / length_mm;
        assert_eq!(joint_mm / length_mm, xi);
        assert_eq!(xi * length_mm, face_i_mm);
        let rigid_zone = RigidZone {
            face_i: Some(face_i_mm),
            ..Default::default()
        };
        let check = |a, rigid_zone| {
            let load = MemberLoad::manual(
                ElemId(0),
                [1.0, 0.0, 0.0],
                MemberLoadKind::Point { a, p: 50_000.0 },
            );
            confirm_frame_recorded_section_cut(
                &canonical_frame(),
                length_mm,
                rigid_zone,
                xi,
                std::iter::once((1.0, &load)),
            )
        };
        for a in [joint_mm.next_down(), joint_mm, face_i_mm] {
            assert!(check(a, &rigid_zone).is_ok());
        }
        assert!(matches!(check(face_i_mm, &RigidZone::default()),
            Err(reason) if reason.contains("切断側を確定できません")));
    }

    fn map_load(kind: MemberLoadKind, direction: [f64; 3]) -> FrameDeadLoadMap {
        FrameDeadLoadMap::new(
            &[MemberLoad::manual(ElemId(0), direction, kind)],
            &canonical_frame(),
            1000.0,
            200.0,
            100.0,
        )
        .unwrap()
    }

    #[test]
    fn 偏心自重は等価節点トルクと任意位置のねじりの両方に効く() {
        let mut load = MemberLoad::auto(
            ElemId(0),
            [0., 0., -1.],
            MemberLoadKind::Distributed {
                a: 0.,
                b: 1000.,
                w1: 2.,
                w2: 2.,
            },
        );
        load.wall_arm_mm = [0., 100., 0.];
        let map = FrameDeadLoadMap::new(&[load], &canonical_frame(), 1000., 0., 0.).unwrap();
        let q = *map.flex_load();
        for k in [3, 9] {
            assert!((q[k] + 100000.).abs() < 1e-7);
        }
        let section = LoadedFrameSection::new(map, q.map(|v| -v));
        for (x, t) in [
            (0., -100000.),
            (250., -50000.),
            (500., 0.),
            (1000., 100000.),
        ] {
            assert!((section.at_mm(x).unwrap()[3] - t).abs() < 1e-6);
        }
    }

    #[test]
    fn 柱の偏心自重の分布曲げは剛域と可撓部を合わせて全区間でつり合う() {
        let mut load = MemberLoad::auto(
            ElemId(0),
            [-1., 0., 0.],
            MemberLoadKind::Distributed {
                a: 0.,
                b: 1000.,
                w1: 2.,
                w2: 2.,
            },
        );
        load.wall_arm_mm = [0., 100., 0.];
        let map = FrameDeadLoadMap::new(&[load], &canonical_frame(), 1000., 200., 100.).unwrap();
        let q = map.flex_load();
        let r = map.rigid_node_load();
        assert!((r[5] - 40000.).abs() < 1e-6);
        assert!((r[11] - 20000.).abs() < 1e-6);
        assert!((q[1] + q[7]).abs() < 1e-6);
        assert!((q[5] + q[11] + 700. * q[7] - 140000.).abs() < 1e-6);
        let section = LoadedFrameSection::new(map, [0.; 12]);
        assert!((section.at_mm(350.).unwrap()[5] + 70000.).abs() < 1e-6);
    }

    #[test]
    fn section_queries_accept_only_roundoff_in_axis_length() {
        let map = map_load(MemberLoadKind::Point { a: 500., p: 100. }, [0., 1., 0.]);
        let section = LoadedFrameSection::new(map, [0.; 12]);
        for (length, ok) in [
            (1000.0_f64.next_up(), true),
            (999.99, false),
            (f64::NAN, false),
        ] {
            assert_eq!(section.at_continuous_section_mm(400., length).is_ok(), ok);
            assert_eq!(
                section.at_girder_check_end_mm(400., length, true).is_ok(),
                ok
            );
            assert_eq!(section.at_section_face_mm(400., length, false).is_ok(), ok);
        }
        assert!(section
            .at_continuous_section_mm(500., 1000.0_f64.next_up())
            .is_err());
    }

    #[test]
    fn flex_face_counts_only_the_point_load_at_its_coordinate() {
        for (a, expected_n) in [
            (200.0_f64.next_down(), 0.0),
            (200.0, 50_000.0),
            (200.0_f64.next_up(), 0.0),
        ] {
            let map = map_load(MemberLoadKind::Point { a, p: 50_000.0 }, [0.0, 1.0, 0.0]);
            let section = LoadedFrameSection::new(map, [0.0; 12]);
            assert_eq!(
                section.flex_face_point_loads(),
                [Ok([0.0, expected_n, 0.0]), Ok([0.0; 3])]
            );
        }
    }

    fn assert_components(actual: &[f64; 12], entries: &[(usize, f64)]) {
        let mut expected = [0.0; 12];
        for &(index, value) in entries {
            expected[index] = value;
        }
        for (i, (&actual, &expected)) in actual.iter().zip(&expected).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-8 * expected.abs().max(1.0),
                "component {i}: {actual} != {expected}"
            );
        }
    }

    fn mapped_node_load(map: &FrameDeadLoadMap) -> [f64; 12] {
        let (li, lj) = map.rigid_lengths_mm();
        let mut node = crate::frame::rigid_arm::to_node_force(map.flex_load(), li, lj);
        for (value, rigid) in node.iter_mut().zip(map.rigid_node_load()) {
            *value += rigid;
        }
        node
    }

    #[test]
    fn dead_load_rigid_point_has_no_flex_load_and_preserves_force_arm() {
        let map = map_load(
            MemberLoadKind::Point {
                a: 100.0,
                p: 1000.0,
            },
            [0.0, 1.0, 0.0],
        );
        assert_components(map.flex_load(), &[]);
        assert_components(map.rigid_node_load(), &[(1, 1000.0), (5, 100000.0)]);
        let d = crate::frame::rigid_arm::to_flex_force(map.rigid_node_load(), 200.0, 100.0);
        assert_components(&d, &[(1, 1000.0), (5, -100000.0)]);
        assert_eq!(
            crate::frame::rigid_arm::to_node_force(&d, 200.0, 100.0),
            *map.rigid_node_load()
        );
    }

    #[test]
    fn dead_load_flex_midpoint_uses_flex_length_hermite() {
        let map = map_load(
            MemberLoadKind::Point {
                a: 550.0,
                p: 1000.0,
            },
            [0.0, 1.0, 0.0],
        );
        assert_components(
            map.flex_load(),
            &[(1, 500.0), (5, 87500.0), (7, 500.0), (11, -87500.0)],
        );
        assert_components(map.rigid_node_load(), &[]);
        let node = mapped_node_load(&map);
        assert!((node[1] + node[7] - 1000.0).abs() < 1e-9);
        assert!((node[5] + node[11] + 1000.0 * node[7] - 550000.0).abs() < 1e-8);
    }

    #[test]
    fn dead_load_points_at_nodes_and_faces_belong_to_exactly_one_region() {
        for (a, flex, rigid) in [
            (0.0, vec![], vec![(1, 1000.0)]),
            (200.0, vec![(1, 1000.0)], vec![]),
            (900.0, vec![(7, 1000.0)], vec![]),
            (1000.0, vec![], vec![(7, 1000.0)]),
        ] {
            let map = map_load(MemberLoadKind::Point { a, p: 1000.0 }, [0.0, 1.0, 0.0]);
            assert_components(map.flex_load(), &flex);
            assert_components(map.rigid_node_load(), &rigid);
            let node = mapped_node_load(&map);
            assert!((node[1] + node[7] - 1000.0).abs() < 1e-9);
            assert!((node[5] + node[11] + 1000.0 * node[7] - a * 1000.0).abs() < 1e-8);
        }
        for a in [200.0 - 1e-10, 900.0 + 1e-10] {
            let map = map_load(MemberLoadKind::Point { a, p: 1000.0 }, [0.0, 1.0, 0.0]);
            assert_components(map.flex_load(), &[]);
            assert!((map.rigid_node_load()[1] + map.rigid_node_load()[7] - 1000.0).abs() < 1e-9);
        }
    }

    #[test]
    fn dead_load_full_udl_preserves_rigid_flex_resultants_moments_and_virtual_work() {
        let map = map_load(
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 2.0,
                w2: 2.0,
            },
            [0.0, 1.0, 0.0],
        );
        assert_components(
            map.flex_load(),
            &[
                (1, 700.0),
                (5, 245000.0 / 3.0),
                (7, 700.0),
                (11, -245000.0 / 3.0),
            ],
        );
        assert_components(
            map.rigid_node_load(),
            &[(1, 400.0), (5, 40000.0), (7, 200.0), (11, -10000.0)],
        );
        assert_components(
            &crate::frame::rigid_arm::to_flex_force(map.rigid_node_load(), 200.0, 100.0),
            &[(1, 400.0), (5, -40000.0), (7, 200.0), (11, 10000.0)],
        );
        let node = mapped_node_load(&map);
        assert!((node[1] + node[7] - 2000.0).abs() < 1e-9);
        assert!((node[5] + node[11] + 1000.0 * node[7] - 1000000.0).abs() < 1e-8);
        let mut u_node = [0.0; 12];
        u_node[1] = 3.0 / 7.0;
        u_node[5] = 1.0 / 350.0;
        u_node[7] = 90.0 / 7.0;
        u_node[11] = 1.0 / 35.0;
        let u_flex = crate::frame::rigid_arm::to_flex_disp(&u_node, 200.0, 100.0);
        let work: f64 = map
            .flex_load()
            .iter()
            .zip(u_flex)
            .map(|(q, u)| q * u)
            .sum::<f64>()
            + map
                .rigid_node_load()
                .iter()
                .zip(u_node)
                .map(|(q, u)| q * u)
                .sum::<f64>();
        // 可撓の仮想変位1+2t+3t²+4t³と両剛域の線形変位を実荷重に対して積分。
        assert!((work - 57200.0 / 7.0).abs() < 1e-9);
    }

    #[test]
    fn dead_load_partial_trapezoid_reevaluates_strength_at_cut_face() {
        let map = map_load(
            MemberLoadKind::Distributed {
                a: 100.0,
                b: 500.0,
                w1: 1.0,
                w2: 5.0,
            },
            [0.0, 1.0, 0.0],
        );
        assert_components(map.rigid_node_load(), &[(1, 150.0), (5, 70000.0 / 3.0)]);
        assert_components(
            map.flex_load(),
            &[
                (1, 297645.0 / 343.0),
                (5, 4356000.0 / 49.0),
                (7, 62505.0 / 343.0),
                (11, -1786500.0 / 49.0),
            ],
        );
        let node = mapped_node_load(&map);
        assert!((node[1] + node[7] - 1200.0).abs() < 1e-9);
        assert!((node[5] + node[11] + 1000.0 * node[7] - 1240000.0 / 3.0).abs() < 1e-8);
    }

    #[test]
    fn dead_load_axial_udl_splits_both_rigid_ends_without_moments() {
        for sign in [-1.0, 1.0] {
            let map = map_load(
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 1000.0,
                    w1: 2.0 * sign,
                    w2: 2.0 * sign,
                },
                [1.0, 0.0, 0.0],
            );
            assert_components(map.flex_load(), &[(0, 700.0 * sign), (6, 700.0 * sign)]);
            assert_components(
                map.rigid_node_load(),
                &[(0, 400.0 * sign), (6, 200.0 * sign)],
            );
            let unrestrained =
                FrameDeadLoadMap::new(map.loads(), map.frame(), 1000.0, 0.0, 0.0).unwrap();
            assert_components(
                unrestrained.flex_load(),
                &[(0, 1000.0 * sign), (6, 1000.0 * sign)],
            );
        }
    }

    #[test]
    fn dead_load_rotation_reversal_and_sign_preserve_physical_nodal_load() {
        let kinds = [
            MemberLoadKind::Point {
                a: 100.0,
                p: 1000.0,
            },
            MemberLoadKind::Point {
                a: 550.0,
                p: 1000.0,
            },
            MemberLoadKind::Distributed {
                a: 100.0,
                b: 500.0,
                w1: 1.0,
                w2: 5.0,
            },
        ];
        let rotated = LocalFrame {
            rot: [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        };
        let reversed = LocalFrame {
            rot: [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]],
        };
        for kind in kinds {
            let original = map_load(kind.clone(), [0.0, 1.0, 0.0]);
            let negative = map_load(kind.clone(), [0.0, -1.0, 0.0]);
            let z_plane = map_load(kind.clone(), [0.0, 0.0, 1.0]);
            let rot = FrameDeadLoadMap::new(
                &[MemberLoad::manual(
                    ElemId(0),
                    [-1.0, 0.0, 0.0],
                    kind.clone(),
                )],
                &rotated,
                1000.0,
                200.0,
                100.0,
            )
            .unwrap();
            let reversed_kind = match kind {
                MemberLoadKind::Point { a, p } => MemberLoadKind::Point { a: 1000.0 - a, p },
                MemberLoadKind::Distributed { a, b, w1, w2 } => MemberLoadKind::Distributed {
                    a: 1000.0 - b,
                    b: 1000.0 - a,
                    w1: w2,
                    w2: w1,
                },
            };
            let rev = FrameDeadLoadMap::new(
                &[MemberLoad::manual(
                    ElemId(0),
                    [0.0, 1.0, 0.0],
                    reversed_kind,
                )],
                &reversed,
                1000.0,
                100.0,
                200.0,
            )
            .unwrap();
            for (actual, expected) in [
                (negative.flex_load(), original.flex_load()),
                (negative.rigid_node_load(), original.rigid_node_load()),
            ] {
                for (a, e) in actual.iter().zip(expected) {
                    assert!((a + e).abs() < 1e-8);
                }
            }
            assert_components(
                rot.flex_load(),
                &original
                    .flex_load()
                    .iter()
                    .copied()
                    .enumerate()
                    .collect::<Vec<_>>(),
            );
            assert_components(
                rot.rigid_node_load(),
                &original
                    .rigid_node_load()
                    .iter()
                    .copied()
                    .enumerate()
                    .collect::<Vec<_>>(),
            );
            let node = mapped_node_load(&original);
            let global_rot = rotated.rotate_to_global(&mapped_node_load(&rot));
            let global_rev = reversed.rotate_to_global(&mapped_node_load(&rev));
            let node_z = mapped_node_load(&z_plane);
            for base in [0, 6] {
                assert!((global_rot[base] + node[base + 1]).abs() < 1e-8);
                assert!((global_rot[base + 5] - node[base + 5]).abs() < 1e-8);
                for axis in 0..6 {
                    assert!((global_rev[base + axis] - node[6 - base + axis]).abs() < 1e-8);
                }
                assert!((node_z[base + 2] - node[base + 1]).abs() < 1e-8);
                assert!((node_z[base + 4] + node[base + 5]).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn dead_load_map_retains_original_input_and_rejects_invalid_geometry_or_loads() {
        let frame = canonical_frame();
        let loads = [MemberLoad::manual(
            ElemId(0),
            [0.0, 1.0, 0.0],
            MemberLoadKind::Point {
                a: 200.0,
                p: 1000.0,
            },
        )];
        let map = FrameDeadLoadMap::new(&loads, &frame, 1000.0, 200.0, 100.0).unwrap();
        assert_eq!(map.loads(), &loads);
        assert_eq!(map.frame().rot, frame.rot);
        assert_eq!(map.length_mm(), 1000.0);
        assert_eq!(map.rigid_lengths_mm(), (200.0, 100.0));
        for (length, li, lj) in [
            (0.0, 0.0, 0.0),
            (1000.0, -1.0, 0.0),
            (1000.0, 600.0, 400.0),
            (f64::NAN, 0.0, 0.0),
        ] {
            assert!(FrameDeadLoadMap::new(&loads, &frame, length, li, lj).is_err());
        }
        for kind in [
            MemberLoadKind::Point { a: -1.0, p: 1.0 },
            MemberLoadKind::Point { a: 1001.0, p: 1.0 },
            MemberLoadKind::Point {
                a: 100.0,
                p: f64::INFINITY,
            },
            MemberLoadKind::Distributed {
                a: 100.0,
                b: 100.0,
                w1: 1.0,
                w2: 1.0,
            },
        ] {
            let load = MemberLoad::manual(ElemId(0), [0.0, 1.0, 0.0], kind);
            assert!(FrameDeadLoadMap::new(&[load], &frame, 1000.0, 200.0, 100.0).is_err());
        }
        let invalid_direction = MemberLoad::manual(ElemId(0), [0.0; 3], loads[0].kind.clone());
        assert!(FrameDeadLoadMap::new(&[invalid_direction], &frame, 1000.0, 200.0, 100.0).is_err());
        let empty = FrameDeadLoadMap::new(&[], &frame, 1000.0, 200.0, 100.0).unwrap();
        assert_components(empty.flex_load(), &[]);
        assert_components(empty.rigid_node_load(), &[]);
    }

    #[test]
    fn dead_load_short_distributed_interval_is_not_dropped() {
        let map = FrameDeadLoadMap::new(
            &[MemberLoad::manual(
                ElemId(0),
                [1.0, 0.0, 0.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 1e-13,
                    w1: 1e16,
                    w2: 1e16,
                },
            )],
            &canonical_frame(),
            1000.0,
            200.0,
            100.0,
        )
        .unwrap();
        assert_components(map.rigid_node_load(), &[(0, 1000.0)]);
        let (a, b) = (100.0, 100.0 + 1e-13);
        let map = map_load(
            MemberLoadKind::Distributed {
                a,
                b,
                w1: 1e13,
                w2: 3e13,
            },
            [0.0, 1.0, 0.0],
        );
        let resultant = (b - a) * 2e13;
        let centroid = a + (b - a) * 7.0 / 12.0;
        assert!((map.rigid_node_load()[1] - resultant).abs() < 1e-12);
        assert!((map.rigid_node_load()[5] - resultant * centroid).abs() < 1e-10);
    }

    #[test]
    fn signed_static_transfer_preserves_independent_reaction_fixtures_and_adapter() {
        let frame = horiz_frame();
        for (a, b, w1, w2, ri, rj) in [
            (0.0, 6000.0, 1.0, -1.0, 1000.0, -1000.0),
            (1000.0, 4000.0, 1.0, -1.0, 250.0, -250.0),
            (0.0, 6000.0, 1.0, -1.0 + 1e-10, 1000.0000001, -999.9999998),
            (0.0, 6000.0, -1.0, 1.0, -1000.0, 1000.0),
            (2000.0, 5000.0, -1.0, 1.0, -250.0, 250.0),
            (0.0, 6000.0, 1.0, -0.9, 1100.0, -800.0),
            (-1000.0, 7000.0, 1.0, 1.0, 4000.0, 4000.0),
            (2.0, 1.0, 1.0, 1.0, 0.0, 0.0),
        ] {
            let load = MemberLoad::manual(
                ElemId(0),
                frame.rot[1],
                MemberLoadKind::Distributed { a, b, w1, w2 },
            );
            let q = consistent_load_local(
                &[load],
                &frame,
                6000.0,
                SpanLoadTransfer::StaticallyEquivalent,
            );
            assert!(
                (q[1] - ri).abs() < 1e-8 && (q[7] - rj).abs() < 1e-8,
                "{q:?}"
            );
            assert_eq!([q[5], q[11]], [0.0, 0.0]);
        }
        for (l, a, expected) in [
            (6000.0, -1.0, [1000.0, 0.0]),
            (6000.0, 7000.0, [0.0, 1000.0]),
            (0.0, 0.5e-9, [500.0, 500.0]),
        ] {
            let load = MemberLoad::manual(
                ElemId(0),
                frame.rot[1],
                MemberLoadKind::Point { a, p: 1000.0 },
            );
            let q =
                consistent_load_local(&[load], &frame, l, SpanLoadTransfer::StaticallyEquivalent);
            assert_eq!([q[1], q[7]], expected);
        }
    }

    fn horiz_frame() -> LocalFrame {
        LocalFrame::from_nodes([0.0, 0.0, 0.0], [1000.0, 0.0, 0.0], [0.0, 0.0, 1.0]).unwrap()
    }

    fn assert_relative(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() <= 2e-14 * expected.abs(),
            "actual={actual:e}, expected={expected:e}"
        );
    }

    #[test]
    fn short_static_distribution_preserves_independent_resultant_and_first_moment() {
        for (width, scale) in [(1e-13, 1e16), (2_f64.powi(-43), 2_f64.powi(43))] {
            for (wi, wj, resultant, first_moment) in [
                (1.0, 3.0, 2.0, 7.0 / 6.0),
                (3.0, 1.0, 2.0, 5.0 / 6.0),
                (-1.0, -3.0, -2.0, -7.0 / 6.0),
                (1.0, -1.0, 0.0, -1.0 / 6.0),
            ] {
                let loads = [MemberLoad::manual(
                    ElemId(0),
                    [0.0, 1.0, 0.0],
                    MemberLoadKind::Distributed {
                        a: 0.0,
                        b: width,
                        w1: wi * scale,
                        w2: wj * scale,
                    },
                )];
                let q = consistent_load_local(
                    &loads,
                    &canonical_frame(),
                    1.0,
                    SpanLoadTransfer::StaticallyEquivalent,
                );
                assert_relative(q[1] + q[7], resultant * width * scale);
                assert_relative(q[7], first_moment * width * width * scale);
                assert_eq!([q[5], q[11]], [0.0; 2]);
            }
        }
    }

    #[test]
    fn short_cut_distribution_preserves_section_force_and_moment_near_both_ends() {
        let width = 2_f64.powi(-43);
        let scale = 1.0 / width;
        for a in [0.0, 1.0 - width] {
            for sign in [1.0, -1.0] {
                let loads = [MemberLoad::manual(
                    ElemId(0),
                    [0.0, sign, 0.0],
                    MemberLoadKind::Distributed {
                        a,
                        b: a + width,
                        w1: scale,
                        w2: 3.0 * scale,
                    },
                )];
                let section = LoadedFrameSection::new(
                    FrameDeadLoadMap::new(&loads, &canonical_frame(), 1.0, 0.0, 0.0).unwrap(),
                    [0.0; 12],
                );
                let cut = a + width / 2.0;
                let cut_force = section.at(cut).unwrap();
                assert_relative(cut_force[1], sign * 0.75);
                assert_relative(cut_force[5], sign * width / 6.0);
                let left = section
                    .applied_force_above_elevation(1.0, 0.0, 1.0 - cut)
                    .unwrap();
                assert_relative(left[1], sign * 0.75);
                let right = section
                    .applied_force_above_elevation(0.0, 1.0, cut)
                    .unwrap();
                assert_relative(right[1], sign * 1.25);
                let q = consistent_load_local(
                    &loads,
                    &canonical_frame(),
                    1.0,
                    SpanLoadTransfer::Consistent,
                );
                let f = fixed_internal_local(
                    &loads,
                    &canonical_frame(),
                    1.0,
                    cut,
                    SpanLoadTransfer::Consistent,
                );
                assert_relative(f[1] + q[1], sign * 0.75);
                if a == 0.0 {
                    assert_relative(f[5] - q[5] + q[1] * cut, sign * width / 6.0);
                } else {
                    assert_relative(-q[11] - q[7] * (1.0 - cut) - f[5], -sign * width / 3.0);
                }
            }
        }
    }

    #[test]
    fn zero_width_distribution_has_no_nodal_or_section_load() {
        let frame = canonical_frame();
        let loads = [MemberLoad::manual(
            ElemId(0),
            [1.0, 1.0, 1.0],
            MemberLoadKind::Distributed {
                a: 0.5,
                b: 0.5,
                w1: 1e16,
                w2: 3e16,
            },
        )];
        for transfer in [
            SpanLoadTransfer::Consistent,
            SpanLoadTransfer::StaticallyEquivalent,
        ] {
            assert_eq!(
                consistent_load_local(&loads, &frame, 1.0, transfer),
                [0.0; 12]
            );
            for xi in [0.0, 0.5, 1.0] {
                assert_eq!(
                    fixed_internal_local(&loads, &frame, 1.0, xi, transfer),
                    [0.0; 6]
                );
            }
        }
    }

    #[test]
    fn short_rigid_distribution_preserves_nodal_force_and_moment_at_both_ends() {
        let width = 2_f64.powi(-43);
        for (a, base, moment) in [
            (0.0, 0, width * 7.0 / 6.0),
            (1.0 - width, 6, -width * 5.0 / 6.0),
        ] {
            let load = MemberLoad::manual(
                ElemId(0),
                [0.0, 1.0, 0.0],
                MemberLoadKind::Distributed {
                    a,
                    b: a + width,
                    w1: 1.0 / width,
                    w2: 3.0 / width,
                },
            );
            let map = FrameDeadLoadMap::new(&[load], &canonical_frame(), 1.0, 0.25, 0.25).unwrap();
            assert_relative(map.rigid_node_load()[base + 1], 2.0);
            assert_relative(map.rigid_node_load()[base + 5], moment);
            assert_eq!(*map.flex_load(), [0.0; 12]);
        }
    }

    #[test]
    fn short_static_distribution_preserves_small_reaction_near_j_end() {
        let width = 2_f64.powi(-43);
        let load = MemberLoad::manual(
            ElemId(0),
            [0.0, 1.0, 0.0],
            MemberLoadKind::Distributed {
                a: 1.0 - width,
                b: 1.0,
                w1: 1.0 / width,
                w2: 3.0 / width,
            },
        );
        let q = consistent_load_local(
            &[load],
            &canonical_frame(),
            1.0,
            SpanLoadTransfer::StaticallyEquivalent,
        );
        assert_relative(q[1], width * 5.0 / 6.0);
        assert_relative(q[7], 2.0 - width * 5.0 / 6.0);
    }

    #[test]
    fn axial_fixed_internal_satisfies_section_equilibrium() {
        let frame = horiz_frame();
        let l = 1000.0;
        for transfer in [
            SpanLoadTransfer::Consistent,
            SpanLoadTransfer::StaticallyEquivalent,
        ] {
            for (kind, qi, samples) in [
                (
                    MemberLoadKind::Distributed {
                        a: 0.0,
                        b: l,
                        w1: 2.0,
                        w2: 2.0,
                    },
                    1000.0,
                    vec![(0.0, 0.0), (0.25, 500.0), (0.5, 1000.0), (1.0, 2000.0)],
                ),
                (
                    MemberLoadKind::Distributed {
                        a: 0.0,
                        b: l,
                        w1: 0.0,
                        w2: 6.0,
                    },
                    1000.0,
                    vec![(0.0, 0.0), (0.25, 187.5), (0.5, 750.0), (1.0, 3000.0)],
                ),
                (
                    MemberLoadKind::Point {
                        a: 250.0,
                        p: 2000.0,
                    },
                    1500.0,
                    vec![(0.0, 0.0), (0.2, 0.0), (0.3, 2000.0), (1.0, 2000.0)],
                ),
            ] {
                let loads = [MemberLoad::manual(ElemId(0), [1.0, 0.0, 0.0], kind)];
                for (xi, resultant) in samples {
                    // 左側切断片の釣合い: N = 等価節点力Qi - 切断位置までの外力合計。
                    let expected = qi - resultant;
                    let actual = fixed_internal_local(&loads, &frame, l, xi, transfer)[0];
                    assert!(
                        (actual - expected).abs() < 1e-9,
                        "xi={xi}: N={actual}, expected={expected}"
                    );
                }
            }
        }
    }

    fn udl(w: f64, l: f64) -> MemberLoad {
        MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: l,
                w1: w,
                w2: w,
            },
        )
    }

    #[test]
    fn point_mid_fixed_end_moment_is_pl_over_8() {
        let l = 1000.0;
        let p = 100.0;
        let frame = horiz_frame();
        let loads = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a: l / 2.0, p },
        )];
        let q = consistent_load_local(&loads, &frame, l, SpanLoadTransfer::Consistent);
        let fem = p * l / 8.0;
        assert!((q[5].abs() - fem).abs() < 1e-6, "q5={} fem={}", q[5], fem);
        assert!((q[1].abs() - p / 2.0).abs() < 1e-6, "q1={}", q[1]);
    }

    #[test]
    fn udl_clamped_internal_field_continuous_and_signed() {
        let l = 1000.0;
        let w = 2.0;
        let frame = horiz_frame();
        let loads = vec![udl(w, l)];
        for &xi in &[0.0, 0.25, 0.45, 0.5, 0.55, 0.75, 1.0] {
            let f = fixed_internal_local(&loads, &frame, l, xi, SpanLoadTransfer::Consistent);
            let m_expected = w * l * l * (6.0 * xi - 6.0 * xi * xi - 1.0) / 12.0;
            let q_expected = w * l * (1.0 - 2.0 * xi) / 2.0;
            assert!(
                (f[5] - m_expected).abs() < 1e-2,
                "xi={xi} Mz={} expected={m_expected}",
                f[5]
            );
            assert!(
                (f[1] - q_expected).abs() < 1e-6,
                "xi={xi} Qy={} expected={q_expected}",
                f[1]
            );
        }
    }

    #[test]
    fn brace_udl_has_no_end_moment_and_preserves_resultant() {
        let l = 1000.0;
        let w = 2.0;
        let frame = horiz_frame();
        let loads = vec![udl(w, l)];
        let q = consistent_load_local(&loads, &frame, l, SpanLoadTransfer::StaticallyEquivalent);
        for &k in &[3usize, 4, 5, 9, 10, 11] {
            assert!(q[k].abs() < 1e-9, "q[{k}]={} は 0 のはず", q[k]);
        }
        let half = w * l / 2.0;
        assert!((q[1].abs() - half).abs() < 1e-6, "q1={}", q[1]);
        assert!((q[7].abs() - half).abs() < 1e-6, "q7={}", q[7]);
        let qc = consistent_load_local(&loads, &frame, l, SpanLoadTransfer::Consistent);
        assert!(
            ((q[1] + q[7]) - (qc[1] + qc[7])).abs() < 1e-6,
            "合力が方式で変わってはいけない"
        );
        for &xi in &[0.0, 0.25, 0.5, 0.75, 1.0] {
            let f = fixed_internal_local(
                &loads,
                &frame,
                l,
                xi,
                SpanLoadTransfer::StaticallyEquivalent,
            );
            for &k in &[1usize, 2, 3, 4, 5] {
                assert!(f[k].abs() < 1e-9, "xi={xi} f[{k}]={} は 0 のはず", f[k]);
            }
        }
    }

    #[test]
    fn brace_point_load_splits_by_lever_rule() {
        let l = 1000.0;
        let p = 100.0;
        let frame = horiz_frame();
        for a in [0.0, 250.0, l] {
            let loads = vec![MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point { a, p },
            )];
            let q =
                consistent_load_local(&loads, &frame, l, SpanLoadTransfer::StaticallyEquivalent);
            assert!(
                (q[1].abs() - p * (1.0 - a / l)).abs() < 1e-6,
                "a={a}: q1={}",
                q[1]
            );
            assert!((q[7].abs() - p * a / l).abs() < 1e-6, "a={a}: q7={}", q[7]);
            assert!(
                q[5].abs() < 1e-9 && q[11].abs() < 1e-9,
                "a={a}: 材端モーメントは 0"
            );
        }
    }

    #[test]
    fn brace_partial_span_load_preserves_resultant() {
        let l = 1000.0;
        let frame = horiz_frame();
        let loads = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 200.0,
                b: 700.0,
                w1: 1.0,
                w2: 4.0,
            },
        )];
        let qs = consistent_load_local(&loads, &frame, l, SpanLoadTransfer::StaticallyEquivalent);
        let qc = consistent_load_local(&loads, &frame, l, SpanLoadTransfer::Consistent);
        assert!(
            ((qs[1] + qs[7]) - (qc[1] + qc[7])).abs() < 1e-6,
            "合力が方式で変わってはいけない: static={} consistent={}",
            qs[1] + qs[7],
            qc[1] + qc[7]
        );
        assert!(((qs[1] + qs[7]).abs() - 1250.0).abs() < 1e-6);
    }

    #[test]
    fn triangle_via_trapezoid_matches_known_fem() {
        let l = 1000.0;
        let w = 3.0;
        let frame = horiz_frame();
        let loads = vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: l,
                w1: 0.0,
                w2: w,
            },
        )];
        let q = consistent_load_local(&loads, &frame, l, SpanLoadTransfer::Consistent);
        let fem_i = w * l * l / 30.0;
        let fem_j = w * l * l / 20.0;
        assert!(
            (q[5].abs() - fem_i).abs() < 1e-2,
            "q5={} fem_i={}",
            q[5],
            fem_i
        );
        assert!(
            (q[11].abs() - fem_j).abs() < 1e-2,
            "q11={} fem_j={}",
            q[11],
            fem_j
        );
    }
}
