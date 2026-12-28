use super::*;
use crate::geom::vec3::{add, cross, dist, dot, scale, sub};

/// i 端基準の位置。距離は mm、比率は 0〜1。交点は実材軸上で決定する。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum LoadPosition {
    FromI(f64),
    FromJ(f64),
    Ratio(f64),
    Axis(String),
    Node(NodeId),
    Member(ElemId),
}

impl MemberLoadExtent {
    pub fn positions_mut(&mut self) -> impl Iterator<Item = &mut LoadPosition> {
        let pair = match self {
            Self::Following { start, end } => [Some(start), end.as_mut()],
            _ => [None, None],
        };
        pair.into_iter().flatten()
    }
    pub fn positions(&self) -> impl Iterator<Item = &LoadPosition> {
        let pair = match self {
            Self::Following { start, end } => [Some(start), end.as_ref()],
            _ => [None, None],
        };
        pair.into_iter().flatten()
    }
}

impl Model {
    pub fn member_load_ends_mm(&self, id: ElemId) -> Result<[[f64; 3]; 2], String> {
        let e = self
            .element(id)
            .filter(|e| e.is_member_load_target() && e.nodes.len() == 2)
            .ok_or_else(|| format!("部材 #{} が見つかりません", id.0))?;
        if let Some(ends) = self.primary_frame_axis_ends(e)? {
            return Ok(ends);
        }
        let pt = |n| {
            self.node(n)
                .map(|v| v.coord)
                .ok_or("荷重の対象部材の節点がありません")
        };
        Ok([pt(e.nodes[0])?, pt(e.nodes[1])?])
    }

    pub fn load_position_mm(&self, id: ElemId, pos: &LoadPosition) -> Result<f64, String> {
        let [a, b] = self.member_load_ends_mm(id)?;
        let len_mm = dist(a, b);
        let v = sub(b, a);
        let project = |q| {
            let t = dot(sub(q, a), v) / dot(v, v);
            let d = dist(q, add(a, scale(v, t)));
            if !d.is_finite() || d > 1e-6 || !(-1e-6..=len_mm + 1e-6).contains(&(t * len_mm)) {
                return Err(format!("部材 #{} の実材軸上に交点がありません", id.0));
            }
            Ok(t.clamp(0., 1.) * len_mm)
        };
        let x = match pos {
            LoadPosition::FromI(mm) => *mm,
            LoadPosition::FromJ(mm) => len_mm - mm,
            LoadPosition::Ratio(t) => t * len_mm,
            LoadPosition::Axis(name) => self.axis_fraction(id, name, a, b)? * len_mm,
            LoadPosition::Node(n) => {
                project(self.node(*n).ok_or("追従する節点がありません")?.coord)?
            }
            LoadPosition::Member(other) => {
                let [c, d] = self.member_load_ends_mm(*other)?;
                let u = sub(d, c);
                let normal = cross(u, v);
                let t = dot(cross(sub(a, c), v), normal) / dot(normal, normal);
                if !t.is_finite() || !(0.0..=1.0).contains(&t) {
                    return Err(format!("部材 #{} との交点が一意に定まりません", other.0));
                }
                project(add(c, scale(u, t)))?
            }
        };
        if !len_mm.is_finite() || len_mm <= 1e-9 || !x.is_finite() || !(0.0..=len_mm).contains(&x) {
            return Err(format!("荷重位置が部材 #{} の範囲外です", id.0));
        }
        Ok(x)
    }

    pub fn resolved_load_kind(
        &self,
        id: ElemId,
        extent: &MemberLoadExtent,
        kind: &MemberLoadKind,
    ) -> Result<MemberLoadKind, String> {
        let MemberLoadExtent::Following { start, end } = extent else {
            return Ok(kind.clone());
        };
        let a = self.load_position_mm(id, start)?;
        match (kind, end) {
            (MemberLoadKind::Point { p, .. }, None) if p.is_finite() => {
                Ok(MemberLoadKind::Point { a, p: *p })
            }
            (MemberLoadKind::Distributed { w1, w2, .. }, Some(end))
                if w1.is_finite() && w2.is_finite() =>
            {
                let b = self.load_position_mm(id, end)?;
                if b <= a {
                    return Err("分布荷重は始点より j 端側に終点を指定してください".into());
                }
                Ok(MemberLoadKind::Distributed {
                    a,
                    b,
                    w1: *w1,
                    w2: *w2,
                })
            }
            _ => Err("追従荷重の種類、位置または強度が不正です".into()),
        }
    }

    /// 一連の座標・接続変更後に参照位置を解決する。失敗時は何も書き換えない。
    pub fn refresh_load_positions(&mut self) -> Result<(), String> {
        let mut changed = vec![];
        for (i, case) in self.load_cases.iter().enumerate() {
            for (j, load) in case.member.iter().enumerate() {
                if matches!(load.extent, MemberLoadExtent::Following { .. }) {
                    let kind = self
                        .resolved_load_kind(load.elem, &load.extent, &load.kind)
                        .map_err(|msg| {
                            format!(
                                "{} 部材 #{} 荷重「{}」 {msg}",
                                case.name, load.elem.0, load.name
                            )
                        })?;
                    if kind != load.kind {
                        changed.push((i, j, kind));
                    }
                }
            }
        }
        for (i, j, kind) in changed {
            self.load_cases[i].member[j].kind = kind;
        }
        Ok(())
    }
}
