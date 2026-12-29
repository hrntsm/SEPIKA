//! 作図に使う基準面と座標系。建物の節点・取付条件とは独立に保存する。
use crate::{
    editing,
    project::Coord,
    state::{State, View},
};
use anyhow::{Result, anyhow, bail, ensure};
use sepika_app::geometry::vec3::{add, cross, dot, scale, sub, unit};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Mode {
    #[default]
    Auto,
    End,
    Grid,
    Mid,
    Crossing,
    Foot,
    Near,
    Axis,
    Face,
    Top,
    Splice,
    Free,
}
impl Mode {
    pub const ITEMS: [(Self, &'static str, &'static str); 12] = [
        (Self::Auto, "自動", "auto"),
        (Self::End, "端点・節点", "end"),
        (Self::Grid, "格子点", "grid"),
        (Self::Mid, "中点", "mid"),
        (Self::Crossing, "交点", "int"),
        (Self::Foot, "垂線の足", "perp"),
        (Self::Near, "最近点", "near"),
        (Self::Axis, "部材芯", "axis"),
        (Self::Face, "柱フェース", "face"),
        (Self::Top, "梁上端", "top"),
        (Self::Splice, "継手", "splice"),
        (Self::Free, "平面上の自由点", "off"),
    ];
    pub fn label(self) -> &'static str {
        Self::ITEMS.iter().find(|v| v.0 == self).unwrap().1
    }
}

#[derive(Clone, Copy, Serialize, Deserialize, Debug, PartialEq)]
pub struct Plane {
    pub origin_mm: Coord,
    pub u: Coord,
    pub v: Coord,
}
impl Plane {
    fn new(origin_mm: Coord, along: Coord, side: Coord) -> Result<Self> {
        let invalid = || anyhow!("同一点・一直線上の点では作業平面を定義できません");
        let u = unit(along).ok_or_else(invalid)?;
        let n = unit(cross(u, side)).ok_or_else(invalid)?;
        let p = Self {
            origin_mm,
            u,
            v: cross(n, u),
        };
        ensure!(p.valid(), "作業平面の座標を確認してください");
        Ok(p)
    }
    fn valid(self) -> bool {
        self.origin_mm.iter().all(|x| x.is_finite())
            && (dot(self.u, self.u) - 1.).abs() < 1e-8
            && (dot(self.v, self.v) - 1.).abs() < 1e-8
            && dot(self.u, self.v).abs() < 1e-8
    }
    pub fn normal(self) -> Coord {
        cross(self.u, self.v)
    }
    pub fn point(self, [u, v]: [f64; 2]) -> Coord {
        add(self.origin_mm, add(scale(self.u, u), scale(self.v, v)))
    }
    pub fn offset_mm(self, p: Coord) -> f64 {
        dot(sub(p, self.origin_mm), self.normal())
    }
}

#[derive(Default, Clone, Serialize, Deserialize)]
enum Basis {
    #[default]
    Auto,
    Floor,
    Axis,
    Fixed(String, Plane),
}
#[derive(Default, Clone, Serialize, Deserialize)]
pub struct Settings {
    views: [Basis; 3],
    pub saved: BTreeMap<String, Plane>,
    #[serde(skip)]
    pub mode: Mode,
    pub restrict: bool,
}

pub fn active(s: &State, view: View) -> Result<(String, Plane)> {
    let basis = &s.cad.views[view as usize];
    match basis {
        Basis::Fixed(name, p) => {
            ensure!(p.valid(), "保存した平面が不正です。自動に戻してください");
            Ok((name.clone(), *p))
        }
        Basis::Floor | Basis::Auto if matches!(basis, Basis::Floor) || view != View::Elevation => {
            let z = s
                .project
                .model()
                .stories
                .get(s.level)
                .and_then(|l| l.sl_mm())
                .ok_or_else(|| anyhow!("階のSLが未設定です"))?;
            Ok((
                format!("{} SL", s.project.level(s.level)),
                Plane::new([0., 0., z], [1., 0., 0.], [0., 1., 0.])?,
            ))
        }
        _ => {
            let ([x, y], d) = s
                .project
                .axes
                .get(s.axis)
                .and_then(|a| a.line)
                .ok_or_else(|| anyhow!("直線の通りを選択してください"))?;
            let sign = if y < 0. || (y.abs() < 1e-6 && x > 0.) {
                -1.
            } else {
                1.
            };
            Ok((
                format!("{} 通り", s.project.axis(s.axis)),
                Plane::new([d * x, d * y, 0.], [y * sign, -x * sign, 0.], [0., 0., 1.])?,
            ))
        }
    }
}

fn member_plane(s: &State, side: &str, key: Option<&str>) -> Result<Basis> {
    let p = &s.project;
    let m = if let Some(k) = key {
        p.members.iter().find(|m| m.key == k)
    } else if s.selection.len() == 1 {
        p.members.get(*s.selection.first().unwrap())
    } else {
        None
    }
    .ok_or_else(|| anyhow!("部材を1本選択するか、末尾に #番号 を指定してください"))?;
    let support = m.support.ok_or_else(|| anyhow!("線材を選択してください"))?;
    let place = p
        .model()
        .beam_placement(support)
        .map_err(anyhow::Error::msg)?;
    let [x, y, z] = place.axes;
    let (normal, along, positive) = match side {
        "+y" => (y, z, true),
        "-y" => (y, z, false),
        "+z" => (z, y, true),
        "-z" => (z, y, false),
        _ => bail!("部材面は +y、-y、+z、-z で指定してください"),
    };
    let range = place
        .section_projection_range_mm(normal)
        .map_err(anyhow::Error::msg)?;
    let origin = add(
        place.actual_ends[0],
        scale(normal, range[usize::from(positive)]),
    );
    Ok(Basis::Fixed(
        format!("{} 中央断面 {side}", m.key),
        Plane::new(origin, x, along)?,
    ))
}

pub fn three_points(s: &mut State, view: View, [o, a, b]: [Coord; 3]) -> Result<()> {
    let plane = Plane::new(o, sub(a, o), sub(b, o))?;
    s.cad.views[view as usize] = Basis::Fixed("3点".into(), plane);
    Ok(())
}

pub fn command(s: &mut State, input: &str) -> Result<String> {
    let view = s.view;
    let words = input.split_whitespace().collect::<Vec<_>>();
    let index = view as usize;
    let next = match words.as_slice() {
        ["snap", name] => {
            s.cad.mode = Mode::ITEMS
                .iter()
                .find(|(_, _, key)| key == name)
                .ok_or_else(|| anyhow!("スナップの種類を確認してください"))?
                .0;
            return Ok(format!("スナップ　{}", s.cad.mode.label()));
        }
        ["plane", "lock" | "unlock"] => {
            s.cad.restrict = words[1] == "lock";
            return Ok(if s.cad.restrict {
                "作業平面内だけにスナップ"
            } else {
                "面外の実座標にもスナップ"
            }
            .into());
        }
        ["plane", "auto"] => Basis::Auto,
        ["plane", "floor"] => Basis::Floor,
        ["plane", "axis"] => Basis::Axis,
        ["plane", "member", side, rest @ ..] if rest.len() <= 1 => {
            member_plane(s, side, rest.first().copied())?
        }
        ["plane", "3p", a, b, c] => {
            three_points(
                s,
                view,
                [
                    editing::numbers(a)?,
                    editing::numbers(b)?,
                    editing::numbers(c)?,
                ],
            )?;
            return Ok("3点で作業平面を設定しました".into());
        }
        ["plane", "save", name] => {
            let (_, p) = active(s, view)?;
            ensure!(!s.cad.saved.contains_key(*name), "同名の平面があります");
            s.cad.saved.insert(name.to_string(), p);
            return Ok(format!("作業平面 {name} を登録しました"));
        }
        ["plane", "use", name] => Basis::Fixed(
            name.to_string(),
            *s.cad
                .saved
                .get(*name)
                .ok_or_else(|| anyhow!("未登録の平面です"))?,
        ),
        ["plane", "delete", name] => {
            ensure!(s.cad.saved.remove(*name).is_some(), "未登録の平面です");
            return Ok(format!("作業平面 {name} の登録を解除しました"));
        }
        _ => bail!(
            "plane auto / floor / axis / 3p 原点 U点 V側の点 / member +y / save・use・delete 名前"
        ),
    };
    let previous = std::mem::replace(&mut s.cad.views[index], next);
    match active(s, view) {
        Ok((name, _)) => Ok(format!("{}の作業平面　{name}", view.title())),
        Err(e) => {
            s.cad.views[index] = previous;
            Err(e)
        }
    }
}

pub fn coordinate(s: &State, raw: &str, first: Option<Coord>) -> Result<Coord> {
    let mut origin = [0.; 3];
    let text = if let Some(rest) = raw.strip_prefix('@') {
        origin = first.ok_or_else(|| anyhow!("先に始点を指定してください"))?;
        rest
    } else {
        raw
    };
    if let Some(local) = text.strip_prefix("uv ") {
        let (_, mut p) = active(s, s.view)?;
        if raw.starts_with('@') {
            p.origin_mm = origin;
        }
        Ok(p.point(editing::numbers(local)?))
    } else {
        Ok(add(origin, editing::numbers(text)?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 自動面は階と通りに追従し登録面は座標を維持する() {
        let mut s = State::default();
        command(&mut s, "plane save 3F").unwrap();
        s.set_level(1);
        assert_eq!(coordinate(&s, "uv 5,7", None).unwrap(), [5., 7., 3600.]);
        command(&mut s, "plane use 3F").unwrap();
        assert_eq!(coordinate(&s, "uv 5,7", None).unwrap(), [5., 7., 7200.]);
        assert!(command(&mut s, "plane save 3F").is_err());
        s.view = View::Elevation;
        s.set_axis(s.project.axes.iter().position(|a| a.name == "X2").unwrap());
        let p = coordinate(&s, "uv 100,50", None).unwrap();
        assert!(sepika_app::geometry::vec3::dist(p, [6000., 100., 50.]) < 1e-6);
        command(&mut s, "plane delete 3F").unwrap();
        assert!(command(&mut s, "plane use 3F").is_err());
    }
    #[test]
    fn 任意面で相対座標と全体座標を区別し縮退した三点は採用しない() {
        let mut s = State::default();
        command(&mut s, "plane 3p 10,10,10 10,15,10 10,13,12").unwrap();
        assert!(command(&mut s, "plane 3p 0,0,0 1,1,1 2,2,2").is_err());
        assert_eq!(coordinate(&s, "uv 3,5", None).unwrap(), [10., 13., 15.]);
        let start = Some([1., 2., 3.]);
        assert_eq!(coordinate(&s, "@uv 3,5", start).unwrap(), [1., 5., 8.]);
        assert_eq!(coordinate(&s, "@3,5,1", start).unwrap(), [4., 7., 4.]);
        assert_eq!(coordinate(&s, "3,5,1", start).unwrap(), [3., 5., 1.]);
        assert!(coordinate(&s, "@uv 3,5", None).is_err());
    }
    #[test]
    fn 選択した大梁の上下の部材面は断面せいだけ離れる() {
        let mut s = State::default();
        command(&mut s, "plane member +y").unwrap();
        let a = coordinate(&s, "uv 0,0", None).unwrap();
        command(&mut s, "plane member -y").unwrap();
        let b = coordinate(&s, "uv 0,0", None).unwrap();
        assert_eq!(sub(a, b), [0., 0., 500.]);
    }
}
