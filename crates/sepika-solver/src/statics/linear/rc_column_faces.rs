use super::{ElemId, StaticOnce};
use sepika_core::face_distance::RcColumnGirderFace;
use sepika_element::frame::member_load::LoadedFrameSection;
use std::collections::HashMap;

/// 柱局所系の符号付き [N, Qy, Qz, Mx, My, Mz] [N, N·mm]。不明な成分は理由付きエラー。
pub type RcColumnSectionForces = [Result<f64, String>; 6];

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcColumnFaceForce {
    pub face: RcColumnGirderFace,
    /// 切断位置の応答全体が回収不能な場合は理由付きエラー。
    pub forces: Result<RcColumnSectionForces, String>,
    /// 部材途中の実材端面における反対側の断面力。実材軸端には存在しない。
    pub opposite: Option<Result<RcColumnSectionForces, String>>,
}

/// i/j順。大梁による検定面が適用外の端はNone、未確定の端は理由付きエラー。
pub type RcColumnFaceEnds = [Option<Result<RcColumnFaceForce, String>>; 2];

pub(super) fn recover(
    cuts: [Option<Result<RcColumnGirderFace, String>>; 2],
    section: Option<&LoadedFrameSection>,
) -> RcColumnFaceEnds {
    let recover = |cut: Option<Result<RcColumnGirderFace, String>>, i_face| {
        cut.map(|cut| {
            cut.map(|face| {
                let cut_at = |right| {
                    section
                        .ok_or_else(|| "実材端面の荷重込み断面力を回収できません".into())
                        .and_then(|section| {
                            section.at_section_face_mm(face.position_mm, face.length_mm, right)
                        })
                };
                let forces = cut_at(i_face);
                let opposite = (0.0 < face.position_mm
                    && face.position_mm < face.length_mm
                    && section.is_some_and(|s| s.has_point_load_at(face.position_mm)))
                .then(|| cut_at(!i_face));
                RcColumnFaceForce {
                    face,
                    forces,
                    opposite,
                }
            })
        })
    };
    let [i, j] = cuts;
    [recover(i, true), recover(j, false)]
}

/// 同じモデル・切断位置の柱実材端応答を合成する。非零係数の応答が不足する端は未算定。
pub fn superpose_rc_column_faces(terms: &[(&StaticOnce, f64)]) -> Vec<(ElemId, RcColumnFaceEnds)> {
    let nonzero = || terms.iter().filter(|(_, factor)| *factor != 0.0);
    let base = nonzero().next().or_else(|| terms.first());
    let mut sum = base.map_or_else(Vec::new, |(res, _)| res.rc_column_face_forces.clone());
    let sources: Vec<_> = nonzero()
        .map(|(res, factor)| {
            let mut by_elem = HashMap::new();
            for (id, ends) in &res.rc_column_face_forces {
                by_elem
                    .entry(*id)
                    .and_modify(|row| *row = None)
                    .or_insert(Some(ends));
            }
            (by_elem, *factor)
        })
        .collect();
    for (id, ends) in &mut sum {
        for (side, end) in ends.iter_mut().enumerate() {
            let Some(Ok(dest)) = end else { continue };
            let matching_faces = || {
                sources.iter().map(|(rows, factor)| {
                    let face = rows
                        .get(id)
                        .copied()
                        .flatten()
                        .and_then(|ends| ends[side].as_ref());
                    (face, *factor)
                })
            };
            let sum_side = |opposite: bool| {
                matching_faces().try_fold(
                    std::array::from_fn(|_| Ok(0.0)),
                    |mut acc, (face, factor)| {
                        let source = face
                            .ok_or("合成対象ケースの実材端面応答が欠落または重複しています")?
                            .as_ref()
                            .map_err(Clone::clone)?;
                        if source.face != dest.face {
                            return Err("合成対象ケースの実材端面位置が一致しません".into());
                        }
                        let forces = if opposite {
                            source.opposite.as_ref().unwrap_or(&source.forces)
                        } else {
                            &source.forces
                        };
                        for (out, value) in
                            acc.iter_mut().zip(forces.as_ref().map_err(Clone::clone)?)
                        {
                            if let Ok(sum) = *out {
                                *out = value.as_ref().map_err(Clone::clone).and_then(|value| {
                                    let next = sum + factor * value;
                                    next.is_finite().then_some(next).ok_or_else(|| {
                                        "合成した実材端面の断面力が非有限です".into()
                                    })
                                });
                            }
                        }
                        Ok(acc)
                    },
                )
            };
            dest.forces = sum_side(false);
            dest.opposite = matching_faces()
                .any(|(face, _)| {
                    face.and_then(|face| face.as_ref().ok())
                        .is_some_and(|face| face.opposite.is_some())
                })
                .then(|| sum_side(true));
        }
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_superposition_requires_a_unique_source_and_keeps_independent_components() {
        let cut = [
            Some(Ok(RcColumnFaceForce {
                face: RcColumnGirderFace {
                    position_mm: 300.0,
                    length_mm: 3000.0,
                },
                forces: Ok(std::array::from_fn(|index| {
                    Ok([0.0, 20.0, 30.0, 0.0, 0.0, 0.0][index])
                })),
                opposite: None,
            })),
            None,
        ];
        let mut base = StaticOnce::empty();
        base.rc_column_face_forces = vec![(ElemId(0), cut.clone()), (ElemId(1), cut.clone())];
        let mut other = StaticOnce::empty();
        let mut partial = cut.clone();
        partial[0]
            .as_mut()
            .unwrap()
            .as_mut()
            .unwrap()
            .forces
            .as_mut()
            .unwrap()[1] = Err("参照不足".into());
        other.rc_column_face_forces = vec![
            (ElemId(1), partial),
            (ElemId(0), cut.clone()),
            (ElemId(0), cut),
        ];
        let result = superpose_rc_column_faces(&[(&base, 1.0), (&other, -0.5)]);
        let [(_, duplicate), (_, independent)] = result.as_slice() else {
            panic!("{result:?}")
        };
        assert!(
            matches!(duplicate[0].as_ref(), Some(Ok(face)) if matches!(&face.forces, Err(reason) if reason.contains("重複")))
        );
        let forces = independent[0]
            .as_ref()
            .unwrap()
            .as_ref()
            .unwrap()
            .forces
            .as_ref()
            .unwrap();
        assert_eq!(forces[1], Err("参照不足".into()));
        assert_eq!(forces[2], Ok(15.0));
    }
}
