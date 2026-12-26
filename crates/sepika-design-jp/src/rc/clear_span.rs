use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::{rc_column_check_faces, RcColumnGirderFace, RcColumnGirderFaces};
use sepika_core::geom::vec3::dist;
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementData, ElementKind, FrameSectionUse, Model};
use sepika_core::structure_kind::{structure_kind_of, StructureKind};
use std::fmt;

/// RC梁・柱の内法長さを確認できない理由。
#[derive(Debug)]
pub enum RcClearSpanError {
    /// フェース距離が未算定の端。
    Uncomputed(&'static str),
    /// 材軸長・フェース距離・控除後の長さのいずれかが不正。
    Invalid(String),
}

impl fmt::Display for RcClearSpanError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Uncomputed(end) => write!(
                f,
                "{end}のフェース距離が未算定のため内法長さを確認できません"
            ),
            Self::Invalid(reason) => f.write_str(reason),
        }
    }
}

impl std::error::Error for RcClearSpanError {}

/// 両端フェースが算定済みで、内法長さ [mm] が有限な正値の場合に返す。
pub fn rc_member_clear_span(elem: &ElementData, model: &Model) -> Result<f64, RcClearSpanError> {
    let faces = (elem.rigid_zone.face_i, elem.rigid_zone.face_j);
    let (Some(face_i_mm), Some(face_j_mm)) = faces else {
        let missing = match faces {
            (None, None) => "両端",
            (None, _) => "i端",
            _ => "j端",
        };
        return Err(RcClearSpanError::Uncomputed(missing));
    };
    for (end, distance) in [("i端", face_i_mm), ("j端", face_j_mm)] {
        if !distance.is_finite() || distance < 0.0 {
            return Err(RcClearSpanError::Invalid(format!(
                "{end}のフェース距離 {distance} mm が有限な非負値ではありません"
            )));
        }
    }
    let invalid_axis = |reason: &str| {
        RcClearSpanError::Invalid(format!("部材の材軸長を確認できません（{reason}）"))
    };
    let axis_ends = model
        .primary_frame_axis_ends(elem)
        .map_err(|reason| invalid_axis(&reason))?;
    let [i, j] = match axis_ends {
        Some(ends) => ends,
        None => {
            let [i, j] = elem.nodes.as_slice() else {
                return Err(invalid_axis("両端に二節点が必要です"));
            };
            let (Some(i), Some(j)) = (model.node(*i), model.node(*j)) else {
                return Err(invalid_axis("材端節点が見つかりません"));
            };
            [i.coord, j.coord]
        }
    };
    let axis_mm = dist(i, j);
    if !axis_mm.is_finite() || axis_mm <= 0.0 {
        return Err(invalid_axis("有限な正値ではありません"));
    }
    let span_mm = axis_mm - face_i_mm - face_j_mm;
    if !span_mm.is_finite() || span_mm <= 0.0 {
        return Err(RcClearSpanError::Invalid(format!(
            "材軸長 {axis_mm} mm、i端フェース距離 {face_i_mm} mm、j端フェース距離 {face_j_mm} mm では正の内法長さが成立しません"
        )));
    }
    Ok(span_mm)
}

/// RC柱の実材端面を求める。接続大梁が定める端はその内側の実面、大梁のない端は
/// 準備計算で確認したフェース距離がゼロの場合だけ材端を使う。
pub(crate) fn rc_column_end_faces(
    elem: &ElementData,
    length_mm: f64,
    geometry: Option<&RcColumnGirderFaces>,
) -> [Result<Option<RcColumnGirderFace>, String>; 2] {
    let distances = [elem.rigid_zone.face_i, elem.rigid_zone.face_j];
    [0, 1].map(|side| {
        if let Some(face) = geometry.and_then(|geometry| geometry.ends[side].as_ref()) {
            face.as_ref().map_err(Clone::clone).and_then(|face| {
                (face.length_mm == length_mm
                    && face.position_mm.is_finite()
                    && (0.0..=length_mm).contains(&face.position_mm))
                .then_some(Some(*face))
                .ok_or_else(|| "実材端面が柱の解析材軸と一致しません".into())
            })
        } else if distances[side] == Some(0.0) {
            Ok(None)
        } else {
            Err("実材端面の位置を確認できません".into())
        }
    })
}

/// RC柱の内法高さ [mm]。接続大梁の実面と、大梁のない端の確認済みゼロ距離から求める。
pub(crate) fn rc_column_height_from_ends(
    length_mm: f64,
    ends: &[Result<Option<RcColumnGirderFace>, String>; 2],
) -> Result<f64, String> {
    let mut issue: Option<String> = None;
    let mut positions = [None; 2];
    for (side, end) in ends.iter().enumerate() {
        match end {
            Ok(face) => positions[side] = face.map(|face| face.position_mm),
            Err(reason) => {
                let reason = format!("{}端: {reason}", ["i", "j"][side]);
                issue = Some(match issue {
                    Some(previous) => format!("{previous}。{reason}"),
                    None => reason,
                });
            }
        }
    }
    if let Some(reason) = issue {
        return Err(format!("内法高さを確認できません。{reason}"));
    }
    let height_mm = positions[1].unwrap_or(length_mm) - positions[0].unwrap_or(0.0);
    if !height_mm.is_finite() || height_mm <= 0.0 {
        return Err("有限で正の内法高さを持つ柱区間が成立しません".into());
    }
    Ok(height_mm)
}

fn rc_column_clear_height_mm(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
) -> Result<f64, String> {
    let length_mm = model.member_length(elem);
    let geometry = rc_column_check_faces(model, elem, adjacency);
    if !length_mm.is_finite()
        || length_mm <= 0.0
        || geometry
            .as_ref()
            .is_some_and(|geometry| !geometry.has_positive_span)
    {
        return Err("有限で正の内法高さを持つ柱区間が成立しません".into());
    }
    rc_column_height_from_ends(
        length_mm,
        &rc_column_end_faces(elem, length_mm, geometry.as_ref()),
    )
}

pub(crate) fn is_rc_column_target(model: &Model, elem: &ElementData) -> bool {
    let Some(sec) = model.element_section(elem) else {
        return false;
    };
    if !elem.kind.is_primary_frame_support()
        || sec.frame_use != Some(FrameSectionUse::Column)
        || !matches!(
            sec.shape,
            Some(
                sepika_core::section_shape::SectionShape::RcColumnRect { .. }
                    | sepika_core::section_shape::SectionShape::RcColumnCircle { .. }
            )
        )
    {
        return false;
    }
    model.element_material(elem).is_some_and(|material| {
        structure_kind_of(Some(sec), Some(material.category)) == StructureKind::Rc
    })
}

fn rc_column_girder_faces_apply(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
) -> bool {
    elem.nodes.iter().all(|&node| {
        adjacency.elements_at(model, node).all(|other| {
            other.id == elem.id
                || other.kind != ElementKind::Beam
                || model
                    .element_section(other)
                    .is_some_and(|sec| sec.frame_use == Some(FrameSectionUse::Column))
                || model.element_section(other).is_some_and(|sec| {
                    model.element_material(other).is_some_and(|material| {
                        structure_kind_of(Some(sec), Some(material.category)) == StructureKind::Rc
                    })
                })
        })
    })
}

/// 準備計算後のモデルで内法高さを確認できないRC柱と、その理由。
/// 終局検定が用いる準備済みフェース距離の内法長さを確認し、接続する直交部材が
/// すべてRC造の柱では接続大梁の実面から求める内法高さも確認する。
pub fn rc_column_clear_height_issues(model: &Model) -> Vec<(ElemId, String)> {
    let adjacency = NodeAdjacency::primary_frame(model);
    model
        .elements
        .iter()
        .filter(|elem| is_rc_column_target(model, elem))
        .filter_map(|elem| {
            if let Err(error) = rc_member_clear_span(elem, model) {
                return Some((elem.id, format!("終局検定に用いる内法長さ: {error}")));
            }
            rc_column_girder_faces_apply(model, elem, &adjacency)
                .then(|| rc_column_clear_height_mm(model, elem, &adjacency))
                .and_then(Result::err)
                .map(|reason| (elem.id, reason))
        })
        .collect()
}
