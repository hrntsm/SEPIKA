use crate::ultimate::RcBondIntersection;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::rc_column_girder_face_ranges_mm;
use sepika_core::model::{ElementData, MemberPosition, Model};
use sepika_core::section_shape::{RebarSize, SectionShape};

/// 検定断面は対象端の内法面から内向き \[mm\]、交点位置は i 端の内法面から \[mm\]。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcColumnCutoffCheck {
    pub check_from_face_mm: f64,
    pub check_moment_kn_m: f64,
    pub intersection: RcBondIntersection,
}

/// 柱の最大内法高さと打切り筋の配置。位置は実材軸 i 端から \[mm\]。配列は i・j の順。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcColumnCutoffLayout {
    pub maximum_height_mm: f64,
    pub origins_mm: [f64; 2],
    pub through_count: usize,
    pub extra_count: [usize; 2],
    /// 数値径は呼び名を特定できないため None。
    pub standard_length_mm: [Option<f64>; 2],
    pub specified_length_mm: [Option<f64>; 2],
}

impl RcColumnCutoffLayout {
    pub fn span_mm(&self) -> f64 {
        self.origins_mm[1] - self.origins_mm[0]
    }

    fn length_mm(&self, side: usize) -> Result<Option<f64>, &'static str> {
        if self.extra_count[side] == 0 {
            return Ok(None);
        }
        let length = self.specified_length_mm[side]
            .or(self.standard_length_mm[side])
            .ok_or("主筋の呼び名を確認できません。打切り筋の実長を指定してください")?;
        if !(length > 0. && length <= self.span_mm()) {
            return Err("打切り筋の長さが内法面間に収まりません");
        }
        Ok(Some(length))
    }

    /// i・j 端の打切り位置 \[mm\]。実長優先。追加筋がない端は None、長さが未確定の端はエラー。
    pub fn positions_mm(&self) -> [Result<Option<f64>, &'static str>; 2] {
        [0, 1].map(|side| {
            Ok(self.length_mm(side)?.map(|length_mm| {
                self.origins_mm[side] + if side == 0 { length_mm } else { -length_mm }
            }))
        })
    }

    /// 実材軸 i 端からの指定位置 \[mm\] を通る主筋本数。内法外・打切り位置が未確定の場合は None。
    pub fn bar_count_at_mm(&self, position_mm: f64) -> Option<usize> {
        if !(self.origins_mm[0]..=self.origins_mm[1]).contains(&position_mm) {
            return None;
        }
        let [Ok(i), Ok(j)] = self.positions_mm() else {
            return None;
        };
        let mut count = self.through_count;
        if i.is_some_and(|cut| position_mm <= cut) {
            count += self.extra_count[0];
        }
        if j.is_some_and(|cut| cut <= position_mm) {
            count += self.extra_count[1];
        }
        Some(count)
    }

    /// 検定断面から打切り位置、不要断面までの距離 \[mm\] の順。負の実長は打切り筋が検定断面に届かない場合。
    pub fn distances_mm(&self, side: usize, input: &RcColumnCutoffCheck) -> Option<(f64, f64)> {
        let point = &input.intersection;
        if !point.confirmed_for(self.span_mm(), input.check_moment_kn_m * 1e6)
            || !(0.0..=self.span_mm()).contains(&input.check_from_face_mm)
        {
            return None;
        }
        let distance_mm = match side {
            0 => point.position_mm,
            1 => self.span_mm() - point.position_mm,
            _ => return None,
        } - input.check_from_face_mm;
        let length_mm = self.length_mm(side).ok()?? - input.check_from_face_mm;
        (distance_mm >= 0.).then_some((length_mm, distance_mm))
    }
}

/// 中央の主筋を通し、各端で増やした主筋だけを打ち切る。全長共通なら None。
/// 異径、配筋段の減少、柱軸や接続梁面を確認できない場合はエラー。
pub fn rc_column_cutoff_layout(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
) -> Result<Option<RcColumnCutoffLayout>, String> {
    if !model.has_member_end_sections(elem) {
        if model.rc_column_cutoff_lengths(elem.id) != [None; 2] {
            return Err("打切り筋の実長を指定するには柱の端部配筋が必要です".into());
        }
        return Ok(None);
    }
    let shape = |position| {
        model
            .member_section_at(elem, position)
            .and_then(|section| section.shape.as_ref())
            .ok_or("柱の断面がありません")
    };
    let center = shape(MemberPosition::Center)?;
    let common_material = model.element_section(elem).and_then(|s| s.rebar_material);
    let mut extra_count = [0; 2];
    let mut designation = [None; 2];
    let mut through_count = 0;
    for side in 0..2 {
        let end = shape(MemberPosition::end(side))?;
        if model
            .member_section_at(elem, MemberPosition::end(side))
            .and_then(|s| s.rebar_material)
            != common_material
        {
            return Err("主筋材料が異なるため通し筋の連続性を確認できません".into());
        }
        let (common, total, size) = match (center, end) {
            (
                SectionShape::RcColumnRect { b, d, rebar },
                SectionShape::RcColumnRect {
                    b: eb,
                    d: ed,
                    rebar: er,
                },
            ) => {
                for (base, local) in [(&rebar.x, &er.x), (&rebar.y, &er.y)] {
                    if base.len() > local.len() || base.iter().zip(local).any(|(n, m)| n > m) {
                        return Err("端部の段別本数が中央の通し筋本数に足りません".into());
                    }
                }
                if rebar.main_dia != er.main_dia {
                    return Err("柱の異径主筋の連続性は別途確認してください".into());
                }
                (
                    rebar.bar_positions(*b, *d),
                    er.bar_positions(*eb, *ed),
                    er.main_dia,
                )
            }
            (
                SectionShape::RcColumnCircle { d, rebar },
                SectionShape::RcColumnCircle { d: ed, rebar: er },
            ) if rebar.main_dia == er.main_dia => {
                (rebar.bar_positions(*d), er.bar_positions(*ed), er.main_dia)
            }
            _ => return Err("柱の断面形式・主筋径の連続性は別途確認してください".into()),
        };
        through_count = common.map_err(|_| "中央の主筋位置を確認できません")?.len();
        extra_count[side] = total
            .map_err(|_| "端の主筋位置を確認できません")?
            .len()
            .checked_sub(through_count)
            .ok_or("端部の主筋本数が中央の通し筋本数に足りません")?;
        if let RebarSize::Standard(bar) = size {
            designation[side] = Some(bar.designation_number());
        }
    }
    let specified_length_mm = model.rc_column_cutoff_lengths(elem.id);
    if extra_count
        .iter()
        .zip(specified_length_mm)
        .any(|(&n, length)| n == 0 && length.is_some())
    {
        return Err("打切り筋がない端に実長の指定があります".into());
    }
    if extra_count == [0; 2] {
        return Ok(None);
    }
    if through_count == 0 {
        return Err("中央の通し筋を確認できません".into());
    }
    let [[i_min, i_max], [j_min, j_max]] = rc_column_girder_face_ranges_mm(model, elem, adjacency)?;
    let maximum_height_mm = j_max - i_min;
    Ok(Some(RcColumnCutoffLayout {
        maximum_height_mm,
        origins_mm: [i_max, j_min],
        through_count,
        extra_count,
        standard_length_mm: designation
            .map(|size| size.map(|db| maximum_height_mm / 2.0 + 15.0 * db)),
        specified_length_mm,
    }))
}
