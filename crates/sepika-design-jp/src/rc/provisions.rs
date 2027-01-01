//! RC 部材の構造規定。

use sepika_core::model::{Material, Model, Section};
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
use sepika_core::units::ConcreteClass;

use super::section_props::{axis_props_from_shape, ColumnProps};
use crate::material_strength::{main_rebar_allowable_tension, main_rebar_category_issue};
use crate::ultimate::rc_props::RcDirection;
use crate::{CheckComponent, CheckKind, DesignCtx, MemberForcesAt};

const MODEL_PROVISION_ERROR: &str = "構造規定エラー: ";

/// 構造規定の判定結果。
#[derive(Default)]
pub(crate) struct ProvisionCheck {
    pub errors: Vec<String>,
    pub warnings: Vec<sepika_core::diagnostic::Diagnostic>,
}

impl ProvisionCheck {
    pub(crate) fn provision_component(&self) -> Option<CheckComponent> {
        if self.errors.is_empty() {
            return None;
        }
        Some(CheckComponent {
            section: None,
            kind: CheckKind::Provision,
            ratio: 1.0 + self.errors.len() as f64 * 0.01,
            detail: format!("{MODEL_PROVISION_ERROR}{}", self.errors.join(" / ")),
        })
    }

    pub(crate) fn is_load_independent_failure(component: &CheckComponent) -> bool {
        component.kind == CheckKind::Provision
            && component.ratio > 1.0
            && component.detail.starts_with(MODEL_PROVISION_ERROR)
    }

    pub(crate) fn warning_suffix(&self) -> String {
        if self.warnings.is_empty() {
            String::new()
        } else {
            format!("; ⚠ {}", self.warnings.join(" / "))
        }
    }
}

/// 部材レベルの項目を付記する位置か。
///
/// 部材中央（pos≈0.5）に付記する。
pub(crate) fn is_member_level_station(pos: f64) -> bool {
    (pos - 0.5).abs() < 1e-6
}

fn cover_errors(cover_mm: f64) -> Vec<String> {
    if cover_mm + 1e-9 < 30.0 {
        vec![format!("かぶり厚 {cover_mm:.0} mm < 30 mm（入力エラー）")]
    } else {
        Vec::new()
    }
}

pub(crate) fn column_member_provisions(
    shape: &SectionShape,
    mat: &Material,
    ctx: &DesignCtx,
) -> Option<ProvisionCheck> {
    Some(ColumnProps::from_shape(shape)?.member_provisions(mat, ctx))
}

pub(crate) fn column_provisions_at_length(
    shape: &SectionShape,
    mat: &Material,
    length_mm: f64,
) -> Option<ProvisionCheck> {
    Some(ColumnProps::from_shape(shape)?.provisions_at_length(mat.concrete_class, length_mm))
}

pub(crate) struct BeamProvisionCheck {
    pub(crate) determined: ProvisionCheck,
    pub(crate) unverified: Vec<String>,
}

impl BeamProvisionCheck {
    pub(crate) fn unverified_detail(&self) -> Option<String> {
        (!self.unverified.is_empty()).then(|| {
            format!(
                "RC梁の構造規定は一部未判定です。{}",
                self.unverified.join("。")
            )
        })
    }
}

pub(crate) fn beam_provisions(shape: &SectionShape, girder: bool) -> Option<BeamProvisionCheck> {
    let SectionShape::RcBeamRect { b, d, rebar } = shape else {
        return None;
    };
    let mut determined = ProvisionCheck::default();
    let mut unverified = Vec::new();
    if rebar.cover.is_finite() {
        determined.errors.extend(cover_errors(rebar.cover));
    } else {
        unverified.push("かぶり厚を確認できません".into());
    }
    if rebar.is_unset() {
        unverified.push("主筋の配置が未入力です".into());
    } else {
        if girder && (rebar.top.is_empty() || rebar.bottom.is_empty()) {
            determined
                .errors
                .push("主要な梁に上端・下端両側の主筋が必要です（複筋）".into());
        }
        if let RebarSize::Standard(_) = rebar.main_dia {
            let minimum_mm = rebar.layer_spacing_mm();
            for (face, layers) in [("上端", &rebar.top), ("下端", &rebar.bottom)] {
                for (layer, &count) in layers.iter().enumerate().filter(|(_, n)| **n > 1) {
                    let pitch_mm = (*b - 2. * rebar.first_layer_mm()) / f64::from(count - 1);
                    if pitch_mm + 1e-9 < minimum_mm {
                        determined.errors.push(format!(
                            "{face}{}段目の主筋中心間隔 {pitch_mm:.2} mm < {minimum_mm:.1} mm（配筋標準、粗骨材25 mm）",
                            layer + 1
                        ));
                    }
                }
            }
            if let (Some(top), Some(bottom)) = rebar.innermost_bar_distances_from_edges_mm() {
                if d - top - bottom < minimum_mm {
                    if let Ok(points) = rebar.bar_positions(*b, *d) {
                        let gap_mm = points
                            .iter()
                            .filter(|a| a.y > 0.)
                            .flat_map(|a| {
                                points
                                    .iter()
                                    .filter(|b| b.y < 0.)
                                    .map(move |b| (a.x - b.x).hypot(a.y - b.y))
                            })
                            .fold(f64::INFINITY, f64::min);
                        if gap_mm + 1e-9 < minimum_mm {
                            determined.errors.push(format!(
                                "上下の主筋中心間隔 {gap_mm:.2} mm < {minimum_mm:.1} mm（配筋標準、粗骨材25 mm）"
                            ));
                        }
                    }
                }
            }
        }
        let [top, bottom] = [rebar.top.len(), rebar.bottom.len()];
        if top > 2 || bottom > 2 {
            determined
                .warnings
                .push(sepika_core::diagnostic::Diagnostic::warning(
                    "D07016",
                    format!("上端{top}段・下端{bottom}段。3段以上の配筋は例外条件を別途確認"),
                ));
        }
        if rebar.main_dia == RebarSize::Standard(StandardRebar::D10) {
            determined.errors.push(format!(
                "主筋 {} はD13以上の異形鉄筋の条件を満たしません",
                rebar.main_dia
            ));
        } else if matches!(rebar.main_dia, RebarSize::DiameterMm(_)) {
            unverified.push(format!(
                "主筋の入力径 {} からD13以上の異形鉄筋であることを確認できません",
                rebar.main_dia
            ));
        }
    }
    let pitch = rebar.stirrup.pitch;
    if pitch.is_finite() && pitch > 0.0 && d.is_finite() && *d > 0.0 {
        for (upper_mm, basis) in [
            (0.75 * d, "令78条の3D/4"),
            ((0.5 * d).min(250.0), "RC規準15条2(4) iiiのmin(D/2, 250)"),
        ] {
            if pitch > upper_mm + 1e-9 {
                determined.errors.push(format!(
                    "あばら筋間隔 {pitch:.1} mm > {upper_mm:.1} mm（{basis}）"
                ));
            }
        }
    } else {
        unverified.push("あばら筋間隔または梁せいを確認できません".into());
    }
    let stirrup_diameter_mm = rebar.stirrup.dia.designation_or_diameter_mm();
    let aw_mm2 = rebar.aw_mm2();
    let pw = if rebar.stirrup.legs == 0 {
        Some(0.0)
    } else if [pitch, *b]
        .into_iter()
        .all(|value| value.is_finite() && value > 0.0)
        && aw_mm2.is_finite()
        && stirrup_diameter_mm > 0.0
    {
        Some(rebar.pw(*b))
    } else {
        None
    };
    match pw {
        Some(pw) if pw + 1e-12 < 0.002 => {
            determined
                .errors
                .push(format!("せん断補強筋比 pw={:.4}% < 0.2000%", 100.0 * pw));
        }
        None => {
            unverified.push("せん断補強筋比の算定に必要な幅・間隔・配筋を確認できません".into())
        }
        Some(_) => {}
    }

    if rebar.stirrup.legs > 0 {
        match rebar.stirrup.dia {
            RebarSize::Standard(_) => {}
            diameter => unverified.push(format!(
                "あばら筋の入力径 {diameter} から鉄筋種類と最小径の条件を確認できません"
            )),
        }
    }
    Some(BeamProvisionCheck {
        determined,
        unverified,
    })
}

/// 実配筋と照査値 [mm²]、幾何の照査だけで下限を満たしたかを返す。
pub(crate) fn beam_minimum_tension_area(
    model: &Model,
    sec: &Section,
    ctx: &DesignCtx,
    forces: &MemberForcesAt,
) -> Result<(f64, f64, bool), &'static str> {
    let Some(shape @ SectionShape::RcBeamRect { b, rebar, .. }) = sec.shape.as_ref() else {
        return Err("梁の断面と配筋を確認できません");
    };
    let mz_nmm = forces.mz.ok_or("長期曲げモーメントが欠落しています")?;
    let material = |id: sepika_core::ids::MaterialId| model.materials.get(id.index());
    let main = sec.rebar_material.and_then(material);
    if shape
        .validate_rebar_size_materials(main, sec.shear_rebar_material.and_then(material))
        .is_err()
    {
        return Err("鉄筋材料と径の指定が一致しません");
    }
    let props = axis_props_from_shape(shape, RcDirection::Strong, mz_nmm < 0.0)
        .ok_or("引張側の段別配筋を確認できません")?;
    let at_mm2 = props.at;
    let depth_mm = props.d;
    let geometry_limit_mm2 = 0.004 * b * depth_mm;
    if !at_mm2.is_finite()
        || at_mm2 <= 0.0
        || !geometry_limit_mm2.is_finite()
        || geometry_limit_mm2 <= 0.0
    {
        return Err("引張鉄筋量または有効せいを確定できません");
    }
    if at_mm2 >= geometry_limit_mm2 {
        return Ok((at_mm2, geometry_limit_mm2, true));
    }

    let rebar_material = main.ok_or("主筋材料が未割当です")?;
    if main_rebar_category_issue(Some(rebar_material)).is_some() {
        return Err("入力から主筋の材料を確認できません");
    }
    let ft = main_rebar_allowable_tension(
        Some(rebar_material),
        rebar.main_dia.designation_or_diameter_mm(),
        true,
    )
    .ok_or("主筋の長期許容引張応力度を確認できません")?;
    let mat = sec
        .material
        .and_then(material)
        .ok_or("コンクリート材料が未割当です")?;
    let fc_raw = mat
        .fc
        .filter(|fc| fc.is_finite() && *fc > 0.0)
        .ok_or("コンクリートの設計基準強度を確認できません")?;
    let allow = super::rc_allow(fc_raw, mat.concrete_class, None, true);
    let (flexure, _) = super::beam_flexure::flexure_at(forces, ctx, shape, &allow)?;
    let mz_nmm = mz_nmm.abs();
    let tension_group_mm2 = flexure.tension_area_mm2();
    let approximate_mm2 = mz_nmm / (ft * (7.0 / 8.0) * flexure.effective_depth_mm());
    if flexure
        .capacity(1.0, ft)
        .is_some_and(|moment| moment.uses_lever_arm)
        && flexure
            .capacity(approximate_mm2 / tension_group_mm2, ft)
            .is_some_and(|moment| moment.uses_lever_arm && capacity_reaches(moment.ma, mz_nmm))
    {
        return Ok((
            at_mm2,
            geometry_limit_mm2.min((4.0 / 3.0) * approximate_mm2),
            false,
        ));
    }

    let exact_capacity = |area_mm2: f64| {
        flexure
            .exact_capacity(area_mm2 / tension_group_mm2, ft)
            .map(|moment| moment.ma)
            .ok_or("引張鉄筋量を変えた断面の許容曲げを算定できません")
    };
    let mut upper_mm2 = 0.75 * geometry_limit_mm2;
    if !capacity_reaches(exact_capacity(upper_mm2)?, mz_nmm) {
        return Ok((at_mm2, geometry_limit_mm2, false));
    }
    let mut lower_mm2 = 0.0;
    for _ in 0..48 {
        let mid_mm2 = f64::midpoint(lower_mm2, upper_mm2);
        if capacity_reaches(exact_capacity(mid_mm2)?, mz_nmm) {
            upper_mm2 = mid_mm2;
        } else {
            lower_mm2 = mid_mm2;
        }
    }
    Ok((
        at_mm2,
        geometry_limit_mm2.min((4.0 / 3.0) * upper_mm2),
        false,
    ))
}

fn capacity_reaches(capacity_nmm: f64, demand_nmm: f64) -> bool {
    capacity_nmm + 64.0 * f64::EPSILON * demand_nmm >= demand_nmm
}

impl ColumnProps {
    pub(super) fn member_provisions(&self, mat: &Material, ctx: &DesignCtx) -> ProvisionCheck {
        let length_mm = ctx.clear_length.filter(|&l| l > 1e-9).unwrap_or(ctx.length);
        self.provisions_at_length(mat.concrete_class, length_mm)
    }

    fn provisions_at_length(
        &self,
        concrete_class: ConcreteClass,
        length_mm: f64,
    ) -> ProvisionCheck {
        let mut errors = cover_errors(self.strong.cover);
        let mut warnings = Vec::new();
        let min_bars = if self.is_circle { 8 } else { 4 };
        if self.main_count < min_bars {
            errors.push(format!(
                "主筋全本数 {} < 最小 {min_bars}（入力エラー）",
                self.main_count
            ));
        }

        if self.strong.shear_pitch > 100.0 + 1e-9 {
            errors.push(format!(
                "帯筋間隔 {:.0} mm > 100 mm（入力エラー）",
                self.strong.shear_pitch
            ));
        }

        if self.min_width_mm > 0.0 && length_mm > 0.0 {
            let ratio = self.min_width_mm / length_mm;
            let lim = match concrete_class {
                ConcreteClass::Normal | ConcreteClass::UserDefined => 1.0 / 15.0,
                ConcreteClass::Lightweight1 | ConcreteClass::Lightweight2 => 1.0 / 10.0,
            };
            if ratio + 1e-12 < lim {
                warnings.push(sepika_core::diagnostic::Diagnostic::warning(
                    "D07017",
                    format!("最小径/支点間距離={:.4} < {:.4}", ratio, lim),
                ));
            }
        }

        if self.gross_area_mm2 > 0.0 {
            let pg = self.strong.ag / self.gross_area_mm2;
            if pg + 1e-12 < 0.008 {
                warnings.push(sepika_core::diagnostic::Diagnostic::warning(
                    "D07018",
                    format!("主筋比 pg={:.3}% < 0.8%", pg * 100.0),
                ));
            }
        }

        let pw_min = self.strong.pw.min(self.weak.pw);
        if pw_min + 1e-12 < 0.002 {
            warnings.push(sepika_core::diagnostic::Diagnostic::warning(
                "D07019",
                format!("pw={:.4} < 0.2%（ルート未連動・下限 0.2%）", pw_min),
            ));
        }

        ProvisionCheck { errors, warnings }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc::tests::{make_material, rc_rect_shape};

    #[test]
    fn beam_cover_error_and_pitch_error() {
        use sepika_core::section_shape::{BeamStirrup, RcBeamRebar};

        let shape = SectionShape::RcBeamRect {
            b: 300.0,
            d: 600.0,
            rebar: RcBeamRebar {
                main_dia: RebarSize::Standard(StandardRebar::D13),
                top: vec![2],
                bottom: vec![2],
                cover: 20.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::Standard(StandardRebar::D10),
                    pitch: 400.0,
                    legs: 2,
                },
            },
        };
        let provisions = beam_provisions(&shape, true).unwrap();
        let errors = provisions.determined.errors;
        assert!(errors.iter().any(|error| error.contains("かぶり")));
        assert!(errors
            .iter()
            .any(|error| error.contains("250.0 mm（RC規準")));
        assert!(!errors.iter().any(|error| error.contains("令78条")));
        assert!(errors.iter().any(|error| error.contains("pw=0.1189%")));
        assert!(provisions.unverified.is_empty());
    }

    #[test]
    fn column_pw_uses_min_of_both_widths() {
        let mat = make_material(24.0, "SD345");
        for (b_mm, d_mm, pitch_mm, expected) in [
            (800., 400., 250., "pw=0.0008"),
            (800., 400., 100., "pw=0.0020"),
            (400., 800., 100., "pw=0.0020"),
        ] {
            let shape = rc_rect_shape(b_mm, d_mm, 4, 22., 1, 40., 10., pitch_mm, 2);
            let p = column_provisions_at_length(&shape, &mat, 4000.).unwrap();
            assert!(
                p.warnings
                    .iter()
                    .any(|w| w.contains(expected) && w.contains("0.2%")),
                "{b_mm}×{d_mm}, 間隔 {pitch_mm} mm: {:?}",
                p.warnings
            );
        }
    }

    #[test]
    fn column_slenderness_uses_passed_span_length() {
        let mat = make_material(24.0, "SD345");
        let shape = rc_rect_shape(400., 400., 6, 22., 1, 40., 10., 100., 2);
        for (length_mm, warn) in [(7000., true), (6000., false), (5000., false)] {
            let p = column_provisions_at_length(&shape, &mat, length_mm).unwrap();
            assert_eq!(
                p.warnings.iter().any(|w| w.contains("最小径/支点間距離")),
                warn,
                "{length_mm} mm"
            );
        }
    }
}
