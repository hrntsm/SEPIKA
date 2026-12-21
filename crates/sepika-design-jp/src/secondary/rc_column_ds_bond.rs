use crate::ultimate::{
    RcUltimateBondAxis, RcUltimateBondBar, RcUltimateBondInput, RcUltimateBondStress,
};
use sepika_core::material_grade::rc_standard_deformed_rebar_fy;
use sepika_core::model::Material;
use sepika_core::rc_rebar_geom::RectEdge;
use sepika_core::section_shape::RcRectColumnRebar;
use sepika_core::units::ConcreteClass;

/// 同じDs評価点・曲げ方向で付着割裂を照査する矩形RC柱。寸法は [mm]、Fcは [N/mm²]。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsBondSection<'a> {
    pub clear_span_mm: f64,
    pub rebar: &'a RcRectColumnRebar,
    pub width_mm: f64,
    pub depth_mm: f64,
    pub axis: RcUltimateBondAxis,
    pub fc_mpa: f64,
    pub concrete_class: ConcreteClass,
    pub main_rebar_material: Option<&'a Material>,
}

/// 主筋一段を代表する付着照査入力。段番号は縁から0始まり。割裂面の最不利条件を用いる。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsBondLayer {
    pub edge: RectEdge,
    pub layer_index: usize,
    pub bar_count: u32,
    pub input: RcUltimateBondInput,
}

/// 付着割裂破壊の確認方法と判定。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RcColumnDsBondStatus {
    DetailedSatisfied,
    Unsatisfied,
    RequiresSeparateCheck,
}

/// 結果と支配段。応力度・強度は [N/mm²]。理由は判定を制限した条件を示す。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsBondResult {
    pub status: RcColumnDsBondStatus,
    pub reason: Option<&'static str>,
    pub controlling_layer: Option<RcColumnDsBondLayerResult>,
}

/// 検討した辺・段における付着応力度・強度。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnDsBondLayerResult {
    pub edge: RectEdge,
    pub layer_index: usize,
    pub stress: RcUltimateBondStress,
}

/// 外周一段の矩形通し筋。四隅は引張面に含め、直交辺の中間筋を内段として照査する。
/// 一端降伏・他端弾性を確認できない場合は両端降伏を仮定する。
pub fn automatic_column_bond(
    section: RcColumnDsBondSection<'_>,
    one_end_elastic: bool,
) -> Result<RcColumnDsBondResult, &'static str> {
    use crate::ultimate::{
        RcUltimateBondConfinement, RcUltimateBondPlacement, RcUltimateBondTransverseRebar,
        RcUltimateThroughBarYield,
    };
    let r = section.rebar;
    let ([nx], [ny]) = (r.x.as_slice(), r.y.as_slice()) else {
        return Err("外周一段の柱主筋が必要です");
    };
    let (b, d) = (section.width_mm, section.depth_mm);
    let bars = r
        .bar_positions(b, d)
        .map_err(|_| "柱主筋を配置できません")?;
    if *nx < 2 || *ny < 2 || bars.len() != 2 * (*nx + *ny - 2) as usize {
        return Err("外周の通し筋本数を確認できません");
    }
    let mat = section
        .main_rebar_material
        .ok_or("柱主筋材料が未設定です")?;
    let fy = rc_standard_deformed_rebar_fy(mat, r.main_dia).ok_or("規格主筋ではありません")?
        * sepika_core::material_grade::material_strength_factor_main_rebar(mat);
    let strong = matches!(section.axis, RcUltimateBondAxis::Strong);
    let cover = r.first_layer_mm();
    let depth_mm = if strong { d } else { b };
    let diameter_mm = r.main_dia.designation_or_diameter_mm();
    let mut governing: Option<RcColumnDsBondLayerResult> = None;
    let rows = [
        (
            [RectEdge::Top, RectEdge::Bottom],
            *nx,
            b,
            r.aw_x_mm2(),
            strong,
        ),
        (
            [RectEdge::Left, RectEdge::Right],
            *ny,
            d,
            r.aw_y_mm2(),
            !strong,
        ),
    ];
    for (edges, count, width_mm, area_mm2, outer) in rows {
        if !outer && count == 2 {
            continue;
        }
        let pitch_mm = (width_mm - 2. * cover) / f64::from(count - 1);
        // 側面筋も同じ引張面の有効せいとし、内段だけ付着長さを延ばさない。
        let effective_depth_mm = depth_mm - cover;
        if section.clear_span_mm.is_finite()
            && section.clear_span_mm > 0.
            && section.clear_span_mm <= effective_depth_mm
        {
            return Ok(RcColumnDsBondResult {
                status: RcColumnDsBondStatus::Unsatisfied,
                reason: Some("付着に使える内法長さが有効せい以下です"),
                controlling_layer: None,
            });
        }
        let input = RcUltimateBondInput {
            bar: RcUltimateBondBar::Through {
                clear_span_mm: section.clear_span_mm,
                cutoff_unnecessary_distance_mm: None,
                yielding: if one_end_elastic {
                    RcUltimateThroughBarYield::OneEndWithOtherElastic
                } else {
                    RcUltimateThroughBarYield::BothEnds
                },
            },
            axis: section.axis,
            bar_designation_mm: diameter_mm,
            effective_depth_mm,
            design_yield_stress_mpa: Some(fy),
            placement: RcUltimateBondPlacement::Other,
            confinement: Some(RcUltimateBondConfinement {
                clear_spacing_mm: pitch_mm - diameter_mm,
                minimum_cover_mm: r.cover,
                splitting_plane_bar_count: count,
                transverse_rebar: Some(RcUltimateBondTransverseRebar {
                    area_mm2,
                    spacing_mm: r.hoop.pitch,
                }),
            }),
        };
        let (stress, _) = input.check_column_layer(
            section.fc_mpa,
            section.concrete_class,
            effective_depth_mm,
            outer,
        )?;
        let stress = stress?;
        // 対称な両辺は同じ応力度と強度になる。
        if governing.is_none_or(|old| stress.margin() < old.stress.margin()) {
            governing = Some(RcColumnDsBondLayerResult {
                edge: edges[0],
                layer_index: usize::from(!outer),
                stress,
            });
        }
    }
    let failed = governing.is_some_and(|v| v.stress.demand_mpa > v.stress.capacity_mpa);
    Ok(RcColumnDsBondResult {
        status: if failed {
            RcColumnDsBondStatus::Unsatisfied
        } else {
            RcColumnDsBondStatus::DetailedSatisfied
        },
        reason: failed.then_some("付着応力度が付着割裂強度を超えています"),
        controlling_layer: governing,
    })
}

/// 矩形RC柱の一方向で、確認できた全段について付着割裂を照査する。
/// 部材種別表の引張鉄筋比をFA相当として扱える結果は `DetailedSatisfied`。
pub fn check_rc_column_ds_bond(
    section: RcColumnDsBondSection<'_>,
    layers: &[RcColumnDsBondLayer],
) -> RcColumnDsBondResult {
    use RcColumnDsBondStatus::{DetailedSatisfied, RequiresSeparateCheck, Unsatisfied};
    let result = |status, reason| RcColumnDsBondResult {
        status,
        reason,
        controlling_layer: None,
    };
    if !(section.clear_span_mm.is_finite() && section.clear_span_mm > 0.0) {
        return result(
            RequiresSeparateCheck,
            Some("付着照査に必要な内法長さを確認できません"),
        );
    }
    let bars = match section
        .rebar
        .bar_positions(section.width_mm, section.depth_mm)
    {
        Ok(bars) if !bars.is_empty() => bars,
        _ => {
            return result(
                RequiresSeparateCheck,
                Some("矩形RC柱の主筋の配置を確認できません"),
            )
        }
    };
    let nominal_yield_mpa = section
        .main_rebar_material
        .and_then(|material| rc_standard_deformed_rebar_fy(material, section.rebar.main_dia));
    let (edges, counts) = match section.axis {
        RcUltimateBondAxis::Strong => ([RectEdge::Top, RectEdge::Bottom], &section.rebar.x),
        RcUltimateBondAxis::Weak => ([RectEdge::Left, RectEdge::Right], &section.rebar.y),
    };
    let declared_bar_count = 2 * counts.iter().map(|&count| count as usize).sum::<usize>();
    let mut unverified = (declared_bar_count != bars.len())
        .then_some("検討方向の配筋段に含まれない側面の主筋は別途照査してください");
    if layers
        .iter()
        .any(|layer| !edges.contains(&layer.edge) || layer.layer_index >= counts.len())
    {
        unverified.get_or_insert("付着照査の検討方向または段番号がモデルと一致しません");
    }

    let mut controlling_layer: Option<RcColumnDsBondLayerResult> = None;
    let mut failure_reason = None;
    for edge in edges {
        let depth_mm = section
            .rebar
            .edge_steel_all_layers(edge, section.width_mm, section.depth_mm)
            .effective_depth_mm;
        let layer_inputs = || layers.iter().filter(|layer| layer.edge == edge);
        let cutoff_distance_mm = layer_inputs()
            .filter_map(|layer| match layer.input.bar {
                RcUltimateBondBar::Cutoff {
                    unnecessary_distance_mm,
                    ..
                } => Some(unnecessary_distance_mm),
                RcUltimateBondBar::Through { .. } => None,
            })
            .reduce(f64::max);
        for (layer_index, &bar_count) in counts.iter().enumerate() {
            let inputs = || layer_inputs().filter(|layer| layer.layer_index == layer_index);
            let mut through = None;
            let mut cutoff = None;
            let mut complete = true;
            for layer in inputs() {
                let group = match layer.input.bar {
                    RcUltimateBondBar::Through { .. } => &mut through,
                    RcUltimateBondBar::Cutoff { .. } => &mut cutoff,
                };
                if layer.bar_count == 0 || group.replace(layer.bar_count).is_some() {
                    complete = false;
                }
            }
            if !complete || through.unwrap_or(0).checked_add(cutoff.unwrap_or(0)) != Some(bar_count)
            {
                unverified.get_or_insert("通し筋と打切り筋を両面の全段で重複なく確認できません");
                continue;
            }
            for layer in inputs() {
                let check = check_layer(
                    section,
                    layer,
                    cutoff_distance_mm,
                    nominal_yield_mpa,
                    depth_mm,
                );
                let (stress, development_length_ok) = match check {
                    Ok(check) => check,
                    Err(reason) => {
                        unverified.get_or_insert(reason);
                        continue;
                    }
                };
                if development_length_ok == Some(false) {
                    failure_reason = Some("カットオフ筋の必要な付着長さが不足しています");
                }
                let stress = match stress {
                    Ok(stress) => stress,
                    Err(reason) => {
                        unverified.get_or_insert(reason);
                        continue;
                    }
                };
                if stress.demand_mpa > stress.capacity_mpa {
                    failure_reason.get_or_insert("付着応力度が付着割裂強度を超えています");
                }
                if controlling_layer.is_none_or(|previous| {
                    stress.demand_mpa / stress.capacity_mpa
                        > previous.stress.demand_mpa / previous.stress.capacity_mpa
                }) {
                    controlling_layer = Some(RcColumnDsBondLayerResult {
                        edge,
                        layer_index,
                        stress,
                    });
                }
            }
        }
    }
    let status = if failure_reason.is_some() {
        Unsatisfied
    } else if unverified.is_some() {
        RequiresSeparateCheck
    } else {
        DetailedSatisfied
    };
    RcColumnDsBondResult {
        status,
        reason: failure_reason.or(unverified),
        controlling_layer,
    }
}

fn check_layer(
    section: RcColumnDsBondSection<'_>,
    layer: &RcColumnDsBondLayer,
    cutoff_distance_mm: Option<f64>,
    nominal_yield_mpa: Option<f64>,
    depth_mm: f64,
) -> Result<(Result<RcUltimateBondStress, &'static str>, Option<bool>), &'static str> {
    let input = layer.input;
    let diameter_mm = section.rebar.main_dia.designation_or_diameter_mm();
    if input.axis != section.axis || input.bar_designation_mm != diameter_mm {
        return Err("付着照査の曲げ軸・主筋本数または径がモデルと一致しません");
    }
    let close = |value: f64, model: f64| (value - model).abs() <= 1e-9 * model;
    if !close(input.effective_depth_mm, depth_mm) {
        return Err("付着照査の有効せいがモデルと一致しません");
    }
    let clear_span_mm = match input.bar {
        RcUltimateBondBar::Through {
            clear_span_mm,
            cutoff_unnecessary_distance_mm,
            ..
        } => {
            if cutoff_unnecessary_distance_mm != cutoff_distance_mm {
                return Err("通し筋の付着長さに反映するカットオフ筋の不要断面を確認できません");
            }
            clear_span_mm
        }
        RcUltimateBondBar::Cutoff { clear_span_mm, .. } => clear_span_mm,
    };
    if !close(clear_span_mm, section.clear_span_mm) {
        return Err("付着照査の内法長さがモデルと一致しません");
    }
    let (stress, length_ok) = input.check_column_layer(
        section.fc_mpa,
        section.concrete_class,
        depth_mm,
        layer.layer_index == 0,
    )?;
    let stress = match (nominal_yield_mpa, input.design_yield_stress_mpa) {
        (None, _) => Err("付着照査に必要な標準異形鉄筋と材料の組合せを確認できません"),
        (Some(fy), Some(value)) if value.is_finite() && value >= fy => stress,
        _ => Err("付着照査の設計用降伏応力度が主筋の規格降伏強度以上と確認できません"),
    };
    Ok((stress, length_ok))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ultimate::{
        RcUltimateBondConfinement, RcUltimateBondPlacement, RcUltimateThroughBarYield,
    };
    use approx::assert_relative_eq;
    use sepika_core::ids::MaterialId;
    use sepika_core::model::MaterialCategory;
    use sepika_core::section_shape::{RebarSize, RectColumnHoop, StandardRebar};

    fn rebar() -> RcRectColumnRebar {
        RcRectColumnRebar {
            main_dia: RebarSize::Standard(StandardRebar::D19),
            x: vec![2, 2],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: RebarSize::Standard(StandardRebar::D10),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        }
    }

    fn steel() -> Material {
        Material {
            id: MaterialId(1),
            name: "SD345".into(),
            category: MaterialCategory::Rebar,
            young: 205_000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(345.0),
            concrete_class: ConcreteClass::Normal,
            strength_factor: None,
        }
    }

    #[test]
    fn 外周一段で側面筋を含め両端降伏と他端弾性を区別する() {
        let mut r = rebar();
        r.x = vec![3];
        r.y = vec![5];
        r.main_dia = RebarSize::Standard(StandardRebar::D22);
        r.hoop.dia = RebarSize::Standard(StandardRebar::D13);
        r.hoop.pitch = 100.;
        r.cover = 40.;
        let material = steel();
        let section = RcColumnDsBondSection {
            width_mm: 600.,
            depth_mm: 600.,
            clear_span_mm: 2100.,
            rebar: &r,
            fc_mpa: 21.,
            concrete_class: ConcreteClass::Normal,
            axis: RcUltimateBondAxis::Strong,
            main_rebar_material: Some(&material),
        };
        let both = automatic_column_bond(section, false).unwrap();
        let side = both.controlling_layer.unwrap();
        assert_eq!(side.edge, RectEdge::Left);
        assert_eq!(side.layer_index, 1);
        assert_relative_eq!(side.stress.capacity_mpa, 1.91066, epsilon = 0.00001);
        assert_eq!(both.status, RcColumnDsBondStatus::Unsatisfied);
        assert_eq!(
            automatic_column_bond(section, true).unwrap().status,
            RcColumnDsBondStatus::DetailedSatisfied
        );
        assert_eq!(
            automatic_column_bond(
                RcColumnDsBondSection {
                    clear_span_mm: 532.,
                    ..section
                },
                true
            )
            .unwrap()
            .status,
            RcColumnDsBondStatus::Unsatisfied
        );
    }

    #[test]
    fn 構造規定と経路最大圧縮力で柱の適用範囲を確認する() {
        use super::super::{
            rc_column_ds::check_column_compression, rc_column_shape::ColumnRankShape,
        };
        use sepika_core::section_shape::SectionShape;
        let mut r = rebar();
        r.x = vec![3];
        r.y = vec![3];
        r.main_dia = RebarSize::Standard(StandardRebar::D22);
        r.hoop.dia = RebarSize::Standard(StandardRebar::D13);
        r.hoop.pitch = 100.;
        r.cover = 40.;
        let mat = Material {
            category: MaterialCategory::Concrete,
            fc: Some(21.),
            young: 23000.,
            ..steel()
        };
        let section = ColumnRankShape {
            column_side_mm: Ok(3000.),
            envelope_mm: 3000.,
            body_depth_mm: 600.,
            body_width_mm: 600.,
            circular: false,
            wings: Default::default(),
            wing_steel_mpa: Default::default(),
            method: Default::default(),
        };
        let check = |rebar: RcRectColumnRebar, n| {
            check_column_compression(
                &SectionShape::RcColumnRect {
                    b: 600.,
                    d: 600.,
                    rebar,
                },
                &mat,
                &steel(),
                true,
                &section,
                3000.,
                n,
            )
        };
        // 8本中6本が中心から232mm、残りの2本が中立軸上。
        assert_relative_eq!(
            check(r.clone(), 2627855.).unwrap(),
            2627856.,
            epsilon = 0.01
        );
        assert!(check(r.clone(), 2627857.).is_err());
        r.hoop.pitch = 101.;
        assert!(check(r, 0.).is_err());
    }
    fn evaluate(clear_span_mm: f64, omit_bottom_inner: bool) -> RcColumnDsBondResult {
        evaluate_with_yield(
            clear_span_mm,
            omit_bottom_inner,
            RcUltimateThroughBarYield::BothEnds,
        )
    }

    fn evaluate_with_yield(
        clear_span_mm: f64,
        omit_bottom_inner: bool,
        yielding: RcUltimateThroughBarYield,
    ) -> RcColumnDsBondResult {
        let rebar = rebar();
        let material = steel();
        let input = RcUltimateBondInput {
            bar: RcUltimateBondBar::Through {
                clear_span_mm,
                cutoff_unnecessary_distance_mm: None,
                yielding,
            },
            axis: RcUltimateBondAxis::Strong,
            bar_designation_mm: 19.0,
            effective_depth_mm: 411.0,
            design_yield_stress_mpa: Some(345.0),
            placement: RcUltimateBondPlacement::Other,
            confinement: Some(RcUltimateBondConfinement {
                clear_spacing_mm: 60.0,
                minimum_cover_mm: 40.0,
                splitting_plane_bar_count: 2,
                transverse_rebar: None,
            }),
        };
        let layers = [RectEdge::Top, RectEdge::Bottom]
            .into_iter()
            .flat_map(|edge| {
                (0..2).map(move |layer_index| RcColumnDsBondLayer {
                    edge,
                    layer_index,
                    bar_count: 2,
                    input,
                })
            })
            .collect::<Vec<_>>();
        check_rc_column_ds_bond(
            RcColumnDsBondSection {
                clear_span_mm,
                rebar: &rebar,
                width_mm: 500.0,
                depth_mm: 500.0,
                axis: RcUltimateBondAxis::Strong,
                fc_mpa: 24.0,
                concrete_class: ConcreteClass::Normal,
                main_rebar_material: Some(&material),
            },
            if omit_bottom_inner {
                &layers[..3]
            } else {
                &layers
            },
        )
    }

    #[test]
    fn inner_layer_can_fail_although_outer_layer_passes() {
        // 外段は1.740 ≤ 2.021 N/mm²、内段は1.305 > 1.213 N/mm²。
        let result = evaluate(2300.0, false);
        assert_eq!(result.status, RcColumnDsBondStatus::Unsatisfied);
        let inner = result.controlling_layer.unwrap();
        assert_eq!(inner.layer_index, 1);
        assert_relative_eq!(inner.stress.demand_mpa, 1.301_283_748_014_822_7);
        assert_relative_eq!(inner.stress.capacity_mpa, 1.212_631_578_947_368_5);
    }

    #[test]
    fn one_yielding_end_with_other_elastic_uses_the_same_demand_factor_for_all_layers() {
        let result = evaluate_with_yield(
            2300.0,
            false,
            RcUltimateThroughBarYield::OneEndWithOtherElastic,
        );
        assert_eq!(result.status, RcColumnDsBondStatus::DetailedSatisfied);
        let inner = result.controlling_layer.unwrap();
        assert_eq!(inner.layer_index, 1);
        assert_relative_eq!(inner.stress.demand_mpa, 0.867_522_498_676_548_5);
    }

    #[test]
    fn detailed_satisfaction_requires_every_layer_and_retains_independent_failure() {
        // 全段重心による共通のdでは適合し、最外段のdでは1.223 N/mm²となり不適合。
        let result = evaluate(2450.0, false);
        assert_eq!(result.status, RcColumnDsBondStatus::DetailedSatisfied);
        assert_relative_eq!(
            result.controlling_layer.unwrap().stress.demand_mpa,
            1.205_554_193_231_976_4
        );
        assert_eq!(
            evaluate(2450.0, true).status,
            RcColumnDsBondStatus::RequiresSeparateCheck
        );
        assert_eq!(
            evaluate(2300.0, true).status,
            RcColumnDsBondStatus::Unsatisfied
        );
    }
}
