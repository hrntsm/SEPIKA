use super::*;
use sepika_app::{
    app::frame_review::PreparedSegment,
    model::{Model, RcFrameShearArea},
};

// 入力欄と同じ順。断面性能表の y・z は要素局所軸と逆になる。
const COMPONENTS: [(&str, &str, &str, &str); 6] = [
    ("EIz", "Iz", "曲げ z 軸・y 変位", "N·mm²"),
    ("EIy", "Iy", "曲げ y 軸・z 変位", "N·mm²"),
    ("GAy", "Asy", "せん断 y 方向", "N"),
    ("GAz", "Asz", "せん断 z 方向", "N"),
    ("EA", "A", "軸方向", "N"),
    ("GJ", "J", "ねじり x 軸", "N·mm²"),
];
const AXIAL: usize = 4;

fn number(value: f64) -> String {
    let plain = value.to_string();
    if plain.len() > 10 || (value != 0. && value.abs() < 0.0001) {
        format!("{value:.5e}")
    } else {
        plain
    }
}

pub(super) struct Comparison {
    component: usize,
    maximum: f64,
}

impl Comparison {
    pub(super) fn new(parts: &[PreparedSegment], component: usize) -> Option<Self> {
        if parts.len() < 2 {
            return None;
        }
        let maximum = parts
            .iter()
            .filter_map(|p| p.beam.as_ref())
            .map(|b| b.rigidities[component])
            .fold(0., f64::max);
        (maximum > 0. && maximum.is_finite()).then_some(Self { component, maximum })
    }

    pub(super) fn caption(&self) -> String {
        format!("{}　同じ部材の最大値を基準", COMPONENTS[self.component].0)
    }

    fn fraction(&self, value: f64) -> f32 {
        (value / self.maximum) as f32
    }

    pub(super) fn bar(&self, part: &PreparedSegment, width: f32, c: Colors) -> Div {
        let Some(beam) = &part.beam else { return div() };
        let value = beam.rigidities[self.component];
        let (name, _, _, unit) = COMPONENTS[self.component];
        div()
            .mb(px(4.))
            .text_size(px(12.))
            .child(
                row()
                    .child(name)
                    .child(spacer())
                    .child(format!("{} {unit}", number(value))),
            )
            .child(
                div()
                    .h(px(5.))
                    .w(px(width))
                    .rounded(px(3.))
                    .bg(rgb(c.rail))
                    .child(
                        div()
                            .w(px(width * self.fraction(value)))
                            .h(px(5.))
                            .rounded(px(3.))
                            .bg(rgb(c.accent)),
                    ),
            )
    }
}

pub(in crate::ui) fn report(part: &PreparedSegment, model: &Model, k: usize) -> String {
    let k = if part.beam.is_some() { k } else { AXIAL };
    format!(
        "材端解放・剛域変換前\n{}",
        details(part, model, k).join("\n")
    )
}

fn details(part: &PreparedSegment, model: &Model, k: usize) -> Vec<String> {
    let (component, property, direction, unit) = COMPONENTS[k];
    let mut lines = vec![format!("{component}　{direction}")];
    let member = part.segment.member;
    if let Some(element) = model.element(member) {
        if let Some(section) = model.element_section(element) {
            lines.push(format!("断面　{}", section.name));
        }
        if let Some(material) = model.element_material(element) {
            lines.push(format!("材料　{}", material.name));
        }
    }
    let axial = if let Some(beam) = &part.beam {
        let steps = &beam.steps;
        let basis = &steps.basis;
        let prop_unit = if matches!(k, 0 | 1 | 5) {
            "mm⁴"
        } else {
            "mm²"
        };
        lines.push(format!("局所 {property}（{prop_unit}）"));
        if k < AXIAL {
            lines.push(format!("断面表の {} に対応", ["Iy", "Iz", "Asz", "Asy"][k]));
        }
        lines.push(format!("原断面　{}", number(basis.section[k])));
        if k == 0 && model.is_girder(member) {
            let slab = model.girder_slab(member);
            let mode = if slab.bending_factor.is_some() {
                "直接"
            } else {
                "既定"
            };
            let side = crate::editing::frame::slab_name(slab.sides);
            lines.push(format!(
                "床板 {side}（{mode}）×{}",
                stiffness(basis.factors.slab)
            ));
            if slab.sides.is_some() {
                lines.push(format!("床板反映後　{}", number(basis.slab_iz_mm4)));
            }
        }
        if steps.composite_index() == Some(k) {
            lines.push(format!(
                "壁上下梁 一体断面　{}",
                number(basis.wall_girder[k])
            ));
        } else if basis.factors.wall_girder != 1. {
            lines.push(format!(
                "壁上下梁 ×{}",
                stiffness(basis.factors.wall_girder)
            ));
            lines.push(format!("壁上下梁反映後　{}", number(basis.wall_girder[k])));
        }
        if k < AXIAL {
            let plane = k % 2;
            if k < 2 {
                if let Some(method) = basis.misc_bending[plane] {
                    lines.push(format!("雑壁　{}", method.label()));
                }
            } else if basis.bare_shear[plane] {
                lines.push(RcFrameShearArea::BareRectangle.label().into());
            } else if basis.misc_shear_energy[plane] {
                lines.push(RcFrameShearArea::StrainEnergy.label().into());
            } else if basis.misc_bending[plane].is_some() {
                lines.push("雑壁のせん断有効断面積を加算".into());
            }
            let source = if model.slit_factors(member)[plane].is_some() {
                "指定"
            } else {
                "JSCA式"
            };
            let index = k / 2;
            if let Some(pair) = basis.slit[plane] {
                lines.push(format!("完全スリット {source} ×{}", stiffness(pair[index])));
            }
            lines.push(format!("元材　{}", number(steps.original_member[k])));
            if let Some(pair) = steps.strips[plane] {
                lines.push(format!("分割壁 {source} ×{}", stiffness(pair[index])));
                lines.push(format!("取付区間　{}", number(steps.before_individual[k])));
            } else if part.segment.wall_planes[plane] {
                lines.push("分割壁の追加倍率なし".into());
            }
        } else if k == AXIAL && basis.misc_bending.iter().any(Option::is_some) {
            lines.push(
                if basis.exclude_wings {
                    "袖壁を軸剛性から除外"
                } else {
                    "雑壁の面積を加算"
                }
                .into(),
            );
            lines.push(format!("元材　{}", number(steps.original_member[k])));
        }
        lines.push(format!("個別倍率　×{}", stiffness(steps.individual[k])));
        lines.push(format!("採用 {property}　{}", number(beam.effective[k])));
        if matches!(k, 2 | 3 | 5) {
            lines.push(format!("G　{} N/mm²", number(beam.shear_n_mm2)));
        } else {
            lines.push(format!("E　{} N/mm²", number(beam.axial.young_n_mm2)));
        }
        lines.push(format!(
            "{component}　{} {unit}",
            number(beam.rigidities[k])
        ));
        if beam.wall_release_yz.is_some() {
            lines.push("壁側柱の面内解放前".into());
        }
        &beam.axial
    } else if let Some(brace) = &part.brace {
        lines.push(format!("A　{} mm²", number(brace.area_mm2)));
        lines.push(format!("E　{} N/mm²", number(brace.young_n_mm2)));
        lines.push(format!("EA　{} N", number(brace.ea_n)));
        brace
    } else {
        return vec!["部材剛性の対象外".into()];
    };
    if k == AXIAL && axial.long_factor != 1. {
        lines.push(format!("長期軸力無効化　×{}", stiffness(axial.long_factor)));
        lines.push(format!("長期 EA　{} N", number(axial.long_ea_n)));
    }
    lines
}

impl Controls<'_, '_> {
    pub(super) fn rigidity(&self, part: &PreparedSegment, j: usize, selected: usize) -> Div {
        let k = if part.beam.is_some() { selected } else { AXIAL };
        let mut panel = div()
            .mt(px(5.))
            .text_size(px(12.))
            .child(bold(format!("区間 {}　部材剛性", j + 1)))
            .child(div().child("材端解放・剛域変換前"));
        for (index, (name, _, _, unit)) in COMPONENTS.into_iter().enumerate() {
            let value = match (&part.beam, &part.brace) {
                (Some(b), _) => b.rigidities[index],
                (_, Some(b)) if index == AXIAL => b.ea_n,
                _ => continue,
            };
            panel = panel.child(
                self.button(name, Action::Rigidity(Some(index)), k == index)
                    .px(px(4.))
                    .w_full()
                    .child(spacer())
                    .child(format!("{} {unit}", number(value))),
            );
        }
        if let Some(a) = part
            .beam
            .as_ref()
            .map(|b| &b.axial)
            .or(part.brace.as_deref())
            && a.long_factor != 1.
        {
            panel = panel.child(
                row()
                    .bg(rgb(self.c.mint))
                    .px(px(4.))
                    .child("長期 EA")
                    .child(spacer())
                    .child(format!("{} N", number(a.long_ea_n))),
            );
        }
        panel.child(
            div()
                .bg(rgb(self.c.rail))
                .rounded(px(6.))
                .p(px(5.))
                .mt(px(4.))
                .children(
                    details(part, self.s.project.model(), k)
                        .into_iter()
                        .map(|line| div().child(line)),
                ),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_app::model::{ElasticMember, FrameSectionUse};

    #[test]
    fn 区間の比較棒は同じ部材の最大値を基準にゼロから描く() {
        let chart = Comparison {
            component: 0,
            maximum: 3.6e14,
        };
        assert_eq!(chart.fraction(0.), 0.);
        assert_eq!(chart.fraction(1.8e14), 0.5);
        assert_eq!(chart.fraction(3.6e14), 1.);
    }

    #[test]
    fn 柱の個別倍率と長期軸力無効化を区別し剛性と断面性能に単位を付ける() {
        let mut project = Project::example();
        let mut model = project.model().clone();
        let id = model
            .elements
            .iter()
            .find(|e| {
                model
                    .element_section(e)
                    .is_some_and(|sec| sec.frame_use == Some(FrameSectionUse::Column))
            })
            .unwrap()
            .id;
        let mut elastic = ElasticMember::new(id);
        elastic.factors = [1.25, 1., 1., 1., 2., 1.];
        model.elastic_members.push(elastic);
        model.stress_cfg.no_long_axial_column = true;
        assert!(project.session.load_model(model));
        let frame = project.session.frame_review_task(None, 1., true)()
            .prepared
            .unwrap()
            .unwrap();
        let part = &frame.segments(id).unwrap()[0];
        let rows = |k| details(part, project.model(), k).join("\n");
        let axial = rows(4);
        assert!(axial.contains("個別倍率　×2"));
        assert!(axial.contains("長期軸力無効化　×1e-6"));
        assert!(axial.contains("長期 EA　"));
        let bending = rows(0);
        assert!(bending.contains("局所 Iz（mm⁴）"));
        assert!(bending.contains("個別倍率　×1.25"));
        assert!(bending.contains("E　205000 N/mm²"));
        assert!(bending.contains(" N·mm²"));
        assert!(!bending.contains("長期"));
        assert!(rows(2).contains("G　79000 N/mm²"));
        assert_eq!(number(1e-9), "1.00000e-9");
    }
}
