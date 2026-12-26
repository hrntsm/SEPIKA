use super::*;
use crate::app::calculation_records::SectionBars;
use sepika_core::section_shape::{RebarSize, SectionShape};

fn bars(
    f: &mut Figure,
    record: Option<&SectionBars>,
    main: RebarSize,
    cover: f64,
    description: String,
) {
    f.item(
        None,
        Ink::Rebar,
        format!("主筋 {main}"),
        format!("{description}　かぶり {cover} mm"),
        None,
    );
    if let Some(layout) = record.filter(|r| !r.centers_mm.is_empty()) {
        for &point in &layout.centers_mm {
            f.shapes.push(Shape::Circle(
                point,
                main.outer_diameter_mm() / 2.,
                Ink::Rebar,
            ));
        }
    } else {
        f.gaps
            .push("主筋中心の検定時記録なし。段別本数と呼び名は入力値です。".into());
    }
}

fn outline(f: &mut Figure, shape: &SectionShape, record: Option<&SectionBars>) {
    use SectionShape::*;
    let rect = |f: &mut Figure, w: f64, h: f64, ink: Ink| f.rect([-w / 2., -h / 2.], w, h, ink);
    let (w, h) = match *shape {
        SteelH {
            height: h,
            width: w,
            web_thick: t,
            flange_thick: a,
            ..
        }
        | SteelChannel {
            height: h,
            width: w,
            web_thick: t,
            flange_thick: a,
        }
        | SteelTee {
            height: h,
            width: w,
            web_thick: t,
            flange_thick: a,
        } => {
            f.rect([-w / 2., h / 2. - a], w, a, Ink::Steel);
            let tee = matches!(shape, SteelTee { .. });
            if !tee {
                f.rect([-w / 2., -h / 2.], w, a, Ink::Steel);
            }
            let bottom = if tee { 0. } else { a };
            let left = if matches!(shape, SteelChannel { .. }) {
                -w / 2.
            } else {
                -t / 2.
            };
            f.rect([left, -h / 2. + bottom], t, h - a - bottom, Ink::Steel);
            (w, h)
        }
        SteelBox {
            height: h,
            width: w,
            thick,
            horizontal_thick,
            ..
        } => {
            rect(f, w, h, Ink::Steel);
            rect(f, w - 2. * thick, h - 2. * horizontal_thick, Ink::Opening);
            (w, h)
        }
        SteelAngle {
            leg_a,
            leg_b,
            thick: t,
        } => {
            f.rect([0., 0.], leg_b, t, Ink::Steel);
            f.rect([0., t], t, leg_a - t, Ink::Steel);
            (leg_b, leg_a)
        }
        SteelFlatBar { width, thick } => {
            rect(f, width, thick, Ink::Steel);
            (width, thick)
        }
        SteelPipe {
            outer_dia: d,
            thick,
        } => {
            f.shapes.push(Shape::Circle([0.; 2], d / 2., Ink::Steel));
            f.shapes
                .push(Shape::Circle([0.; 2], d / 2. - thick, Ink::Opening));
            (d, d)
        }
        SteelRoundBar { dia: d } => {
            f.shapes.push(Shape::Circle([0.; 2], d / 2., Ink::Steel));
            (d, d)
        }
        RcBeamRect { b, d, ref rebar } => {
            rect(f, b, d, Ink::Concrete);
            let st = &rebar.stirrup;
            let inset = rebar.cover + st.dia.outer_diameter_mm() / 2.;
            if inset > 0. && 2. * inset < b.min(d) {
                rect(f, b - 2. * inset, d - 2. * inset, Ink::Hoop);
            }
            bars(
                f,
                record,
                rebar.main_dia,
                rebar.cover,
                format!(
                    "上端 {:?}　下端 {:?}　あばら筋 {}-{} @{}",
                    rebar.top, rebar.bottom, st.legs, st.dia, st.pitch
                ),
            );
            (b, d)
        }
        RcColumnRect { b, d, ref rebar } => {
            rect(f, b, d, Ink::Concrete);
            let st = &rebar.hoop;
            let inset = rebar.cover + st.dia.outer_diameter_mm() / 2.;
            if inset > 0. && 2. * inset < b.min(d) {
                rect(f, b - 2. * inset, d - 2. * inset, Ink::Hoop);
            }
            bars(
                f,
                record,
                rebar.main_dia,
                rebar.cover,
                format!(
                    "片側 X {:?}　Y {:?}　帯筋 {} @{}　X {}肢 Y {}肢",
                    rebar.x, rebar.y, st.dia, st.pitch, st.legs_x, st.legs_y
                ),
            );
            (b, d)
        }
        RcColumnCircle { d, ref rebar } => {
            f.shapes.push(Shape::Circle([0.; 2], d / 2., Ink::Concrete));
            let st = &rebar.hoop;
            let radius = d / 2. - rebar.cover - st.dia.outer_diameter_mm() / 2.;
            if radius > 0. {
                f.shapes.push(Shape::Circle([0.; 2], radius, Ink::Hoop));
            }
            bars(
                f,
                record,
                rebar.main_dia,
                rebar.cover,
                format!(
                    "{}本　帯筋 {} @{}　{:?}",
                    rebar.count, st.dia, st.pitch, st.kind
                ),
            );
            (d, d)
        }
        RcWall { thickness, .. } | RcSlab { thickness } => {
            rect(f, thickness, thickness * 3., Ink::Concrete);
            f.shapes
                .push(Shape::Dimension(0, -thickness / 2., thickness / 2.));
            f.item(
                None,
                Ink::Member,
                "板厚".into(),
                format!("{thickness} mm　長さ方向は模式表示"),
                None,
            );
            if let RcWall { bars, .. } = shape {
                for (label, bar) in [("縦筋", bars.vertical), ("横筋", bars.horizontal)] {
                    f.item(
                        None,
                        Ink::Rebar,
                        label.into(),
                        format!(
                            "{} @{}　{}",
                            bar.dia,
                            bar.pitch_mm,
                            if bar.double { "複配筋" } else { "単配筋" }
                        ),
                        None,
                    );
                }
            }
            return;
        }
    };
    let x = if matches!(shape, SteelAngle { .. }) {
        0.
    } else {
        -w / 2.
    };
    let y = if matches!(shape, SteelAngle { .. }) {
        0.
    } else {
        -h / 2.
    };
    f.shapes.push(Shape::Dimension(0, x, x + w));
    f.shapes.push(Shape::Dimension(1, y, y + h));
}

pub(super) fn draw(
    c: &mut Chapter,
    key: &str,
    m: &Model,
    layouts: &[SectionBars],
    run: Option<&str>,
) {
    let first = c.figures().count() + 1;
    for (i, s) in m.sections.iter().enumerate() {
        let scope = if run.is_some() {
            "検定時"
        } else {
            "生成時"
        };
        let mut f=Figure::new("sections",first+i,c,format!("{scope}　断面 #{}　{}",s.id.0,s.name),key,"断面寸法 mm　鋼材の角部・フィレットと補強筋の中子筋は省略。主筋は記録のある位置のみ表示。");
        if let Some(id) = run {
            f.sources.push(id.into());
        }
        f.item(
            None,
            Ink::Member,
            format!("断面 #{}", s.id.0),
            format!(
                "{}　{}",
                s.name,
                s.shape
                    .as_ref()
                    .map_or_else(|| "形状未記録".into(), SectionShape::dimension_label)
            ),
            Some(format!("section-{key}-{}", s.id.0)),
        );
        if let Some(shape) = &s.shape {
            outline(&mut f, shape, layouts.iter().find(|r| r.section == s.id));
        } else {
            f.gaps
                .push("断面形状の記録なし。断面性能からの推定は行いません。".into());
        }
        for (label, mat) in [
            ("主材料", s.material),
            ("主筋", s.rebar_material),
            ("補強筋", s.shear_rebar_material),
        ] {
            if let Some(id) = mat {
                if let Some(m) = m.materials.iter().find(|m| m.id == id) {
                    f.item(
                        None,
                        Ink::Member,
                        label.into(),
                        format!("#{}　{}", m.id.0, m.name),
                        Some(format!("material-{key}-{}", m.id.0)),
                    );
                } else {
                    f.gaps.push(format!("{label} #{} が見つかりません", id.0));
                }
            }
        }
        let d = c.listed_figure("C16", None, "断面図・符号・使用箇所", &f);
        d.evidence_id = Some(format!("section-{key}-{}", s.id.0));
        let members = m
            .elements
            .iter()
            .filter(|e| {
                m.element_section(e)
                    .is_some_and(|section| section.id == s.id)
            })
            .map(|e| format!("#{}", e.id.0))
            .collect::<Vec<_>>();
        if members.is_empty() || s.name.trim().is_empty() {
            d.status = "一部不足";
            d.reason.push_str("　部材との対応または符号を確認");
        } else {
            d.target.push_str(&format!("　部材 {}", members.join("・")));
        }
        c.add_figure(f);
    }
}
