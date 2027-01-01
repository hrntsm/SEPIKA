use sepika_core::{
    frame_gen::{frame_model, FrameSpec},
    ids::{MaterialId, SectionId},
    material_grade::{material_presets, MaterialPreset},
    model::{FrameSectionUse, Material, Model},
    section_shape::{SectionShape, StandardRebar, WallBar, WallBars},
};

pub enum InitialFrame {
    Frame,
    Columns,
    Grid,
    Empty,
}

pub fn standard_material(p: &MaterialPreset, id: MaterialId) -> Material {
    Material {
        id,
        name: p.name.into(),
        category: p.category,
        young: p.young,
        poisson: p.poisson,
        density: p.density,
        shear: None,
        fc: p.fc,
        fy: p.fy,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    }
}

/// 床板を配置せず、見本断面と材料を登録した新規物件を作る。生成した柱には `C1`、梁には `G1` を割り当てる。
/// `Columns` は基礎梁を残す。`Grid` は節点と支点を残し、`Empty` は節点と支点も生成結果から除く。
pub fn new_frame(mut spec: FrameSpec, initial: InitialFrame) -> Result<Model, String> {
    spec.with_slabs = false;
    spec.with_girders = matches!(initial, InitialFrame::Frame);
    let mut model = frame_model(&spec)?;
    if matches!(initial, InitialFrame::Grid | InitialFrame::Empty) {
        model.elements.clear();
    }
    if matches!(initial, InitialFrame::Empty) {
        model.nodes.clear();
        for axis in model.axes.iter_mut().flat_map(|g| &mut g.axes) {
            axis.nodes.clear();
        }
    }
    register_sections(&mut model)?;
    Ok(model)
}

pub fn office_spec() -> FrameSpec {
    FrameSpec {
        x_spans: vec![6000., 9000., 6000.],
        y_spans: vec![6000., 6000.],
        story_heights: vec![3600.; 3],
        story_names: ["1階", "2階", "3階", "R階"].map(String::from).to_vec(),
        ..Default::default()
    }
}

/// 断面変更の練習用。全層に事務室用途の床板を配置し、壁を版なしとする。
pub fn office_example() -> Result<Model, String> {
    let mut model = frame_model(&office_spec())?;
    // 自動生成された床の断面と材料を、新規物件と同じ見本断面群に揃える。
    model.materials.clear();
    model.sections.clear();
    for slab in &mut model.slabs {
        slab.plate.section = Some(SectionId(5));
    }
    register_sections(&mut model)?;
    for r in &mut model.wall_assignment_regions.regions {
        r.assignment = sepika_core::model::PlateAssignment::NoPlate;
    }
    Ok(model)
}

fn register_sections(model: &mut Model) -> Result<(), String> {
    let presets = material_presets();
    for (id, grade, mark, usage, shape) in [
        (
            0,
            "SN490",
            "G1",
            FrameSectionUse::Girder,
            SectionShape::SteelH {
                height: 500.,
                width: 200.,
                web_thick: 10.,
                flange_thick: 16.,
                root_r: Some(13.),
            },
        ),
        (
            1,
            "BCR295",
            "C1",
            FrameSectionUse::Column,
            SectionShape::SteelBox {
                height: 400.,
                width: 400.,
                thick: 16.,
                horizontal_thick: 16.,
                corner_r: Some(40.),
            },
        ),
        (
            2,
            "SN400",
            "B1",
            FrameSectionUse::Beam,
            SectionShape::SteelH {
                height: 300.,
                width: 150.,
                web_thick: 6.5,
                flange_thick: 9.,
                root_r: Some(13.),
            },
        ),
        (
            3,
            "STKR400",
            "P1",
            FrameSectionUse::Post,
            SectionShape::SteelBox {
                height: 200.,
                width: 200.,
                thick: 9.,
                horizontal_thick: 9.,
                corner_r: Some(22.5),
            },
        ),
        (
            4,
            "SS400",
            "BR1",
            FrameSectionUse::Brace,
            SectionShape::SteelH {
                height: 200.,
                width: 100.,
                web_thick: 5.5,
                flange_thick: 8.,
                root_r: Some(11.),
            },
        ),
        (
            5,
            "Fc21",
            "S1",
            FrameSectionUse::Slab,
            SectionShape::RcSlab { thickness: 150. },
        ),
        (
            6,
            "Fc21",
            "EW1",
            FrameSectionUse::Wall,
            SectionShape::rc_wall(
                180.,
                WallBars::both(WallBar::single(StandardRebar::D10, 200.)),
            ),
        ),
        (
            7,
            "Fc21",
            "W1",
            FrameSectionUse::Wall,
            SectionShape::rc_wall(
                150.,
                WallBars::both(WallBar::single(StandardRebar::D10, 200.)),
            ),
        ),
    ] {
        let mut register = |grade: &str| -> Result<MaterialId, String> {
            if let Some(m) = model.materials.iter().find(|m| m.name == grade) {
                return Ok(m.id);
            }
            let id = MaterialId(model.materials.len() as u32);
            let preset = presets
                .iter()
                .find(|p| p.name == grade)
                .ok_or_else(|| format!("標準材料 {grade} が見つかりません"))?;
            model.materials.push(standard_material(preset, id));
            Ok(id)
        };
        let mut section = shape.input_section(SectionId(id), mark.into())?;
        section.material = Some(register(grade)?);
        if usage == FrameSectionUse::Wall {
            let bar = register("SD295")?;
            section.rebar_material = Some(bar);
            section.shear_rebar_material = Some(bar);
        }
        section.frame_use = Some(usage);
        model.sections.push(section);
    }
    let mut horizontal = model.sections[4].clone();
    horizontal.id = SectionId(model.sections.len() as u32);
    horizontal.name = "HBR1".into();
    model.sections.push(horizontal);
    for e in &mut model.elements {
        let z = |i: usize| model.nodes[e.nodes[i].index()].coord[2];
        e.section = Some(SectionId(u32::from(z(0) != z(1))));
    }
    model.rebuild_assignment_regions()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 空の建物と格子は同じ見本断面を持ち空の建物は支点も通りの所属節点も持たない() {
        let empty = new_frame(FrameSpec::default(), InitialFrame::Empty).unwrap();
        let grid = new_frame(FrameSpec::default(), InitialFrame::Grid).unwrap();
        assert_eq!(empty.sections, grid.sections);
        assert!(empty.nodes.is_empty() && empty.elements.is_empty());
        assert!(empty
            .axes
            .iter()
            .flat_map(|g| &g.axes)
            .all(|a| a.nodes.is_empty()));
        assert!(!grid.nodes.is_empty() && grid.elements.is_empty());
        assert!(empty.slabs.is_empty() && grid.slabs.is_empty());
    }
}
