use super::*;
use sepika_app::units::{to_display::mass_density_t_per_m3, to_internal::mass_density_g_per_cm3};

pub(super) fn uses(s: &Section, id: MaterialId) -> bool {
    SectionMaterialRole::ALL
        .iter()
        .any(|role| role.assigned(s) == Some(id))
}

fn standard(v: &Material) -> bool {
    material_presets().iter().any(|p| p.name == v.name)
}

pub(super) fn title(v: &Material) -> String {
    format!("{} {}", if standard(v) { "標準" } else { "物件" }, v.name)
}

pub(super) fn value(v: &Material, col: usize) -> String {
    match col {
        0 => return v.name.clone(),
        1 => Some(v.young),
        2 => Some(v.poisson),
        3 => Some(mass_density_t_per_m3(v.density)),
        4 => {
            if v.category == MaterialCategory::Concrete {
                v.fc
            } else {
                v.fy
            }
        }
        5 | 6 if !v.supports_approved_rebar_input() => return "対象外".into(),
        5 => v.approved_rebar.long_term_n_mm2,
        _ => v.approved_rebar.short_term_n_mm2,
    }
    .map_or_else(|| "-".to_string(), |x| x.to_string())
}

pub(super) fn edit(
    m: &Model,
    id: MaterialId,
    col: usize,
    raw: &str,
    d: &mut Draft,
) -> Result<String> {
    let mat = &m.materials[id.index()];
    let old = value(mat, col);
    if old == raw {
        return Ok(old);
    }
    ensure!(!standard(mat), "SEPIKA 標準の材料は変更できません");
    if col == 0 {
        ensure!(
            !material_presets().iter().any(|p| p.name == raw),
            "標準材料の名前は使用できません"
        );
        d.ops.push(Box::new(SetMaterialName {
            id,
            name: raw.into(),
        }));
        return Ok(raw.into());
    }
    ensure!(old != "対象外", "指定書の基準強度は対象鉄筋のみです");
    let field = match col {
        1 => MaterialField::Young,
        2 => MaterialField::Poisson,
        3 => MaterialField::Density,
        4 if mat.category == MaterialCategory::Concrete => MaterialField::Fc,
        4 => MaterialField::Fy,
        5 => MaterialField::LongTermF,
        _ => MaterialField::ShortTermF,
    };
    let number = if raw == "-" && col >= 5 {
        None
    } else {
        ensure!(
            old != "-" || !raw.contains('='),
            "未指定値には数値を入力してください"
        );
        Some(calc(old.parse().unwrap_or_default(), raw)?)
    };
    let value = if col == 3 {
        number.map(mass_density_g_per_cm3)
    } else {
        number
    };
    d.ops.push(Box::new(SetMaterialField { id, field, value }));
    Ok(number.map_or_else(|| "-".to_string(), |n| n.to_string()))
}

pub(super) fn impact(p: &Project, id: MaterialId) -> Vec<String> {
    let m = p.model();
    let mut lines = Vec::new();
    for rule in m.material_plan.rules.iter().filter(|r| r.material == id) {
        lines.push(format!(
            "{}　{}の標準",
            m.materials[id.index()].name,
            rule.scope.floor.as_deref().unwrap_or("建物")
        ));
    }
    for sec in m.sections.iter().filter(|sec| uses(sec, id)) {
        let users = p
            .members
            .iter()
            .filter(|member| member.sections.contains(&Some(sec.id)))
            .map(|member| {
                format!(
                    "{} {}",
                    member.story.map(|s| p.level(s.index())).unwrap_or_default(),
                    member.key
                )
            })
            .collect::<Vec<_>>();
        lines.push(format!(
            "{}　{} 箇所　{}",
            sec.display_name(),
            users.len(),
            users.join("・")
        ));
    }
    lines
}
