use super::{buckling_strength_n, euler_n};
use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
use sepika_core::geom::vec3::{cross, scale};
use sepika_core::model::{ElementData, ElementKind, MaterialCategory, Model};
use sepika_element::frame::incremental_brace_limits;

struct Peak {
    lengths_mm: [f64; 2],
    stable_n: f64,
    compression_n: f64,
    forces_n: [[f64; 3]; 2],
    moments_nmm: [[f64; 3]; 2],
}

fn peak(model: &Model, elem: &ElementData) -> Result<Peak, String> {
    let spring = incremental_brace_limits(elem, model)?;
    let section = model.element_section(elem).ok_or("断面未指定")?;
    let e_mpa = model.element_material(elem).ok_or("材料未指定")?.young;
    let attr = model.steel_design_attrs.iter().find(|a| a.elem == elem.id);
    let (strong, weak) = attr
        .map(|a| (a.lk_y_direct, a.lk_z_direct))
        .unwrap_or_default();
    let (y, z) = crate::steel::buckling_lengths_with_defaults(
        crate::MemberKind::Brace,
        model.member_length(elem),
        strong,
        weak,
    );
    let critical_n = [euler_n(e_mpa, section.iy, y), euler_n(e_mpa, section.iz, z)];
    if ![y, z, critical_n[0], critical_n[1]]
        .into_iter()
        .all(|x| x.is_finite() && x > 0.)
    {
        return Err("強軸・弱軸の座屈長さまたは弾性座屈荷重が不正です".into());
    }
    let compression_n = buckling_strength_n(spring.tension_n, critical_n[0].min(critical_n[1]));
    let forces_n = [-compression_n, compression_n].map(|n| scale(spring.axis, n));
    let moments_nmm = [0, 1].map(|i| cross(elem.end_offsets_mm[i], forces_n[i]));
    if !(compression_n > 0.
        && compression_n.is_finite()
        && moments_nmm.iter().flatten().all(|x| x.is_finite()))
    {
        return Err("最大圧縮耐力または偏心によるモーメントを算定できません".into());
    }
    Ok(Peak {
        lengths_mm: [y, z],
        stable_n: spring.compression_n,
        compression_n,
        forces_n,
        moments_nmm,
    })
}

/// 鋼ブレース単材の最大圧縮耐力と、部材が両節点に伝える全体座標の力。
pub fn brace_diagnostic(model: &Model, elem: &ElementData) -> Option<Diagnostic> {
    if elem.kind != ElementKind::Brace
        || model.element_material(elem)?.category != MaterialCategory::Steel
    {
        return None;
    }
    let (severity, detail) = match peak(model, elem) {
        Err(reason) => (
            DiagSeverity::Warning,
            format!("最大圧縮耐力・端部伝達力は未算定。{reason}"),
        ),
        Ok(p) => {
            let xyz = |v: [f64; 3], d: f64| {
                format!("({:.3}, {:.3}, {:.3})", v[0] / d, v[1] / d, v[2] / d)
            };
            let mut msg=format!("最大圧縮耐力 {:.3} kN（座屈長さ 強軸 {:.1}、弱軸 {:.1} mm）、解析用の座屈後安定耐力 {:.3} kN。最大圧縮時に節点に伝わる力 XYZ [kN] はi端 {}、j端 {}。",p.compression_n/1000.,p.lengths_mm[0],p.lengths_mm[1],p.stable_n/1000.,xyz(p.forces_n[0],1000.),xyz(p.forces_n[1],1000.));
            if p.moments_nmm != [[0.; 3]; 2] {
                msg.push_str(&format!(
                    "偏心モーメント XYZ [kN·m] はi端 {}、j端 {}。",
                    xyz(p.moments_nmm[0], 1e6),
                    xyz(p.moments_nmm[1], 1e6)
                ));
            }
            (DiagSeverity::Info, msg)
        }
    };
    Some(Diagnostic::new("D03007",severity,format!("{detail} 未指定軸は交差部拘束なしの実材軸長。周辺部材の同時応力と大変形後の劣化・破断は未照査です。")).member(elem.id).at("増分解析"))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn brace() -> Model {
        let mut m = super::super::model_fixture::single_column_model(235., 0.);
        m.elements[0].kind = ElementKind::Brace;
        m.nodes[1].coord = [4000., 0., 3000.];
        m.sections[0].frame_use = None;
        m.sections[0].area = 2000.;
        m.sections[0].iy = 2e7;
        m.sections[0].iz = 5e6;
        m
    }
    #[test]
    fn 圧縮時の節点力は実材軸の外向きで安定耐力と区別する() {
        let mut m = brace();
        let p = peak(&m, &m.elements[0]).unwrap();
        assert!((p.compression_n - 278926.).abs() < 1.);
        assert!((p.stable_n - 82459.71).abs() < 0.01);
        assert!((p.forces_n[0][0] + 223140.).abs() < 1. && (p.forces_n[1][2] - 167355.).abs() < 1.);
        m.elements[0].nodes.reverse();
        m.elements[0].end_offsets_mm = [[0., 100., 0.]; 2];
        let q = peak(&m, &m.elements[0]).unwrap();
        assert_eq!(p.forces_n[0], q.forces_n[1]);
        assert!((q.moments_nmm[0][2] + 22_314_000.).abs() < 100.);
        let row = brace_diagnostic(&m, &m.elements[0]).unwrap();
        assert!(row.contains("未照査") && row.contains("偏心") && row.code == "D03007");
        m.materials[0].category = MaterialCategory::Concrete;
        assert!(brace_diagnostic(&m, &m.elements[0]).is_none());
    }
    #[test]
    fn 弱軸のみの指定と不正値を区別する() {
        let mut m = brace();
        m.steel_design_attrs
            .push(sepika_core::model::SteelDesignAttr {
                elem: m.elements[0].id,
                lk_y_direct: None,
                lk_z_direct: Some(10000.),
                lb_direct: None,
                lateral_brace_count: None,
                shear_areas_mm2: [None; 2],
                column_lateral_buckling_end_supports: None,
            });
        let p = peak(&m, &m.elements[0]).unwrap();
        assert_eq!(p.lengths_mm, [5000., 10000.]);
        assert!((p.compression_n - 84302.87).abs() < 0.1);
        m.steel_design_attrs[0].lk_z_direct = Some(0.);
        assert_eq!(
            brace_diagnostic(&m, &m.elements[0]).unwrap().severity,
            DiagSeverity::Warning
        );
    }
}
