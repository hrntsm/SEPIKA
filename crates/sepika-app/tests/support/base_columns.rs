use sepika_app::app::App;
use sepika_core::{dof::Dof6Mask, model::ElementKind};

/// 柱脚（支点に取り付く鉛直部材の支点側材端）の軸力 [N] を集める。
/// 同じ支点に取り付く基礎梁の負担分を含まないため、合計を総反力の代わりには使えない。
pub fn base_column_axials_n(
    app: &App,
    res: &sepika_solver::statics::linear::StaticOnce,
) -> Vec<f64> {
    let mut out = Vec::new();
    for (eid, mf) in &res.member_forces {
        let Some(e) = app.core.model.elements.get(eid.index()) else {
            continue;
        };
        if e.kind != ElementKind::Beam || e.nodes.len() != 2 {
            continue;
        }
        let (Some(na), Some(nb)) = (
            app.core.model.nodes.get(e.nodes[0].index()),
            app.core.model.nodes.get(e.nodes[1].index()),
        ) else {
            continue;
        };
        if (nb.coord[2] - na.coord[2]).abs() <= 1e-6 {
            continue;
        }
        let i_is_base = na.coord[2] < nb.coord[2];
        let base_node = if i_is_base { na } else { nb };
        if base_node.restraint == Dof6Mask::FREE {
            continue;
        }
        let (Some((_, fi)), Some((_, fj))) = (mf.at.first(), mf.at.last()) else {
            continue;
        };
        out.push(if i_is_base { fi[0] } else { fj[0] });
    }
    out
}
