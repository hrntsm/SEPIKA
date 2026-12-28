use super::*;
use sepika_app::{
    app::frame_review::{MpcSource, PreparedFrame, PreparedMpc},
    ids::NodeId,
    model::Dof,
};

pub(super) fn parse_command(raw: &str) -> Option<Action> {
    let mut words = raw.split_whitespace();
    let verb = words.next()?;
    if !verb.eq_ignore_ascii_case("mpc") && verb != "多点拘束" {
        return None;
    }
    let number = words.next().unwrap_or("1");
    if words.next().is_some() {
        return None;
    }
    if number.eq_ignore_ascii_case("off") {
        return Some(Action::Mpc(None));
    }
    Some(Action::Mpc(Some(
        number.parse::<usize>().ok()?.checked_sub(1)?,
    )))
}

fn term(target: Dof, node: NodeId, dof: Dof, factor: f64) -> String {
    let translation = |d| matches!(d, Dof::Ux | Dof::Uy | Dof::Uz);
    let unit = match (translation(target), translation(dof)) {
        (true, false) => " mm",
        (false, true) => " /mm",
        _ => "",
    };
    let value = if factor != 0. && !(0.0001..1e6).contains(&factor.abs()) {
        format!("{factor:e}")
    } else {
        factor.to_string()
    };
    format!("#{} {dof:?} × {value}{unit}", node.0)
}

fn description(mpc: &PreparedMpc) -> &'static str {
    match mpc.source {
        MpcSource::Specified => "この多点拘束を使用",
        MpcSource::OtherMpc => "別の多点拘束を優先",
        MpcSource::RigidLink => "剛体連結を優先",
        MpcSource::Diaphragm => "剛床を優先",
        MpcSource::Inactive => "対象自由度なし（固定・解析対象外）",
    }
}

impl Controls<'_, '_> {
    pub(super) fn mpc_details(&self, frame: &PreparedFrame) -> Option<Div> {
        let count = frame.mpcs.len();
        if count == 0 {
            return None;
        }
        let Some((index, mpc)) = self.s.mpc.and_then(|i| frame.mpcs.get(i).map(|m| (i, m))) else {
            return Some(
                self.button(
                    format!("多点拘束　{count} 成分"),
                    Action::Mpc(Some(0)),
                    false,
                )
                .w_full(),
            );
        };
        let mut pane = div()
            .mt(px(6.))
            .bg(rgb(WHITE))
            .p(px(5.))
            .child(
                row()
                    .child(bold(format!("多点拘束　{} / {count}", index + 1)))
                    .child(spacer())
                    .child(self.button("閉じる", Action::Mpc(None), false)),
            )
            .when(count > 1, |d| {
                d.child(
                    row()
                        .child(self.button(
                            "前へ",
                            Action::Mpc(Some(if index == 0 { count - 1 } else { index - 1 })),
                            false,
                        ))
                        .child(self.button("次へ", Action::Mpc(Some((index + 1) % count)), false)),
                )
            })
            .child(bold(format!("対象節点 #{}　{:?}", mpc.target.0, mpc.dof)))
            .child(div().child(description(mpc)))
            .child(bold("指定した項"))
            .children(
                mpc.specified
                    .iter()
                    .map(|&(n, c)| div().child(term(mpc.dof, n, mpc.dof, c))),
            );
        if mpc.source != MpcSource::Inactive {
            pane = pane
                .child(bold("縮約後の項（青線）"))
                .when(mpc.reduced.is_empty(), |p| {
                    p.child(div().child("対象成分は 0"))
                })
                .children(
                    mpc.reduced
                        .iter()
                        .map(|&(n, d, c)| div().child(term(mpc.dof, n, d, c))),
                );
        }
        Some(pane)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 多点拘束は一始まりで不正な番号や余分な引数を拒否する() {
        assert!(parse_command("MPC") == Some(Action::Mpc(Some(0))));
        assert!(parse_command("多点拘束 3") == Some(Action::Mpc(Some(2))));
        assert!(parse_command("mpc off") == Some(Action::Mpc(None)));
        for text in ["mpc 0", "mpc -1", "mpc 1 2", "mpc 0.5"] {
            assert!(parse_command(text).is_none());
        }
    }

    #[test]
    fn 微小係数の符号と回転から並進への腕の単位を保つ() {
        assert_eq!(term(Dof::Uy, NodeId(8), Dof::Rz, 1200.), "#8 Rz × 1200 mm");
        assert_eq!(term(Dof::Uz, NodeId(3), Dof::Uz, -1e-8), "#3 Uz × -1e-8");
    }
}
