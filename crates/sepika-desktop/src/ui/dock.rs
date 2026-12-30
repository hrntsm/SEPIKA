use super::*;

impl Controls<'_, '_> {
    pub(super) fn dock(&self, shell: &Shell, f: &Frame, w: f32, h: f32) -> Div {
        let s = self.s;
        let c = self.c;
        let mut tabs = row()
            .w_full()
            .h(px(DOCK_TAB))
            .px(px(10.))
            .bg(rgb(c.rail))
            .border_t_1()
            .border_color(rgb(c.line));
        for (d, n) in [
            (Dock::Command, "コマンド"),
            (Dock::Members, "部材表"),
            (Dock::Review, "診断"),
            (Dock::Messages, "接続・結果"),
            (Dock::Sections, "断面リスト"),
        ] {
            tabs = tabs.child(self.button(n, Action::Dock(d), s.dock == d));
        }
        tabs = tabs
            .child(self.button(
                "表入力",
                Action::Build(Build::Begin(Tool::Grid)),
                shell.editor.tool == Some(Tool::Grid),
            ))
            .child(spacer())
            .when(
                matches!(s.dock, Dock::Members | Dock::Sections) && !shell.detached,
                |d| d.child(self.button("別ウィンドウ", Action::Detach, false)),
            )
            .child(self.button("建物構成", Action::Nav, s.nav))
            .child(self.button("部材情報", Action::Inspector, s.inspect))
            .child(self.button(
                if s.expanded {
                    "元に戻す"
                } else {
                    "最大化"
                },
                Action::Expand,
                false,
            ));
        let mut area = div()
            .id("dock")
            .overflow_y_scroll()
            .px(px(12.))
            .w_full()
            .h(px(h - f.bottom - DOCK_TAB - FOOT));
        match s.dock {
            Dock::Command
                if shell.editor.tool == Some(Tool::Grid)
                    || shell.editor.tool == Some(Tool::Copy)
                        && !shell.editor.transfer.details.is_empty() =>
            {
                area = area.child(self.input_rows(shell, h - f.bottom - DOCK_TAB - FOOT));
            }
            Dock::Command => {
                area = area.children(self.lesson_rows(shell)).children(
                    shell.history.iter().enumerate().map(|(i, msg)| {
                        let (label, body) = msg
                            .split_once('　')
                            .filter(|(l, _)| matches!(*l, "Error" | "Warn" | "Info"))
                            .unwrap_or(("Info", msg.as_str()));
                        row()
                            .min_h(px(32.))
                            .child(
                                bold(label)
                                    .rounded(px(9.))
                                    .bg(rgb(if label == "Info" { c.mint } else { PEACH }))
                                    .px(px(8.)),
                            )
                            .child(div().flex_1().child(body.to_owned()))
                            .when(label != "Info", |d| {
                                d.child(self.button(
                                    "問い合わせる",
                                    Action::Contact(contact::Source::Message(i)),
                                    false,
                                ))
                            })
                    }),
                );
            }
            Dock::Members | Dock::Sections => {
                area = area.child(table::contents(
                    s,
                    s.dock,
                    self.cx.entity(),
                    h - f.bottom - DOCK_TAB - FOOT,
                    &shell.table_scroll,
                    shell.editor.profile_preview.as_ref(),
                ));
            }
            Dock::Calculation => area = area.child(self.calculation_rows(shell)),
            Dock::Output => area = area.child(self.output_rows()),
            Dock::Review => {
                area = area.child(self.review_rows(shell, h - f.bottom - DOCK_TAB - FOOT));
            }
            Dock::Messages => {
                if let Some(msg) = &s.project.analysis_stop {
                    area = area.child(div().text_color(rgb(HOT)).child(format!("Error　{msg}")))
                }
                for (idx, link) in s.project.model().frame_connections.iter().enumerate() {
                    use sepika_app::model::FrameConnection;
                    let (label, edit) = match link {
                        FrameConnection::Attachment {
                            node,
                            host,
                            position,
                            ..
                        } => (
                            format!(
                                "節点 #{}　取付先 #{}　{}",
                                node.0,
                                host.0,
                                crate::editing::connections::position_name(position)
                            ),
                            Some(Tool::Attachment(idx)),
                        ),
                        FrameConnection::Post { member, .. } => {
                            (format!("間柱 #{}　柱として解析", member.0), None)
                        }
                        FrameConnection::BracePair { members, shape } => (
                            format!("{}　#{}・#{}", shape.label(), members[0].0, members[1].0),
                            None,
                        ),
                        FrameConnection::Crossing {
                            members, transfer, ..
                        } => (
                            format!(
                                "#{}・#{}　交差部 {}",
                                members[0].0,
                                members[1].0,
                                if *transfer { "接続" } else { "非接続" }
                            ),
                            None,
                        ),
                    };
                    area = area.child(
                        row()
                            .my(px(3.))
                            .child(
                                self.button(label, Action::Connection(idx), false)
                                    .bg(rgb(c.rail)),
                            )
                            .when_some(edit, |d, t| {
                                d.child(self.button(
                                    "取付位置を変更",
                                    Action::Build(Build::Begin(t)),
                                    false,
                                ))
                            }),
                    );
                }
                let shown: std::collections::HashSet<_> =
                    s.project.warnings.iter().map(String::as_str).collect();
                let unseen =
                    |level, msg: &str| level != DiagSeverity::Warning || !shown.contains(msg);
                area = area.children(s.project.warnings.iter().map(|w| {
                    row()
                        .my(px(3.))
                        .child(bold("Warn").text_color(rgb(HOT)))
                        .child(w.clone())
                }));
                if s.stage == 4 {
                    if let Some(Ok(report)) = &s.project.ratios {
                        area = area.children(
                            report
                                .notices
                                .iter()
                                .filter(|(level, msg)| unseen(*level, msg))
                                .map(|(level, msg)| div().child(diagnostic_text(*level, msg))),
                        );
                        if let Some(period) = s.ratios() {
                            area = area.children(period.failures.iter().map(|msg| {
                                div().text_color(rgb(HOT)).child(format!("Error　{msg}"))
                            }));
                        }
                    } else if let Some(Err(error)) = &s.project.ratios {
                        area =
                            area.child(div().text_color(rgb(HOT)).child(format!("Error　{error}")));
                    }
                } else if let Some(preview) = &s.project.linear {
                    area = area
                        .child(bold(format!(
                            "{}　線形応力解析の準備計算",
                            s.result_label()
                        )))
                        .children(
                            preview
                                .single
                                .notices
                                .iter()
                                .filter(|n| unseen(n.severity, &n.message))
                                .map(|notice| {
                                    div().child(diagnostic_text(notice.severity, &notice.message))
                                }),
                        );
                } else {
                    area = area.child(
                        div()
                            .pt(px(12.))
                            .child("線形応力解析は solve ケース名 で実行できます。"),
                    );
                }
            }
            Dock::Help => {
                area = area
                    .child(self.button("スタートに戻る", Action::Home, false))
                    .child(self.button(
                        "ご意見・お問い合わせ",
                        Action::Contact(contact::Source::Screen),
                        false,
                    ))
                    .child(bold("コマンド欄に語句を入力すると絞り込みます。Esc で解除"))
                    .children(guide(&shell.command));
            }
            Dock::Palette => {
                let settings = |title: &'static str,
                                names: [&'static str; 3],
                                key: fn(usize) -> Action,
                                index: usize| {
                    row().child(bold(title)).children(
                        names
                            .into_iter()
                            .enumerate()
                            .map(|(i, n)| self.button(n, key(i), index == i)),
                    )
                };
                let colors = row()
                    .mt(px(10.))
                    .gap(px(32.))
                    .child(settings("テーマ", THEMES, Action::Theme, s.theme))
                    .child(settings(
                        "背景",
                        ["白", "生成り", "灰青"],
                        Action::Paper,
                        s.paper,
                    ))
                    .child(settings(
                        "部材",
                        ["テーマ色", "青", "茶"],
                        Action::Ink,
                        s.ink,
                    ));
                let grid = row()
                    .mt(px(6.))
                    .child(settings(
                        "グリッド",
                        ["点", "方眼", "なし"],
                        Action::Grid,
                        s.grid,
                    ))
                    .child(spacer())
                    .child(self.button("閉じる", Action::Dock(Dock::Command), true));
                area = area.child(colors).child(grid);
            }
        }
        let field = div()
            .ml(px(10.))
            .max_w(px(w - 186.))
            .truncate()
            .text_color(rgb(c.bar));
        let field = field.relative().child(shell.command_input(self.cx));
        let input = row()
            .h(px(33.))
            .px(px(12.))
            .w_full()
            .border_t_1()
            .border_color(rgb(c.line))
            .child(icon("cmd", 16.).text_color(rgb(c.accent)))
            .child(bold(shell.editor.tool.map_or("コマンド", Tool::name)))
            .child(field.child(if let Some(t) = &shell.preedit {
                format!("{}【{}】", shell.command, t)
            } else if shell.command.is_empty() && s.pick_active() {
                "選択中　　Enter・右クリックで確定　／　Esc で元の選択に戻す".into()
            } else if shell.command.is_empty() && shell.editor.tool.is_some() {
                "Enter で確認・確定　／　Esc で取消".into()
            } else if shell.command.is_empty() {
                if matches!(s.dock, Dock::Review | Dock::Calculation | Dock::Output) {
                    shell.history.first().cloned().unwrap_or_default()
                } else {
                    "コマンドを入力　　open  /  plan  /  3d  /  front  /  fit  /  部材番号".into()
                }
            } else {
                format!("{}│", shell.command)
            }))
            .child(spacer())
            .child(
                self.button(
                    if cfg!(windows) { "↵" } else { "実行" },
                    Action::Submit,
                    false,
                )
                .bg(rgb(c.rail)),
            );
        let status = row()
            .h(px(25.))
            .w_full()
            .bg(rgb(c.bar))
            .text_color(rgb(WHITE))
            .px(px(12.))
            .gap(px(14.))
            .child(s.project.level(s.level).to_owned())
            .child(s.project.axis(s.axis).to_owned())
            .child(if shell.loading {
                "処理中…"
            } else if s.through {
                "貫通選択"
            } else {
                "通常選択"
            })
            .child(STAGES[s.stage])
            .child(spacer())
            .child(
                s.hover
                    .map(|i| format!("候補　{}", s.describe(i)))
                    .unwrap_or_default(),
            )
            .child(s.summary())
            .child("mm");
        at(0., f.bottom, w, h - f.bottom)
            .bg(rgb(WHITE))
            .child(tabs)
            .child(area)
            .child(input)
            .child(status)
    }
}

pub(super) const HELP: &[&str] = &[
    "はじめに　新規 → X・Yスパンと階高（mm）を入力 → 伏図で柱・大梁、床板・壁の割当と荷重を確認。",
    "階と通り芯　new で Xスパン / Yスパン / 階高を入力。各方向はカンマ区切り。例 6000,9000 / 6000 / 3600,3600",
    "階・剛床　levels で階と床レベルを編集。geometry で通り芯と所属節点の追従を確認。",
    "例題　2階 Y1 通り X2〜X3 の G1 を三図で確認 → 一括検定 → 階別寸法を変更 → 再検定で比較。",
    "例題の検定比　断面を変更しても短期の検定比は 1 を超えます。短期に切り替えて支配する荷重組合せと検定項目を確認してください。",
    "保存　save で物件を保存。Web版は OVIKA 出力。左上のイカ または start でスタートに戻ります。",
    "計算　prepare で診断を確認し、calculate で計算実行。check の検定比図は計算書用記録を更新しません。",
    "断面算定 または check で一括検定。長期・短期を切り替え、部材を選んで各検定位置を確認。",
    "鋼小梁端部　bolts 符号 種類 径 摩擦面数 片端本数　例 bolts B1 F10T M20 1 3",
    "recorded 検定記録　小梁・間柱・床板を選択　／　report 計算書　drawings 図面",
    "sections 断面リスト　行をダブルクリックで寸法変更。柱・大梁・ブレースは size 選択階のみ、sizeall 共有先すべて",
    "drawing 断面図　haunch 大梁の端部断面長・ハンチ長　例 900 600 650,200,10,16,13",
    "splice 鉄骨の継手　例 fi600 mid j900　複数階の柱は節の下端からの距離を入力",
    "cantilever 片持ちスラブ・バルコニー・出隅　大梁を選択して張出し側と面荷重・先端荷重を入力",
    "prepare で準備計算 → mesh で準備後のモデル。mpc 1 で多点拘束。Ctrl＋Shift＋クリックで要素と両端節点を確認。building で建物に戻る。",
    "解析 → 応力解析 で DL を計算。解析結果の「荷重」で単独・長期・短期を切替。solve LL や solve DL + LL + EX も使用可能。",
    "右ドラッグ　平面は移動、立体は回転　／　Shift＋右　移動　／　Ctrl＋右・ホイール　ズーム",
    "作図編集　move 部材移動、movei・movej 端部移動、movenode 節点移動、rotate 中心→角度（度）",
    "copy 連続複写、array 配列（count 3,2 は元を含め3×2）、copystory 階複製。Enter で一括確定",
    "左ドラッグ　右へ完全包含、左へ交差　／　Shift 追加・Ctrl 除外・Ctrl＋Shift 個別区間　／　貫通で奥も選択",
    "open ・ plan ・ 3d ・ front ・ triple ・ fit ・ 階名 ・ 通り名 ・ 部材番号 ・ table ・ theme　　Enter 確定、Esc 取消",
];

pub(super) fn guide(query: &str) -> impl Iterator<Item = Div> + use<> {
    let key = query.trim().to_lowercase();
    HELP.iter()
        .filter(move |line| line.to_lowercase().contains(&key))
        .map(|line| div().mt(px(8.)).child(*line))
}
