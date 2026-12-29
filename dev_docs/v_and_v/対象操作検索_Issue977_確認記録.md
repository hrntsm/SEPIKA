# 対象・操作検索の確認（#977）

確認日: 2026-10-29。状態は🔶。最新の実装コミットは `47454e4b`。
現在の操作仕様は[画面構成と工程タブ](https://github.com/hrntsm/SEPIKA/blob/f433be4260fdf3d19e0120d566f0082f56a8b3f4/docs/guide/model/workspace/search.md)を正とする。
計算式・解析モデル・検定式は変更しない。外部AI、比較案、全文検索は対象外である。

## 自動回帰と観測対象

`crates/sepika-app/src/app/search/tests.rs` の次の8件を、全GUIライブラリ回帰に含めて確認した。
eguiの実描画と合成したポインタ・キー・IMEイベント、および参照・モデル・Undoの直接照合によるVerificationである。
Windowsの日本語IME、実画面での判読性、通常の利用者操作を確認した証拠には代用しない。
検索の全フレームでAccessKit出力を有効にし、フォーカス先が表示中のノードに含まれることも検証する。

| 観測する契約 | 回帰テスト（`app::search::tests`） |
| --- | --- |
| 日本語・英数字・同名候補の識別、結果なし、自動選択なし、明示確定だけで解析設定へ移動し解析を開始しない | `search_names_distinguish_member_section_story_axis_and_operation_without_selecting` |
| 両領域でボタン・ショートカットから開き、Esc・取消ボタンで不正文字と有効数値の節点ドラフト・focus・選択・モデル・Undoを保持し、同表・別表への確定後も元の入力を保持する。検索を開く初回から閉じた後までAXのフォーカス先が実在する | `search_button_and_shortcut_preserve_invalid_grid_draft_and_selection_on_cancel` |
| IME変換中・変換確定と同時のEnterでは移動せず、その後の明示Enterで移動する | `ime_commit_enter_does_not_navigate_but_next_explicit_enter_does` |
| 幅460pxで図表示の非対応理由と読み取り専用の検索元を表示し、本案への移動を拒否する | `narrow_search_reports_unavailable_views_and_read_only_source_without_navigation` |
| 共通参照と同じ対象・図へ移動し、検索元入力版の変更後は確定を拒否する | `search_target_reuses_reference_visibility_and_rejects_changed_input` |
| 両領域から既存表へ移動し、既存編集の同名拒否・Undo／Redoを共有する | `both_panes_open_the_existing_table_and_share_validation_and_undo` |
| 非表示状態を示し、詳細への暗黙移動を拒否し、明示した図表示だけで絞込みを解除する | `hidden_member_requires_explicit_reveal_before_detail_navigation` |
| 狭幅で補助領域が閉じている場合と左側を表示している場合の両方で、検索・共通参照から詳細ドックと対象を表示する | `narrow_detail_confirmation_reveals_the_shared_reference_inspector` |

初回の限定回帰では、テスト用モデルの断面件数・部材への割当・IME入力列の設定不備によって失敗した。
これらを修正し、最終差分の全GUIライブラリ回帰を再実行して成功した。初回の失敗を成功として扱わない。

## ローカル検証

| コマンド／確認 | 結果 |
| --- | --- |
| `rustup update stable` | 最新stableのRust 1.99.1を確認 |
| `cargo clippy --version` | clippy 0.1.99（58cf8f9c35 2026-10-13） |
| `cargo test -p sepika-app --features gui --locked --lib --quiet` | 最新main（#976統合済みの `c17c7ce9`）と整合した `47454e4b` で1075件成功、失敗0。上記検索8件・既存参照・主領域回帰を含む |
| `cargo clippy -p sepika-app --features gui --all-targets --locked -- -D warnings` | 成功 |
| `cargo build -p sepika-app --features gui --bin sepika --locked` | 成功。専用作業ツリーの `target/debug/sepika.exe` を生成 |
| `cargo fmt --all -- --check`・`git diff --check` | 成功 |
| `cargo run -p xtask -- check-docs` | 製品文書のリンク・実装参照の検証成功 |
| `mdbook build` | 製品文書HTMLのビルド成功 |

#976の共通テーマに、検索候補の選択印・省略と全文ホバー、案名の省略と全文ホバー、検索入力のフォーカス輪郭を接続した。
上表の全コマンドは `d1e90cec` で成功した。後述の異常終了を修正した `47454e4b` ではGUI全回帰・clippy・build・fmt・差分チェックを再確認し、実機観測の文書反映後にcheck-docsとmdBookも再確認した。
最新の実機再確認用exeは専用作業ツリーの `target/debug/sepika.exe`（2026-10-29 09:16:52 JST、51,140,608 bytes、
SHA256 `FDA370BDE0F494ED4061C60A3CB1DD1E88B7302E48E5243E1249565589CBDFCF`）である。

## Windows実機の試行と観測範囲

親エージェントによる実機試行の報告を記録する。初回は専用exeのウィンドウ取得後の
`activate_window` が `failed to activate captured window` となり、規定の1回の復旧も失敗した。
この初回試行ではアプリへ入力せず、画面内容も未確認だった。

再試行では `d1e90cec` の専用exe（exec session 72103、ウィンドウ43387814）を操作した。
内蔵の門型サンプルだけを使用し、ファイル保存は行っていない。ウィンドウは1282×827であった。

| 実機での操作 | 観測結果 |
| --- | --- |
| 検索ボタンとCtrl+Shift+P | どちらも検索を開いた |
| `H-300`を検索 | 同名の部材#0・#1と断面#0を識別して表示した |
| 候補未選択のEnter | 移動せず検索を継続した |
| Downを2回、Enter | 部材#1の詳細へ移動し、選択は1件。Undo無効・解析未実行を維持した |
| 空の検索欄でAlt+grave、`k`・`a`・`i`を入力、Space、Return | 未確定の「かい」から「解」へ変換し、変換確定後も検索を継続した。候補は未選択だった |
| Alt+graveで入力モードを戻し、Down、Return | 既存画面へ移動し、解析未実行を維持した |

狭幅化のためSEPIKAのウィンドウ境界のドラッグとシステムメニューのSizeを試したが、
1282×827から変化しなかった。Alt+Spaceは常駐ランチャーに捕捉され、直ちにSEPIKAへ戻した。
以後Alt+Spaceを使用していない。OS設定の取得・起動・変更は行っていない。

その後、ユーザーの物理EscapeによってComputer Useが停止された。実機操作はそこで停止し、
ユーザーの「私の誤操作ですComputerUseを再開してください」という明示指示を受けた後に再開した。

### 再開後の入力保持確認での異常終了と修正

`d1e90cec` の実機で、通常の取消ボタンでは部材#1の選択・モデル・Undo・解析未実行が変わらないことを確認した。
左右二画面の領域2を操作対象として検索し、検索元が領域2であることと、節点入力表への明示移動も確認した。
その後、節点#0のXセルをF2で編集し、`abc`を入力した状態で検索を開いてEscで取り消すと、アプリが異常終了した。
これはユーザーによるComputer Useの停止とは異なる。

`target/manual-977-stderr.log` には `accesskit_consumer-0.35.0/src/tree.rs:71` のpanicと
`Focused ID #8153120502741787496 is not in the node list` が記録された。
検索だけを描画したフレームで未描画の元入力へフォーカスを戻し、AccessKitのフォーカス先が出力ツリーに存在しなくなっていた。
AccessKitを有効にした既存のドラフト保持回帰でも、修正前コードが同じフォーカス実在契約に違反して失敗することを確認した。

`47454e4b` は元画面を描画する次フレームまで取消時のフォーカス復帰を延期する。
確定による画面移動では旧フォーカスを復帰せず、既存ドラフトの保持を再開する。
両領域、検索ボタン・ショートカット、Esc・取消ボタン、同じ節点表・別の断面表への移動を含む拡張回帰と、GUI全1075件が成功した。
修正後の同じexeで、左右二画面の領域2から節点入力表へ移動し、節点#0のXセルをF2で編集して`abc`を入力、
検索を開いてEscで取り消す再現操作を行った。アプリは生存し、元セルへのフォーカス復帰とAXの値`abc`、
Undo無効・編集世代0・同じ本案を画像とAXで確認した。

### 狭幅での表示確認と別のウィンドウ消失

ウィンドウ最外端のドラッグで802×631へ変更できた。この幅で「長期」を検索してDownで候補を選択し、
候補・荷重ケース#0・図表示の非対応理由・無効な図ボタン・「表へ」「詳細へ」「取消」を画像で判読できた。
次に検索欄をクリックする操作でウィンドウが消失したが、stderrにpanicはなく、原因は未確定である。
リサイズ後の古い操作対象indexを使用した可能性も含めて、アプリ不具合か操作による終了かを断定していない。
この消失を前節のAccessKit panicの再発や、検証成功とは扱わない。

同じexeを再起動してAXを再取得し、`H-300`を入力後、幅802へ変更してDown/Enterで部材#0の詳細へ移動した。
802×831の実画面で詳細ドック・選択1件・対象情報を確認した。

### 修正版での最終一連操作

以下はすべて `47454e4b` の同じ専用exeで行い、ファイル保存はしていない。

| 実機での操作 | 観測結果 |
| --- | --- |
| 有効数値`123`を節点セルのドラフトへ入力し、検索ボタン→取消ボタン | 元の編集セルにフォーカスと値`123`が戻り、編集世代0・Undo無効を維持した |
| そのセルでReturnを明示入力し、既存Undoを実行 | 確定で編集世代1・Undo有効となり、Undoで節点#0のX=0へ戻り編集世代2になった |
| 既存準備計算画面の階定義で2Fを「日本語階」へ変更しTabで確定、同名を検索してDown/Return | 編集世代1で階#1の候補を表示し、階#1「日本語階」の詳細へ移動した |
| 既存通り入力表で柱位置から3本を自動生成し、X1を「日本語通り」へ既存編集で変更・Tab/Enterで確定、同名を検索してDown/Return | 通り生成で編集世代2、名称確定で世代3となった。「通り / グループ X #0 / 通り #0」の候補から「日本語通り」の詳細へ移動した |
| 空の検索欄でAlt+grave、`k`・`a`・`i`、Space、Return | 未確定「かい」から画像では「解」へ変換した（AXは一時「かい」、Return後「解」）。Return後も検索継続・候補未選択であった |
| Alt+graveで入力モードを戻し、Down/Return | 明示したこの操作だけで既存画面へ移動した。ログは通り生成の1件を維持し、解析を開始しなかった |

最後の起動（PID 7204、ウィンドウ918116）はAlt+F4で終了し、`WaitForExit` の終了コード0、
プロセス不存在、`target/manual-977-final-stderr.log` にpanicがないことを確認した。
親エージェントはWindows操作を引き渡した。全試行でOS設定の取得・起動・変更は行っていない。

以上は、#977の日本語名・英数字・明示操作・IME・二画面・ドラフト保持・狭幅表示を対象にした有限の実機Verificationである。
読み取り専用・非表示・結果なし・入力版変更・既存編集の検証拒否は前述の自動回帰で確認した。
全名称・全入力方式・全モニタとDPI・全支援技術の組合せや、構造計算の妥当性を保証するものではない。
前述のpanicなしの途中ウィンドウ消失は原因未確定の試行記録として保持し、成功へ読み替えない。
今回の有限な実機確認は完了し、PRは最終HEADのCIと独立確認待ちである。
最終headのCI・mergeは本記録時点では未実施であり、将来の成功を予記しない。
