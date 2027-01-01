# アーキテクチャ

[製品クレート](../Cargo.toml)は、アプリケーションを介して画面操作、編集、永続化、構造計算、計算書の出力を組み合わせます。[ADR 0257](adr/0257-crate-dependencies.md) に依存の方針を定めています。

主な処理の呼び出し方向を示します。各クレート名の `sepika-` と、共通のモデルや結果型への参照は省略しています。

```text
desktop → app ┬→ edit → core
              ├→ io   → core
              ├→ pdf（Web 版を除く）
              └→ job ┬→ design-jp → 解析応答・断面性能・荷重の参照
                     ├→ solver ┬→ element → section → material
                     │         └→ math
                     └→ load → core
```

## UI と計算の分担

| クレート | 担当する処理 |
| --- | --- |
| `sepika-app` | 解析の実行と確認待ち、保存結果と入力の照合、結果の採用・破棄、保存と出力、検定表や図の表示データの作成 |
| [`sepika-desktop`](../crates/sepika-desktop/src/ui.rs) | 入力、画面選択、描画、ダイアログ |
| `sepika-io` | プロジェクトと画面配置の読み書き、波形 CSV の列と単位の解釈 |
| `sepika-job` | 解析条件の適用、入力波の方向と時間刻みの設定、準備計算の集計、解析対象の選別、求解と検定の組み立て |
| `sepika-design-jp` | 検定比の合否と未評価の判定、床の支持条件と検定、層指標・主軸角、部材種別、検定位置の判定 |
| `sepika-solver` | 標準地震力の層別分布と採用係数、時刻歴と増分解析の部材応答、代表波形の最大絶対値、材端別のヒンジ履歴の集計 |
| `sepika-element` | 要素の応答、梁の変形補間、仕口パネルの生成と除去、断面内のファイバーの降伏判定と集計 |
| `sepika-section` | 断面の降伏曲面と比較用の材端骨格曲線の算定 |
| `sepika-core` | 入力モデルの材軸方向、間柱の下端、壁版の自重負担率の判定 |

GUI が通常依存する製品クレートは `sepika-app` だけです。モデルや結果は `App::state()` で参照します。
[検定表の行](../crates/sepika-app/src/check_view.rs)や[応力図の系列](../crates/sepika-app/src/diagram_view.rs)もアプリケーションから受け取ります。
[アプリケーションの公開 API](../crates/sepika-app/src/app/mod.rs) は GUI に依存しません。
別のフロントエンドからは `App::request_analysis` で解析を要求し、未設定の割当領域がある場合は
`resume_pending_analysis` または `cancel_pending_analysis` で応答します。
`poll_job` で結果を受け取り、`run_design_check` で検定し、`current_design_results` で現入力との一致を確認します。
応力図は `select_displayed_result`、一括検定の詳細は `select_check_detail` で選びます。
`sepika-app` が選択中の保存結果と入力の一致を確認し、[`sepika-job` の検定処理](../crates/sepika-job/src/member_design.rs)が
架構の検定に必要な重力応答を求め、床と架構の検定結果を返します。架構の入力がない場合は床だけを検定します。

[モデル編集](../crates/sepika-app/src/app/actions/mod.rs)では、`try_apply_model_edit` が操作ごとに変更の有無、または拒否・確認待ちの理由を返します。
節点表の一括編集は `apply_edits_preserving_assignments` が一度の Undo で取り消せる単位にまとめ、版や入力荷重を失う編集を拒否します。
[二次部材の親領域](../crates/sepika-core/src/model/secondary.rs)への一点の包含判定を、表示候補と編集時の取付点の確認で共有します。
[端別偏心の編集](../crates/sepika-edit/src/beam_placement.rs)と[荷重の編集](../crates/sepika-edit/src/section_material/loads.rs)は、確定時点のモデルで適用条件を検証します。
[計算書の出力](../crates/sepika-desktop/src/ui/output.rs)では、画面で形式と収録範囲を選びます。

1. `sepika-app` が[章と記載内容](../crates/sepika-app/src/app/report/document.rs)を決めます。
2. PDF を含めるときは[印刷用の文字列と図](../crates/sepika-app/src/app/report/pdf.rs)を `sepika-pdf` に渡します。組版時に物件を読み直したり、解析や検定を実行したりしません。
3. [PDF・ZIP の書き出し](../crates/sepika-io/src/report.rs)は `sepika-io` が担当します。Web 版の計算書は電子版の ZIP をダウンロードします。

[波形の取り込み](../crates/sepika-app/src/app/actions/wave_library.rs)は `sepika-app` の共通機能です。Windows 版・Web 版の画面から時刻歴解析を開始する操作はありません。
[波形ファイルの読み込み](../crates/sepika-io/src/wave_library.rs)では、立体と質点系のいずれも同じ読み込みで得た本文と SHA-256 を使います。

静的解析から最大検定比までの責務は [ADR 0261](adr/0261-design-execution.md) に従います。

| 担当 | 入力と出力 |
| --- | --- |
| [core](../crates/sepika-core/src/load_combo.rs) | モデルに荷重組合せIDと入力した項を保持し、同じ荷重ケースを参照する係数をまとめる |
| [solver](../crates/sepika-solver/src/statics/linear/mod.rs) | 荷重ケースごとの応答を求め、指定された係数で応答を重ね合わせる |
| [job](../crates/sepika-job/src/member_design.rs) | [静的解析](../crates/sepika-job/src/static_analysis.rs)と組合せ編集後の再利用で、構成ケースの応答が揃うかを共通の手順で確認する。個別・全組合せの実行順序を管理し、壁展開、検定用の部材情報と共通の重力応答を一回の実行内で再利用する |
| [design-jp](../crates/sepika-design-jp/src/design_batch.rs) | [標準組合せ](../crates/sepika-design-jp/src/design_load/standard.rs)を生成し、[荷重状態](../crates/sepika-design-jp/src/design_load.rs)と増分解析の長期重力条件を判定する。各位置を検定し、対象・位置・項目ごとに最大検定比と出所を求める |
| [app](../crates/sepika-app/src/app/actions/design/check.rs) | 保存応答、生成入力、実効係数を照合し、検定対象と応力図の表示対象を管理する。検定履歴の応力源は[検定時の入力](../crates/sepika-app/src/app/result_validity.rs)から復元する。CSV は検定比図と同じ集約規則を使う |
| desktop・io | `sepika-desktop` は範囲の選択と結果の表示、`sepika-io` はプロジェクトの読み書きを担う |

[検定式ごとの判定](../crates/sepika-design-jp/src/check_ratio.rs)は、未評価を含む場合も確認できた許容値超過を残します。
[RC 梁の段別付着照査の入力](../crates/sepika-design-jp/src/ultimate/beam_bond_input.rs)と
[CMQ の部材応答](../crates/sepika-job/src/cmq.rs)は画面を介さず取得できます。

準備計算の地震力一覧は、[標準地震力の算定](../crates/sepika-solver/src/statics/analysis/seismic.rs)で使った層と係数をそのまま表示します。
`sepika-app` から `sepika-load` への直接依存はテストに限ります。
[梁の変形補間](../crates/sepika-element/src/frame/deflection.rs)は要素側が行います。
CMQ 図では、`sepika-job` が選択された大梁について同じ断面の曲げとせん断を一度に取得し、
[自動荷重の同期先](../crates/sepika-job/src/auto_loads.rs)に応じた案内を GUI が表示します。倍率と構面への投影は GUI が決めます。
[荷重の同期条件](../crates/sepika-job/src/prepare.rs)は生成処理と同じクレートで特定します。
[外周スラブの線荷重](../crates/sepika-load/src/slab_load.rs)と[単純梁の反力](../crates/sepika-load/src/simple_beam.rs)は `sepika-load` が求めます。

[公開 API の結合テスト](../crates/sepika-app/tests/application.rs)は画面なしで実行します。画面状態の復元や描画は `sepika-desktop` で検証します。
依存方向とテスト範囲は [ADR 0257](adr/0257-crate-dependencies.md) を参照してください。

```bash
cargo test -p sepika-app --no-default-features --locked --test application
cargo test -p sepika-desktop --locked
cargo run -p sepika-desktop --locked
```

荷重組合せを単体で実行するときは [CombinationJob](../crates/sepika-job/src/static_analysis.rs) が
水平力を確認してからモデルを保持します。一括解析は同じ判定を用い、成功したケースと組合せ、
除外・失敗した対象と理由を返します。アプリは荷重ケース番号と組合せ名を使って表示・保存する結果を更新します。
同期実行とバックグラウンド実行は同じ計算入口を使います。

[部材検定](../crates/sepika-job/src/member_design.rs) では、アプリから各組合せの係数と構成ケースの保存応答を受け取り、
対応する長期応答を合成します。荷重状態の判定と、保存した鋼梁の応答の欠落・重複・不一致の確認も計算側で行います。
[S 造ルート 2](../crates/sepika-job/src/steel_route_two.rs)では、求解した長期と地震時の応答を
[割増と検定範囲の判定](../crates/sepika-design-jp/src/steel_route_two.rs)に渡します。
接合部と壁の集計や計算根拠の参照には検定対象と種別を使い、表示ラベルから種別を復元しません。
画面と CSV は[検定位置の区分](../crates/sepika-design-jp/src/design_position.rs)に表示名を付けます。

共通機能で時刻歴の波形と層応答分布を取得するときは、選択中の解析結果を参照します。
[時刻歴の部材履歴](../crates/sepika-solver/src/dynamic/timehistory/member.rs)と増分解析は、
[弦からの材端回転](../crates/sepika-solver/src/common/member_recording.rs)の算定を共有します。
増分解析の[部材応答](../crates/sepika-solver/src/nonlinear/pushover/types.rs)では、曲げ軸と履歴の採用端を判定します。
[断面の比較用曲線](../crates/sepika-section/src/mn_surface/comparison.rs)は同じ断面と強度から算定し、
解析で使用した復元力特性の表示とは区別します。

[保有水平耐力の評価](../crates/sepika-job/src/holding/mod.rs) では、アプリが方向・加力符号ごとの保存結果と
現在の入力を照合し、Ds 判定用と Qu 比較用の評価点を渡します。計算側は[崩壊時の評価点と層範囲](../crates/sepika-job/src/holding/points.rs)
を確認し、同じ壁展開済みモデルを [RC 柱の照査](../crates/sepika-design-jp/src/secondary/rc_column_evaluation.rs) と部材種別の判定に使います。
画面と CSV は同じ[層別の耐力比較](../crates/sepika-design-jp/src/secondary/holding_capacity.rs)と[採用保留の理由](../crates/sepika-job/src/holding/conditions.rs)を使い、
独立に算定できた非崩壊階の結果や耐力不足も表示します。
[Ds の決定](../crates/sepika-design-jp/src/secondary/holding_ds.rs)と[指定脆性部材の耐力比](../crates/sepika-design-jp/src/ultimate/brittle.rs)は `sepika-design-jp` が担当します。

[保有水平耐力](../crates/sepika-app/src/app/actions/design/holding.rs)と[終局検定](../crates/sepika-app/src/app/actions/design/ultimate.rs)の表示では、
`holding_review` と `ultimate_review` が準備済みモデルと記録済みの応答を読み取ります。
診断への記録は実行操作で行います。表示によって剛域、生成パネル、採用元を更新しません。表示する βu は照合した採用元の層別応答から取得します。

[準備計算の集計](../crates/sepika-job/src/preparation_result.rs) と
[層指標の算定](../crates/sepika-design-jp/src/secondary/story_metrics.rs) は、
アプリから受け取った周期や方向別の解析結果が利用できないときも、独立に評価できる結果と算定不能の理由を返します。
[地震応答を扱うジョブ](../crates/sepika-job/src/parallel_seismic.rs)が、層剛性の記録と単独照査で必要な補足解析を担当します。

GUIはモデル・解析状態と表示・選択状態を分離します。編集は編集コマンドを通し、
計算とモデルの処理を画面へ複製しません。所有権と編集経路は
[ADR 0257](adr/0257-crate-dependencies.md)、プロジェクトの保存対象は[ADR 0260](adr/0260-single-project-model.md)を参照してください。

各クレートの直接依存が[許可した依存先](../xtask/src/check_deps.rs)に収まることを、通常用とテスト用に分けて CI と次のコマンドで確認します。

```bash
cargo run -p xtask --locked -- check-deps
```

同じ検査で、公開 API と[責務をまたぐ判定](../xtask/src/check_deps/responsibilities.rs)、[診断台帳](diagnostics.json)の登録・変更も確認します。鋼部材の照査には、ジョブから増分解析へ渡す [SteelEvaluation](../crates/sepika-solver/src/nonlinear/pushover/steel_limits.rs) を使います。[設計側](../crates/sepika-design-jp/src/steel/limits.rs)が照査し、解析側が確定前の打切りと確定後の記録を扱います。

## 計算結果と診断

[診断の共通型](../crates/sepika-core/src/diagnostic.rs)はコード・重要度・本文と、該当する場合は対象・位置・ステップを持ちます。発番元は判定の責務で決めます。判定を持つ層で診断を作るか、その層が記録した判定結果から診断に変換します。重要度から計算の停止や設計への採用可否を決める処理は置きません。発番・移管の扱いは [ADR 0301](adr/0301-diagnostic-codes.md) に従います。

[App::diagnostic_report](../crates/sepika-app/src/app/diagnostics.rs) は画面の選択に依存せず、保持結果を入力と照合して工程順に返します。[ADR 0302](adr/0302-diagnostic-report.md) に従い、計算書などで利用するときは各区分の状態を先に確認します。今回失敗と前回結果は別の区分で返すため、前回値を今回の成功として扱わないでください。[保存時の記録](../crates/sepika-app/src/app/diagnostics/archive.rs)と現在の診断を区別し、入力と設定が一致するときだけ実行失敗を復元します。終局検定と保有水平耐力は実行した判定を方向別に保持します。増分解析では対象と位置ごとの回数、発生ステップ、最大比のステップを返します。[診断CSVと計算書の診断章](../crates/sepika-app/src/app/diagnostics/output.rs)は同じ区分と集約結果を使用します。

## クレート一覧

| クレート | 役割 |
|----------|------|
| `sepika-core` | 基本データ構造・DOF 管理・荷重組合せ・壁解析モデル生成 |
| `sepika-math` | 疎行列・ソルバ |
| `sepika-material` | 一軸材料履歴則 |
| `sepika-section` | 断面性能、曲げ耐力、RC 部材・壁のせん断耐力 |
| `sepika-element` | 梁・板・仕口パネル要素、RC 梁の材端ばね |
| `sepika-load` | Ai 分布・床/壁/部材の荷重・重量・質量 |
| `sepika-solver` | 力学量、数値解析、収束・停止制御 |
| `sepika-design-jp` | 日本の規準の適用、設計計算と結果の採否 |
| `sepika-io` | プロジェクト・結果の入出力、波形ライブラリ |
| `sepika-edit` | 編集トランザクション |
| `sepika-job` | 解析の前処理、解析条件の適用、求解と検定の実行順序 |
| `sepika-app` | 操作の実行、編集履歴、解析結果の採用と保存 |
| [`sepika-pdf`](../crates/sepika-pdf/src/lib.rs) | 印刷用の文字列と図を組版し、PDF を生成 |
| `sepika-desktop` | Windows 版・Web 版の画面状態と描画、実行ファイル `sepika-desktop` |

## 関連情報

- [設計判断](adr/README.md)
- [APIリファレンス](https://hrntsm.github.io/SEPIKA/api/sepika_core/index.html)
