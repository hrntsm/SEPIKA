# アーキテクチャ

SEPIKA は 13 の製品クレートからなります。アプリケーションが編集、永続化、構造計算の
各系統を組み合わせます。[ADR 0257](adr/0257-crate-dependencies.md) に依存の方針を定めています。

主な処理の呼び出し方向を示します。共通のモデルや結果型の参照は省略しています。

```text
gui → app ┬→ edit → core
          ├→ io   → core
          └→ job  ┬→ design-jp → 解析応答・断面性能・荷重の参照
                  ├→ solver    → element → section → material
                  │            → math
                  └→ load      → core
```

## UI と計算の分担

| クレート | 担当する処理 |
| --- | --- |
| `sepika-app` | 解析の実行と確認待ち、保存結果と入力の照合、結果の採用・破棄、検討案の比較、保存と出力 |
| [`sepika-gui`](../crates/sepika-gui/src/app/mod.rs) | 入力、画面選択、描画、ダイアログ |
| `sepika-job` | 解析条件の適用、波形 CSV の数値変換、準備計算の集計、解析対象の選別、求解と検定の組み立て |
| `sepika-design-jp` | 検定比の合否と未評価の判定、床の支持条件と検定、層指標・主軸角、部材種別、検定位置の判定 |
| `sepika-solver` | 標準地震力の層別分布と採用係数、時刻歴と増分解析の部材応答、代表波形の最大絶対値、材端別のヒンジ履歴の集計 |
| `sepika-element` | 要素の応答、梁の変形補間、仕口パネルの生成と除去、断面内のファイバーの降伏判定と集計 |
| `sepika-section` | 断面の降伏曲面と比較用の材端骨格曲線の算定 |
| `sepika-core` | 入力モデルの材軸方向、間柱の下端、壁版の自重負担率の判定 |

[アプリケーションの公開 API](../crates/sepika-app/src/app/mod.rs) は GUI に依存しません。
別のフロントエンドからは `App::request_analysis` で解析を要求し、未設定の割当領域がある場合は
`resume_pending_analysis` または `cancel_pending_analysis` で応答します。
`poll_job` で結果を受け取り、`run_design_check` で検定し、`current_design_results` で現入力との一致を確認します。
画面のフォーカスで検定の応力源は変わりません。対象を変更するときは `select_displayed_result` を使います。
`sepika-app` が選択中の保存結果と入力の一致を確認し、[`sepika-job` の検定処理](../crates/sepika-job/src/member_design.rs)が
架構の検定に必要な重力応答を求め、床と架構の検定結果を返します。架構の入力がない場合は床だけを検定します。

[モデル編集](../crates/sepika-app/src/app/actions/mod.rs)では、`try_apply_model_edit` が操作ごとに変更の有無、または拒否・確認待ちの理由を返します。
節点表の一括編集は `apply_edits_preserving_assignments` が一度の Undo で取り消せる単位にまとめ、版や入力荷重を失う編集を拒否します。
GUI がファイルを選択し、`sepika-app` が[波形の読み込み](../crates/sepika-app/src/app/actions/wave_library.rs)と
[レポートの保存](../crates/sepika-app/src/app/actions/io.rs)を行います。

[検討案の比較](../crates/sepika-app/src/app/study/comparison.rs)は `Comparison::new` で計算時の入力と結果を保持し、
`results` で現在案との一致を再確認します。再編集や再計算があれば、保持した値を残して差の判定を止めます。
断面変更は計算時の入力から抽出し、自動荷重と階重量は選択したケースの解析モデルで比較します。
[検定式ごとの判定](../crates/sepika-design-jp/src/check_ratio.rs)は、未評価を含む場合も判明した不適合を残します。
[部材・節点ごとの集計](../crates/sepika-app/src/app/check_ratio.rs)、検討案の比較、レポート出力にはこの判定を使います。
[RC 梁の段別付着照査の入力](../crates/sepika-design-jp/src/ultimate/beam_bond_input.rs)と
[CMQ の部材応答](../crates/sepika-job/src/cmq.rs)は画面を介さず取得できます。

準備計算の地震力一覧は、[標準地震力の算定](../crates/sepika-solver/src/statics/analysis/seismic.rs)で使った層と係数をそのまま表示します。
`sepika-app` と `sepika-gui` から `sepika-load` への直接依存はテストに限ります。
[梁の変形補間](../crates/sepika-element/src/frame/deflection.rs)は要素側が行います。
CMQ 図では、`sepika-job` が選択された大梁について同じ断面の曲げとせん断を一度に取得し、
GUI が表示倍率と構面への投影を決めます。

[公開 API の結合テスト](../crates/sepika-app/tests/application.rs)は画面なしで実行します。画面状態の復元や描画は `sepika-gui` で検証します。
依存方向とテスト範囲は [ADR 0256](adr/0256-gui-session.md) を参照してください。

```bash
cargo test -p sepika-app --no-default-features --locked --test application
cargo test -p sepika-gui --locked
cargo run -p sepika-gui --locked
```

荷重組合せを単体で実行するときは [CombinationJob](../crates/sepika-job/src/static_analysis.rs) が
水平力を確認してからモデルを保持します。一括解析は同じ判定を用い、成功したケースと組合せ、
除外・失敗した対象と理由を返します。アプリは荷重ケース番号と組合せ名を使って表示・保存する結果を更新します。
同期実行とバックグラウンド実行は同じ計算入口を使います。
[案ごとの自動生成荷重の比較](../crates/sepika-job/src/auto_loads.rs)は同じケース ID を照合し、手入力分を除外します。

[部材検定](../crates/sepika-job/src/member_design.rs) では、アプリから選択中の保存応答と検定対象の断面力を受け取り、
対応する長期応答を合成します。荷重状態の判定と、保存した鋼梁の応答の欠落・重複・不一致の確認も計算側で行います。
画面と CSV は[検定位置の区分](../crates/sepika-design-jp/src/design_position.rs)に表示名を付けます。

時刻歴の波形と層応答分布は、選択中の解析結果を直接参照します。
[時刻歴の部材履歴](../crates/sepika-solver/src/dynamic/timehistory/member.rs)と増分解析は、
[弦からの材端回転](../crates/sepika-solver/src/common/member_recording.rs)の算定を共有します。
増分解析の[部材応答](../crates/sepika-solver/src/nonlinear/pushover/types.rs)では、曲げ軸と履歴の採用端を判定します。
[断面の比較用曲線](../crates/sepika-section/src/mn_surface/comparison.rs)は同じ断面と強度から算定し、
解析で使用した復元力特性の表示とは区別します。

[保有水平耐力の評価](../crates/sepika-job/src/holding/mod.rs) では、アプリが方向・加力符号ごとの保存結果と
現在の入力を照合し、Ds 判定用と Qu 比較用の評価点を渡します。計算側は[崩壊時の評価点と層範囲](../crates/sepika-job/src/holding/points.rs)
を確認し、同じ壁展開済みモデルを [RC 柱の照査](../crates/sepika-job/src/holding/rc_column.rs) と部材種別の判定に使います。
画面と CSV は同じ[採用保留の判定](../crates/sepika-job/src/holding/conditions.rs)を使い、
独立に算定できた非崩壊階の結果や耐力不足も表示します。

[準備計算の集計](../crates/sepika-job/src/preparation_result.rs) と
[層指標の算定](../crates/sepika-design-jp/src/secondary/story_metrics.rs) は、
アプリから受け取った周期や方向別の解析結果が利用できないときも、独立に評価できる結果と算定不能の理由を返します。
[地震応答を扱うジョブ](../crates/sepika-job/src/parallel_seismic.rs)が、層剛性の記録と単独照査で必要な補足解析を担当します。

GUIはモデル・解析状態と表示・選択状態を分離します。編集は編集コマンドを通し、
計算とモデルの処理を画面へ複製しません。所有権と編集経路は
[ADR 0003](adr/0003-single-writer-edit-commands.md)、断面案の検討の保存と採用は[ADR 0140](adr/0140-remove-mcp-and-local-ai.md)を参照してください。

各クレートの直接依存が[許可した依存先](../xtask/src/check_deps.rs)に収まることを、通常用とテスト用に分けて CI と次のコマンドで確認します。

```bash
cargo run -p xtask -- check-deps
```

## クレート一覧

| クレート | 役割 |
|----------|------|
| `sepika-core` | 基本データ構造・DOF 管理・荷重組合せ・壁解析モデル生成 |
| `sepika-math` | 疎行列・ソルバ |
| `sepika-material` | 一軸材料履歴則 |
| `sepika-section` | 断面性能、曲げ耐力、RC 部材・壁のせん断耐力 |
| `sepika-element` | 梁・板・仕口パネル要素、RC 梁の材端ばね |
| `sepika-load` | Ai 分布・床/壁/部材の荷重・重量・質量 |
| `sepika-solver` | 各種解析 |
| `sepika-design-jp` | 日本仕様設計計算 |
| `sepika-io` | プロジェクト・結果の入出力、波形ライブラリ |
| `sepika-edit` | 編集トランザクション |
| `sepika-job` | 解析前処理・解析条件・解析の純粋計算 |
| `sepika-app` | 操作の実行、編集履歴、解析結果の採用と保存 |
| `sepika-gui` | 画面状態と描画、実行ファイル `sepika` |

## 関連情報

- [設計判断](adr/README.md)
- [APIリファレンス](https://hrntsm.github.io/SEPIKA/api/sepika_core/index.html)
