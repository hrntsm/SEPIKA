# アーキテクチャ

SEPIKA は 12 のクレートから成る階層型アーキテクチャで構成されています。

```
Layer 0: sepika-core（基本データ構造・DOF 管理・荷重組合せ・壁解析モデル生成）、sepika-math（疎行列・ソルバ）、
         sepika-material（一軸材料履歴則）
Layer 1: sepika-section（断面性能算定）、sepika-load（Ai 分布・床/壁/部材の荷重・重量・質量）
Layer 2: sepika-edit（編集トランザクション）
Layer 3: sepika-element（梁・板・仕口パネル要素）
Layer 4: sepika-solver（各種解析）、sepika-io（結果 I/O）
Layer 5: sepika-design-jp（日本仕様設計計算）
Layer 6: sepika-job（解析前処理・解析条件・解析の純粋計算）
Layer 7: sepika-app（GUI アプリケーション）
```

## UI と計算の分担

| クレート | 担当する処理 |
| --- | --- |
| `sepika-app` | 画面入力、実行制御、保存結果と入力の照合、結果の採用・破棄、表示と出力 |
| `sepika-job` | 解析条件の適用、波形の読取、準備計算の集計、解析対象の選別、求解と検定の組み立て |
| `sepika-design-jp` | 床の支持条件と検定、層指標・主軸角、部材種別などの算定と判定 |

荷重組合せを単体で実行するときは [CombinationJob](../crates/sepika-job/src/static_analysis.rs) が
水平力を確認してからモデルを保持します。一括解析は同じ判定を用い、成功したケースと組合せ、
除外・失敗した対象と理由を返します。アプリは荷重ケース番号と組合せ名を使って表示・保存する結果を更新します。
同期実行とバックグラウンド実行は同じ計算入口を使います。

[部材検定](../crates/sepika-job/src/member_design.rs) では、アプリから選択中の保存応答と検定対象の断面力を受け取り、
対応する長期応答を合成します。荷重状態や応答の不足による未検定の判定も計算側で行います。

[保有水平耐力の評価](../crates/sepika-job/src/holding/mod.rs) では、アプリが方向・加力符号ごとの保存結果と
現在の入力を照合し、Ds 判定用と Qu 比較用の評価点を渡します。計算側は[崩壊時の評価点と層範囲](../crates/sepika-job/src/holding/points.rs)
を確認し、同じ壁展開済みモデルを [RC 柱の照査](../crates/sepika-job/src/holding/rc_column.rs) と部材種別の判定に使います。
画面と CSV は同じ[採用保留の判定](../crates/sepika-job/src/holding/conditions.rs)を使い、
独立に算定できた非崩壊階の結果や耐力不足も表示します。

[準備計算の集計](../crates/sepika-job/src/preparation_result.rs) と
[層指標の算定](../crates/sepika-design-jp/src/secondary/story_metrics.rs) は、
アプリから受け取った周期や方向別の解析結果が利用できないときも、独立に評価できる結果と算定不能の理由を返します。

GUIはモデル・解析状態と表示・選択状態を分離します。編集は編集コマンドを通し、
計算とモデルの処理を画面へ複製しません。所有権と編集経路は
[ADR 0003](adr/0003-single-writer-edit-commands.md)、断面案の検討の保存と採用は[ADR 0140](adr/0140-remove-mcp-and-local-ai.md)を参照してください。

依存方向は上層から下層のみと定めているため、循環依存が生じていないかを次のコマンドで検出します。

```bash
cargo run -p xtask -- check-deps
```

## クレート一覧

| クレート | 役割 |
|----------|------|
| `sepika-core` | 基本データ構造・DOF 管理・荷重組合せ・壁解析モデル生成 |
| `sepika-math` | 疎行列・ソルバ |
| `sepika-material` | 一軸材料履歴則 |
| `sepika-section` | 断面性能算定 |
| `sepika-element` | 梁・板・仕口パネル要素 |
| `sepika-load` | Ai 分布・床/壁/部材の荷重・重量・質量 |
| `sepika-solver` | 各種解析 |
| `sepika-design-jp` | 日本仕様設計計算 |
| `sepika-io` | 結果 I/O |
| `sepika-edit` | 編集トランザクション |
| `sepika-job` | 解析前処理・解析条件・解析の純粋計算 |
| `sepika-app` | GUI アプリケーション |

## 関連情報

- [設計判断](adr/README.md)
- [APIリファレンス](https://hrntsm.github.io/SEPIKA/api/sepika_core/index.html)
