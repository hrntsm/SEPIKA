# 解析の実行手順

Windows 版・Web 版では、[準備計算](../preparation/index.md)の後、目的に合わせて操作を選びます。

| 目的 | 操作 | 確認するもの |
| --- | --- | --- |
| 一つの荷重や組合せを調べる | 「解析」→「応力解析」 | [静的解析の応力図・変形・反力](static.md) |
| 長期・短期の検定比を比較する | 「断面算定」→「一括検定」 | [検定比図](../results/06_検定比の表示.md)の支配項目・未検定 |
| 計算書・結果図の記録を作る | 「解析」→「計算実行」 | [計算の範囲と記録の状態](../files/index.md#計算を実行して記録を保存する) |

「応力解析」と「一括検定」は図を更新します。計算書に使うには「計算実行」で必要な範囲まで計算し、物件を保存してください。

## 画面から実行できない解析

次の解析は共通の計算機能で扱います。Windows 版・Web 版の「計算実行」には含まれず、それぞれを単独で開始するボタンもありません。条件や保存済みの結果を読むときは次のページを参照してください。

- [固有値解析の条件](eigen.md)
- [増分解析の条件](pushover.md)と[建物全体の耐震評価](../../design/seismic/index.md)
- [時刻歴応答解析の条件](time-history.md)と[波形の保存先](../files/formats/04_波形ライブラリ.md)
- [質点系解析](../../theory/analysis/lumped-mass/index.md)

各解析の仮定と収束条件は[構造解析の方法](../../theory/analysis/index.md)に示します。

<div class="impl-ref">

**実装参照**　`crates/sepika-desktop/src/ui/ribbon.rs`、`crates/sepika-desktop/src/ui/calculation.rs`、`crates/sepika-job/src/calculation.rs`。

</div>
