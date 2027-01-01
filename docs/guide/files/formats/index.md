# モデル入出力（ファイル形式）

構造モデルの保存・読込には OVIKA（`.ovika`）を使います。[物件の開き方と保存先](project/gui.md)を参照してください。読込に失敗した場合は、現在のモデルを保持します。

<div class="impl-ref">

**実装参照**　`.ovika` は `sepika_io::ovika`（`save_ovika` / `load_ovika`、`crates/sepika-io/src/ovika.rs`）が入出力を担います。

</div>

現在の結果と時刻歴の履歴は保存条件が異なります。[OVIKAの保存対象と再読込](project/saved.md)を確認してください。外部波形は別途管理します。

## この章の内容

- [OVIKA プロジェクト形式（.ovika）](01_プロジェクト形式_ovika.md)
- [波形ライブラリ](04_波形ライブラリ.md)
