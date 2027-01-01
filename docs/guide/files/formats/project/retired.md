# 廃止されたモデル入力

[OVIKA — SEPIKA Project File](../01_プロジェクト形式_ovika.md)の項目一覧

**次の旧項目を含むOVIKAは開けません。** 空欄、空の一覧、ゼロ、既定値でも、現行形式にない項目が保存されていれば読込を中止します。

## 入力モデルの旧項目

| 対象 | 読み込めない項目 |
| --- | --- |
| ハンチ・継手位置を持つ旧部材属性 | `member_detail_attrs` |
| 一本部材の旧指定 | `girder_groups` |
| 鉄骨部材の検定属性 `steel_design_attrs` | `joint_flange_loss`、`joint_web_loss`、`scallop_web_loss` |
| 廃止した部材別の属性 | `brb_attrs`、`pca_attrs` |
| 床板・壁版の旧形状指定 | `slabs` または `wall_plates` の各要素の `shape` |
| 床板の先端荷重 | `slabs` の各要素の `tip_loads` |
| 自立壁の旧n倍法設定 | `stress_cfg` の `misc_wall_n` |
| 積算専用の数量設定 | `quantity_cfg` |

旧形式では、通常の床板・壁版にも `shape` があり、先端荷重を置いていない床板にも空の `tip_loads` がある場合があります。入力値の有無と、ファイルに項目があるかどうかは別です。

## 廃止した設定値

| 保存位置 | 読み込めない値 |
| --- | --- |
| 部材荷重の生成元 `source` | 旧床板の先端荷重から生成された `SlabTip` |
| 部材別履歴則 `member_hysteresis_attrs` の `rule` または `rule_th` | `KarsanJirsa`、`TsujiYamada` |

旧項目や荷重を自動削除して別のモデルへ変換する処理はありません。同梱の解析・検定結果も引き継ぎません。

<div class="impl-ref">

**実装参照**　読込と廃止入力の検査は `crates/sepika-io/src/ovika.rs`、部材属性の境界条件は `crates/sepika-io/tests/ovika_reference_boundaries.rs`。

</div>
