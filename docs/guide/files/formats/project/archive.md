# 保存形式の構成

[OVIKA — SEPIKA Project File](../01_プロジェクト形式_ovika.md)の項目一覧

OVIKAは ZIP 形式の物件ファイルです。任意項目がないときの扱いは [保存対象と再読込](saved.md) を参照してください。

## 収録するファイル

| 項目 | 必須 | 内容 |
| --- | --- | --- |
| `manifest.json` | 必須 | スキーマ版、単位系、作成元、各保存項目の名前と SHA-256 |
| `model.msgpack` | 必須 | 入力モデル |
| `preparation.msgpack` | 任意 | 準備計算結果 |
| `results.msgpack` | 任意 | 解析・検定結果 |
| `report_info.msgpack` | 任意 | 表紙情報・改訂番号・記載事項別の設計者記述・別途資料索引 |
| `diagnostics.msgpack` | 任意 | 保存時の診断一覧と直近の実行失敗などの記録 |
| `analysis_settings.msgpack` | 任意 | 解析・検定設定、波形の選択、プロジェクト識別と固定参照 |

## 読み込み時の確認

`manifest.json` のスキーマ版は 1、単位系は `internal: N-mm-s`、作成元は `SEPIKA` です。読込時に確認する項目とサイズの上限は [読込時の整合確認と保存方法](integrity.md) に示します。

入力モデルの構造体は、入れ子も含めて MessagePack のフィールド名付きマップで保存します。フィールドの並び順は問いません。

- **鉄筋寸法**　RC梁柱の標準呼び名は文字列、数値径は数値です。標準公称値で検定する場合は、断面編集で標準呼び名を指定します。
- **要素種別**　`elements[].kind` は名前で指定します。追加データを持たない種別は文字列で表し、番号は使いません。
- **未定義の項目**　未定義の要素種別や、入力モデルの最上位・階データに定義されていない項目があると、読込を拒否します。

立体時刻歴・質点系時刻歴の同梱結果は、計算時入力との対応を確認できない場合に復元せず、対象を通知します。復元した結果を現在の入力に再利用する条件は [保存結果の計算契約と再実行](results.md) に示します。

<div class="impl-ref">

**実装参照**　`crates/sepika-io/src/manifest.rs`、`crates/sepika-io/src/ovika.rs`、`crates/sepika-app/src/app/actions/io.rs`。

</div>
