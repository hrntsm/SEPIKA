# 物件を開く・保存する

<a id="gui-からの操作"></a>

[スタート](../../../model/workspace/index.md#スタートから物件を開く)で例題・新規作成・既存の物件から選びます。作業中は画面上部のボタンを使います。

| 目的 | Windows 版 | Web 版 |
| --- | --- | --- |
| OVIKA を読み込む | 「開く」でファイルを選択 | 「開く」でブラウザへ読み込む |
| 変更を残す | 「保存」で現在のファイルを更新。保存先がなければ指定 | 同じブラウザの同じプロファイルに自動保存 |
| 別のファイルに残す | 「別名保存」で保存先を指定 | 「OVIKA 出力」でファイルに保存 |

**Windows 版の復元用コピーとWeb 版のブラウザ内の保存**は、物件ファイルとは別に管理されます。パソコンやブラウザを替える前に、ファイルを保存してください。Web 版ではサイトデータを消すとブラウザ内の物件も消えます。

- [保存待ち・保存失敗時の対応](../../../model/workspace/index.md#自動保存と復元)
- [計算結果を含めて保存する条件](saved.md)

<div class="impl-ref">

**実装参照**　`crates/sepika-desktop/src/ui/files.rs`、`crates/sepika-desktop/src/ui/autosave.rs`、`crates/sepika-desktop/src/ui/storage.rs`。

</div>
