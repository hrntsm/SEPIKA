# 波形の登録

[波形ライブラリ](../04_波形ライブラリ.md)への登録は、入力ファイルをユーザーごとの保存先にコピーする操作です。同じユーザーの別の物件からも参照できます。

- 同名の波形があり、上書きを指定しなかった場合は、確認が必要なファイルを返し、コピーを保留します。
- 同名ファイルを上書きすると、ほかの物件でも[保存時の内容と異なる](../project/waveforms.md)場合があります。
- 登録だけでは解析を実行しません。入力条件は[CSV入力仕様](csv.md)を確認してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-app/src/app/actions/wave_library.rs`、`crates/sepika-io/src/wave_library.rs`。

</div>
