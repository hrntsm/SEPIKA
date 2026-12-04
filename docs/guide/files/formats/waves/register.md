# 波形の登録

[波形ライブラリ](../04_波形ライブラリ.md)の項目一覧

ファイルメニューの「🌊 波形を保存…」から、波形 CSV を選んでライブラリへコピーします（この操作では解析は実行しません）。ライブラリに同名の波形が既にある場合は、上書き確認ダイアログを表示します。

<div class="impl-ref">

**実装参照**：`sepika_app::app::App::{register_wave_to_library_dialog, confirm_register_wave}`（`crates/sepika-app/src/app/actions/wave_library.rs`）が受け付け、コピーは `sepika_io::wave_library::register_wave` が行います。

</div>
