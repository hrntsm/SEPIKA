# `.ovika` との連携

[波形ライブラリ](../04_波形ライブラリ.md)の項目一覧

保存対象と可搬性は[OVIKAの外部波形と可搬性](../project/waveforms.md)を正本とします。一回限りの「📂 波形CSVを開いて実行…」はライブラリ参照を保存しません。

「▶ 選択した波形で実行」で実行した波形のファイル名と、実行時点のファイル内容の SHA-256 は、解析タブの設定値に同梱して保存します。プロジェクトを開き直すと、ライブラリに同名のファイルが存在する限り、この選択を自動的に復元します。

- ライブラリにファイルが見つからない場合（削除された等）は、通知したうえで選択を解除します。
- ファイルは見つかるが内容（SHA-256）が保存時と異なる場合（ライブラリ側で上書きされた等）は、選択は維持したうえで内容が変わっている旨を通知します。

<div class="impl-ref">

**実装参照**：保存・復元は `sepika_app::app::App::save_project_to_opts` と `App::{restore_wave_library_selection, restore_lumped_wave_library_selection}`（`crates/sepika-app/src/app/actions/wave_library.rs`）が行います。

</div>
