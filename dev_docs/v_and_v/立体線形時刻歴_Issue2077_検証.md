# 立体線形時刻歴の全区間応答と保存の検証（#2077）

[Issue #2077](https://github.com/hrntsm/SEPIKA/issues/2077)・[ADR 0190](../adr/0190-remove-linear-timehistory-restart.md)

## 条件

S造ポータル架構（`sepika_app::sample::portal_frame`、仕口パネルなし、明示重力組合せあり）を単一スレッドで加振した。波形は X・Y の2方向、時間刻み 0.02 s、6 点で、詳細記録は3ステップごととした。応答の比較元と旧途中状態は変更前の `cc8a4c56e8619a670088e654d08188380876db06` で実行して得た。

旧途中状態の固定入力は [issue2077-legacy.sepika-th](../../crates/sepika-app/tests/fixtures/issue2077-legacy.sepika-th)。確定ステップ2（0.04 s）で旧公開ジョブから生成した。SHA-256 は `afb79436b08a4e29c5867fd7039c12aa9e537ac033bdb8f96775010b51b4bb7d`。

## 変更前後の照合結果

同じモデルと波形の全区間応答は、変更前後で直列化した5,201バイトが完全に一致した。変更前の実行で保存した `.ovika` を変更後に開いた結果も、その応答と完全に一致した。比較には代表履歴、詳細フレーム、層応答、変位最大値、部材内力の包絡・軸力極値が含まれる。

## 回帰試験

恒久試験は [GUI・プロジェクト読込](../../crates/sepika-app/src/app/time_history_tests.rs)、[初期釣合い・全区間の独立値](../../crates/sepika-solver/src/dynamic/timehistory/tests/timeline.rs)、[間引き前の正負軸力極値](../../crates/sepika-solver/src/dynamic/timehistory/recording.rs) に配置した。

- 回帰例は時刻0から0.10 sまでの代表応答6点、詳細記録3点（0、0.06、0.10 s）、節点変位の最大値、軸力極値の記録、完了結果の `.ovika` 保存・再読込後の応答と部材履歴を照合する。
- 本番の時刻歴パネルを egui で描画し、通常実行が表示され、途中保存・読込・再開の操作がないことを確認する。旧途中状態は元の名前と `.ovika` に改名した名前の双方で通常の ZIP 形式エラーになり、表示中の完了結果を置き換えないことを確認する。

Windows の stable Rust 1.100.1 で `cargo test -p sepika-solver -p sepika-job -p sepika-app --features sepika-app/gui --locked -- --test-threads=1` を実行し、1,957件成功、0件失敗、5件無視だった。旧途中状態の拒否は `cargo test -p sepika-app --lib --locked app::time_history_tests` でも通過した。同じ3クレートの `cargo clippy` は、`sepika-app/gui` と `--all-targets --locked -- -D warnings` で警告なく通過した。製品文書は `check-docs` と `mdbook build docs` を通過した。

手動でのウィンドウ操作や任意のモデルにおける数値精度の再評価は行わない。積分、減衰、記録の算定方法を変更する作業ではない。
