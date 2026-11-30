# 大梁・柱の通常断面検定の指定位置

関連: [Issue #2045](https://github.com/hrntsm/SEPIKA/issues/2045)、[ADR 0182](../adr/0182-normal-design-check-sections.md)。

## 再現条件と独立値

| 照合対象 | 入力と独立な期待値 |
| --- | --- |
| S造片持ち大梁 | 材長8,000 mm。自由端に22.5 kN、i端から2,000 mmに逆向きの40 kN。釣合いより両端・中央の強軸曲げの絶対値は100、90、0 kN·m。指定外の2,000 mmの135 kN·mは比較位置に加えない。内部最大により C=1、短期許容曲げ応力度は98.3121 N/mm²。指定断面の短期最大曲げ比は0.885847849。 |
| 中間横補剛3箇所のS造単純梁 | 材長8,000 mm。i端から1,000 mmの100 kNで反力は87.5／12.5 kN。曲げ極値は1,000 mm、指定外の補剛端2,000／6,000 mmも照査しない。中央の曲げは50 kN·m。両隣の補剛区間の端部曲げ比は−2/3、−1/2。C=1.183333…／1.3、短期許容値227.1922／227.8716 N/mm²、中央の曲げ検定比0.191664941／0.191093451。 |
| XYZ偏心のS造片持ち大梁 | 接続節点は [0,0,0]、[8000,−520,−300] mm、偏心は [200,−520,150]、[−300,0,450] mm。実材軸の0／50／100%は [200,−520,150]、[3950,−520,150]、[7700,−520,150] mm。j節点の鉛直下向き1 kNの作用点から各切断面への腕で、強軸曲げの絶対値は7.8／4.05／0.3 kN·m。j接続節点まわりは0であり、同じ値にならない。自由体の軸力と強軸せん断力の絶対値も各位置で照合する。 |
| RC大梁 | 節点間6,000 mm。準備計算で定まったフェース距離をi側400 mm・j側1,000 mmとしたモデル。両端と中央は400／3,000／5,000 mm。フェース間中点の2,700 mmは照査しない。i端ハンチ長800 mmと継手4,200 mmを入力した場合は、1,200／4,200 mmを加える。 |
| 上下対称H形鋼柱 | 材長3,000 mm。柱頭の115 kNとi端から1,000 mmの逆向き135 kN。強軸曲げは両端・中央で210／172.5／0 kN·m。1,000 mmの230 kN·mは指定外。C=1、短期許容値192.3854 N/mm²、端部と中央の比0.950633641／0.780877634に対し、指定外の極値で照査した場合の比は1.041170179。指定断面では同じ荷重状態の断面力で比較する。別の試験では入力済みの継手が集中荷重点に一致するモデルで左右それぞれの軸力との組合せを確認する。 |

## 照合入口と限界

- 公開線形静的確定応答と通常検定で、[S造大梁](../../crates/sepika-design-jp/tests/steel_beam_span.rs)、[RC大梁とたわみ](../../crates/sepika-design-jp/tests/girder_deflection.rs)、[鋼柱](../../crates/sepika-design-jp/tests/steel_column_span.rs)を照合する。選択位置の応答がない場合と、集中荷重の切断側を比較できない場合には近接位置で代用しない。
- [GUIの大梁](../../crates/sepika-app/src/app/steel_beam_span_tests.rs)と[GUIの柱](../../crates/sepika-app/src/app/steel_column_span_tests.rs)は、通常検定と保存・再読み込み、旧検定を失効させて保存応答から再検定する経路を照合する。
- 照合は表の荷重・幾何条件と既存回帰に限る。指定断面間の適合、個々のハンチや継手の詳細設計、規準式の再検証、実機GUIの手動操作は確認範囲外。RC柱の長期せん断と、たわみなどの全体評価には今回の位置限定を適用しない。

## ローカル実行結果

Windows、Rust stable 1.100.1 で実行した。公開確定応答・通常検定の独立値、保存検定の失効後の再検定、同じ組合せにおけるGUIと確定応答APIの位置・検定比が一致した。

- `cargo test -p sepika-core -p sepika-solver -p sepika-design-jp -p sepika-app --features sepika-app/gui --locked --no-fail-fast`

  3,791件成功、失敗0件、既定の除外6件。
- `cargo clippy -p sepika-core -p sepika-solver -p sepika-design-jp -p sepika-app --all-targets --features sepika-app/gui --locked -- -D warnings`

  成功。
- cargo fmt -p sepika-core -p sepika-design-jp -p sepika-solver -p sepika-app -- --check、xtask check-docs、mdbook build docs

  成功。

## 検定断面の表示

検定表で「i端」「中央」「j端」と数値位置が同じセルに表示され、CSVの「検定断面」列が各行の数値位置・検定比に対応することを確認した。SRC大梁の非対称な材端フェースとハンチ端・継手、算定できない行の断面名も確認した。表示修正後の sepika-app（GUI有効）・sepika-design-jp の回帰テストは2,651件成功、失敗0件、既定の除外4件。両クレートの Clippy、文書リンク検査、mdBook ビルドは成功。
