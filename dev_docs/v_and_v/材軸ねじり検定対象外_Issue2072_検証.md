# 材軸ねじりを検定対象外とした範囲の検証

対象は [#2072](https://github.com/hrntsm/SEPIKA/issues/2072)。照査範囲を限定する判断は[ADR 0189](../adr/0189-member-torsion-outside-design-checks.md)、製品仕様は[材軸ねじりの対象範囲](../../docs/calc_basis/06_一次設計/README.md#材軸ねじりの対象範囲)を参照。

| 検証条件 | 比較対象と観測内容 |
| --- | --- |
| 円形鋼管柱頭に ±100 kN·m を作用、無載荷を対照 | 材端と中央の断面力 Mx は載荷と釣り合い、純ねじりでは他の断面力がゼロ。ねじりの有無を検定比の 0 と混同しない。 |
| 円形鋼管柱の引張 1,500 kN、材軸ねじりを併存 | 断面積は π(100²−90²) mm²。短期引張許容 235 N/mm² との独立した比較で検定比は 1 を超える。ねじりを照査せず、この軸力 NG を保持する。 |
| RC柱のゼロ、非零、非有限の Mx | ねじりの対象外理由と、既知の軸力または帯筋間隔による不適合を区別する。非零の最小正値もゼロにはしない。 |
| RCの静的・両端ヒンジ略算と増分・確定総応答 | GUIまたは公開検定結果に対象外を明示し、軸別せん断の既知の比較値を変更しない。 |
| H形鋼柱の純ねじりと旧検定契約版の保存成果 | 保存・再読込と再検定で Mx を含む解析断面力は一致する。旧検定結果は失効し、再検定後のCSV・GUIは対象外を示す。 |

Windowsのstable Rustで次の確認を実行した。

- `cargo test -j 1 -p sepika-core -p sepika-design-jp -p sepika-app --features sepika-app/gui --locked --offline` — 2,623成功、0失敗、既存の5件は無視。ねじれと偏心率の既存試験を含む。
- `cargo clippy -p sepika-core -p sepika-design-jp -p sepika-app --features sepika-app/gui --all-targets --locked --offline -- -D warnings` — 成功。
- `cargo run -p xtask --locked --offline -- check-docs`、`mdbook build docs` — 成功。

ねじり耐力式・ねじりを含む組合せの妥当性は対象外。微小な実作用と丸め残差を区別する数値判定は [#1518](https://github.com/hrntsm/SEPIKA/issues/1518) で扱う。
