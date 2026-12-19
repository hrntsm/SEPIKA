# SRC造・CFT造の対応終了の検証

対象は [#2073](https://github.com/hrntsm/SEPIKA/issues/2073) と [#2074](https://github.com/hrntsm/SEPIKA/issues/2074)。判断は [ADR 0183](../adr/0183-remove-src-cft.md) に記録した。

## 確認対象

- 旧SRC矩形梁・柱、角形・円形CFTを含むRC・S混在モデルを、現行の断面型で復号できないこと。失敗した読込が既に開いているモデル・解析結果を置き換えないこと。
- RC柱とS柱・梁を含む門型フレームで、各部材の構造種別、質量、鉛直載荷時の変位と断面検定が保持され、OVIKAから現行のモデル・計算結果を復元できること。500 mm角のRC柱は単位体積重量24 kN/m³、単位長重量6 N/mmを基準に、質量を重力加速度で換算して照合する。
- 解析契約120、検定契約137の保存成果を現行扱いにしないこと。旧成果の失効は、現行モデルで契約番号のみを前版にした既存の回帰試験を用いる。
- Sの角形・円形鋼管が空洞を保ち、通常の断面性能・質量・仕口パネルの生成と検定に使えること。RCの壁・柱梁接合部への既存の適用も確認する。

Appの混在モデル・読込失敗は [OVIKAのApp回帰試験](https://github.com/hrntsm/SEPIKA/blob/963272f93099e141e44eba5521a94f90f4aa7862/crates/sepika-app/src/app/frame_node_count_tests.rs)、保存成果の失効は [計算契約の試験](../../crates/sepika-app/src/app/result_contract_tests.rs) で検証する。S鋼管の [仕口パネル生成](../../crates/sepika-element/src/springs/panel_gen.rs) と [断面性能](../../crates/sepika-core/tests/built_box.rs) には既存の回帰試験を用いる。

## 実行結果

Windows（`stable-x86_64-pc-windows-msvc`、Rust 1.100.1）で確認した。

| 確認 | 結果 |
| --- | --- |
| `cargo test --workspace --features sepika-app/gui --no-fail-fast --locked --offline` | 成功4,929件、失敗0件、無視8件 |
| `cargo clippy --workspace --features sepika-app/gui --all-targets --locked --offline -- -D warnings` | 成功 |
| `cargo fmt --all --check`、`git diff --check` | 成功 |
| `target/debug/xtask.exe check-docs`、`mdbook build docs` | 成功 |

## 限界

今回の対象はソフトウェアの回帰検証。規準算定式の再照合、実験による妥当性確認、旧モデルの移行、手動GUI操作は対象外。
