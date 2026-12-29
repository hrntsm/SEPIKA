# 鋼圧縮材の有効細長比上限（Issue #901）

記録日: 2026-10-27。状態: 🔶。通常鋼の公開検定・表示・保存経路の有限Verificationであり、全規準適合、実験Validation、専門家サインオフ、手動GUIを意味しない。

## 根拠と適用範囲

2025年版『建築物の構造関係技術基準解説書』第2版第1刷（2026-02-11）、本文p175、3.6.3（分冊「第03章_構造細則/3.06_鉄骨造.pdf」PDF2頁）の原画像を確認した。令65条の圧縮力を負担する構造耐力上主要な鋼部材の柱200以下、柱以外250以下、および主軸ごとの有効座屈長/断面二次半径の最大値を対象とした。原画像・本文抽出は追跡しない。書誌・刊行状況は[#879記録](鉄骨材料と許容応力度_Issue879_原典照合.md)を参照。

公開一括検定は入力の断面力配列から既存危険断面位置を抽出し、引張正のNをそのまま検定器へ渡す。このため、応力度計算と同じ位置のN<0で圧縮を判定する。端部・中央・追加位置、各ケース・組合せを独立に扱い、別位置・別組合せの引張によって圧縮NGを相殺しない。検定位置間の未供給の内力分布を推定する機能は追加していない。上限・表示仕様の正本は[製品文書](../../docs/design/allowable/03_鋼構造_断面検定.md#圧縮材の有効細長比上限)を参照。

SRC/CFTは構造種別による既存別検定器を維持する。当時のBRBは製品Na・Lk/限界長の独立検定であり、芯材/拘束材の断面性能と令65用有効長の対応が未確認である。通常鋼λの流用・法令対象外の認定はせず、[#932](https://github.com/hrntsm/SEPIKA/issues/932)へスコープ分割した。BRB適合は令65適合を保証しない。

## 山形鋼の主軸未確認と制限（Issue #935）

山形鋼に固有の試験と未検定の扱いは [ADR 0356](../adr/0356-remove-steel-angle.md) による対応終了前の記録。現在の混在表示・組合せ切替の回帰には[平鋼を使う](テスト索引_鋼構造.md#鋼材断面)。

freshレビューで、山形鋼の幾何軸Iy/Izを主軸として扱う危険側反例を確認した。等辺L100×100×10 mmの矩形和による独立値はA=1900 mm²、Iy=Iz=1800043.859649 mm⁴、Iyz=-1065789.473684 mm⁴、Imin=734254.385965 mm⁴。両軸有効長6000 mmでは幾何軸λ=194.933512に対し主軸λ=305.2142288であり、柱200・他250の双方を超える。幾何軸の値を使うと小圧縮N=-1000 Nを適合と誤判定しうる。

coreの`SectionShape::calc_iy/calc_iz`が保持する幾何軸定義は変更しない。有効長と主軸の対応を推定せず、圧縮山形鋼は理由付き未検定へ制限した。これは確定NGや法令対象外の認定ではない。本格的な主軸・有効長・検定適用の対応は[#935](https://github.com/hrntsm/SEPIKA/issues/935)へ分割した。引張・軸力0への追加制限は行わず、それらの既存検定全体を再承認したものとも扱わない。

未検定位置を含む部材は他位置の適合値だけで集約しない。理由文字列による山形鋼だけの表示特例を避け、既存の検定不能結果を用いて、部材の適合色を抑止する。選択項目の確認済みNGと、全項目に残す構造規定NGは保持する。

## 結果表現と安全性

既存の構造規定成分を用い、上限超過時にλ/上限を不適合として返す。これは応力度比ではない。確定した法定不適合を応力度未対応によるSkippedで隠さないため、超過時は応力度検定より先に返す。表示の項目フィルタでも超過した構造規定を残す。NaN・無限値・負の有効長・非正の断面性能、表現不能な二次半径/λは理由付き未判定とし、0への補完で適合にしない。座屈長さ0の既存座屈無視契約は変更しない。

許容fc式・材料E共通適用・自動Kは変更しない。自動K原典の未確認、採用fcと告示式の差、BRB、設計ルートは本是正で確認済みとしない。#489は再開しない。

## 要素と回帰証拠

| 要素 | 独立期待値・試験入口 |
| --- | --- |
| 柱200/200.0001、梁・筋かい250/250.0001 | `tests/steel_slenderness.rs::issue901_statutory_boundaries_both_axes_and_terms_ignore_tension_and_zero_axial_force`。A10000、Iy400000000、Iz100000000、二次半径200/100mm。長短期・各軸支配・N=-100000/0/+100000、N0には二軸曲げ。比率の期待値は柱1.0000005、他1.0000004 |
| 不正入力・相似 | 同ファイル`issue901_invalid_compression_inputs_cannot_become_passing_zero_slenderness`と`issue901_similar_sections_have_no_artificial_slenderness_cutoff`。scale=1e-12/1e-6/1/1e6、I/Aのoverflow/underflowも拒否 |
| SRC/CFT非流用 | 同ファイル`issue901_composite_checkers_do_not_apply_ordinary_steel_limit`。構造種別で別検定器を選ぶ |
| 公開一括・位置混在 | 同ファイル`issue901_public_batch_retains_compression_failure_among_tension_and_zero_positions`。端引張/中央圧縮/他端0を独立に判定。`issue901_public_batch_uses_face_positions_without_node_center_axial_substitution`ではフェース0.1/0.9・中央0.5を判定し節点芯を除外 |
| 全フィルタ部材集約 | `viewer/check_ratio.rs::issue901_failed_provision_survives_all_filters_and_mixed_positions`。適合曲げ2位置と超過1位置を集約して全項目でNG |
| App・OVIKA・旧検定失効 | `app/result_contract_tests.rs::issue901_ovika_current_failure_roundtrips_and_old_design38_39_and40_expire_until_recheck`。実解析、実保存・読込、検定38・39・40失効と41再検定、解析応力維持 |
| 荷重組合せ | 同ファイル`issue901_load_combinations_keep_tension_and_compression_outcomes_separate`。G+P±Eの実求解で圧縮NGとなる柱が正負で入れ替わる |
| 圧縮山形の独立反例 | `tests/steel_slenderness.rs::issue901_compressed_angles_require_principal_axis_effective_lengths`。上記矩形和と固定Iminから主軸λ305.2142288を確認し、長短期・柱/大梁/筋かいの圧縮を未検定、引張/0を区別 |
| 未検定混在の描画 | `viewer/check_ratio.rs::issue901_angle_mixed_positions_draw_unknown_gray_and_keep_reasons_for_all_filters`。公開runnerの引張/圧縮/0の3位置を使い、全フィルタの実egui描画線がグレー、表とホバーの理由が残ることを観測 |
| 山形鋼の組合せ切替 | 同ファイル`issue901_angle_selected_combinations_do_not_reuse_tension_success_for_compression`。G+P±Wの実求解で引張Checkedと圧縮Skippedを切り替え、過去の適合色を再使用しない |
| 自動egui | 同ファイル`issue901_egui_table_displays_statutory_failure`。表の上限理由・構造規定・NGの描画文字を検査 |

## 実行結果

以下の全体回帰はmain取込前の`3409021f`の変更を対象とする。全cargoで専用`CARGO_TARGET_DIR`を指定。`rustup update stable`後、rustc 1.99.1 / clippy 0.1.99を確認した。

- `cargo test -p sepika-design-jp --locked`: 単体658件・統合27件（新規`steel_slenderness`6件を含む）、合計685件成功。doc-testは対象0件で、新規試験の成功件数へ算入しない。
- `cargo test -p sepika-app --lib --features gui --locked`: 990件成功。
- `cargo test -p sepika-app --lib --features gui issue901 --locked`: 新規4件成功（0件filterを成功扱いしない）。
- `cargo clippy -p sepika-design-jp -p sepika-app -p sepika-core --all-targets --features sepika-app/gui --locked -- -D warnings`: 成功。
- `cargo run -p xtask -- check-docs`: summary124・links663・impl refs707で成功。
- `cargo fmt --all --check`、`mdbook build`、`git diff --check`: 成功。


### 長期付着修正の統合後の確認

先行#923（main `8a1df66d`、検定契約38）を`eface27c`で取り込み、解析63・検定39を維持した。統合後に上記の`steel_slenderness`6件とAppの`issue901`4件を再実行して全成功。3クレートの同じclippyコマンド、fmt、mdBook、diff検証も再成功した。`check-docs`はsummary124・links664・impl refs707。main取込を理由に無関係なcore全試験を繰り返さず、全体回帰と統合後の直接再検証を区別した。

### 自立壁修正の統合と検定契約40

先行#740（main `53693092`、解析契約64・検定契約39）を`a34a75e5`で取り込んだ。解析64を保持し、鋼細長比上限の検定契約を40へ更新した。OVIKA回帰は旧検定38・39の適合データをそれぞれ失効させ、解析応力を保持した明示再検定で現行40の構造規定NGとなることを対象とする。先行する自立壁の保存結果回帰も保持した。

`da4ce52c`の版・試験更新に対して、専用targetで`cargo test -p sepika-design-jp --test steel_slenderness --locked`の6件と`cargo test -p sepika-app --lib --features gui issue901 --locked`の4件が成功した。上記3クレートのall-targets・GUI有効clippy、fmt、mdBook、diff検証も成功。`check-docs`はsummary124・links666・impl refs708。`rustup update stable`はrustc1.99.1を維持し、clippy0.1.99を再確認した。全体回帰は上記取込前の記録と区別し、今回の版更新だけでcore全試験を繰り返していない。検証ログは作業用の`verification-901/`へ保持し、追跡対象には含めない。


### 山形鋼制限と未検定混在表示の確認

対象コード: `7119e05d`。

- `cargo test -p sepika-design-jp --test steel_slenderness --locked`: 7件成功（圧縮山形鋼の独立反例を含む）。
- `cargo test -p sepika-app --lib --features gui issue901 --locked`: 6件成功（混在位置・選択組合せ・全フィルタの灰色と理由表示を含む）。
- `cargo test -p sepika-design-jp --locked`: 単体664件・統合28件、合計692件成功。doc-test0件は新規試験の件数に算入しない。
- `cargo test -p sepika-app --lib --features gui --locked`: 996件成功。既存`viewer::check_ratio`38件すべての成功を含む。
- `cargo clippy -p sepika-design-jp -p sepika-app --all-targets --features sepika-app/gui --locked -- -D warnings`: 成功。stable更新後のrustc1.99.1・clippy0.1.99を確認。
- `cargo run -p xtask -- check-docs`: summary124・links666・impl refs708で成功。fmt、mdBook、diff検証も成功。

全cargoは専用targetを使用した。描画試験は対象線分に唯一のグレー線があり、適合色の重ね描きがないことを直接観測する。確認済み構造規定NGと未検定が混在する場合は、全フィルタでNGを保持する。初回のApp試験fixtureは水平梁と柱用途の不整合で解析準備に拒否されたため、水平梁用途へ修正した。上記は修正後の成功結果。

### リップ溝形鋼の未検定と確定法定NGの表示条件

feature CIで、既存のリップ溝形鋼の未検定理由表示試験が、自動有効長による確定法定NGと衝突した。製品の上限判定を弱めず、未検定を検証するfixtureだけに上限内の有効長を指定し、上限超過は別の観測回帰へ分けた。

C150×75×20×2.3 mmを重複しない5矩形へ分けた独立算術は、A=760.84 mm²、Iy=2804950.3045333333 mm⁴、Iz=600198.7674505038 mm⁴、最小二次半径28.08671071462023 mm。Decimal35桁で矩形の面積・図心・平行軸項を合算した。製品の細長比関数・自動Kを期待値計算には使用しない。

`sepika-app/tests/lip_channel.rs`では、両軸の直接有効長1000 mmでλ=35.60402676414013<200とし、`lip_channel_egui_design_table_displays_unchecked_reason`が未検定理由だけを検証する。一方、`lip_channel_egui_reports_statutory_failure_before_unsupported_stress_check`は有効長6000 mm、λ=213.6241605848408、λ/200=1.068120802924204を独立期待値とし、実解析後のegui表が構造規定NGを先に表示することを確認する。法定NGは応力度・有効断面の算定対応を意味しない。

対象テストの修正は`ef64d6ea`。GUI有効の`cargo test -p sepika-app --test lip_channel --test load_state_report --features gui --locked`でlip_channel全7件と荷重状態CSV1件が成功した。他のApp統合targetの部材検定・未検定集計の期待も検索し、今回のfixture変更が共通supportや製品コードを変更しないこと、CIでfull_model38件は既に成功していることを確認した。無関係なApp全単体・core全試験は繰り返さない。

`cargo test -p sepika-design-jp --test steel_slenderness --locked`の7件、`cargo test -p sepika-app --lib --features gui issue901 --locked`の6件も成功。`cargo clippy -p sepika-app --all-targets --features gui --locked -- -D warnings`、fmt、mdBook、diff検証が成功し、`check-docs`はsummary124・links666・impl refs708。stable更新後のrustc1.99.1/clippy0.1.99と専用targetを使用した。


### 仕口パネル実断面積修正の統合と検定契約41

先行#892（main `a71c5a4a`、解析64・検定40）を`091ae4ab`で取り込み、先行する仕口パネルの実断面積・基準軸耐力・保存結果回帰を保持した。解析64は変更せず、本件の検定契約を41へ更新した。OVIKA回帰は旧検定38・39・40の適合データをそれぞれ失効させ、解析応力を保持して明示再検定した現行41の構造規定NGを確認する構成へ更新した。製品の保存結果ページの現行版も41へ整合した。

版・試験更新は`36378558`。統合後の専用targetによるローカル確認は次のとおりで、すべて成功した。

- `cargo test -p sepika-design-jp --test steel_slenderness --locked`: 7件。
- `cargo test -p sepika-app --lib --features gui issue901 --locked`: 6件。旧38・39・40の実OVIKA失効と現行41への明示再検定を含む。
- `cargo test -p sepika-app --test lip_channel --test load_state_report --features gui --locked`: リップGUI統合7件、荷重状態CSV1件。
- `cargo test -p sepika-app --lib --features gui panel_892 --locked`: 先行保存契約1件。
- `cargo clippy -p sepika-core -p sepika-design-jp -p sepika-app --all-targets --features sepika-app/gui --locked -- -D warnings`: 成功。
- `cargo run -p xtask -- check-docs`: summary124・links667・impl refs708。fmt、mdBook、diff検証も成功。

stable更新後のrustc1.99.1・clippy0.1.99を使用し、新規filterの実行件数が0でないことを確認した。版定数の更新を理由とする無関係な全App・core・design試験の反復は行っていない。


## 残る未検証

山形鋼の主軸・有効長の調査結果は[#935の確認記録](圧縮山形鋼の主軸と有効座屈長さ_Issue935_確認記録.md)を参照。物理実験・実建物Validation、手動GUI、全認定鋼材・全製品適用条件は未確認。BRBの製品別検定は [#1739](https://github.com/hrntsm/SEPIKA/issues/1739) で対応を終了した。自動有効長の根拠とfc採用式の差は#879/#697の記録を維持する。
