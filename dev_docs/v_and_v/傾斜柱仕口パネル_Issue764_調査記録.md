# 傾斜柱の材端力による仕口パネル検定（Issue764）

## 結論

[Issue764](https://github.com/hrntsm/SEPIKA/issues/764) を、確定した**鉛直パネル仮定**の下で材端力経路に実装した。接合部パネルは傾斜柱でも鉛直方向と仮定し、耐力・剛性の高さには梁フランジ板厚中心間の鉛直距離 `db`、設計用パネルモーメントには同じ短期荷重状態の実境界断面力から求める値を用いる。この仮定は柱と梁が取り付く形状に基づく SEPIKA のモデル化仮定であり、原典が傾斜柱への直接適用を明記したものではない。解析MS経路・パネル要素のモデル化・共通幾何の適用範囲は拡張していない。判断は [ADR 0313](../adr/0313-inclined-column-vertical-panel-assumption.md)、製品仕様は [S柱梁接合部の設計用モーメント](../../docs/design/allowable/steel-joint/demand.md#傾斜柱の鉛直パネル仮定) を参照する。

## 原典の直接確認

日本建築学会『鋼構造接合部設計指針』第4版の原典を直接確認した。

- §5.2 pp.238–240: 標準形式、式(5.1)–(5.11)、解説式(C5.1)、梁フランジ板厚中心間距離 `db`。
- §5.3 pp.253–254: 異形形式。一般の傾斜柱向けの設計用パネルモーメント規定はない。

したがって原典の式・実験範囲は鉛直パネルを対象とするものとして扱い、傾斜柱への適用は SEPIKA の仮定と表示する。原典を傾斜補正式の根拠には用いない。

## 採用したデータ契約

### 実境界断面の位置

傾斜柱の実材軸と水平な上下フランジ中心面の交点を、材軸に沿う実距離で求める。対象柱の i→j 単位材軸を `n`、鉛直成分を `n_z`、接合節点からのフランジ中心面の鉛直位置を `z_u=flange.upper`、`z_l=flange.lower` とする。上柱・下柱の交点は `r_u=(z_u/n_z)n`、`r_l=(z_l/n_z)n` で、材軸に沿う節点からの距離は `|z_c|/|n_z|` である。i/j 反転、接合節点が柱の上端か下端か、材軸の向きが上下どちらかを一つの符号にそろえ、断面位置は実材軸の i端からの距離 `[mm]` と実材軸長 `[mm]` で表す。実装は `sepika_core::panel_zone::inclined_panel_column_sections`（`crates/sepika-core/src/panel_zone.rs`）。core は断面位置と符号だけを返し、標準形式・材料・基準強度の設計適用は `crates/sepika-design-jp/src/joint_wiring/steel_panel.rs` の `validate_inclined_panel_column_design` が確認する。傾斜柱の判定は `sepika_core::panel_zone::panel_column_is_inclined` を solver と design-jp で共有する。既存の鉛直柱用 `steel_panel_column_sections` は変更しない。

### 実境界断面力

ソルバーは線形静的応答の `steel_panel_column_face_forces` に、傾斜柱でも同じ荷重状態の実境界断面の局所 `[N,Qy,Qz,Mx,My,Mz]` を i端側・j端側の順で保持する。荷重込み断面力は `LoadedFrameSection::at_girder_check_end_mm` で回収するため、評価断面より内側の分布荷重と、集中部材荷重の両切断側を区別する。荷重組合せは既存の `superpose` が節点・断面位置ごとに係数付きで合成する。欠落・評価位置不一致・非有限値は理由付きエラーを保持する。実装は `crates/sepika-solver/src/statics/linear/steel_panel_faces.rs`。解析結果の契約が変わるため `ANALYSIS_CONTRACT_VERSION` を176から177へ更新した。

### 設計用パネルモーメント

耐力・剛性の実効高さは `db=z_u-z_l`（鉛直距離）のままとする。設計用モーメントは次式で組み立てる。

\\[ T_{c,a}=-\\eta_c\\bigl(\\boldsymbol r_c\\times\\boldsymbol F_c^{\\mathrm{int}}\\bigr)\\cdot\\boldsymbol b_a,\\qquad {}_pM_a=B_a+\\sum_c T_{c,a} \\]

`B_a` は鉛直柱と同じ梁フェースモーメントの主軸合成、`η_c` は i端−1・j端+1、`F_c^int` は実境界断面の局所端力を全体座標へ変換した力、`b_a` は採用柱の主軸である。鉛直柱では `r_c=±(db/2)z` として既存式 `B_a + (db/2)Σ s_c(F_c^int·h_a)` に一致する。傾斜柱の純軸力は `r_c` と平行な力の外積が零になるため、不要な偶力を生じない。横せん断は実材軸に沿う腕、上下非対称は上柱・下柱で異なる `r_c`、i/j反転は `η_c` と局所端力の反転則、全体回転は `r_c`・`F_c`・`b_a` の同時回転で表す。柱境界の偶力は鉛直柱の式と同様に柱補正へ直接加えない。実装は `crates/sepika-design-jp/src/joint_wiring/steel_panel.rs`。検定結果の基準欄と説明欄に「傾斜柱・鉛直パネル仮定」と仮定下であることを表示する。検定契約版は `DESIGN_CONTRACT_VERSION` を194から195へ更新した。

### 適用範囲と未算定

短期・解析MS応答なし・上下柱1本ずつ・柱の非0XYZ偏心なし・同一直線上の実材軸と同一断面・主軸・材料・有効パネル板厚・既存の標準梁形式を満たす場合だけ算定する。接合節点で分割された同一直線上の上下柱は、梁が交差する実柱面を求める場合に一つの連続した柱として扱い、梁材軸が接合節点を通る配置も対象にする。検定する柱主軸が水平でない場合、H形弱軸など既存耐力式の対象外断面、円形鋼管で水平主軸を二つ確定できない場合、解析MS応答を渡した傾斜柱、長期、接合部内に集中部材荷重がある場合は理由付き未算定とする。保存結果に傾斜柱の実境界断面力がない場合も再解析を案内して未算定とし、0で補わない。梁フェース幾何が柱境界の接線・交点不確定で解決できない場合も既存の理由で未算定となる。

## 独立期待値と実ソルバー統合検証

独立期待値は製品の需要式を使わず、`n=(0.6,0,0.8)`、`e=(0.8,0,-0.6)`、`n×e=+Y`、加えた節点力・部材荷重の釣合いから求めた。実モデルは中央節点 `O=(0,0,3000)`、下柱 `(-1800,0,600)→O`、上柱 `O→(1800,0,5400)`、左右の水平梁を `O` から±6000 mmに置き、下柱脚を固定した。柱はH形（強軸・弱軸の抵抗板の基準強度が一致する寸法）、梁はH-600×200×11×20、材質SN400Bとし、`girder_torsion=Keep` で解析した。梁の実材軸は `O` から鉛直に+50 mmずらし、フランジ板厚中心を `z_u=+340 mm`、`z_l=-240 mm`、`db=580 mm` の非対称配置とした。上端力 `F=R n+V e` に対し上柱の接合部への作用は `F`、下柱は `-F`、梁は無載荷で `B=0` である。

| 検証 | 独立期待値 | 実ソルバー・公開検定入口の結果 |
| --- | --- | --- |
| 純軸力 `N=100000 N` | `pM=0`（腕と軸力の外積0） | 強軸 Checked、`pM=0.0`、ratio 0、基準・説明に鉛直パネル仮定 |
| 横せん断・曲げ `V=20000/-35000/80000 N` | `pM=-(db/n_z)V=-725V` | 各値が一致 |
| 軸力と横せん断の符号加算・相殺 `N=±100000 N`、`V=20000 N` | `pM=-725V`（軸力の寄与は相殺） | 3通りとも一致。応答合成 `0.5(+V)+0.5(-V)` は `pM≈0`、`0.5(+V)-0.5(-V)` は `-725V` |
| 上下非対称 `R=10000 N`、接合節点力 `P=25000 N` | `pM=-(580/0.8)R-(240/0.8)P=-14750000 N·mm` | 下柱実断面位置2700 mm、上柱425 mmを回収し一致 |
| 全体Z回転37° | 符号付き `pM=-725V` 不変 | 一致 |
| 上下柱のi/j同時反転 | 実断面は同じ物理位置（下柱300 mm、上柱2575 mm）、絶対値と検定比不変 | 一致。主軸の向きも反転するため符号付きpMは反転 |
| 集中部材荷重 `P=15000 N` を上フランジ中心面（i端から425 mm）に作用 | 荷重を上側切断片に含む `pM=-(db/n_z)P=-10875000 N·mm`、含まない側 `-(240/0.8)P` | 両側のせん断差と曲げ連続を確認し、支配値は絶対値の大きい `-10875000 N·mm` |
| 上柱の分布荷重 `w=50 N/mm`（300–500、400–900、1000–1600 mm） | `pM=-[(340/0.8)R_upper+(240/0.8)R_total]` | 評価面を跨ぐ分布を含め一致 |
| 保存応力の欠落・非有限 | 未算定 | 理由付き Skipped |
| 解析MS応答を渡した傾斜柱 | 未算定 | 理由付き Skipped。人工断面力だけの公開入口も未算定 |

追加の回帰は次のとおり。核心の `inclined_vertical_panel_cuts_follow_real_axis_for_every_end_orientation_and_flange_level` が上下フランジ対称 `z_u=+290,z_l=-290` と非対称 `+340,-240`、上下柱のi/j反転で実断面位置を確認する。`panel_758_inclined_steel_columns_do_not_produce_standard_checks` は傾斜柱の解析MS経路と水平でない主軸が未算定のままであることを確認する。既存の鉛直柱・解析MS・保存結果不足の試験は変更せず通過した。

## 実行した検証と結果

| コマンド | 実際の結果 |
| --- | --- |
| `cargo test -p sepika-design-jp --test inclined_column_vertical_panel --locked -- --test-threads=1 --nocapture` | 9 passed、0 failed。上表の実ソルバー統合検証 |
| `cargo test -p sepika-core --lib --locked inclined_vertical_panel_cuts -- --nocapture` | 1 passed、0 failed |
| `cargo test -p sepika-design-jp --lib --locked` | 583 passed、0 failed |
| `cargo test -p sepika-solver --test panel_zone --locked` | 25 passed、0 failed |
| `cargo test -p sepika-job --test panel_regeneration --locked` | 4 passed、0 failed |
| `cargo test -p sepika-job --test girder_column_face_forces --locked` | 18 passed、0 failed |
| `cargo clippy -p sepika-core -p sepika-solver -p sepika-design-jp --all-targets --locked -- -D warnings` | 成功 |
| `cargo run -p xtask --locked -- check-docs` | 成功（summary: 565, links: 7187, impl refs: 620） |
| `cargo run -p xtask --locked -- check-deps` | 成功（直接依存49件と再公開・責務・診断台帳を確認） |
| `cargo fmt --all`、`git diff --check` | 成功 |

`sepika-app`・`sepika-gui` の全試験と `mdbook build` は本作業では実行していない。検定契約版・解析契約版を更新したため、旧保存結果は再解析・再検定の対象になる。

### 追補: 梁材軸が接合節点を通る配置

統合レビューで、左右の水平梁の実材軸が中央節点 `O` を通る代表モデルを追加した。柱の上下分割位置が接合節点と一致するため、従来の実柱面判定は片側の柱要素の端面で梁が終わり、側面出口を求めて未算定にしていた。接合節点で分割された同一直線上の上下柱を一つの連続した柱として扱い、梁が実際に交差する側面を求めるよう `sepika_core::model::beam_placement::BeamPlacement::girder_exit_at_column_face_mm` を修正した。上下柱の断面形状と参照方向が一致し、材軸が同一直線上で接合節点を共有する場合だけ連続区間へ含める。

追加した `inclined_column_with_centered_beam_calculates_vertical_panel_demand` は、梁の鉛直偏心を0、フランジ中心を `z_u=+290 mm`、`z_l=-290 mm`、`db=580 mm` とし、純軸力 `100 kN` と横せん断 `V=20000 N` を同時に作用させる。独立期待値 `pM=-(db/n_z)V=-14500000 N·mm` に対し、実ソルバー応答と公開通常検定入口が `Checked` で一致した。あわせて傾斜柱統合試験10件、coreの `beam_placement` 単体試験9件、solverの `panel_zone` 統合試験25件が成功した。既存の鉛直柱・解析MS・保存結果不足の試験結果は変わらない。

### 責務境界の整理

傾斜柱の断面位置計算を core の純粋な幾何へ限定し、材料・板厚・基準強度・上下柱の標準形式一致の判定を design-jp へ移した。solver は `Nominal` の設計適用判定を持たず、応力回収に必要な実材軸上の断面位置だけを core から受け取る。鉛直パネル仮定の接合部解決関数は `resolve_vertical_panel_joint` とし、設計経路専用の名称を避けた。傾斜の定義は水平成分と鉛直成分を `PANEL_DIRECTION_TOL` で判定する一関数に統一し、数値ノイズで solver の回収位置と design-jp の評価位置が分かれないようにした。

連続柱として大梁の実柱面を定める規則は core の汎用幾何にあるため、鋼製パネル検定だけでなく RC 梁の実柱面にも適用される。接合節点で分割した傾斜鋼柱と中央を通る大梁の回帰を `sepika_core::face_distance::tests` に追加し、左右の大梁が同じ連続柱から柱面位置を得ることを確認した。

整理後の確認は、core の `panel_zone` 56件・`face_distance` 16件、solver の `panel_zone` 25件、design-jp の単体584件・傾斜柱統合10件・RC終局15件、job の準備計算5件・長期せん断50件、section の壁耐力17件が成功した。計算式、耐力、需要の値は整理前と変えていない。

## 残る限界

- 鉛直パネル仮定の妥当性は原典の実験・解析的裏付けの範囲外である。傾斜柱のフランジ切断形状、ダイアフラム、溶接、パネル板のせん断変形と柱軸力の連成、接合詳細は保証しない。
- 傾斜柱の解析MS経路、パネル要素のモデル化・剛性、共通幾何は拡張していない。解析MS応答を持つ傾斜柱は未算定のままである。
- 柱主軸が水平でない傾斜柱、円形鋼管・正方形等厚鋼管の傾斜柱で複数主軸を水平に確定できない場合、H形弱軸など既存耐力式の対象外断面は未算定である。
- 接合部内の集中部材荷重、長期荷重状態、上下柱が1本でない接合、非0偏心柱は対象外である。梁フェース幾何が既存の境界判定で一意にならない配置も未算定となる。
- 実験による妥当性確認、傾斜柱の耐力式そのものの拡張、メッシュ・3次元FEMとの照合は行っていない。したがって本記録は Verification と原典範囲の確認であり、傾斜柱への規準適合や実験 Validation ではない。

## 初期調査の記録（実装前）

実装前の記録として、純軸力の不要な偶力の独立算術と、既存公開入口が傾斜柱を非鉛直理由で未算定にしていた再現を残す。当時の人工断面力・MS対照は同じ材端力から復元した需要ではなく、未対応制限を恒久要件として固定しない。当時の作業は worktree内 `target/issue764-evidence/` の一時試験とDecimal算術で行い、製品コードは変更しなかった。初期調査で未確定だった耐力高さ・境界断面・区間荷重・保存結果の扱いは、上記のとおり確定方針と実ソルバー統合検証で置き換えた。
