# テスト入力と補助コードの配置

- `src/` 内の単体テストは、対象モジュールの契約・内部状態を検証する。GUI操作・描画に依存する補助だけをGUI内部に置く。
- `tests/*.rs` はクレートの公開入口・複数機能を接続する統合テストを置く。テスト本体を別ファイルから読み込む場合も、親の統合テストを実行入口とする。
- `tests/support/` はモデル構築・操作・通信などのRust/Python補助コードを置く。固定入力ファイルは `tests/fixtures/` に置き、読み込み側で期待結果を検証する。
- 新しいフォルダを増やさず既存の検証責務を維持するため、`sepika-job/tests/fixtures/` と `sepika-design-jp/tests/fixtures/` のRust補助コードは既存位置で管理する。モデル生成は `*_model.rs`、独立期待値とassertは `*_reference.rs` とし、読み込むOVIKA・JSON・TSV等と区別する。
- 管理先は検証対象を所有するクレートで決める。core型だけを使う入力でも、解析・耐力などの仕様を検証するものはその責務側に置く。共有のための製品API・依存・共有クレートは追加しない。
- 共有入力は一か所で構築し、各利用側のテスト・独立期待値・許容誤差を保持する。共通の期待契約を使う場合も、入力構築とは別ファイルにする。

## クレートをまたぐ共有の管理先

入力の管理先は検証対象の責務で決める。以下は管理先を選ぶ例であり、利用元は変更時にソースから確認する。
パスは `crates/` からの相対パス。

| 管理先 | 共有する検証対象と管理理由 |
| --- | --- |
| `sepika-core/tests/support/` | 割当領域の識別、支持、二次部材の解析要素化など、複数の入口で維持するモデルの契約 |
| `sepika-solver/tests/support/` | 静的解析、増分解析、側柱付き壁など、解析モデルと応答の照合 |
| `sepika-design-jp/tests/fixtures/` | 部材検定・耐力・偏心率など、検定条件をそろえて保存や GUI からも照合する入力。矩形・円形 RC 柱の長期せん断は[指定断面での検定](../docs/design/allowable/basis/locations.md)を確認する |
| `sepika-job/tests/fixtures/` | 重量準備や地震荷重の更新など、複数の計算を接続して検証する入力 |
| `sepika-app/tests/support/`・`sepika-app/tests/fixtures/` | 表示・保存まで含む実モデルの回帰。OVIKA の読み書きの性能計測でも同じ `full_model.ovika` を使う |

## 参照元と検証の追跡

`#[path]` や `include!` によるソース共有は Cargo の依存関係だけでは追跡できない。

1. 入力や補助コードのファイル名で直接参照を探す。例えば `rg -n -F 'rc_beam_asymmetric_model.rs' crates` で、管理元のほか job や app からの利用も確認する。
2. 読み込み側のモジュール名と再公開先をたどり、親の統合テストや単体テストまで確認する。補助コードが別の入力を読み込む場合はその参照元も探す。
3. 利用元すべての該当テストを実行する。`#[cfg]` と各 `Cargo.toml` から必要な feature を確認し、[CI の構成](../.github/workflows/ci.yml)も参照する。

### 間接参照の例

- core の `tests/support/rc_section_model.rs` は app の断面用途試験で直接使い、core・edit・io・solver では `rc_section_reference.rs` を通じて使う。
- core の `tests/support/rc_rebar_model.rs` は配筋幾何と design-jp の梁の部材種別判定で直接使い、design-jp の許容応力度・終局耐力の試験では `tests/fixtures/rc_bar_model.rs` を通じて使う。solver の `tests/support/rc_wall_side_column_model.rs` を使う試験は、同じ配筋入力をクレートのルートで読み込む。
- core の `tests/support/panel_joint_model.rs` は仕口パネルの節点・部材と断面形状を core・element・solver で共有する。材料と断面性能は各試験で与え、solver の `tests/panel_zone.rs` では面外拘束と剛域を設定する。
- solver の `tests/support/axial_springs.rs` は固有値と時刻歴応答に共通の入力で、節点と部材は core の `tests/support/frame_members.rs` から作る。
- app の `tests/support/frame_gravity.rs` は `holding_clear_span.rs` を通じて `tests/rc_rank_clear_span.rs` と `src/app/actions/design/holding.rs` からも使う。
- app の `src/app/steel_beam_span_tests.rs` は `shear_area_acceptance_tests` 経由で H 形鋼柱の入力を使う。`steel_beam_span_model.rs` だけを検索しても、この依存関係は分からない。
- solver の `tests/support/pushover_column_model.rs` は増分解析・時刻歴応答と `tests/main_rebar_strength.rs` に加え、app の `tests/rc_brittle_qu.rs` と design-jp の `src/steel/limits.rs` からも使う。節点・部材は core の `tests/support/frame_members.rs` を参照する。

### 実行例

該当する入口ごとに実行する。画面操作や描画を伴うテストは `sepika-desktop` に置き、`sepika-app` 単体では GUI をビルドしない。

```bash
cargo test -p sepika-job --locked --test rc_column_long_term_shear
cargo test -p sepika-app --locked --lib
cargo test -p sepika-desktop --locked
```

過去の V&V 文書や保存ログのパス・コマンド・ハッシュは記録時点の証跡として扱う。
