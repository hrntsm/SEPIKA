# SEPIKA の開発資料

| 調べたいこと | 最初に開く場所 |
| --- | --- |
| 今の仕様・計算根拠 | [使い方](../docs/guide/SUMMARY.md)・[解析理論](../docs/theory/SUMMARY.md)・[設計](../docs/design/SUMMARY.md) |
| 現在の設計判断と理由 | [分野別の ADR](adr/README.md#一覧) で該当する判断と有効範囲を確認する |
| 新UIの画面・操作と検討状況 | [新UIの設計記録](new-ui/README.md) で合意と相談中の案を確認する |
| 電子計算書 | [出力範囲](../docs/guide/preparation/11_出力と保存.md)・[設計判断](adr/0307-calculation-report.md)・[記載事項](report/requirements.md)・[標準章構成](report/chapters.md)・[共通データ構造](report/data.md)・[検証仕様](v_and_v/report-spec.md) |
| 試験・検証結果・未確認範囲 | [分野別の V&V](v_and_v/README.md) から必要な列を選ぶ |
| 当時の判断・試験結果 | [整理前の ADR 一覧（過去の判断を含む）](https://github.com/hrntsm/SEPIKA/blob/6c7fff1fc8b12ecd9b78f021e2b5e3f5ae8bbb71/dev_docs/adr/README.md)・[検証レポート目録](v_and_v/レポート目録.md) |

## ドキュメント配置ルール（正本）

情報は次の正本に一度だけ書く。

| 置き場 | 正本とする内容 |
| --- | --- |
| [README.md](../README.md) | 初見の読者向けのプロジェクト紹介と各正本への入口 |
| [AGENTS.md](../AGENTS.md) | 実装・テスト・安全性の判断原則 |
| [CONTRIBUTING.md](../CONTRIBUTING.md) | 開発参加の基本フロー。言語、コミット形式、ローカル検証の考え方、Issue / PR の手順 |
| [知的財産・他社製品参照に関する開発方針](intellectual_property.md) | 比較の受付、第三者の資料・成果物の利用判断、独立した実装と検証 |
| [testing.md](testing.md) | テスト入力・補助コードの配置、共有先と検証範囲の調べ方 |
| [issue_management.md](issue_management.md) | Issue の種類・分野ごとのラベルの選び方 |
| [GitHub Issues](https://github.com/hrntsm/SEPIKA/issues) | 未完了の開発課題・不具合報告・提案 |
| [.github/ISSUE_TEMPLATE/](../.github/ISSUE_TEMPLATE/) | Issue 起票時の入力項目 |
| [.github/pull_request_template.md](../.github/pull_request_template.md) | PR で記録する内容。実際にローカルで実行した検証と結果 |
| [.github/workflows/ci.yml](../.github/workflows/ci.yml) | CI で実行する網羅的検証のコマンド・構成 |
| [GLOSSARY.md](../GLOSSARY.md)・[glossary/](glossary/) | 共通の禁止語と分野別の定義 |
| [docs/](../docs/) | 製品の現在仕様・理論・計算根拠・保存形式と、分離した実装参照 |
| [docs_authoring.md](docs_authoring.md) | 製品ドキュメントの執筆・検証・プレビュー手順 |
| [adr/](adr/README.md#規約) | 設計判断・承認の記録と有効範囲 |
| [v_and_v/](v_and_v/README.md#更新手順) | 検証結果・再現条件・未確認範囲 |
| [architecture.md](architecture.md) | クレート構成・依存方向等のアーキテクチャ |
| [画面とテーマ](../crates/sepika-desktop/src/ui.rs)・[表入力](../crates/sepika-desktop/src/ui/table.rs) | Windows 版の共通表示と入力操作 |
| [full_model.rs](../crates/sepika-app/tests/full_model.rs)・[wall_model.rs](../crates/sepika-app/tests/wall_model.rs) | 実モデル統合テスト固有の情報・実行方法 |
| [トップ](../docs/index.html)・[使い方](../docs/guide/book.toml)・[解析理論](../docs/theory/book.toml)・[設計](../docs/design/book.toml)・[theme/](../docs/theme/)・[docs workflow](../.github/workflows/docs.yml) | 製品ドキュメントの入口、mdBook 設定、共通ナビゲーション、公開と API リファレンス生成 |

通常の変更理由は PR・コミットに残す。実装手順や製品仕様を開発文書に複製しない。

## GUIの共通表示

画面ごとに独自の装飾を追加せず、既存のテーマと表入力を使う。
UI用パレットと、モデル・結果の意味を表す配色を分け、UI調整で結果系列やモデル選択色を変えない。

主要グループは淡色の見出しと白い内容面を使い、外周と見出し境界だけに枠の質感を加える。
内部の小分類は小見出し・余白・細い区切り線とし、表の行・セルを装飾枠で囲まない。
濃い文字と淡い面を組み合わせ、選択印・フォーカス線・状態名を保つ。
装飾は描画だけを追加し、入力IDや当たり判定を増やさない。

## 資料と比較の記載ルール（正本）

資料を利用する前に[開発時の判断](intellectual_property.md#開発時の判断)を確認する。

`docs/` と `dev_docs/` では、SEPIKA と同種の構造解析・構造設計ソフト名（製品名・略称を含む）と、
その文脈で挙げる他社名を、見出し・本文・表・脚注・リンク表示名に記載しない。
必要な技術比較は方式・適用条件・制限の違いを匿名で説明し、有用な比較や独立した検証結果を維持する。
材料・構造部材を識別する固有商品名・材種・型番・必要なメーカー名は保持する。
一般の開発ツール・エディタ・表計算ソフト・MCP クライアント等の名称も削除対象に含めない。
法令・告示・規準の必要な特定情報や、学術的・技術的な標準名称は区別して扱う。

- `docs/` には他の構造解析・構造設計ソフトの資料紹介・リンク・照合経緯を残さず、SEPIKA の採用方式と適用条件を説明する。
  GUI 利用者向けの具体的な書き方は [docs_authoring.md](docs_authoring.md#本文) に従う。
- `dev_docs/` では、公開元で公開を実際に確認した資料の URL を記載してよい。
  表示名には上記の削除対象の名称を含めない。URL 自体にそれらを含む場合は例外として許容するが、完全な匿名化にはならない。
  URL が記載されているだけで公開済みとは判断しない。
- 提供・添付された資料など公開可否を確認できない資料は、非公開と断定せず、
  資料名・ファイル名・ページ・引用・受領や照合の履歴・ハッシュ等、その資料への言及を残さない。
  同じ内容を公開元で確認できる場合は、公開 URL に基づく説明へ置き換えてよい。
- 資料本文の抽出テキスト等を保存する場合は、公開元と転載・利用条件を確認する。
  必要な条件を確認できない本文はリポジトリに保存・転載しない。
- 整理対象の資料だけに依存した計算根拠・検証結果を、独立した根拠なしに確認済みとしない。
  公開原典・コード・独立したテスト等で裏付けられる範囲と、未確認の範囲を明記する。

## 直下の文書と情報の振り分け

- GUI未接続の計算は機能不足としてGitHub Issuesで管理する。必要な計算資料・適用条件・未確認事項をIssueへ集約し、GUI実装時に確定した根拠を `docs/` へ反映する。
- 一時的な作業資料を `issue-*` 等の作業名のままGitで追跡しない。残す必要のある証跡は用途に対応する管理場所と内容を示す名前で保存する。

GUIの表示は[文字と状態表示](../docs/guide/model/15_文字と状態表示.md)を参照する。
