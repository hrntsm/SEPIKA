# 設計判断（ADR）

今の仕様・計算条件は[製品文書](../../docs/)で確認する。理由が必要なときは分野を一つ選ぶか、`rg '検索語' dev_docs/adr/index` で絞り、該当する行と本文だけを読む。

## 一覧

- [開発・単位・保存・画面](index/development.md)
- [階・部材配置・断面](index/members.md)
- [荷重・重量・静的応答](index/loads.md)
- [解析・質点系・時刻歴](index/analysis.md)
- [壁・接合部・剛性](index/walls.md)
- [断面検定・結果の集約](index/checks.md)
- [RC梁の検定](index/rc-beams.md)
- [RC柱の検定](index/rc-columns.md)
- [RC梁・柱の付着と打切り筋](index/rc-bond.md)
- [RC共通・材料・配筋・柱梁接合部](index/rc.md)
- [鋼構造・二次部材](index/steel.md)
- [耐震指標・増分解析・保有水平耐力](index/seismic.md)
- [対応終了の判断](index/retirement.md)

変更部分には右欄の判断を使う。例えば標準 EX・EY の設計用偏心率は [0219](0219-eccentricity-seismic-force-resultant.md) が対象で、[0133](0133-column-horizontal-force-section.md) の長期軸力による略算は比較用に限る。

## 規約

- [安全性判断で必須の記録](../../AGENTS.md#構造計算上の安全性判断)は、理由と承認を必ず残す。その他は「覆すコストが高い」「背景なしでは意外」「実際のトレードオフがあった」のすべてを満たす判断に絞る。
- 短い表題、`Status: accepted`、背景・決定・理由を示す1〜3文を基本とする。仕様・実装手順・検証ログは転記しない。次の番号は 0264 から始め、使用済みの番号は再利用しない。分野別の索引一つに有効範囲を記す。
- 判断を覆すときは、後続に旧案と撤回理由を短く残す。全部を置き換えたら旧本文と索引行を削除し、検証・承認の参照は削除前のコミットに固定する。現行の説明からは後続を参照する。
- 一部を引き継ぐ場合は旧本文の冒頭に `Status: partially superseded by ADR-XXXX（変更範囲）` を記し、索引に残る範囲と直接の後続へのリンクを示す。仕様と矛盾したら実装前に確認する。
