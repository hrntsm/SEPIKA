# SEPIKA 用語集

下の禁止語を確認し、分野内の見出しから探す（例 `rg -n '^\*\*(床領域|床板割当)[^*]*\*\*[:：]' dev_docs/glossary/floors.md`）。
分野が不明なら、先に `rg -l -F -- "検索語" dev_docs/glossary` で候補を絞る。

正式名・別名・型名で直接探すには `rg -n -F -B 1 -A 3 -- "検索語" GLOSSARY.md dev_docs/glossary` を使う。
別名や本文に一致した場合も、該当する見出しから項目末尾の注意まで読む。

新しい概念は一つの分野にだけ `**正式名**:` と定義を記す。混同しやすい表現は、見出しの次の行から3行以内に `_Avoid_` で示す。

## 禁止語

**パネル**:
床領域・床板・構面を指す用法は禁止。構造用語では「仕口パネル（PanelZone）」「面内壁パネル」のように対象を明記する。「パネル」単独で使えるのは UI の画面部品に限る。

**区画**:
**補語なしでの使用を禁止**。何に囲まれた区画かを必ず示す（大梁の区画＝床領域、柱・梁の区画＝壁領域、通り芯の区画＝架構作成ウィザードが床を作る升目）。床領域・壁領域を指すだけなら補語を付けるのではなく型名を使う。

**需要**:
検定で比較する量の総称として使わず、「設計用せん断力」「曲げ応力度」など、比較する量を具体的に書く。

**適合・不適合**:
**検定結果の表現として使用しない**。部材・検定項目を問わず、比較した基準に応じて「許容値以下」「許容値超過」「耐力以下」「耐力超過」など、確認した内容を具体的に書く。結果を求められなかった場合は「未算定」「未検定」と区別する。

**減衰末尾**:
時刻歴応答解析の説明では、対象とする物理量を示して「入力加速度の振幅が十分に小さくなった時間帯」や「応答振幅が十分に小さくなった時間帯」と記す。

## 分野別の定義

- [作業領域・計算結果・保存](dev_docs/glossary/results.md)
- [階・剛床・階高・偏心](dev_docs/glossary/stories.md)
- [床・床板割当・二次部材](dev_docs/glossary/floors.md)
- [荷重・組合せ・検定対象](dev_docs/glossary/loads.md)
- [壁・開口・壁エレメント](dev_docs/glossary/walls.md)
- [断面と材料](dev_docs/glossary/sections.md)
- [鋼材・座屈・接合部のボルト](dev_docs/glossary/steel.md)
- [設計重量・物理質量・ダンパー](dev_docs/glossary/mass.md)
- [RC配筋・付着](dev_docs/glossary/rebar.md)
- [RC検定・設計用せん断力](dev_docs/glossary/rc.md)
- [柱梁接合部](dev_docs/glossary/joints.md)
- [解析](dev_docs/glossary/analysis.md)
- [層力・保有耐力・間柱検定](dev_docs/glossary/capacity.md)
- [時刻歴・質点系・減衰](dev_docs/glossary/dynamic.md)
