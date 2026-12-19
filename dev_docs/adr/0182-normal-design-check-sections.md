# 通常断面検定は指定断面に限る

Status: partially superseded by ADR-0184（分割大梁の一本部材指定） / ADR-0211（鋼大梁の補剛区間の入力）

区間内の極値も照査する方式に比べ、指定断面間の許容値超過を見落とす危険がある。指定断面の検定比がすべて1以下でも、部材全長で許容値以下とは限らない。この限界を踏まえ、次の範囲で利用者の明示的な承認を得た。

- 大梁・柱の通常断面検定では、計算根拠に限界を明記する条件で、軸力・せん断力・曲げモーメントを許容値と比較する位置を準備計算で定めた検定断面に限る（[#2045](https://github.com/hrntsm/SEPIKA/issues/2045)、[#2044](https://github.com/hrntsm/SEPIKA/issues/2044)）。極値や補剛端であることだけでは追加しない。
- RC柱の長期せん断は当初、[区間最大を各検定行に使う例外](https://github.com/hrntsm/SEPIKA/blob/6c7fff1fc8b12ecd9b78f021e2b5e3f5ae8bbb71/dev_docs/adr/0145-rc-column-long-term-shear-span.md)としたが、[#2051](https://github.com/hrntsm/SEPIKA/issues/2051) の明示指示で廃止した。実材端面の確認、同一断面の内力、[割増係数](0171-rc-column-real-girder-face.md)と長期許容せん断力の算定条件は維持する。RC規準15条2項(1)が求める[RC梁・柱の長期せん断](../../docs/design/allowable/02_05_RC梁_柱の許容せん断の共通式.md#長期せん断の検定位置)の最大値が指定断面外にある場合は設計者が照査する。[指定断面への変更後の検証](../v_and_v/RC柱の長期せん断と指定断面_Issue2051_照合記録.md#指定断面に限定した後の検証)
- [独立鋼間柱](0097-secondary-steel-post-check.md)の軸力・曲げ・せん断と鋼小梁の曲げは両端と中央の3断面に限る（[#2093](https://github.com/hrntsm/SEPIKA/issues/2093)）。両端は内側、中央で断面力が跳ぶ場合は同じ側の成分を組み合わせて両側を検定し、荷重点や極値に位置を追加しない。たわみ、荷重分配・端部反力、鋼小梁端部の高力ボルト接合、許容値の算定、終局検定には広げない。

[H形鋼梁の横座屈](../../docs/design/allowable/steel-beam-bending/moment-distribution.md)では、短い横座屈長さを指定しても支点の位置は定まらず、解析要素の分割位置も補剛端とは限らない（[#1897](https://github.com/hrntsm/SEPIKA/issues/1897)、[旧 ADR 0158](https://github.com/hrntsm/SEPIKA/blob/6c7fff1fc8b12ecd9b78f021e2b5e3f5ae8bbb71/dev_docs/adr/0158-grouped-steel-girder-lateral-buckling.md)）。[H形鋼柱](0174-steel-column-static-braced-span.md)と同じく係数と許容値には補剛区間全体の曲げ分布を使う。従来は各区間の最大曲げも照査したが、鋼大梁の曲げの絶対値最大が指定断面外にあれば、設計者が検定断面を追加するか別途照査する。

分割大梁の一本部材指定は [ADR 0184](0184-single-element-frame-members.md) で廃止し、鋼大梁の補剛区間を等間隔本数や直接入力で定める扱いは [ADR 0211](0211-derive-girder-bracing-positions-from-secondary-beams.md) で変更した。全スパンの評価や別の規則で位置が定まる照査は維持し、検定位置の変更前の結果は再利用せず、同じ解析入力・解析契約に対応する保存応答から再検定する。
