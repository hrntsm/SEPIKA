# 採用式と出典の対応

[一軸材料構成則（ファイバー断面用）](../01_一軸材料構成則.md)の項目一覧

次表は原式の位置と本頁の採用形・確認範囲を区別します。原典位置を未特定の式は、文献名への帰属だけで照合済みとはしません。

| 本頁の採用式 | 一次文献・位置 | 対応と確認範囲 |
| --- | --- | --- |
| MPの正規化遷移曲線 | Menegotto & Pinto, *Method of Analysis for Cyclically Loaded R.C. Plane Frames Including Changes in Geometry and Non-Elastic Behavior of Elements under Combined Normal Force and Bending*（1973）、IABSE vol.13、p.16 Fig.2（[原文](https://doi.org/10.5169/seals-13741)） | 2漸近線を結ぶ曲線とRによる曲率変化を確認。正負分枝を同じ式で表すため本頁は絶対値を用いる。 |
| MPの正規化、反転点・交点、Rの劣化 | Filippou, Popov & Bertero, *Effects of Bond Deterioration on Hysteretic Behavior of Reinforced Concrete Joints*（1983）、UCB/EERC-83/19、§3.1、pp.31–33、式(3.4)–(3.7)、Figs.3.1–3.3（[原文](https://nehrpsearch.nist.gov/static/files/NSF/PB84192020.pdf#page=57)） | 遷移曲線・正規化・反転時更新の説明とRの劣化式を確認。本頁の交点式は2直線の交点を解いた採用形。原文にない \\( R\ge1 \\) の下限はSEPIKAの数値処理。全履歴の再現精度の保証とは区別する。 |
| MPの等方硬化と既定パラメータ | 同文献、pp.34–35、式(3.8)および使用パラメータ（[原文](https://nehrpsearch.nist.gov/static/files/NSF/PB84192020.pdf#page=60)） | 降伏漸近線をシフトする考え方、R₀=20・a₁=18.5・a₂=0.15を確認。原文の式(3.8)と本頁のひずみ範囲によるshft式の一致は未確認。原文のa₃=0.01・a₄=7に対し、本頁はa₃=0・a₄=1を既定とし等方硬化を無効化する。降伏後の漸近勾配比 b=0 は本プログラムの仮定。 |
| 圧縮有理式・係数A・形状係数D | 青山博之ほか『鉄筋コンクリート造建築物の超軽量・超高層化技術の開発』建築研究報告 No.139（2001）、§3.3.4 pp.57–58、式 (5)、(8)、(9)、(14)（[原文](https://www.kenken.go.jp/japanese/contents/publications/report/139/4.pdf#page=33)） | 横拘束を受けるコンクリートの式です。SEPIKAでは式 (9) の横拘束寄与をゼロとし、MPa 系の強度項を用います。無拘束のファイバーを用いた架構応答の精度は未確認です。 |
| 普通コンクリートの設計基準強度 | 日本建築学会『鉄筋コンクリート構造計算規準・同解説』（2024年）、第3条解説 (4)、p.53 | 設計式を検討した普通コンクリートの強度範囲は18〜60 N/mm²です。SEPIKAの入力条件に用います。 |

MPのゼロ応力近傍・大ひずみの式変形は同一構成式の数値評価です。

<div class="impl-ref">

**実装参照**：`sepika_material::uniaxial`（`crates/sepika-material/src/uniaxial/mod.rs`）、`sepika_material::newrc`（`crates/sepika-material/src/newrc.rs`）。

</div>
