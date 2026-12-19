# 集中荷重点と一致する検定断面では断面力が存在する各側を検定する

Status: partially superseded by [ADR 0262](0262-section-selection-and-reuse.md)（主架構での切断側の採用単位）

Related: [ADR 0171](0171-rc-column-real-girder-face.md)、[ADR 0182](0182-normal-design-check-sections.md)、[ADR 0197](0197-normal-check-center-within-faces.md)

通常断面検定では、部材の集中荷重点と検定断面の計算用座標が一致するとき、片側だけでは反対側の許容値超過を見落とし得る。実材端面など検定位置を選ぶ境界でも、部材途中なら両側を検定する。[#2097](https://github.com/hrntsm/SEPIKA/pull/2097) の「端」は、外側に断面力が存在しない実材軸のi端・j端に限り、内側だけを検定する。

同じ側の軸力・曲げ・せん断を組み合わせ、必要な側を算定できなければ反対側で代用せず、確認できた許容値超過は残す。当初は同じ断面・荷重状態で最大検定比を一件返したが、主架構での採用単位は [ADR 0262](0262-section-selection-and-reuse.md) で変更した。

節点荷重は対象外とし、表示上の丸めや入力位置の高精度な前後判定を使わない。検定位置の追加や解析用荷重の移動は行わない。
