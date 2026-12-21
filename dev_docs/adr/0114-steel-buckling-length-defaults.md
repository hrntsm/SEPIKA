# 通常S部材に軸別の座屈長さ既定値を用いる

Status: partially superseded by ADR-0180（時刻歴の断面検定のみ廃止）、ADR-0282（通常鋼柱の未指定軸）

[#1443](https://github.com/hrntsm/SEPIKA/issues/1443)でユーザーが指定した既定値を、通常S主架構部材の未指定軸に適用する。両軸とも直接指定を必須とする方式を改め、指定した軸ではその値を優先する。0を含む不正な指定を空欄へ読み替えると、入力済みの軸を利用者の知らないうちに別の長さで検定するため、理由付き未検定を選ぶ。

この判断は、節点剛度比から支持条件や層内座屈を自動判定する方式の採用を意味しない。水平移動非拘束・理想ピン柱脚の独立例では既定値より長い有効長が得られ、許容圧縮応力度を過大評価して適否が逆転する。各方向の条件を確認した直接指定を優先する。適用条件と有限反例は[確認記録](../v_and_v/通常S部材の座屈長さと時刻歴簡易検定_確認記録.md)に示す。

[旧 ADR 0110](https://github.com/hrntsm/SEPIKA/blob/6c7fff1fc8b12ecd9b78f021e2b5e3f5ae8bbb71/dev_docs/adr/0110-steel-column-explicit-buckling-length.md)の通常S柱に対する両軸直接指定と0の扱いを置き換える。[ADR 0108](0108-eccentric-brace-buckling-length.md)の偏心ブレースの直接指定要件を置き換え、実材軸と剛体腕の力学上の区別を保持する。横座屈長さの扱いは [ADR 0148](0148-steel-calculation-sources.md)、CFT柱とSRCの対応終了は [ADR 0183](0183-remove-src-cft.md) による。旧検定成果は失効させる。座屈拘束ブレースの製品別検定はこの決定の対象外で、後に [#1739](https://github.com/hrntsm/SEPIKA/issues/1739) で対応を終了した。

現在仕様は[鋼構造の断面検定](../../docs/design/allowable/03_鋼構造_断面検定.md#通常s主架構部材の座屈長さ)を正とする。
