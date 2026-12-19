# 仕口パネルの参照柱は物理的に下側の柱を優先する

Status: accepted

[2026年10月21日の利用者の決定](https://github.com/hrntsm/SEPIKA/issues/585)により、[解析要素と断面算定](0024-separate-panel-element-and-joint-check.md)で同じ柱を参照し、上下の平均や体積最小の選択を採らない。材料・形状係数・軸力比が異なれば最小体積でも剛性や耐力の最小値を保証できず、同体積では入力順にも依存するためである。[下側柱の不在と諸元不備](../../docs/theory/elements/06_パネルゾーン.md)を区別し、不備はエラーとする。

この順序は上下両側の応力を用いる釣合いの扱いを変えず、耐力の安全側を保証しない。[実板厚と強度](https://github.com/hrntsm/SEPIKA/issues/601)・[耐力式とN/Aの定義](https://github.com/hrntsm/SEPIKA/issues/723)・[軸力更新と履歴](https://github.com/hrntsm/SEPIKA/issues/724)の検証は別に行う。
