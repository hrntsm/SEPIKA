# モデル内の材料割当は断面が持つ

Status: partially superseded by ADR-0141（交換入力） / ADR-0183（SRC の内蔵鋼材料）

主材料・主筋・せん断補強筋の材料は断面が持ち、異なる材料には別の断面を使う。部材や二次部材にも材料を持たせると、同じ断面で材料が食い違い、断面性能と材料強度の参照先が分かれるため、[旧 ADR 0005](https://github.com/hrntsm/SEPIKA/blob/6c7fff1fc8b12ecd9b78f021e2b5e3f5ae8bbb71/dev_docs/adr/0005-materials-on-sections.md)の割当を引き継いだ。

交換用に元の強度指定を別に保持する方式は [ADR 0141](0141-remove-st-bridge.md)、SRC の内蔵鋼材料は [ADR 0183](0183-remove-src-cft.md) で廃止した。
