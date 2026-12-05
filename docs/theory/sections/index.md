# 断面形状別の算定

形状から求める幾何性能と、E・Gを掛けた剛性EA・EI・GAs・GJを区別します。

断面公式・Ec式・換算式の採用条件と、未算定・近似・適用限界は各ページに示します。数値が得られることを、全条件での原典適合や安全側の保証とは解釈しないでください。材料入力の意味と変更可否は[材料定数・強度](../materials/index.md)を参照してください。

<div class="impl-ref">

**実装参照**：`sepika_core::section_shape`（`crates/sepika-core/src/section_shape/mod.rs`）が断面諸量を算定します。

</div>

非線形の断面積分は[ファイバー断面](../nonlinear/03_ファイバー断面.md)を参照してください。

## 断面形状

- [H形断面](h-section.md)
- [角形鋼管](box-section.md)
- [組立BOX](built-up-box.md)
- [円形鋼管](circular-tube.md)
- [T形断面](t-section.md)
- [溝形断面](channel.md)
- [山形断面](angle.md)
- [平鋼](flat-bar.md)
- [中実円形断面](solid-circle.md)
- [中実矩形断面](rectangle.md)
- [壁・床板の断面性能](slab-and-wall.md)

算定元・未知寸法の扱いと断面表の軸は[断面諸量の基本](elastic-properties.md)を参照してください。
