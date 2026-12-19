# 3D 表示

3D ビューアの「質点モード」「質点時刻歴」で、各階の質点を球、階間ばねを線で描きます。
球の半径は質量に応じます。
「骨組を重ねる」をオフにすると、質点の基準位置は鉛直 1 列です。
質点モードでは変形前の串を破線と高い透過で重ねます。
表示倍率は立体の変形図と同じく、ピーク並進がモデル対角長の 10% になる自動倍率に手動係数を掛けます。
詳細は [質点系の 3D 表示](../../../guide/results/13_質点系の3D表示.md) です。

<div class="impl-ref">

**実装参照**：`sepika_job::lumped_mass`（`crates/sepika-job/src/lumped_mass.rs`）と `sepika_solver::dynamic::lumped_mass`（`crates/sepika-solver/src/dynamic/lumped_mass/mod.rs`）がモデル生成・求解の入口です。層剛性と骨格の同定は `sepika_solver::dynamic::lumped_mass::reduction`（`crates/sepika-solver/src/dynamic/lumped_mass/reduction.rs`）が実装します。

</div>
