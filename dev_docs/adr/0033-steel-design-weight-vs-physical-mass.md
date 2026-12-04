# 鋼材の設計重量と物理質量を分離する

Status: partially superseded by ADR-0187（数量積算を廃止）

## 決定

鋼材の単位体積重量を用途で分離する。

- **設計重量（DL 荷重・地震用重量）**: 設計用単位体積重量 γs = 78.5 kN/m³。
  **固定値**とし、保存された物理質量密度 ρ には
  依存せず、密度 > 0 の鋼材は 78.5 kN/m³ とする。対象設計自重に参照される鋼でρgが固定値を超える場合は計算不可（Issue #501）。密度0は自重0、負・非有限値は入力不正として別診断。
- **物理質量（質量行列・動的解析）**: 物理質量密度 ρ = 7.85 t/m³。
  質量密度 `Material.density` はこの物理質量密度のまま（鋼材 7.85e-9 t/mm³）とし、
  設計重量は密度から導出しない（設計重量から物理質量も導出しない）。
- **数量積算**: 積算の慣用値 7.85 t/m³。物理質量密度と値は同じだが用途は独立で、
  独立の定数として扱う。

`CorrectedLumped` と `LumpedOnly` の公称並進総動的質量が一致するよう、各自重は
「設計重量 `load`」と「物理質量相当の重量 `mass_equiv`」の 2 値を持つ。動的質量は
`Σ mass_equiv / g` に一致し、地震用重量（設計重量）とは一致しない。

鉄骨重量割増 `factor`（スチフナ・スプライスプレート・ボルト等の実重量の割増）は、
設計重量だけでなく**動的質量側にも 7.85 t/m³ ベースで同じ `factor` を掛ける**
（主架構線材・二次部材で同一の規則）。したがって質量行列が躯体を 1 領域で計上する
鋼材の `mass_equiv` の躯体分は「質量行列の物理質量 × factor」である。CFT は質量行列が
鋼管と充填コンクリートを別領域で計上するためこの一般則は成り立たず、鋼管部にのみ
`factor` を掛け、充填コンクリート部（無筋 \\( \gamma\_C \\)）には掛けない。
二次部材・床のコンクリートは設計単位体積重量が密度×g に等しいため `factor = 1` で
設計重量と物理質量相当は一致する。RcWall の壁版は [ADR-0050](0050-wall-weight-purpose-partitions.md) に従い、
設計は既存材料設計値、physical/matrix は SectionMassProperties の標準 RC 密度を参照する。
保存密度が標準値と異なる場合、両重量の一致は保証しない。
仕上げ・付加線重量は質量行列に対応物がないため質量の 2 値でも同値として質点に残す。

## 背景と理由

従来は固定荷重の γs = 77 kN/m³ から質量密度を
g で除して導出していたため、設計重量と動的質量が
暗黙に同じ値で扱われていた。

78.5 kN/m³ を g で換算すると約 8.005 t/m³ となり、物理質量密度 7.85 t/m³ とは
一致しない。設計重量を過小評価しないこと（安全側）と、物理的に正しい質量で動的解析を
行うことを両立するため、用途を分離する。78.5 kN/m³ と 7.85 t/m³ の用途分離と
両質量方式の一致は Squid-n 側の設計判断である。設計用固定値の原典照合は未確認であり、
[Issue #697](https://github.com/hrntsm/SEPIKA/issues/697) で追跡する。

設計重量は密度に依らず 78.5 kN/m³ の固定値とする。質量密度 0 の材料は
自重 0 とし、密度に依らず 78.5 を適用すると質量 0 の材料にも自重が発生して荷重ケースの
自動生成を通じて解析が成立してしまう問題を避ける。標準密度 7.85 t/m³ の鋼材では
78.5/g ≈ 8.005 t/m³ に相当し、設計重量は物理重量より約 2% 大きい（安全側）。

鋼材の設計単位体積重量は材料の区分（`MaterialCategory::Steel`）から解決し、
`Material.fc` の有無では判定しない（RC/SRC の鉄骨内蔵材など、fc の有無と区分が
一致しない場合があるため）。鉄筋は鋼材に含めない。RC/SRC の主材料はコンクリートで
あり、鉄筋の自重は γRC/γSRC に内包されるため別加算しない。

## 階生成における自重の置換契約

標準構成では躯体自重を「DL」ケースへ同期する。階生成の入口で扱いを分ける。

- `generate_stories_with_opts(..., include_density_self_weight = false)`: 密度からの
  自重直接算入を行わず、`gravity_lcs` のケース内容だけを地震用重量・質点質量へ算入する。
  モデル自重の置換も質量行列分の控除もしない（`false` の公開契約）。
- `generate_stories_with_synced_self_weight`: `gravity_lcs` に自重同期済みの DL
  （`compute_gravity_auto_load_cases` が生成した自動荷重）が含まれることを呼び出し側が
  保証する前提で、DL に含まれる設計自重を質量のみ物理質量へ置換する。設計自重を
  含まないケースを渡すと節点質量が負になるため、clamp で隠さずエラーにする。

## 影響

- 鋼材を含む DL 荷重・地震用重量が増える（78.5/77.0 ≈ +1.9%。従来の質量換算比
  7.85 t/m³ との比では 78.5/76.98 ≈ +2.0%）。
- 設計重量は保存密度に依存せず78.5 kN/m³固定とする。Issue #501では、対象設計自重に
  参照される鋼材の物理単位重量が固定値を超える場合は理由付き計算不可とする。
  高密度の物理質量算定は一律禁止しない。製品仕様は
  [標準材料の計算可否](../../docs/theory/materials/presets/custom-components.md)を正とする。
- 固有値解析の動的質量は物理密度 7.85 t/m³ ベースのままで、`CorrectedLumped` と
  `LumpedOnly` の総動的質量が一致する。
- 設計重量と動的質量は一致しない。利用者向け計算根拠に両者の用途分離を明記する。
- 数量積算（7.85 t/m³）は不変。
- プリセットと UI 既定の鋼材・鉄筋密度は 7.85e-9 t/mm³ とする。廃止前の ST-Bridge 取り込みでも同じ値を使っていた。取り込みは [ADR 0141](0141-remove-st-bridge.md) で廃止した。
- 質点系解析 `crates/squid-n-job/src/lumped_mass.rs` の層質量は、本決定当時は
  `seismic_weight/g`（設計重量ベース）のままであった。その後 [ADR-0034](0035-lumped-mass-physical-mass.md)
  で `Story::dynamic_mass`（物理質量相当）へ統一した（GitHub Issue #365）。
- CFT 線材の設計重量（DL・地震用重量）が充填コンクリート分を欠く問題は GitHub Issue #364
  で解消した。鋼管部は `factor` を掛けた \\( \gamma\_s \\)、充填コンクリート部は無筋
  \\( \gamma\_C \\) を重複計上せずに合算し、物理質量側（質量行列が鋼管と充填を別領域で
  計上する）と整合する。

## 関連

- `crates/squid-n-core/src/units.rs`
- `crates/squid-n-core/src/model/material.rs`
- `crates/squid-n-load/src/story_gen/self_weight_calc.rs`
- `crates/squid-n-load/src/story_gen/generate.rs`
- `crates/squid-n-load/src/cascade.rs`
- `crates/squid-n-load/src/wall_plate_load.rs`
- `crates/squid-n-load/src/floor/joist_design.rs`
- `docs/calc_basis/01_荷重/05_地震用重量_層データの生成.md`
- `docs/calc_basis/01_荷重/06_自重の長期応力解析への接続.md`
- `docs/calc_basis/02_材料/04_標準材料一覧.md`
- `docs/calc_basis/05_構造解析/03_固有値解析.md`
- `docs/calc_basis/10_数量積算/01_数量積算の算定式.md`
