# RC部材・耐震壁のテスト

[テスト索引](テスト索引.md) ｜ [未検証一覧](未検証一覧.md) ｜ [レポート目録](レポート目録.md)

通常の断面検定と終局検定を対象とする。過去の記録に併記された[時刻歴応答による検定](テスト索引_過去の試験.md#時刻歴応答と断面検定)は廃止済み。

## 弾性大梁の荷重項とRC柱・梁の割増

- [RC例題の全長換算と方向別割増](../../crates/sepika-job/tests/frame_examples/rc_frame.rs) は準備計算、屋上柱面、固定端曲げ、長期応力、地震時正負の通常検定と参考値を確認する。[照合条件と差](検証記録_RC.md#大梁の全長換算と方向別のせん断力割増)を参照。
- [弾性大梁](../../crates/sepika-element/src/frame/beam/tests.rs) は荷重換算と剛性、独立したねじりの解放を、[方向別割増](../../crates/sepika-design-jp/src/member_design_check/rc_amplification.rs) は下限、複数開口、方向・高さの不足を確認する。

## 端部断面とRC部材の自動種別

- [端部指定梁は逆符号の材端曲げ降伏と中央の上下引張を照合する](../../crates/sepika-design-jp/src/secondary/holding_members.rs) は、内法4 mで曲げ降伏時のせん断力が150 kNと100 kNになる組合せを与え、中央のせん断耐力の等号と1 N不足を区別する。
- [rc_end_section_ranks_use_column_rebar_and_local_beam_shear](../../crates/sepika-app/src/app/actions/design/holding.rs) は、準備計算から増分解析を経た架構で、柱頭だけの9-D22によるFBを確認する。梁は中央せん断力だけを置き換えて種別の変化と応答不足時の保留を確認する。
- [wall_rank_requires_constant_side_column_dimensions](../../crates/sepika-app/src/app/actions/design/holding.rs) は、側柱の端部と中央の寸法が違うときに矩形壁の自動判定を保留することを確認する。

## 耐震壁の面内初期剛性

[面内有効せん断断面積の照合](耐震壁の面内有効せん断断面積.md)に、単体試験、二層架構の準備計算、設定の変更・保存・取消しと比較条件を記録する。

## RC柱の長期せん断

[検定位置と割増係数](../../docs/design/allowable/02_04_RC柱のせん断検定.md)は別々に確認する。矩形柱・円形柱とも、各指定断面で長期せん断力の絶対値を方向ごとに α＝1 の長期許容せん断力と比較する。許容値を超える方向は柱脚・柱頭の小さい方の α で再照査する。指定断面間の最大値は別途照査が必要。[区間最大を全行に使った時期の照合](テスト索引_過去の試験.md#rc柱の長期せん断)と区別する。

| 対象 | 現行の代表試験と実行箇所 | 関連記録（実施時点） |
| --- | --- | --- |
| 長期保存組合せと単独ケース | [job / `長期保存組合せは矩形と円形の指定断面だけでせん断を検定する`](../../crates/sepika-job/tests/rc_column_long_term_shear.rs)<br>[job / `単独ケースと保存組合せで同じ指定断面のせん断を使う`](../../crates/sepika-job/tests/rc_column_long_term_shear.rs) | [#2051](RC柱の長期せん断と指定断面_Issue2051_照合記録.md#指定断面に限定した後の検証) |
| 解析断面力の欠落と中央断面だけの長期許容せん断力超過 | [job / `不明な指定断面の長期せん断を別の断面で代用しない`](../../crates/sepika-job/tests/rc_column_long_term_shear.rs)<br>[job / `指定した中央断面の長期せん断超過を他の断面に写さない`](../../crates/sepika-job/tests/rc_column_long_term_shear.rs)<br>[job / `指定断面で曲げ参照を欠いても許容上限でせん断の不適合を確定する`](../../crates/sepika-job/tests/rc_column_long_term_shear.rs) | [#2051](RC柱の長期せん断と指定断面_Issue2051_照合記録.md#指定断面に限定した後の検証) |
| 許容せん断力の割増係数のみ | [job / `割増なしで需要を満たせば両方向の材端曲げモーメントを要しない`](../../crates/sepika-job/tests/rc_column_long_term_shear.rs)<br>[job / `矩形と円形で柱脚と柱頭の小さい方の割増係数を採用する`](../../crates/sepika-job/tests/rc_column_long_term_shear.rs) | [#1854](RC柱の長期許容せん断力_Issue1854_検証.md)・[#2051](RC柱の長期せん断と指定断面_Issue2051_照合記録.md#指定断面に限定した後の検証) |
| 旧検定結果の失効と再検定 | [app / `rc_column_long_term_shear_preserves_current_analysis_and_rechecks_old_ovika`](../../crates/sepika-app/src/app/rc_column_boundary_tests.rs) | [#2051](RC柱の長期せん断と指定断面_Issue2051_照合記録.md#指定断面に限定した後の検証) |

## RC柱の短期せん断と梁降伏

| 対象 | 現行の代表試験と実行箇所 | 関連記録（実施時点） |
| --- | --- | --- |
| QD1 柱頭の接続 | [design-jp / `qd1_terminal_column_uses_full_head_girder_moment`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs)<br>[design-jp / `qd1_continuous_column_uses_half_head_girder_moment`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs) | [#1800](RC柱頭の梁降伏による設計用せん断力_Issue1800_照合記録.md#要素と検証) |
| QD1 一般階の候補比較と脚側の連続 | [design-jp / `qd1_continuous_column_compares_the_reduced_girder_moments`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs)<br>[design-jp / `qd1_excludes_foot_girder_yield_unless_the_continuation_and_beam_pair_are_confirmed`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs) | [#1817](RC柱QD1の崩壊メカニズム_Issue1817_検証.md#照合経路と限界) |
| QD1 対向する大梁 | [design-jp / `qd1_counts_both_opposing_girders`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs) | [#1820](RC柱QD1の接続大梁_Issue1820_照合記録.md#要素と検証) |
| QD1 ピン・剛接と剛域 | [design-jp / `qd1_uses_only_opposing_girders_that_transfer_bending_at_the_column`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs)<br>[design-jp / `pinned_flexible_end_can_transfer_nodal_moment_through_a_rigid_arm_or_xyz_offset`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs) | [#1839](RC柱QD1の柱側梁端条件_Issue1839_照合記録.md#接続条件の回帰) |
| QD1 梁降伏候補の実曲げ軸 | [design-jp / `qd1_issue1970_requires_matching_real_bending_axes_for_both_head_candidates`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs) | [#1907](RC柱QD1の大梁曲げ軸_Issue1907_照合記録.md)・[#1970](RC柱QD1の実曲げ軸_Issue1970_検証.md) |
| QD1 左右大梁の引張面 | [design-jp / `qd1_pairs_opposite_tension_faces_before_comparing_the_end_mechanisms`](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs) | [#1980](RC柱QD1の左右大梁の引張側_Issue1980_照合記録.md) |

## RC梁の通常検定と剛性

| 対象 | 現行の代表試験と実行箇所 | 関連記録（実施時点） |
| --- | --- | --- |
| 梁の配筋量による許容曲げの支配条件と補強筋の鋼種別せん断 | [design-jp / `test_beam_moment_governing_stress_by_reinforcement`](../../crates/sepika-design-jp/src/rc/beam.rs)<br>[design-jp / `test_beam_shear_damage_control_and_safety_by_rebar_grade`](../../crates/sepika-design-jp/src/rc/tests.rs) | — |
| QD1 上下異配筋と両端降伏 | [design-jp / `opposite_end_moment_strengths_govern_qd1_independent_of_response_sign_and_station`](../../crates/sepika-design-jp/tests/rc_beam_qd1.rs) | [#1851](RC矩形梁のQD1両端降伏_Issue1851_検証.md#要素と検証) |
| QD1 直接支持端の並進拘束 | [design-jp / `qd1_requires_a_transverse_reaction_at_each_direct_support_even_with_a_finite_q0`](../../crates/sepika-design-jp/tests/rc_beam_qd1.rs) | [#1966](RC矩形梁QD1の直接支持端_Issue1966_検証.md#検証経路と限界) |
| RC梁Q0の符号付き端反力合成 | [job / `rc_q0_envelopes_after_signed_end_superposition_for_all_public_helpers`](../../crates/sepika-job/tests/signed_q0.rs) | [#600](RC梁Q0の符号付き端反力合成_Issue600_2026-10.md#接続保存受入の対応) |
| RC梁の通し筋の平均付着 | [design-jp / `average_bond_uses_same_load_shear_to_select_effective_length_and_reports_off_station_peak`](../../crates/sepika-design-jp/tests/rc_beam_short_shear.rs) | [#2018](RC梁の平均付着_Issue2018_照合記録.md) |
| 短期せん断の区間内極値 | [design-jp / `damage_control_recovers_the_peak_between_saved_stations_and_both_face_cuts`](../../crates/sepika-design-jp/tests/rc_beam_short_shear.rs) | [#2019](RC梁の許容せん断と部材内極値_Issue2019_照合記録.md#公開検定と独立計算)（当時の公開検定は一時試験） |
| RC梁の左右床板厚 | [element / `rc_slab_length_weighted_thickness_and_different_side_breaks_match_independent_values`](../../crates/sepika-element/src/frame/beam/tests.rs) | [#618](RC梁左右床板厚_Issue618_2026-10.md#独立期待値とテスト索引) |
| 降伏剛性低下率 αy | [element / `test_flexural_alpha_y_sugano_for_rc_beam`](../../crates/sepika-element/src/factory/tests.rs) | [#523](RC梁αyと追加端ばね_Issue523_2026-10.md) |

## 終局検定と付着

| 対象 | 現行の代表試験と実行箇所 | 関連記録（実施時点） |
| --- | --- | --- |
| 重力参照の符号と端部条件 | [app / `actual_rc_beam_reports_reference_strengths_from_signed_gravity_without_passing_a_free_end`](../../crates/sepika-app/src/app/actions/design/ultimate565_rc_tests.rs) | [#565](終局需要の重力契約_Issue565_2026-10.md) |
| RC梁の方向別両端降伏せん断 | [design-jp / `verified_directions_use_both_unequal_face_moments_and_signed_gravity`](../../crates/sepika-design-jp/tests/rc_ultimate_beam_hinge_shear.rs) | [#1582](RC梁の方向別両端降伏せん断_Issue1582_検証.md#公開入口での照合)・[#1497](RC梁両端曲げ降伏時せん断力_Issue1497_確認記録.md#公開入口の観測)・[#1501](RC梁の曲げ終局耐力略算_Issue1501_確認記録.md#公開入口と再現) |
| RC梁の方向別両端降伏の確認入力 | [app / `directional_beam_confirmation_rechecks_each_referenced_run_after_two_saves`](../../crates/sepika-app/src/app/result_validity/rc_beam_confirmations/check/tests.rs) | [#1973](RC梁の降伏とせん断・付着の照合_Q235-Q242.md#方向別の確認入力と保存) |
| RC梁の非有限なあばら筋間隔による終局検定 | [design-jp / `symmetric_beam_with_nonfinite_stirrup_spacing_is_unchecked_with_only_independent_ng`](../../crates/sepika-design-jp/tests/rc_beam_asymmetric.rs) | [#1857](RC梁の非有限なあばら筋間隔による終局検定_Issue1857_検証.md#独立算術と公開検定) |
| 二段配筋の内側通し筋 | [design-jp / `the_inner_layer_must_meet_the_limit_without_rounding`](../../crates/sepika-design-jp/tests/rc_ultimate_beam_bond_layers.rs) | [#1500](RC梁の二段配筋の終局付着_Issue1500_照合記録.md#段別照査の実装検証)・[#1805](RC梁柱の異形鉄筋1段の終局付着_Issue1805_照合記録.md#独立算術と公開検定)（一段） |
| 柱の終局軸力 Nuc・Nut と圧縮・引張 | [design-jp / `test_rc_column_axial_ultimate_matches_handcalc`](../../crates/sepika-design-jp/src/ultimate/rc_axial.rs)<br>[design-jp / `test_rc_axial_margin_compression_and_tension`](../../crates/sepika-design-jp/src/ultimate/rc_axial.rs) | — |
| 略算せん断耐力 Qsu | [section / `test_rc_qsu_simple_matches_handcalc`](../../crates/sepika-section/src/rc_capacity.rs) | — |
| 二軸曲げ・接合部の終局耐力（索引 25） | [design-jp / `test_ultimate_check_biaxial_bending`](../../crates/sepika-design-jp/src/ultimate/tests.rs)<br>[design-jp / `test_rc_joint_ultimate_matches_handcalc`](../../crates/sepika-design-jp/src/ultimate/joint.rs) | — |
| 異形鉄筋の許容付着応力度 | [design-jp / `test_concrete_allowable_bond_table`](../../crates/sepika-design-jp/src/material_strength/mod.rs) | [#923](異形鉄筋長期付着_Issue923_2026-10.md#要素と直接回帰) |

## 材料・断面と配筋

| 対象 | 現行の代表試験と実行箇所 | 関連記録（実施時点） |
| --- | --- | --- |
| 梁の引張側・圧縮側と多段配筋の重心 | [core / `test_beam_tension_face_selects_tension_and_compression_bars`](../../crates/sepika-core/src/rc_rebar_geom.rs)<br>[design-jp / `beam_tension_face_selects_area_count_and_centroid`](../../crates/sepika-design-jp/src/ultimate/rc_props.rs)<br>[design-jp / `強軸曲げがゼロなら引張鉄筋量の小さい側を同量なら下端を採る`](../../crates/sepika-design-jp/src/ultimate/rc_props.rs) | — |
| 矩形柱の交点の主筋、帯筋比の小さい方向と円形柱の元断面 | [design-jp / `多段配筋の矩形柱は交点の主筋を一度だけ数える`](../../crates/sepika-design-jp/src/rc/section_props.rs)<br>[design-jp / `column_pw_uses_min_of_both_widths`](../../crates/sepika-design-jp/src/rc/provisions.rs)<br>[design-jp / `円形柱は全主筋本数と元の直径を保持する`](../../crates/sepika-design-jp/src/rc/section_props.rs) | — |
| 材料グレードとプリセット（索引 27） | [core / `test_rebar_f_value`](../../crates/sepika-core/src/material_grade.rs)<br>[core / `test_parse_concrete_fc`](../../crates/sepika-core/src/material_grade.rs)<br>[core / `test_material_presets`](../../crates/sepika-core/src/material_grade.rs) | — |
| コンクリート長期許容せん断 | [design-jp / `concrete_shear_922_matches_independent_legal_boundary_values`](../../crates/sepika-design-jp/src/material_strength/mod.rs) | [#922](コンクリート長期せん断_Issue922_是正記録.md#独立期待値と要素からの証拠索引) |
| RC鉄筋径と未指定強度 | [design-jp / `rebar_long_term_tension_follows_article_90_diameter_boundary_mm`](../../crates/sepika-design-jp/src/material_strength/mod.rs) | [#947](RC鉄筋径と未指定強度_Issue947_照合記録.md#独立期待値と公開入口の実行)・[#961](https://github.com/hrntsm/SEPIKA/issues/961) |
| 断面設計用ヤング係数比の境界 | [design-jp / `public_design_young_ratio_includes_the_upper_end_of_each_range`](../../crates/sepika-design-jp/tests/rc_design_young_ratio.rs)<br>[design-jp / `public_design_young_ratio_reports_out_of_range_strength_as_absent`](../../crates/sepika-design-jp/tests/rc_design_young_ratio.rs) | [#944](RC断面設計n_Issue944_適用照合.md#要素から用途への対応と検証限界)・[#1923](RC断面設計n_Issue944_適用照合.md#断面設計用ヤング係数比の公開apiの検証issue-1923) |
| 異形鉄筋の公称断面積 | [design-jp / `beam_ultimate_reference_mu_uses_nominal_main_bar_area`](../../crates/sepika-design-jp/tests/rebar_nominal_properties.rs)<br>[design-jp / `rc_beam_bending_and_shear_use_nominal_areas`](../../crates/sepika-design-jp/tests/rebar_nominal_properties.rs) | [#1580](異形鉄筋の公称値_Issue1580_照合記録.md#独立算術と公開入口) |
| RC鉄筋比の単位・分母（索引 34） | [section / `rebar_ratios_use_distinct_denominators_and_tension_directions`](../../crates/sepika-section/src/rc_capacity.rs) | [#435](RC鉄筋比契約_Issue435_2026-10.md#独立fixtureと直接回帰) |
| 大臣認定主筋の指定強度、接続梁による柱の設計用せん断力と警告 | [主筋の指定強度・付着](../../crates/sepika-design-jp/tests/main_rebar_category.rs)・[梁の最小引張鉄筋量](../../crates/sepika-design-jp/tests/rc_beam_provisions.rs)・[柱のQD1](../../crates/sepika-design-jp/tests/rc_column_mechanism.rs) | [#1937](大臣認定主筋の許容応力度と梁柱のQD1_Issue1937_検証.md) |
| USD590系・USD685系主筋の基準強度未入力時に該当する許容応力度に依存する検定は未算定とし、せん断・構造規定の検定比が 1 を超える結果は残す | [design-jp / `rc_allowable_usd_grades_withhold_main_bar_checks_and_keep_independent_failures`](../../crates/sepika-design-jp/tests/main_rebar_category.rs) | 是正前の調査 [#1925](USD590主筋_Issue1925_許容応力度照合.md)・[#945](USD685主筋_Issue945_認定条件照合.md) |
| USD685主筋のせん断耐力適用範囲 | [design-jp / `arakawa_mean_withholds_capacity_for_usd685_main_rebar`](../../crates/sepika-design-jp/tests/main_rebar_category.rs) | — |
| USD590主筋の付着検定 | [design-jp / `rc_allowable_usd590_beam_bond_requires_an_independently_known_bar_shape`](../../crates/sepika-design-jp/tests/main_rebar_category.rs) | — |
| コンクリートの材料 E（Fc ≤ 60 N/mm²）（索引 31） | [element / `fc_at_or_below_60_uses_material_young_in_concrete_materials`](../../crates/sepika-element/src/frame/fiber/tests.rs) | [NewRC高強度コンクリート外挿_2026-09.md](NewRC高強度コンクリート外挿_2026-09.md)（高強度域の外挿は当時の記録） |
| RC専用断面の板参照境界 | [app / `rc_frame_sections_reject_plate_assignment_and_shape_edit_without_state_changes`](../../crates/sepika-app/tests/rc_section_purpose.rs) | [#677](RC専用断面の板参照境界_Issue677_2026-10.md#修正後の独立期待値と実入口) |
| RC断面の専用用途 | [io / `rc_purpose_rejects_save_and_correctly_hashed_load_without_overwriting_existing_file`](../../crates/sepika-io/src/ovika.rs) | [#674](RC断面の専用用途_Issue674_2026-10.md#独立期待値と実入口) |

## 接合部と耐震壁

| 対象 | 現行の代表試験と実行箇所 | 関連記録（実施時点） |
| --- | --- | --- |
| 耐震壁の厚さ・開口・スリットの適用境界と剛体回転 | [design-jp / `seismic_wall_includes_thickness_and_opening_limits_and_excludes_slits`](../../crates/sepika-design-jp/src/wall_opening.rs)<br>[element / `elastic_and_fiber_walls_have_zero_force_under_rigid_rotations`](../../crates/sepika-element/src/wall/wall_element.rs) | — |
| 接合部のせん断と帯筋の判定 | [design-jp / `rc_joint_load_state_hold_preserves_hoop_recommendation_and_withholds_shear`](../../crates/sepika-design-jp/src/joint_wiring/tests.rs) | [#948](RC接合部許容せん断_Issue948_照合記録.md#rc規準2024年版に基づく再照合) |
| 単独壁の Ds 応力度と側柱寸法 | [app / `rc_wall_619_real_support_faces_and_side_columns_select_table_without_changing_stress`](../../crates/sepika-app/src/app/actions/design/holding.rs) | [#619](単独RC壁Ds応力度と側柱寸法_Issue619_2026-10.md#独立期待値と試験への対応)・[#882](RC耐震ルート_Issue882_原典照合.md#独立算術境界と要素証拠索引) |
| 壁の横筋比上限 | [section / `vertical_limit_and_one_point_two_percent_intersection_match_independent_values`](../../crates/sepika-section/src/rc_wall_capacity.rs) | [#883](RC部材力学モデル_Issue883_原典照合.md#独立数値境界と要素証拠索引)・[#910](RC壁横筋寄与の縦筋比上限_Issue910_2026-10.md) |
| 壁の Qu と両側柱 | [section / `supported_wall_capacity_matches_independent_values`](../../crates/sepika-section/src/rc_wall_capacity.rs)<br>[section / `absent_or_invalid_compression_column_is_rejected`](../../crates/sepika-section/src/rc_wall_capacity.rs) | [#969](RC壁公開耐力の適用外拒否_Issue969_確認記録.md)（是正前の調査 [#943](RC壁Qu適用条件_Issue943_調査記録.md#要素から証拠への索引)） |
| 壁のひび割れ耐力 Qc の表示 | [旧画面の記録 / `gui_wall_check_draws_crack_force_displacement_and_both_reference_axes`](https://github.com/hrntsm/SEPIKA/blob/f433be4260fdf3d19e0120d566f0082f56a8b3f4/crates/sepika-gui/src/app/rc_wall_cracking_tests.rs) | [#1870](RC壁の参考骨格Qc_Issue1870_照合記録.md) |
| スリットによる耐震壁判定と階重量（索引 29） | [element / `test_any_slit_breaks_seismic_wall`](../../crates/sepika-element/src/wall/misc_wall.rs)<br>[load / `test_wall_slits_preserve_geometric_story_weight`](../../crates/sepika-load/src/story_gen/tests.rs) | — |
| 柱際・梁際スリットと剛域・袖壁 | [element / `柱際スリットのある側は剛域の袖壁張り出しを持たない`](../../crates/sepika-element/src/frame/beam/rigid_zone.rs)<br>[element / `test_column_face_slit_drops_wing_wall_but_keeps_girder_strip`](../../crates/sepika-element/src/frame/beam/tests.rs)<br>[element / `test_strip_height_follows_beam_face_slit`](../../crates/sepika-element/src/wall/misc_wall.rs) | — |
| スリットの左右と厚さの欠落 | [element / `test_column_face_slit_is_per_side`](../../crates/sepika-element/src/wall/misc_wall.rs)<br>[element / `test_plate_without_thickness_is_not_counted_as_misc_stiffness`](../../crates/sepika-element/src/wall/misc_wall.rs) | — |
| 壁版の断面参照と境界座標 | [core / `test_becomes_element_requires_section`](../../crates/sepika-core/src/model/wall_plate.rs)<br>[core / `test_boundary_coords`](../../crates/sepika-core/src/model/region.rs) | — |
| 壁版の要素生成判定と可視化（索引 30） | [core / `test_becomes_element_agrees_with_generated_elements`](../../crates/sepika-core/src/wall_expand.rs)<br>[旧画面の記録 / `囲まれた壁版は境界節点が全て構面上にあるときだけ描く`](https://github.com/hrntsm/SEPIKA/blob/f433be4260fdf3d19e0120d566f0082f56a8b3f4/crates/sepika-gui/src/viewer/scene.rs) | — |
| 耐震壁の架構応答と Ds の保留（#1504） | [app / `snapshot_wall_bay_scalars`](../../crates/sepika-app/tests/wall_model.rs)<br>[app / `snapshot_wall_response_and_ds_hold`](../../crates/sepika-app/tests/wall_model.rs) | — |
| 壁の線形応答と釣合い（索引 30a） | [solver / `rc_wall_stiffness_forces_reactions_and_work_match_independent_reference`](../../crates/sepika-solver/tests/wall_system_linear.rs) | [#652](RC壁線形軸曲げ剛性_Issue652_調査記録.md#独立期待値と実入口) |
| 開口壁の分類と監査（後者は `--ignored`）（索引 30b） | [solver / `rc_opening_area_threshold_changes_the_linear_analysis_wall_model`](../../crates/sepika-solver/tests/wall_system_linear.rs)<br>[solver / `audit_rc_wall_opening_linear_response`](../../crates/sepika-solver/tests/wall_system_linear.rs) | [#821](RC開口壁_Issue821_モデル監査.md) |
| 耐震壁の未検定状態（索引 35） | [gui / `wall_status_app_csv_save_and_recalculation_keep_keys_and_none`](../../crates/sepika-app/tests/wall_check_status.rs) | [#495](耐震壁_未検定_Issue495_2026-10.md) |
| RC片持ち架構の階入力と安定性 | [app / `rc_cantilever_keep_torsion_matches_independent_displacements_and_support_balance`](../../crates/sepika-app/src/app/tests.rs) | [#786](RC片持ち架構の階入力_Issue786_確認記録.md#自動回帰と実行記録) |
