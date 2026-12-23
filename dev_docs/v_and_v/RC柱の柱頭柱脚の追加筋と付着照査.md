# RC柱の柱頭・柱脚の追加筋と付着照査

対象は日建連・JSCA『鉄筋コンクリート造配筋標準図』2023年4月改定版第7節7-1の4・図7-1-1の打切り長さの仮定、RC規準2024第16条の検定断面からの付着長さと必要延長である。

## 配置と検定位置

`crates/sepika-design-jp/tests/rc_column_mechanism.rs` の `column_cutoff_uses_maximum_height_and_distinct_origins_for_staggered_beams` は、実材軸長3600 mmの矩形柱に上下各2本の梁を取り付ける。各端で梁せい600 mmの梁と、当該接合端のせい750 mmの梁を用い、後者の材軸は上端で下へ50 mm、下端で上へ25 mmずらす。

- 梁天端は300、400 mm、梁下端は3175、3300 mm。最大内法高さは3000 mm、検定面の基準間距離は2775 mm。通常検定で単一の梁面が必要な場合は両端とも未確定を維持する。
- 中央は各辺3本のD19、柱脚と柱頭は別々の対辺を5本に増やす。通し筋8本に各端4本の追加筋となる。各端から1785 mmの長さで打ち切り、打切り位置は2185、1390 mm。重なりは795 mmである。i端から1389、1800、2186 mmの断面で主筋はそれぞれ12、16、12本になる。
- i端だけ1510 mmを指定すると1910 mmで打ち切り、j端は変わらない。j端に2776 mmを指定すると対面を超えるため算定不可。i・j反転時は基準位置425、3200 mm、最大内法高さは不変。
- j端の検定断面が内法面から125 mm、不要断面がi端内法面から2400 mmのとき、付着長さは1660 mm、不要断面までの距離は250 mm。交点の曲げが許容曲げに一致しない入力は受理しない。

`numeric_column_diameter_requires_an_explicit_length_at_each_cutoff` は同じ梁配置で数値径19.1 mmを使う。両端の自動長は未確定。j端だけ1630 mmを指定すると、i端は未確定のまま、j端の打切り位置1545 mm、検定面から打切り位置まで1505 mm、不要断面まで250 mmを取得できる。i端にも1540 mmを指定すると、その打切り位置は1940 mmとなる。

## 段別照査

`crates/sepika-design-jp/src/secondary/rc_column_confirmation.rs` で矩形柱500×600 mm、D19、かぶり40 mm、帯筋D10を使用。中央は各辺2本、端部で対辺を各4本とする。

- `column_cutoff_checks_extension_before_hinge_and_confinement_are_confirmed` は不要断面まで1000 mm、有効せい540.5 mmを用いる。実長1540.49 mmは不適合。1540.5 mmでは必要延長を満たすが、付着強度と降伏条件が未確定のため別途照査になる。
- 同じ段で数値径19.1 mmを指定した場合は、有効せい540.45 mmに対して実長1540.4 mmなので、必要延長の不足が残る。
- `rc_column_detailed_bond_uses_confirmed_yielding_and_section_geometry` は両端降伏、内法4000 mm、打切り筋実長1785 mm、不要断面まで1000 mm、設計用降伏応力度379.5 N/mm²を用いる。通し筋の設計用付着応力度1.46585 N/mm²が打切り筋の1.44847 N/mm²より大きく、通し筋が支配する。同じ段・区分を二度入力した場合は別途照査になる。

## 実行結果

- `sepika-design-jp --test rc_column_mechanism` は61件適合。試験モデルは断面性能を再計算し、モデル検証を通した。柱頭に475 mm偏心した梁が中央断面では接触せず、柱頭だけを800 mm角に変えたときに接触することも `column_girder_contact_uses_only_the_connected_column_end_outline` で確認した。
- `sepika-job --lib holding::confirmation` の2件はテスト実行ファイルで適合。必要延長の境界、通し筋と追加筋の混在、支配応力度、重複入力時の保留を確認した。
- `sepika-app --lib column_end_reinforcement_and_cutoff_length_invalidate_external_bond_evidence` は適合。証跡の再読込後、柱脚実長を1600 mmから1599 mmに変えると旧証跡が失効し、1600 mmに戻すと回復する。同じ断面IDのまま端部主筋を増やしたときも失効する。

## 限界

梁の面が異なる場合でも打切り位置は求めるが、通常の柱検定やせん断用応力の採否は変更しない。曲げ分布と通し筋だけの許容曲げの交点は設計者が採用点別・方向別に確認する。実施工での配筋の連続性、重なり部の最不利の割裂面、側面筋、円形柱の応力度の自動判定はこの検証の対象外である。
