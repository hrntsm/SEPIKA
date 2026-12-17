# 設計判断（ADR）

Squid-n の重要な設計判断の正本。用語の意味はルートの [CONTEXT.md](../../CONTEXT.md) が持つ。

過去の ADR の MCP・GUI 外部 AI 接続専用の契約は、一覧で accepted のものも含めて失効しています。共通機能、通常 GUI、OVIKA の判断は引き継ぎます。[ADR 0140 の適用範囲](0140-remove-mcp-and-local-ai.md#既存-adr-の適用範囲)

ST-Bridge 固有の入出力・保存・編集・診断は [ADR 0141](0141-remove-st-bridge.md#既存-adr-の適用範囲) で廃止しました。

SRC造・CFT造に固有の入力・計算・検定は [ADR 0183](0183-remove-src-cft.md) で廃止しました。RC造・S造と共用していた設計判断は、対応を残した範囲に限り引き継ぎます。

取付き床板・壁版に固有の入力・荷重の伝達・剛性算入は [ADR 0185](0185-remove-attached-plates.md) で廃止します。割当領域に割り当てる版、小梁・間柱、外周スラブに関する判断は引き継ぎます。

## 一覧

| # | Status | タイトル |
|---|--------|----------|
| [0001](0001-internal-units.md) | accepted | 内部単位系は N・mm・s とする |
| [0002](0002-determinism.md) | accepted | 決定性は単一スレッドのビット一致を保証する |
| [0003](0003-single-writer-edit-commands.md) | partially superseded by ADR-0140 | モデル所有権は単一ライタとし、編集はコマンド経由に限る |
| [0004](0004-story-and-diaphragm-separation.md) | accepted | 階と剛床を分離し、階は床レベル基準の利用者定義とする |
| [0005](0005-materials-on-sections.md) | superseded by ADR-0051 | 材料は断面が持つ |
| [0006](0006-wall-elements-generated-from-wall-plates.md) | accepted | 壁エレメントは壁版から都度生成する派生物とする |
| [0007](0007-floor-regions-slabs-secondary-members.md) | accepted | 床は床領域・床板・二次部材で表し、解析要素は柱と大梁までとする |
| [0008](0008-secondary-member-load-cascade.md) | superseded by ADR-0018 | 二次部材の荷重は支持相手へ逐次伝達し、交点は常にピンとする |
| [0009](0009-fail-loud-unassigned-inputs.md) | accepted | 未設定の材料・断面を既定値で埋めない |
| 0010 | — | 欠番（HHT-α 廃止は ADR 化していない） |
| [0011](0011-no-gpu-reserved-crates.md) | accepted | GPU は恒久的に実装せず、予約クレートを置かない |
| [0012](0012-stbridge-partial-roundtrip.md) | superseded by ADR-0141 | ST-Bridge は完全往復を保証しない |
| [0013](0013-adopt-wall-element-model.md) | accepted | 耐震壁は壁エレメント置換モデルを採用し、TVLEM は採用しない |
| [0014](0014-schema-compatibility.md) | accepted | スキーマ互換は初回リリースまで維持しない |
| [0015](0015-cantilever-secondary-members.md) | accepted | 片持ち小梁は支持条件で表し、基端モーメントは伝達しない |
| [0016](0016-attached-slabs-between-members.md) | superseded by ADR-0185 | 取り付く床板は支持部材の間ごとに表す |
| [0017](0017-attached-slab-support-edges.md) | superseded by ADR-0037 | 取り付く床板の荷重は、全長を覆う支持部材の辺へ最近接負担面積で分配する |
| [0018](0018-explicit-gravity-supports.md) | partially superseded by ADR-0050 | 壁自重の支持辺と鉛直二次部材の端部負担率を明示する |
| [0019](0019-material-wall-section-and-directional-strength.md) | accepted | 壁の材料別実断面と正負別せん断耐力を採用する |
| [0020](0020-assign-plates-to-member-bounded-regions.md) | accepted | 囲まれた床板・壁版は支持部材で分割された領域へ割り当てる |
| [0021](0021-same-position-support-members.md) | accepted | 同じ位置に支持部材が重なる場合は同種をエラー、異種は主架構優先とする |
| [0022](0022-unmapped-slit-specification-warning.md) | accepted | 耐震スリット指定が辺へ反映できない場合は警告する |
| [0023](0023-hinge-detail-single-source-analysis-models.md) | partially superseded by ADR-0176（マルチスプリングへの適用のみ失効） | ヒンジ詳細の表示は解析要素と同じ非線形モデルを単一情報源とする |
| [0024](0024-separate-panel-element-and-joint-check.md) | accepted | 仕口パネル解析要素と柱梁接合部の断面算定を分離する |
| [0025](0025-consistent-mass-section-properties.md) | partially superseded by ADR-0176（マルチスプリングへの適用のみ失効） | Beam と Fiber の整合質量は共通の断面質量特性から算定する |
| [0026](0026-current-spec-single-source-docs.md) | partially superseded by ADR-0140 | 現在仕様の正本は docs とし、フェーズ実装仕様書を置かない |
| [0027](0027-calc-docs-use-code-units.md) | accepted | 計算根拠の単位表記は法令・規準の単位に従う |
| [0028](0028-src-cft-ns-material-or-fallback.md) | superseded by ADR-0183 | SRC/CFT の等価断面剛性は材料由来 ns を通常とし、算定不能時は N_S_EQ=15 へフォールバックして通知する |
| [0029](0029-live-load-four-purposes.md) | accepted | 積載荷重を床用・小梁用・大梁用・地震力用の 4 区分とする |
| [0030](0030-cft-steel-allowable-stress-fixed-young.md) | superseded by ADR-0183 | CFT の鋼管を専用材料で参照し、許容圧縮には正の有限な材料Eを用いる |
| [0031](0031-withdraw-high-strength-shear-reinforcement.md) | accepted | 高強度せん断補強筋の製品別対応を撤回する |
| [0032](0032-concrete-allowable-stress-basis.md) | accepted | コンクリートの許容圧縮・せん断応力度の採用値 |
| [0033](0033-steel-design-weight-vs-physical-mass.md) | partially superseded by ADR-0187（数量積算を廃止） | 鋼材の設計重量（78.5 kN/m³）と物理質量（7.85 t/m³）を分離する |
| [0034](0034-rc-section-purpose-types-and-real-rebar.md) | accepted | RC 断面を用途別に型分離し、実配筋モデルへ移行する |
| [0035](0035-lumped-mass-physical-mass.md) | accepted | 質点系の層質量を物理質量相当へ統一する |
| [0036](0036-stbridge-section-use-explicit-mapping.md) | partially superseded by ADR-0141 | ST-Bridge 断面と主架構用途の対応を明示する |
| [0037](0037-cantilever-slab-load-to-attachment-girder.md) | superseded by ADR-0185 | 線アンカーの取り付く床板は取付き大梁だけへ等分布伝達する |
| [0038](0038-cantilever-slab-tip-load-transfer.md) | superseded by ADR-0185 | 片持ちスラブの先端荷重は取付き梁へ力のみ等分布伝達する |
| [0039](0039-section-property-basis.md) | partially superseded by ADR-0186（H形の形状算定におけるフィレット半径の既定値） | 断面性能の算定元を項目別に区別し、フィレット半径・角Rの編集時の更新を分ける |
| [0040](0040-damper-total-weight-and-mass-source.md) | partially superseded by ADR-0176（マルチスプリングへの適用のみ失効） | ダンパーはモデル化範囲の総重量を直接入力し、断面由来質量を置き換える |
| [0041](0041-holding-result-input-validity.md) | accepted | 保有水平耐力に採用する結果ごとに生成入力を照合する（検定・時刻歴の入力所属にも適用） |

| [0042](0042-attached-slab-validation-and-support-resolution.md) | partially superseded by ADR-0185（取付き床板のみ廃止） | 取り付く床板の幾何と支持先を入力境界で共通検査する |

| [0043](0043-member-load-explicit-extent.md) | accepted | 部材荷重の全長追従は強度を保持する明示属性とする |

| [0044](0044-wall-horizontal-ratio-and-component-validation.md) | accepted | 壁横筋比は最小筋比から推定せず出力成分ごとに入力不足を扱う |

| [0045](0045-wall-committed-response.md) | accepted | 壁単体の確定step応答を線材応答から分離する |

| [0046](0046-polygon-floor-finite-segment-integration.md) | accepted | 全周支持の凹形床を有限線分最近接と境界実面積で分配し、モデル差と格子誤差を区別する |
| [0047](0047-source-story-and-analysis-membership.md) | superseded by ADR-0141 | 原階の明示所属は解析用所属から独立して保存する |
| [0048](0048-rc-beam-reference-total-rotation.md) | accepted | RC梁の明示基準総角と追加端回転を分離する |
| [0049](0049-purpose-specific-story-evaluation.md) | accepted | 目的別確定評価点と層切断面力を保持する |
| [0050](0050-wall-weight-purpose-partitions.md) | accepted | 壁版の物理総量からDL支持と地震用階帯を独立生成する |

| [0051](0051-stbridge-strength-input-and-section-material.md) | partially superseded by ADR-0141 | ST-Bridgeの元強度指定と断面材料を分離する |

| [0052](0052-stbridge-rebar-source-and-analysis-boundary.md) | superseded by ADR-0141 | 標準配筋の元入力と解析用配筋を分離する |

| [0053](0053-src-material-regions-and-discrete-rebar.md) | superseded by ADR-0183 | 矩形SRCの内蔵H控除と離散主筋近似・独立質量を分離する |

| [0054](0054-mcp-result-publication-provenance.md) | superseded by ADR-0140 | MCP 保存成果の開始入力・計算契約と公開ファイルを結び付ける |

| [0055](0055-rc-wall-static-face-and-initial-capacity.md) | accepted | RC壁の同一face内力とrun初期耐力を分離する |

| [0056](0056-rc-wall-shear-method.md) | accepted | RC壁の終局せん断耐力方式を建物共通の二択にする |

| [0057](0057-quantity-settings-and-directional-wall-subtotals.md) | superseded by ADR-0187 | 数量設定を保存モデルに持ち、方向別壁筋の不足を小計へ伝播する |

| [0058](0058-rc-beam-signed-q0.md) | accepted | RC梁Q0を符号付きlocal Qy端反力の合成から求める |

| [0059](0059-incomplete-model-reference-integrity.md) | accepted | 入力完成度と保存可能な参照ID整合性を分離する |

| [0060](0060-steel-directional-shear-ratio-sum.md) | accepted | 鋼柱・鋼梁の二方向せん断は方向別検定比の和を採用する |

| [0061](0061-ultimate-gravity-demand-modes.md) | partially superseded by ADR-0120 | 終局需要を静的ヒンジ略算と初期重力を含む確定総応答に分ける |

| [0062](0062-cft-core-torsion-resolution.md) | partially superseded by ADR-0183（CFTコアの算定のみ失効） | 断面 J の算定元を解決し、CFT コアの数値ねじりを幾何性能から分離する |

| [0063](0063-wall-side-column-foundations.md) | accepted | 側柱の物理分類・回転接続・局所釣合いを要素表現から分離する |

| [0064](0064-fiber-ms-axial-biaxial-consistency.md) | partially superseded by ADR-0176（マルチスプリングへの適用のみ失効） | Fiber と MS の軸・二軸曲げを同じ材料応答へ整合させる |

| [0065](0065-elastic-wall-top-bottom-girders.md) | partially superseded by ADR-0176（マルチスプリングへの適用のみ失効） | 壁上下の剛梁を連続した壁板の弾性高剛性部材として扱う |

| [0067](0067-nonlinear-timehistory-unconverged-rollback.md) | accepted | 骨組の非線形時刻歴の全体未収束は時刻開始状態へ復元して停止する |

| [0068](0068-panel-reference-column-lower-first.md) | accepted | 仕口パネルの参照柱を物理的な下側優先で統一する |
| [0069](0069-panel-column-axes-and-h-weak-shear.md) | accepted | 仕口パネルを柱2主軸へ接続し、H形弱軸はフランジ2枚の純せん断モデルとする |
| [0074](0074-pushover-physical-support-resistance.md) | accepted | 増分性能曲線を物理支持反力から回復し、層切断面力と区別する |

| [0070](0070-story-fl-sl.md) | accepted | 階の FL・差分を入力とし SL と用途別の高さを導出し、層間変形角では SL 上の上下端を一意に定める |

| [0071](0071-beam-actual-placement.md) | partially superseded | 梁の実配置を基準材軸・解析接続から分離する |

| [0072](0072-slab-actual-placement.md) | accepted | 床板の実配置を支持座標から分離する |

| [0073](0073-panel-connection-face-distance.md) | accepted | 仕口パネルの梁端接合面を既存入力から一意に解決する |
| [0075](0075-rc-beam-length-weighted-slab-thickness.md) | accepted | RC梁の床板厚を各側の取付長で加重平均する |
| [0076](0076-beam-eccentric-connection.md) | partially superseded by ADR-0104, ADR-0105 and ADR-0106 | 梁の実材軸への偏心接続を既存要素の外側で合成する |
| [0077](0077-beam-centerline-slab-upstand.md) | accepted | 梁の床板嵩上げを中心線上端と水平投影幅で算定する |

| [0078](0078-equilibrated-cholesky-condition-estimate.md) | accepted | 平衡化後の推定逆条件数で正定値求解の数値条件を診断する |

| [0079](0079-bending-shear-stick.md) | accepted | 曲げせん断型を弾性曲げと履歴せん断の直列要素で扱う |

| [0080](0080-retire-reference-skeleton.md) | accepted | 参考用スケルトン計算を廃止し製品計算の責務を維持する |
| [0081](0081-load-responsibility-and-cmq.md) | accepted | 壁解析モデル生成をモデル層へ、梁CMQを実荷重応答へ集約する |

| [0082](0082-full-long-term-initial-load.md) | accepted | 長期初期状態を全量1回の静的求解で確定する |

| [0083](0083-misc-wall-coefficient-lower-bound.md) | superseded by ADR-0185 | 自立壁n倍法の下限と方式全体の適合判断を分離する |

| [0084](0084-steel-compression-material-e.md) | partially superseded by ADR-0225（圧縮式の選択） | 鋼材の許容圧縮式を登録材料のEで共通適用する |

| [0085](0085-misc-wall-methods-and-rs-analysis.md) | superseded by ADR-0185 | 自立壁の基準剛性を二方式から選択し、Rsは付加剛性を反映して再解析する |

| [0086](0086-initial-stiffness-damping.md) | partially superseded by ADR-0104 | 非線形時刻歴の既定減衰を未載荷の初期剛性比例とする |
| [0087](0087-gui-owned-study-and-local-ai.md) | superseded by ADR-0260 | GUIを検討の所有者とし、外部AIは名前付きパイプで比較案を操作する |

| [0088](0088-version-scoped-references.md) | partially superseded by ADR-0141 and ADR-0260 | 対象参照を入力版内で照合し、計算開始時の案版を保存する |
| [0089](0089-recorded-result-and-quantity-evidence.md) | partially superseded by ADR-0187（固定数量根拠を廃止） | 結果と数量の根拠を固定入力の参照から開く |

| [0090](0090-study-calculation-evidence.md) | superseded by ADR-0260 | 検討の計算根拠を現在の案入力と分離して保存する |

| [0091](0091-study-comparison-evidence.md) | superseded by ADR-0260 | 比較用のケース別検定根拠を原本から分け、数量の固定対象を保持する |

| [0092](0092-confirmed-study-adoption.md) | superseded by ADR-0260 | 確認済み断面割当を既存Undoで採用し、判断根拠を固定する |
| [0093](0093-gui-ai-connection-protocol.md) | superseded by ADR-0140 | GUIの検討操作を限定DACLのパイプと保存受理台帳で中継する |
| [0094](0094-prepared-ai-study-requests.md) | superseded by ADR-0140 | AI依頼を未開始から保存し、確認元入力を編集対象と分離する |
| [0095](0095-fixed-steel-quantity-evidence.md) | superseded by ADR-0187 | 固定したS造部材の鋼材数量と全体数量の算定状態を分離する |
| [0096](0096-stbridge-built-box-provenance.md) | superseded by ADR-0141 | ST-Bridge組立BOXの再出力は原形状の来歴で区別する |
| [0097](0097-secondary-steel-post-check.md) | partially superseded by ADR-0186（H形の未指定フィレット半径） and ADR-0194（断面検定位置） | 鋼製間柱の独立検定条件を鉛直荷重伝達と分離する |
| [0098](0098-fixed-elastic-story-yield.md) | accepted | 共通弾性静的応答を固定した層骨格と未同定診断を分離する |
| [0100](0100-rounded-cft-flexure.md) | superseded by ADR-0183 | 角形CFTの許容・終局曲げで同じ角部材料領域を積分する |
| [0101](0101-secondary-beam-bolt-symbol.md) | partially superseded by ADR-0239（設定なし・片端0本の扱い） | 小梁のボルト条件を断面符号名で共有し、部分検定と総合判定を分ける |
| [0102](0102-secondary-beam-invalid-input.md) | accepted | 小梁の必要入力が不正な場合は検定全体をエラーにする |

| [0103](0103-linear-timehistory-restart.md) | superseded by ADR-0190 | 線形時刻歴の再開状態に前半結果と生成条件を保持する |

| [0104](0104-remove-axial-geometric-stiffness.md) | accepted | 軸力による幾何剛性を削除し、材料非線形と軸力を維持する |

| [0105](0105-required-beam-eccentricity.md) | accepted | 梁の鉛直偏心を必須の数値として保持する |

| [0106](0106-beam-end-offsets.md) | accepted | 部材の両端で異なるXYZ方向の並進偏心に段階的に対応する |

| [0107](0107-rc-joint-ultimate-unresolved-state.md) | accepted | RC終局接合部の設計状態が未確定ならモデル候補を未算定で保持する |

| [0108](0108-eccentric-brace-buckling-length.md) | partially superseded by ADR-0114 | 偏心ブレースの軸力接続と圧縮座屈長さを分離する |

| [0109](0109-stb-reference-placement.md) | superseded by ADR-0141 | STBの配置基準を材軸偏心へ変換し未確定の幾何を拒否する |

| [0110](0110-steel-column-explicit-buckling-length.md) | superseded by ADR-0113 and ADR-0114 | 通常S柱は両軸の座屈長さ直接指定を必要とする |

| [0111](0111-rc-beam-bending-applicability.md) | accepted | RC梁の矩形許容曲げを上下同重心かつ各段が中立軸の想定側にある配筋に制限する |

| [0112](0112-flat-bar-shear-unresolved.md) | accepted | 平鋼の柱・大梁のせん断に検定不能を適用する |

| [0113](0113-cft-column-explicit-buckling-length.md) | superseded by ADR-0183 | CFT柱は両軸に有限な正の座屈長さ直接指定を必要とする |

| [0114](0114-steel-buckling-length-defaults.md) | partially superseded by ADR-0180（時刻歴の断面検定のみ廃止） | 通常S部材に軸別の座屈長さ既定値を用いる |

| [0115](0115-h-column-weak-axis-combined-stress.md) | accepted | H形鋼柱の弱軸せん断と軸曲げの同一点評価を適用制限する |

| [0116](0116-steel-girder-slab-composite-applicability.md) | superseded by ADR-0148 | H形鋼大梁の合成剛性を床板主材料と設計者の明示確認で制限する |

| [0117](0117-unequal-built-h-strong-axis-shear.md) | superseded by ADR-0186 | 上下のフランジ厚が異なる組立H形鋼の強軸せん断を未算定とする |

| [0118](0118-asymmetric-column-time-history-peaks.md) | superseded by ADR-0180 | 上下非対称組立H形鋼柱の時刻歴簡易検定で全確定時刻の断面を照査する |

| [0119](0119-standard-rebar-designation.md) | accepted | RC・SRC梁柱の標準異形鉄筋の呼び名と数値径を区別する |

| [0120](0120-rc-beam-static-hinge-applicability.md) | accepted | RC矩形梁の静的略算に両端の曲げ降伏機構の確認を求める |
| [0121](0121-asymmetric-built-h-weak-axis-shear.md) | superseded by ADR-0186 | 上下非対称組立H形鋼の弱軸せん断を未算定とする |
| [0122](0122-asymmetric-built-h-girder-bending.md) | superseded by ADR-0186 | 上下非対称組立H形鋼大梁の強軸曲げは上下縁と横座屈長さの直接指定で照査する |
| [0123](0123-asymmetric-built-h-column-pure-bending.md) | superseded by ADR-0186 | 上下非対称組立H形鋼柱の軸力ゼロの強軸曲げは実縁で照査する |
| [0124](0124-asymmetric-built-h-girder-local-buckling.md) | superseded by ADR-0186 | 上下非対称組立H形鋼大梁の全断面照査に幅厚比の条件を設ける |
| [0125](0125-asymmetric-built-h-column-compression-local-buckling.md) | superseded by ADR-0186 | 上下非対称組立H形鋼柱の圧縮と強軸曲げに局部座屈を省く条件を適用する |
| [0126](0126-src-column-rank-steel-material.md) | superseded by ADR-0183 | SRC柱の部材種別の候補計算を内蔵H形鋼の材種表と実板厚で制限する |
| [0127](0127-src-column-seismic-bending-demand.md) | superseded by ADR-0183 | SRC柱の短期地震時せん断に適用確認済みの曲げ耐力を用いる |
| [0128](0128-src-primary-h-steel-applicability.md) | superseded by ADR-0183 | SRC梁・柱の一次検定で内蔵H形鋼の材種と実板厚を確認する |
| [0129](0129-src-pushover-shear-steel-applicability.md) | superseded by ADR-0183 | SRC矩形梁・柱の増分解析でせん断降伏に用いる内蔵H形鋼の基準強度を確認する |
| [0130](0130-src-joint-hoops-by-plane.md) | superseded by ADR-0183 | SRC接合部帯筋を節点と構面ごとに登録する |
| [0131](0131-src-joint-allowable-shear.md) | superseded by ADR-0183 | SRC柱梁接合部を構面別に評価し、応力欠落と応力伝達の別途確認を保持する |
| [0132](0132-steel-column-lateral-buckling-end-supports.md) | superseded by ADR-0148 | 一般H形鋼柱の横座屈長さに実材端支持の確認を求める |
| [0133](0133-column-horizontal-force-section.md) | accepted | 通常柱の負担水平力を上階SL接続節点の層側で求める |
| [0134](0134-story-column-paths-for-rigidity.md) | accepted | 偏心率は上下階SL間の区間が定まる柱をすべて集計する |
| [0135](0135-torsional-cancellation-holds-column-stiffness.md) | accepted | ねじれで柱の層間変位が相殺される層の水平剛性を保留する |
| [0136](0136-coupled-story-rigidity.md) | accepted | 方向間連成層の剛心とねじり剛性を剛床応答から求める |
| [0137](0137-column-axial-force-gravity-center.md) | accepted | 長期軸力重心には柱頭の層側断面の材軸圧縮力を使う |
| [0138](0138-common-planar-column-drift.md) | superseded by ADR-0188 | 二次元線形せん断型の柱剛性に加力方向の共通層間変位を求める |
| [0139](0139-rc-beam-ultimate-shear-demand.md) | accepted | RC矩形梁の要求せん断力の上側評価を静的終局検定の条件とする |
| [0140](0140-remove-mcp-and-local-ai.md) | partially superseded by ADR-0260 | MCP サーバと GUI の外部 AI 接続を廃止する |
| [0141](0141-remove-st-bridge.md) | accepted | ST-Bridge の入出力と専用情報の保持を廃止する |
| [0142](0142-remove-pca-members.md) | accepted | PCa 部材への対応を廃止する |
| [0143](0143-rc-column-head-shear-factor.md) | accepted | RC柱の短期地震時せん断の柱頭係数を接続節点から決める |
| [0144](0144-rc-column-qd1-girder-end-conditions.md) | partially superseded by ADR-0180（時刻歴の断面検定のみ廃止） | RC柱の短期地震時QD1では柱側梁端の曲げ伝達条件を確認する |
| [0145](0145-rc-column-long-term-shear-span.md) | superseded by ADR-0193 | RC柱の長期設計用せん断力を両材端フェース間で求める |
| [0146](0146-rc-column-long-term-shear-alpha.md) | partially superseded by ADR-0193（長期せん断力の検定位置と材端断面力の取得方法） | RC柱の長期せん断で必要な方向に両材端フェースの小さい割増係数を使う |
| [0147](0147-rc-calculation-sources.md) | accepted | RCの算定根拠を技術基準解説書とRC規準にそろえる |
| [0148](0148-steel-calculation-sources.md) | accepted | S造・SRC造の算定根拠を指定の5資料にそろえる |
| [0149](0149-src-shear-wall-scope.md) | superseded by ADR-0183 | SRC耐震壁は両側SRC柱付きの壁を対象にする |
| [0150](0150-rc-beam-directional-bond-stress.md) | partially superseded by ADR-0252（自動取得時の圧縮成分と対象主筋の選別） | 非降伏RC梁の大地震時付着照査は確認済みの方向別応力度から行う |
| [0151](0151-rc-column-qd1-mechanism-comparison.md) | partially superseded by ADR-0155 / ADR-0165 / ADR-0180（時刻歴の断面検定のみ廃止） / ADR-0237 | 一般階のRC柱のQD1は適用条件を満たす片側梁降伏を係数適用後に比較する |
| [0152](0152-rc-beam-directional-hinge-shear-demand.md) | accepted | RC梁の方向別両端降伏による要求せん断力は独立した直接入力で求める |
| [0153](0153-rc-column-ductility-advisory.md) | accepted | RC柱の短期圧縮靱性推奨は設計者の適用判断と独立した付記で扱う |
| [0154](0154-src-column-route21-shear-evidence.md) | superseded by ADR-0183 | SRC柱のルート2-1設計用せん断力には組合せと方向に対応する確認済み入力を用いる |
| [0155](0155-rc-column-qd1-floor-girder-hold.md) | partially superseded by ADR-0180（時刻歴の断面検定のみ廃止） | 床板筋の寄与を確認できないRC大梁による柱のせん断需要低減は保留する |
| [0156](0156-src-h-manufacture-plate-strength.md) | superseded by ADR-0183 | SRC内蔵H形断面の軸力・曲げの材料強度は製造区分と各母材の実板厚から選ぶ |
| [0157](0157-rc-shear-damage-control-demand.md) | partially superseded by ADR-0180（時刻歴の断面検定のみ廃止） | RC梁・柱の損傷制御では長期・水平の合算応答を用いる |
| [0158](0158-grouped-steel-girder-lateral-buckling.md) | superseded by ADR-0184 | 一本部材の鋼梁横座屈は明示した単一補剛区間全体で照合する |
| [0159](0159-rc-beam-round-bar-primary-bond-hold.md) | partially superseded by ADR-0180（時刻歴の断面検定のみ廃止） | 丸鋼主筋を使うRC梁の一次付着は未算定とする |
| [0160](0160-steel-beam-intermediate-bracing.md) | partially superseded by ADR-0182（通常断面検定の需要位置） and ADR-0211（鋼大梁の横補剛区間の入力） | 等間隔の中間横補剛を指定したH形鋼梁は区間ごとに最大曲げを照査する |
| [0161](0161-rc-grouped-beam-qd1.md) | superseded by ADR-0184 | 一本部材のRC矩形梁は物理スパン全体の釣合いでQD1を求める |
| [0162](0162-rc-beam-qd1-slab-reinforcement-source.md) | accepted | RC梁のQD1に用いるスラブ筋は床版の実配筋から判定する |
| [0163](0163-rc-beam-qd1-support-path.md) | accepted | RC梁のQD1の算定条件に接続先の支持経路を含めない |
| [0164](0164-rc-beam-qd1-eccentric-material-end.md) | partially superseded by ADR-0180（時刻歴の断面検定） and ADR-0214（Q0の支点） | 偏心で実柱面を取れないRC梁端は実材端で検定する |
| [0165](0165-rc-column-qd1-girder-bending-axis.md) | partially superseded by ADR-0180（時刻歴の断面検定のみ廃止） | RC柱QD1の片端梁降伏は検討曲げ軸に対応する場合に採用する |
| [0166](0166-symmetric-column-time-history-lateral-buckling.md) | superseded by ADR-0180 | 上下対称H形鋼柱の時刻歴横座屈を同時刻・補剛区間で照査する |
| [0167](0167-rc-physical-beam-ultimate-shear.md) | partially superseded by ADR-0184（複数要素の合成を廃止） | RC梁の終局せん断は採用ステップの一本部材全体の内力から求める |
| [0170](0170-src-concentrated-spring-flexural-backbone-hold.md) | superseded by ADR-0183 | 矩形SRC梁・柱の材端集中ばねは曲げ復元力の適用条件を確認できるまで使わない |
| [0171](0171-rc-column-real-girder-face.md) | partially superseded by ADR-0192（短期地震時QD1の柱端軸力と内法高さのみ） | RC柱の通常検定では接続大梁が定める実材端面の静的応答を採る |
| [0173](0173-rc-beam-qd1-confirmed-haunch-face.md) | superseded by ADR-0184 | RC梁のハンチ付き材端のQD1は確認済みの実フェース・有効主筋を使う |
| [0174](0174-steel-column-static-braced-span.md) | partially superseded by ADR-0182（通常断面検定の需要位置のみ） | 上下対称H形鋼柱の通常検定は同じ補剛区間全体で照査する |
| [0176](0176-remove-explicit-multi-spring.md) | accepted | 非線形線材のマルチスプリング指定を廃止する |
| [0177](0177-remove-shell-elements.md) | accepted | シェル要素による解析を廃止する |
| [0178](0178-member-analysis-method-from-preparation.md) | accepted | 部材表と解析モデルの3D表示は準備計算の方式判定を共有する |
| [0179](0179-single-member-nonlinear-analysis-setting.md) | accepted | 柱・大梁の非線形解析方式は部材の一つの設定で指定する |
| [0180](0180-remove-time-history-section-checks.md) | partially superseded by ADR-0190（途中状態の継続利用のみ廃止） | 時刻歴応答を用いた断面検定を廃止する |
| [0181](0181-registered-section-use.md) | accepted | 柱・大梁の用途は割当断面で決め、配置候補と計算上の支持を分ける |
| [0182](0182-normal-design-check-sections.md) | partially superseded by ADR-0184（複数要素の一本部材指定を廃止） and ADR-0193（RC柱の長期せん断も指定断面に限定） | 大梁・柱の通常断面検定は指定断面に限る |
| [0183](0183-remove-src-cft.md) | accepted | SRC造・CFT造の製品対応を廃止する |
| [0184](0184-single-element-frame-members.md) | accepted | 線材部材は一つの等断面要素で表す |
| [0185](0185-remove-attached-plates.md) | accepted | 床板・壁版は割当領域へ割り当てる形式に限る |
| [0186](0186-unify-symmetric-h-section-shapes.md) | accepted | 上下対称H形断面を製法で分類しない |
| [0187](0187-remove-quantity-takeoff.md) | accepted | 概算数量積算を廃止し、構造計算用の重量を維持する |
| [0188](0188-planar-lumped-mass-single-diaphragm.md) | accepted | 二次元質点系の自動生成は各階一剛床とし、線形せん断型は層 Q/δ を用いる |
| [0189](0189-member-torsion-outside-design-checks.md) | accepted | 材軸ねじりを部材検定の対象にしない |
| [0190](0190-remove-linear-timehistory-restart.md) | accepted | 立体線形時刻歴の途中保存・再開を廃止し、全区間の完了結果を保存する |
| [0191](0191-pushover-load-increments-only.md) | accepted | 増分解析はAi分布に基づく荷重増分に限る |
| [0192](0192-rc-column-qd1-clear-height.md) | accepted | RC柱の短期地震時QD1は確認できた内法高さを使う |
| [0193](0193-rc-column-long-term-shear-at-design-sections.md) | accepted | RC柱の長期せん断も指定断面で検定する |
| [0194](0194-secondary-member-design-check-sections.md) | accepted | 二次部材の断面検定は両端と中央に限る |
| [0195](0195-steel-column-lateral-buckling-reference-value.md) | superseded by ADR-0196 | H形鋼柱の横座屈で曲げ分布が未確認の場合は参考計算とする |
| [0196](0196-steel-column-lateral-buckling-default-c.md) | accepted | H形鋼柱の横座屈修正係数が求まらない場合は C=1.0 で算定する |
| [0197](0197-normal-check-center-within-faces.md) | partially superseded by ADR-0198（集中荷重点と検定位置が一致する場合の共通規則のみ） | フェース間の外にある材中央は断面検定に用いない |
| [0198](0198-section-check-point-load-sides.md) | partially superseded by ADR-0262（主架構での切断側の採用単位） | 集中荷重点と一致する検定断面では断面力が存在する各側を検定する |
| [0199](0199-explicit-section-force-availability.md) | accepted | 通常の断面検定は有限な断面力と理由付きの欠落を区別する |
| [0200](0200-use-consistent-load-projection-cutoff.md) | accepted | 等価節点力と検定用の断面力回復で方向成分の打ち切りを共有する |
| [0201](0201-rc-beam-zero-axial-force-for-shear.md) | accepted | 荷重と支持条件で確認したRC梁の軸力ゼロをせん断耐力評価に使う |
| [0202](0202-newrc-source-applicability.md) | accepted | NewRC は原典で適用条件を確認できる範囲に限る |
| [0203](0203-rc-wall-opening-elastic-section.md) | accepted | RC耐震壁の軸・面内曲げ剛性は開口を控除せずに評価する |
| [0205](0205-rc-beam-short-term-shear-corresponding-actions.md) | partially superseded by ADR-0214（Q0の支点と長期荷重項） | RC梁の短期許容せん断力には採用した設計用せん断力に対応する断面力を使う |
| [0206](0206-rc-beam-short-term-shear-evaluation-span.md) | accepted | RC梁の短期せん断に用いる部材内極値は原則として材端フェース間で求める |
| [0207](0207-manual-wall-frame-column-check.md) | accepted | 耐力壁付き架構の柱の追加照査は設計者が行う |
| [0208](0208-rc-beam-long-term-shear-cracking.md) | accepted | RC梁の長期許容せん断力はひび割れ許容の指定で切り替える |
| [0209](0209-rc-beam-long-term-shear-extrema.md) | accepted | RC梁の長期許容せん断力に使う極値は荷重区間から求める |
| [0210](0210-steel-beam-code-lateral-buckling-factor.md) | accepted | 鋼梁の横座屈修正係数は補剛区間ごとに規準式で算定する |
| [0211](0211-derive-girder-bracing-positions-from-secondary-beams.md) | accepted | 鋼大梁の横補剛の候補位置を小梁の取付きから求める |
| [0212](0212-rc-wall-overall-depth-and-fallback.md) | partially superseded by ADR-0233（両端曲げ降伏方式の追加を保留） | RC耐震壁の許容せん断には壁の全せいを用いる |
| [0213](0213-rc-column-qd1-gravity-shear-review.md) | accepted | RC柱のQD1で大きな常時せん断力は設計者が別途照査する |
| [0214](0214-rc-beam-q0-clear-span-supports.md) | accepted | RC梁の短期せん断に用いるQ0の支点はQD1の内法境界にそろえる |
| [0215](0215-rc-column-qd2-signed-load-combination.md) | accepted | RC柱のQD2は荷重組合せごとに符号付きで合成する |
| [0216](0216-rc-joint-assumed-through-reinforcement.md) | accepted | RC柱梁接合部の対向部材は主筋のほとんどが通ると仮定する |
| [0217](0217-rc-wall-gross-elastic-section.md) | accepted | RC耐震壁の線形軸・面内曲げ剛性にコンクリート総断面を用いる |
| [0218](0218-stiffness-ratio-translational-analysis.md) | accepted | 剛性率は並進架構の専用解析で評価する |
| [0219](0219-eccentricity-seismic-force-resultant.md) | accepted | 偏心率の作用位置は標準地震荷重の層せん断力の合力から求める |
| [0220](0220-split-product-docs-into-three-books.md) | accepted | 製品ドキュメントは静的なトップと3冊の mdBook で公開する |
| [0221](0221-rc-column-ds-shear-lever-arm.md) | accepted | 矩形RC柱の部材種別判定に用いる応力中心距離は7d/8とする |
| [0222](0222-rc-primary-design-section-and-slab-assumptions.md) | accepted | RC梁・柱の一次設計は指定断面と確認できる床板・支点に基づいて照査する |
| [0223](0223-steel-route2-brace-stress-transfer.md) | accepted | S造ルート2の割増し応力は付録①を標準とし、柱軸力の下階伝達を照査する |
| [0224](0224-steel-design-strength-list.md) | accepted | 鋼材の設計用基準強度は対応リストから決める |
| [0225](0225-steel-compression-formula-selection.md) | accepted | 鋼材の許容圧縮応力度は学会規準式を既定とし告示式も選べる |
| [0226](0226-standard-steel-shear-modulus.md) | accepted | 標準鋼材は学会規準表のせん断弾性係数を使う |
| [0227](0227-rc-allowable-bond-table-scope.md) | accepted | RC規準表6.3の付着照査は普通コンクリートの実際の設計基準強度を用いる |
| [0228](0228-steel-concentrated-spring-plastic-moment.md) | accepted | 鋼材端集中ばねの曲げ降伏には軸力を考慮した全塑性モーメントを使う |
| [0229](0229-steel-panel-face-forces.md) | accepted | S仕口パネルの短期検定はパネル要素をモデル化しない場合にフェース応力を使う |
| [0230](0230-steel-joist-web-shear.md) | accepted | 鋼小梁の長期ウェブせん断を総合判定に含める（両端と中央の3断面） |
| [0231](0231-rc-column-axial-ultimate-confirmed-total.md) | accepted | 増分・確定総応答のRC柱終局検定に軸耐力の照査を含める |
| [0232](0232-rc-wall-ds-shear-adopted-step.md) | partially superseded by ADR-0241（非崩壊階の設計用Dsの採用条件） | RC耐力壁のせん断終局を照査してからDs算定時の応力を選定する |
| [0233](0233-rc-wall-safety-route-shear.md) | accepted | RC耐力壁の短期安全性には計算ルートに従う割増し方式を維持する |
| [0234](0234-continuous-rc-wall-allowable-shear.md) | accepted | スパン方向に連続するRC耐震壁の許容せん断力を一体算定する |
| [0235](0235-rc-joint-ds-shear.md) | partially superseded by ADR-0236（梁降伏時点） | RC柱梁接合部のDs算定時の保証設計にRC規準の許容せん断力を用いる |
| [0236](0236-rc-beam-end-yield-evidence.md) | accepted | RC梁の引張降伏先行はヒンジ表示と梁端断面応答を併せて確認する |
| [0237](0237-rc-column-qd1-girder-pairing.md) | accepted | RC柱の短期せん断では同一加力の梁端曲げを組み合わせ、柱頭は片側一本も対象とする |
| [0238](0238-rc-bond-common-splitting-plane.md) | accepted | 一段配筋の通し筋とカットオフ筋の併用照査は共通の付着割裂面に限る |
| [0239](0239-required-steel-joist-bolts.md) | accepted | 鋼小梁の支持端の高力ボルトを必須入力とする（準備計算時と小梁算定APIの実行前に確認） |
| [0240](0240-rc-noncollapsed-story-reference-ds.md) | superseded by ADR-0241 | RC造の非崩壊階では最初の崩壊時点の応力から参考Dsを算定する |
| [0241](0241-rc-noncollapsed-story-design-ds.md) | accepted | RC造の非崩壊階では最初の崩壊時点の応力から求めたDsを設計に用いる |
| [0242](0242-exclude-elastic-wall-girders-from-ds.md) | accepted | 壁と一体のRC剛梁をDsの自動部材種別と柱梁群の集計から除く |
| [0243](0243-rc-brittle-member-shear-qu.md) | accepted | 事前指定したRC梁・柱のせん断破壊時に対象階のQuを求める |
| [0244](0244-pushover-qu-evaluation.md) | accepted | 増分解析でQuを評価する時点を終了目標と抵抗限界の先後で決める |
| [0245](0245-standard-seismic-wall-reference.md) | accepted | RC耐力壁の初期耐力を求める水平参照荷重に標準EX・EYを使う |
| [0246](0246-rc-ultimate-demand-rotation.md) | accepted | RC終局検定の直接入力で部材変形角を必要とする条件 |
| [0247](0247-rc-bond-design-adoption.md) | accepted | RC梁・柱の付着照査と部材種別・Quの設計採用 |
| [0248](0248-rc-beam-through-bond-layers.md) | accepted | 曲げ降伏するRC梁の通し筋は各段の最不利な割裂面を設計者が確認する |
| [0249](0249-rc-beam-bond-with-slab.md) | accepted | スラブ付き一段配筋RC梁の大地震時付着は梁本体で照査する |
| [0250](0250-rc-bond-development-length-comparison.md) | accepted | カットオフ筋の必要延長は内部値の直接比較を維持する |
| [0251](0251-rc-beam-bond-design-sections.md) | accepted | 非降伏RC梁の付着照査で荷重別応力度を自動取得する位置を両端と材中央に限る |
| [0252](0252-rc-beam-signed-bond-stress.md) | accepted | 非降伏RC梁の付着照査で同じ主筋の荷重別応力度を符号付きで加算する |
| [0253](0253-continuous-rc-wall-openings.md) | accepted | 開口を含む連続RC耐震壁の許容せん断力を一体算定する範囲 |
| [0254](0254-rc-beam-second-layer-cutoff.md) | accepted | 曲げ降伏する二段配筋RC梁の打切り筋を鉄筋ごとに照査する |
| [0255](0255-headless-application.md) | partially superseded by ADR-0256 and ADR-0260 | GUI から独立して解析・検定・保存結果を扱う公開 API |
| [0256](0256-gui-session.md) | partially superseded by ADR-0260 | 画面状態を GUI クレートで所有する |
| [0257](0257-crate-dependencies.md) | accepted | クレートごとに直接依存を制限する |
| [0258](0258-static-case-design.md) | accepted | ケース別の解析応答から検定用の応力を組み立てる |
| [0259](0259-combination-checks.md) | partially superseded by ADR-0261 | 全組合せの断面検定結果から支配組合せを求める |
| [0260](0260-single-project-model.md) | accepted | 設計案比較を廃止し、プロジェクトごとに一つの編集モデルを扱う |
| [0261](0261-design-execution.md) | accepted | 荷重組合せIDで保存応答と架構検定を対応付ける |
| [0262](0262-section-selection-and-reuse.md) | accepted | 検定項目ごとに切断側を採用し、組合せの編集とケースの再解析を分ける |
| [0263](0263-verified-loads.md) | accepted | 検定用の荷重状態を一度判定し、静的解析入力を組合せ間で共有する |

## 規約

- [構造計算上の安全性判断](../../AGENTS.md#構造計算上の安全性判断)で記録が必須の判断は、以下の 3 条件によらず ADR に残す。
- その他は「後から覆すコストが高い」「背景を知らないと意外に見える」「実際のトレードオフがあった」の 3 条件をすべて満たす**現在有効な判断**だけを ADR にする。単なる実装手順・容易に変えられる選択・未実装の計画・自明な判断は書かない。
- 番号は本ディレクトリ内の新規連番。欠番は許容し、削除した番号を再利用しない。本文で D 番号（文書ローカルな識別子）を引用するときは「文書パス＋定義節＋番号」で書く。
- 判断を覆すときは、新しい ADR を作成し、旧 ADR の Status を `superseded by ADR-XXXX` に更新する。
- 判断を理解するために必要な経緯はADRに記録する。改訂前の一次資料を引く場合は、コミットを固定して参照する。
- 追加・更新したら、この一覧にも 1 行追記する。
