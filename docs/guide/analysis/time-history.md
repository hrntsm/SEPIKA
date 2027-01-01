# 時刻歴応答解析の条件

Windows 版・Web 版の[計算実行](index.md)からは開始できません。

共通の計算機能で得た結果を確認するときは、次の条件を照合します。

1. 立体時刻歴か質点系か、線形か非線形かを確認します。
2. [入力波形](../files/formats/04_波形ライブラリ.md)の加速度列・時間間隔、加振方向と倍率を確認します。同名の波形でも内容が異なる場合があります。
3. [計算条件](../../theory/analysis/time-history/index.md)と[詳細記録](../results/10_時刻歴アニメーションの表示.md)の有無を確認します。保存時に詳細を省いた結果から、各時刻の全節点変位は復元できません。

<div class="impl-ref">

**実装参照**　`crates/sepika-app/src/app/actions/time_history.rs`、`crates/sepika-app/src/app/actions/lumped_mass.rs`。

</div>
