# 手動経路を使わない自動追従試験

走行前に固定した実験座標で車軸中点を評価する。原点と前方、車軸中点への補正、測位方式は全反復で統一し、走行後に位置合わせしない。基準は +X の有限線分、原点から +X に出る正方形の4辺、中心 (0,5) 半径5 m の円。制御には従来の5次時間軌道を使う。Epath は幾何学的距離のRMSEで、直線内での進行遅れは検出しない。Ev、Eomega、到達時間、終点誤差と併記する。

## オフラインのみ

```bash
cd ~/path_dry_ws/src/path_ladrc
python3 simulate.py ~/ladrc_trials --short
python3 simulate.py ~/ladrc_trials --stride 20
```

最初は synthetic_short/straight/flat 配下に1 m、0.2 m/s、目標9.375秒、保持5秒、模擬制限0.5 A、2 A/sの結果を保存。次は synthetic 配下に3軌道を保存。いずれも姿勢は理想モデルから10 Hzで取得し、車輪予測と制御は200 Hz。実機のEKF、摩擦、通信遅延を検証する試験ではない。電流制限はシミュレーション専用。実機autoは未接続。モータ起動不要。

MATLABでmatlabフォルダに移動し、試行のmeta.jsonがあるディレクトリを選ぶ。

```matlab
test_metrics
d = uigetdir;
r = evaluate_trial(d,"ideal-ekf",true)
```

trueは合成データの明示許可。実機の自動走行ログ用には第3引数を省略する。比較可能なGNSS車軸中点座標があれば "ideal-gps" で別集計する。手動ログ由来の従来の .mat も引き続き利用可能。静止診断CSVは対象外。
