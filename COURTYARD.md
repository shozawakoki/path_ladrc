# 実験専用のGNSS位置補正

研究室用の座標除外設定を保持する。実験版は機体PCにインストール済みの GPSData と ExtendedKalmanFilter を継承し、座標範囲での除外を全域で無効化する。参照版 orange2026B 66ca482。タイマーは従来の100 ms。GNSS変換とEKFを同一プロセスに置き、変換に使用した測位文と同一の位置をEKFに渡す。/odom/UM982 は引き続き配信する。EKF側はこのトピックの重複購読を外すので、ros2 node info /sensor_fusion での確認時に注意する。

静止試験のドメイン92、既存ドライバ、UTC版GNSS、wheel_odom.py を各1つだけ使用。実機駆動の変更・停止機能なし。既存の axle-sensors と compare_ekf.py を終了。機体を静止し、ソースディレクトリから以下を起動。

```bash
bash outdoor.sh courtyard-sensors
```

別端末で同じディレクトリから以下を実行。ドメイン92とlocalhostは outdoor.sh 内で設定される。

```bash
bash outdoor.sh probe
bash outdoor.sh static --wheels --seconds 30 --trial 4
```

/path_ladrc/ekf_stats に2秒ごとに起動以来の累積値を配信。gps_update は初期化後の KalfGPSXY 完了回数、prediction_only は KalfXY 完了回数。fix_received は受理数で補正回数と一致するとは限らない。10 Hzタイマーまでに複数到着すると最新だけを使用。RTK FIX=4、正常な入力形式、前進するUTC、変換ノード受信後0.30秒以内の新規観測を使用。時刻の古さは受信後の経過で、絶対時刻の同期や遅延は未検証。日本国内のN/E用。非FIX等は変換前に除外されるため /odom/UM982 にも出ない。上流の /gps_raw は変更しない。欠測時は従来の非GNSS側の重み・速度倍率・復帰処理が働く。FIXでも位置飛びや方位品質は保証されない。地図原点、倍率1.675、アンテナ変位の妥当性は別途確認する。

従来版に戻す場合はこのlaunchをCtrl+Cで終了してから bash outdoor.sh axle-sensors を起動。IMU・EKFが初期化される。試験間の位置合わせには使わない。
