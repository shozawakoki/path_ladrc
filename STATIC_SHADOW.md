# 静止実測ログでの無出力検査

ROSやCANの起動不要。保存済みの outdoor.sh static --wheels 試行（通常・診断）を指定する。

```bash
cd ~/path_dry_ws/src/path_ladrc
python3 static_shadow.py ~/ladrc_trials/outdoor/static/manual_wheels/static_002_20261229T023316832156Z --trial 2
```

保存先は ~/ladrc_trials/offline_static/straight/flat/shadow_* 。完了した元データから受信時刻順に、各5 ms時点で届いた最新の情報だけを使用。最初の利用可能なEKF姿勢で固定変換し、測位点の補正は行わない。車輪角速度でEKFを予測し、1 m目標9.375秒と保持5秒を演算する。仮想上限0.5 A、変化率2 A/s。prevは前回の仮想制限値で、appliedと実電流は不明。静止したまま目標が進むので制限頻度は実走行の推定に使えない。別のESOで目標固定、入力0 Aを仮定した結果がhold_zero_input_R/L。実電流・閉ループ特性・実時間周期の検証ではない。車輪積分と既存odomはそれぞれ開始時からの相対座標、最新値比較で厳密な同時刻ではない。

## 別トピックの車輪オドメトリ

既に静止試験の /joint_states がドメイン92にある場合だけ、別端末で実行可能。
```bash
source /opt/ros/humble/setup.bash
cd ~/path_dry_ws/src/path_ladrc
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92 python3 wheel_odom.py
```
別端末で同じ環境変数を付けて ros2 topic hz /path_ladrc/wheel_odom を実行。Ctrl+Cで双方を終了。位置差から積分し、約20 msごとに出力。入力停止時は新規発行しない。TF、/odom、指令の配信なし。独立した初期座標で、既存EKFに接続しない。実機用電流モードと停止監視は未接続。
