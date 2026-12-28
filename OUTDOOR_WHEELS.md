# 屋外の手動操縦と車輪データの記録

既存の手動操縦で走る診断用。通常のモータ起動時にサーボONとなるので人力で押さない。モータを起動せずGNSSとIMUだけで手押しする場合は [HANDPUSH.md](HANDPUSH.md) を参照。両構成は併用しない。ドライバや手動操縦の起動は自動化していない。記録を終了しても駆動は停止しない。

## 準備

全端末を機体PC上で使用する。ドメイン92をこの試験専用とし、同じ機体に接続する他のドライバや自動指令を停止しておく。別ドメインでもCANは共有される。従来のドライバと手動操縦は、dry環境を読み込んでいない各専用端末で以下を設定する。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1
ros2 pkg prefix zlac8015d_hardware
ros2 pkg prefix zlac_can_bringup
```

両方が ~/ros2_ws/install 配下であることを確認。path_dry_ws 等なら起動しない。駆動を伴う従来の運用手順で、ドライバは ros2 launch zlac_can_bringup zlac_can_bringup.launch.py を一度だけ起動。操縦は従来の手動入力だけに限定し、停止方法も従来の手順を使う。orange_robot.launch.xml は併用しない。

## 記録

1. [受信機の手順](HANDPUSH.md) の手順1だけを使用し、現機版 UM982 受信機を起動。
2. ~/path_dry_ws/src/path_ladrc で bash outdoor.sh wheel-sensors を実行。静止してIMU初期化を待つ。車輪融合の倍率は1.0。別途 sensors やEKFを重複起動しない。
3. 別端末で次を順に確認し、各試行の結果を確認してから次に進む。時間は記録窓の例。RECORDING が出てから冒頭と末尾の10秒は静止。直線は実測した標示間を車軸中点で合わせる。

```bash
cd ~/path_dry_ws/src/path_ladrc
bash outdoor.sh probe
bash outdoor.sh static --wheels --seconds 120 --trial 1
bash outdoor.sh straight --wheels --distance 1 --seconds 45 --trial 1
bash outdoor.sh straight --wheels --distance 10 --seconds 120 --trial 2
bash outdoor.sh turn --wheels --seconds 45 --trial 1
bash outdoor.sh path --wheels --shape square --seconds 300 --trial 1
bash outdoor.sh path --wheels --shape circle --seconds 240 --trial 1
```

保存先は ~/ladrc_trials/outdoor/<形状>/manual_wheels/ 。joint.csv の posR,L はrad、qR,Lはrad/s。effort単位は未確認。odom、wheel_imu、combine、ekf、imu、gps、ggaは個別CSV。summary.json の joint.signed_center_m は符号付き左右輪変位の平均。他の位置の endpoint_displacement_m は始終点の直線距離。閉経路の周長とは異なる。静止時の散らばり、時刻、欠測、Fix率、直線の尺度、旋回の符号を確認する。閉経路の一周確認は軌跡でも行う。試行ごとのGGA原点は異なるため、正式な基準経路は別途共通原点と方位、アンテナ補正を固定して複数回記録する。
