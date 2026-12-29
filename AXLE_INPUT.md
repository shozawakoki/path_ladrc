# 専用車輪オドメトリを使う静止試験

試験中も既存ドライバはサーボON。診断から駆動指令は送らず、駆動停止も行わない。手動操縦や走行は行わない。従来のドライバとUTC版GNSS受信、wheel_odom.py が各1つずつ稼働中の構成で、機体を静止させる。センサー用の wheel-sensors だけを Ctrl+C で終了し、終了を確認してから以下を起動する。同時起動しない。IMU、初期方位、融合処理が再初期化される。

```bash
cd ~/path_dry_ws/src/path_ladrc
bash outdoor.sh axle-sensors
```

別端末で確認する。

```bash
source /opt/ros/humble/setup.bash
cd ~/path_dry_ws/src/path_ladrc
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1
ros2 param get /wheel_spimu_odom odom_topic
ros2 param get /wheel_spimu_odom scale_factor
bash outdoor.sh probe
python3 online_shadow.py --axle --trial 2
```

odom_topic は /path_ladrc/wheel_odom、scale_factor は 1.0。既存の /odom は比較用に残す。--axle は車輪融合ノードの購読先と専用配信元を確認し、/odom/wheel_spimu と /odom/combine も記録・監視する。出力先は ~/ladrc_trials/online_axle/straight/flat 。axle_input_verified はグラフの確認であり、動的な精度を保証しない。従来系に戻すときは axle-sensors を終了して bash outdoor.sh wheel-sensors を使う。
