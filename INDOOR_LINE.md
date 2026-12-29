# 屋内直進の接地試験

実機の直進専用。既存の path_ladrc.core の前方注視点型2次MIMO-LADRCを使用。
直進0.30 m、目標速度上限0.10 m/s、5次多項式5.625 s、保持5 s。
設計ゲインは従来通り。初回試験用に0.5 A、2 A/sを継承。
既存の同定範囲0.8〜4 Aの外なので、始動できる保証はない。
自動増加・再始動はしない。室内の動作確認専用で、屋外EKFの評価とは区別する。

CANから左右位置増分の平均を距離に換算し、IMUの初期方位との差を使って
車軸中点を積分。初期位置・姿勢は毎回ゼロ、倍率1。直近値保持、位置約50 Hz、
速度・電流約200 Hz、IMU約480 Hz。200 Hz目標の単調時計実周期で
ESOをRK4更新し、直前区間の制限・整数化後の指令を使用。実測電流は別列。
静止シャドーとログ再生は仮想指令を使用。制御周期中のログはメモリ保持。
電流は専用SocketCAN一系統。ROSはIMU購読のみ。既存速度制御、
wheel_current_trial.py、他のCAN送信者と同時起動しない。
既存のモータ起動launch、/cmd_vel、GNSS、EKF、wheel_odom.pyは不要。

## 手順

ソース直下で python3 indoor_line.py を実行すると公称モデルの閉ループ試験。
python3 indoor_line.py --replay <indoor_check.pyの直進ディレクトリ> は
jointとimuの先頭共通時刻から10.625秒を再生。目標と過去の走行開始は同期しない。
移動を含まない場合もある。閉ループ性能評価には使わない。

端末1と2で共通に実行する。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92
cd ~/path_dry_ws/src/path_ladrc
```

端末1で静止したまま起動。付随するwheel_spimu_odomは未使用。

```bash
ros2 launch "$PWD/launch/orange_sensors.launch.py" imu:=true
```

端末2で、IMU初期化後、既存のTPDOが流れる状態で静止確認。
ドライバ設定は変更しない。TPDOがない場合は中止する。

```bash
python3 indoor_line.py --shadow --trial 1
```

shadowはCAN受信のみ。complete、tx_frames=0、実周期、位置・方位の静止を確認。
仮想目標が移動するため電流飽和は起こり得る。
実機走行には平坦で立入を管理した試験路と十分な停止余裕、非常停止担当者、
現機の通信途絶時の独立停止、他送信者なし、速度・電流の符号と左右対応を
確認する。過去の通信途絶試験は担当者申告。2000h=0の意味は未確定。
PC停止時にはソフトウェアの停止処理を実行できない。
以前の0.2 A試験だけでは物理的な回転方向を確定していない。

```bash
python3 indoor_line.py --arm --trial 1
```

LINE30 入力で読出し照合・駆動有効化・自動直進に移る。非常停止が作動中なら
開始を拒否する。非常時は物理非常停止、通常中断はCtrl+C。停止後は
再始動なし。終了・中断時は回転試験と同じゼロ電流送信と6040h=6、
状態語と速度の読戻し。ゼロ電流での制動や停止保持を保証しない。
停車と進路を実際に確認する。異常時は再実行せずログを確認。
周期20 ms超、IMU経過30 ms超、既存の車輪監視条件、X0作動、
状態語異常、追従偏差（縦6 cm、横4 cm、方位0.15 rad）、
継続飽和0.25秒超などで中断する。X0と状態語は交互に約40 msごとに
読出すので瞬時の変化をすべて検出できる保証はない。

~/ladrc_trials/indoor_line/モード/試行番号_UTC/ に samples.csv、
summary.json、実機入力時には frames.csv、imu.csv、tx.csv。
COMPLETEは処理終了。距離の独立計測は地上標示で行い、滑りと車輪推定を区別する。
CAN送信成功はOSの受付まで。実機の走行・停止距離、ROSタイミングは未検証。
