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

## 電流上限±8 A、ソフトウェア変化率制限なしの選択肢

単位はA。電圧8 Vの指定には使用できない。既存コマンドの設定は変更しない。
室内直進に限り --direct-8a を明示すると振幅を各輪±8 Aに制限し、
1 mA単位に丸める。前回値による変化率制限は適用しない。直前の確定指令は
引き続きESOに使用。summary.json は cap_A=8.0、slew=null、direct_8a=true。
車輪浮上試験、制御ゲイン、目標軌道、ドライバ設定は変更しない。

無出力の公称モデルは python3 indoor_line.py --direct-8a で実行する。
静止中の実センサ確認は python3 indoor_line.py --shadow --direct-8a --trial 2 で実行する。
実機出力にはさらに --arm と専用の入力確認が必要。電流単位と実機の許容条件を
確認するまで出力しない。従来のLINE30では新条件を開始できない。

制限前のいずれかの指令が選択上限以上の状態が0.25秒を超えると中断。
受信した実測電流は従来どおり絶対値8 A以上で即時中断する。指令上限と
同値なので、上限付近で停止する可能性がある。静止のままの模擬試験では
1.84秒で縦偏差停止し、直前の最大指令が4.422 Aに達する。
0.8〜4 Aの同定範囲外の応答・実機の滑りや停止距離は未検証。

## 1 m 直進の選択と記録の評価

--one-meter を明示した場合に限り距離を1 mに変更する。
目標最高速度0.10 m/s、T=18.750 s、保持5 s、合計23.750 s。
並進速度監視0.18 m/sを維持。確認入力はLINE100、--direct-8a併用時は
LINE100-8A。既存の30 cm試験の起動方法は変更なし。
上記の共通環境・IMU起動と実機の安全確認を行い、以下を個別に実施する。

```bash
python3 indoor_line.py --one-meter --direct-8a --trial 3
python3 indoor_line.py --one-meter --direct-8a --shadow --trial 3
```

静止中のshadowでは移動目標に対し仮想電流が飽和し得る。
COMPLETEと送信ゼロ、センサの静止を確認後、実機走行は別起動する。

```bash
python3 indoor_line.py --one-meter --direct-8a --arm --trial 3
```

python3 indoor_line_report.py 試行ディレクトリ で indoor_metrics を確認する。
走行[0,T]を5 ms刻みで線形補間し、有限直線への最短距離と
エンコーダ由来のv、omegaのRMSEを計算。到達は終点距離50 mm以下、
絶対速度0.02 m/s以下、絶対角速度0.05 rad/s以下が連続1秒成立した
最初の区間の開始時刻。20 ms超の欠測は補間せずNA。中止はABORTED。
終点距離平均は(T+4,T+5]の200点。未送信の終了周期の観測は
summary.json の terminal_observation に保存する。旧版では最終点が欠けるため
final_mean_mm は null、observed_tail_mean_mm は取得範囲だけの参考値。
室内の推定位置に基づく指標であり、床上の実測距離とも照合する。
