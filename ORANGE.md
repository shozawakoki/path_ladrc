# Orange2026B 受信確認と無出力試験

既存のモータドライバ、CAN、EKF、GNSS変換、IMUのソースは変更しない。path_ladrc の auto は無効。orange_probe は購読専用で、センサーも起動しない。専用launchはオプションでセンサーノードを起動する。モータドライバは含まない。既存の駆動系を停止する機能もない。

## 1. 更新と模擬試験

```bash
cd ~/ladrc_ws/src/path_ladrc
git status --short
git pull --ff-only
bash build_humble.sh
source ~/ladrc_ws/install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 python3 ros_smoke.py --orange
```

未使用のドメインで実施する。ここでは一意なトピック名で上流データを合成する。試験中に実機のGNSS、IMU、EKFは起動しない。センサードライバの実装自体は検証対象外。

## 2. 最初に現状を確認する

普段のロボット用ワークスペースを読み込んだ端末で、既に安全に運用しているROSグラフと同じドメインを使う。確認のためにモータを起動する必要はない。

```bash
source ~/ladrc_ws/install/local_setup.bash
ros2 run path_ladrc orange_probe --seconds 15
ros2 param get /wheel_spimu_odom scale_factor
ros2 param get /gps_data_acquisition Position_magnification
ros2 topic info -v /odom/combine
ros2 topic info -v /joint_states
```

配信元の数と名前、受信周波数、最大受信間隔、時計異常、joint名、effortの有無、GGAの品質番号別件数を確認する。位置・生文字列・NTRIPの接続情報は表示しない。欠落や重複時の終了コード2は診断結果。TFは変換の受信回数と /tf 全体の配信元を表示する。全体の配信元数だけでは、その変換の競合は断定できない。effortの数値が存在しても単位は判定できない。メッセージが流れていても上流の静止値再送や時刻の付け直しはあり得る。

## 3. 接続の照合結果

|系統|入力と出力|注意点|
|---|---|---|
|ZLAC|joint_state_broadcaster → /joint_states、diff_drive_controller → /odom|現機のbringup 392bc2b は200 Hz更新、odomは50 Hz設定。モータとオドメトリの同じlaunchを2回起動しない|
|SPRESENSE|/imu/spresense → /imu/spresense/madgwick → /imu/spresense/inityaw|起動時に静止しバイアス推定と初期方位の確定を待つ|
|wheel_spimu_odom|/odom と /imu/spresense/inityaw → /odom/wheel_spimu|IMUを受信するまで出力なし。位置積分に scale_factor が掛かる|
|GNSS|外部受信プログラム → /gps_raw (String) → gnss_odom_publisher_ttyUSB → /odom/UM982|外部プログラムの発行有無と書式は現機確認。変換ノードはStringを購読する。シリアルを二重に開かない|
|orange_gnss odom_combination|/odom/wheel_spimu と /odom/UM982 → /odom/combine|初回GNSS位置・角度で車輪軌跡を変換。車輪データが止まってもタイマで再発行し得る|
|try_navigation ekf_myself_gps|/odom/combine と /odom/UM982 → /fusion/odom|設定周期0.1秒。発行時刻と取得時刻の差は別途確認|
|path_ladrc|/fusion/odom・/joint_states で予測、/odom/UM982 と上流各段を並行記録|EKF、GNSSとも odom 座標。原点と測位点は別途確認|

[orange_robot.launch.xml](https://github.com/KBKN-Autonomous-Robotics-Lab/orange2026B/blob/66ca482894593b198b597946cd4385af29f3b7b6/orange_bringup/launch/orange_robot.launch.xml) の現機版では motor_driver_node はコメントアウトされている。joint_state_publisher は有効で、joint_state_broadcaster との重複に注意する。GNSS変換も含む。このXMLの combination が出すのは /odom_CLAS_movingbase であり、[odom_combination](https://github.com/KBKN-Autonomous-Robotics-Lab/orange2026B/blob/66ca482894593b198b597946cd4385af29f3b7b6/orange_gnss/orange_gnss/odom_combination.py) とは別の実行物。

## 4. 足りない系統だけを起動する場合

配信元が既にある場合は追加起動しない。/odom/combine がなく、/odom/wheel_spimu と /odom/UM982 が正常に配信されている場合の例。

```bash
ros2 launch path_ladrc orange_sensors.launch.py combine:=true
```

全オプションの初期値は false。以下は必要なものだけを個別の端末で使用する例。ロボットの各パッケージと依存関係は既存環境を使う。起動済みのEKFを再起動する必要はない。

```bash
# 専用launchは並進距離の倍率を1.0に固定している
ros2 launch path_ladrc orange_sensors.launch.py imu:=true
# /gps_raw 配信開始後。従来の単独 ros2 run と同じパラメータ既定値を使用
ros2 launch path_ladrc orange_sensors.launch.py gnss:=true
# /odom/combine と /odom/UM982 の配信確認後
ros2 launch path_ladrc orange_sensors.launch.py ekf:=true
```

専用launchではMadgwick、wheel_spimu_odom、EKFのTF発行を無効にする。CAN側のodom TFとの競合を避け、記録は /fusion/odom を直接使う。独自にEKFを起動する場合も odom → base_footprint の配信主体は1つにする。専用launchで起動したプロセスはその端末でCtrl+C。モータの停止は別系統で行う。

## 5. 校正と記録

- [wheel_spimu_odom](https://github.com/shozawakoki/cxd5602pwbimu/blob/8723f116d35078f8441b2849e095f5f2d1a8a790/src/processor/wheel_spimu_odom.cpp) の当該コミットの既定値は1.0。提示された現機の未コミット変更では0.45、Madgwick の publish_tf は false。path_ladrc の専用launchでは scale_factor=1.0 を明示する。出力twistは元の速度を転記する。保存済みの直進データで、既知の標示間距離と /odom の速度積分、/odom/wheel_spimu の位置差を比較し、二重補正を避ける。
- [GNSS変換](https://github.com/KBKN-Autonomous-Robotics-Lab/orange2026B/blob/66ca482894593b198b597946cd4385af29f3b7b6/orange_gnss/orange_gnss/gnss_odom_publisher_ttyUSB.py) はGGAの数値を100で割り、位置倍率は既定1.675。入力が通常の度分形式なら100で割るだけでは十進度にならない。入力形式、既存の開始点設定、距離尺度、方位基準を標示で検証する。現行コードでは変換呼出しに角度0を渡している。アンテナ変位の明示的な補正は確認できない。child_frame_idだけで中点補正済みとは判定しない。
- [EKF](https://github.com/KBKN-Autonomous-Robotics-Lab/orange2026B/blob/66ca482894593b198b597946cd4385af29f3b7b6/try_navigation/try_navigation/ekf_myself_gps.py) は位置差のノルムで速度を計算し、GNSS使用時には1.05倍している。後退符号、初期方位、静止時の方位更新を確認する。EKFに混在する測位点が異なる場合、出力に一律のオフセットを引くだけでは補正できない。
- 既存参考hardwareでは両輪とも前進正に換算済みで、effortをAとして扱うコードがある。現機で同じ版・単位・チャネル・鮮度であると確認した場合だけ current に /joint_states、current_signs に [1,1] を設定。未確認なら null のままとし、実測電流はNaNとする。
- 基準の位置、補正、左右対応を決めたら設定をホームにコピーする。site、trial、repos、origin、ekf_offset、gps_offset、mapping_checked を設定する。mode は手動記録なら manual、出力なしなら shadow。shadow は vmax、wmax と短距離用のsideも設定。permit は false のまま。

```bash
cp -n ~/ladrc_ws/src/path_ladrc/config/orange2026b.yaml ~/orange_trial.yaml
# 確認値の記入後
ros2 launch path_ladrc trial.launch.py config:="$HOME/orange_trial.yaml"
# manual終了時に別端末で実行
ros2 service call /path_ladrc/finish std_srvs/srv/Trigger '{}'
```

追加ログは imu.csv、odom.csv、wheel_imu.csv、combine.csv、gga.csv。GGAは受信時刻、パース成否、fix、衛星数、HDOPのみ。samples.csv は直近のGGAと経過時間を記録し、GNSSの個々の観測との厳密な同期は保証しない。fix=0 は無効、-1 は解析失敗。受信品質による採否は別途決める。配信途絶・重複を監視し、異常時には記録・演算を終了する。実機の駆動停止機能ではない。座標を含むCSVと現機設定は公開Gitに追加しない。

## 6. GNSSを起動しない屋内試験

```bash
cd ~/ladrc_ws/src/path_ladrc
git pull --ff-only
bash build_humble.sh
source ~/ladrc_ws/install/local_setup.bash
ros2 run path_ladrc orange_probe --indoor --seconds 15
ros2 topic info -v /joint_states
ros2 param get /wheel_spimu_odom scale_factor
```

既に安全に動作しているROSグラフを対象にする。確認のために駆動開始する必要はない。屋内診断は /joint_states、/odom、SPRESENSEの3段、/odom/wheel_spimu の6トピックを検査する。/gps_raw、/odom/UM982、/odom/combine、/fusion/odom は未評価。診断専用の切替で、manual、shadow や実機出力の条件は変えない。通常モードは引き続き10トピックを検査する。終了時の鮮度に加えて、試験中に受信間隔が暫定閾値を超えた場合も gap_over_limit になる。

ZLAC側の joint_state_broadcaster のみが /joint_states を配信する構成を確認する。joint_state_publisher が同時に見える場合は、次回の停止状態で起動構成を整理する。orange_robot.launch.xml 全体をCAN系と同時起動せず、必要なIMU部分だけを上記のセンサー用launchで起動する。robot_state_publisher は joint_state_publisher とは別のノード。

### 受信プログラムの現機版照合

普段 examples/log_position.py を実行するディレクトリで次を実行する。受信機を開かず、ソースを実行せず、ファイル本文・接続先・認証情報・座標を出力しない。

```bash
python3 ~/ladrc_ws/src/path_ladrc/inspect_um982.py .
```

[上流の記録例](https://github.com/t-nakabayashi/UM982-RTK-GPS-Library/blob/e52398145123d87764303d63f09864e314ff6b46/examples/log_position.py) と [受信クライアント](https://github.com/t-nakabayashi/UM982-RTK-GPS-Library/blob/e52398145123d87764303d63f09864e314ff6b46/um982/client.py) では /gps_raw の発行は確認できない。[別ブランチのROSノード](https://github.com/t-nakabayashi/UM982-RTK-GPS-Library/blob/bd6294e6d19895108b3e844353d79e3dc3a72d5f/um982_ros/um982_ros/um982_node.py) も型と出力が異なる。Orangeの変換ノードは HDT: ... GGA: ... 形式の std_msgs/msg/String を期待する。現機独自の変更、別ノード、リマップを確認する。静的検査だけでは実際の配信を確定できない。屋外で通常の受信系が動作しているときは ros2 topic info -v /gps_raw で照合する。異なる2プログラムで同じシリアルポートを開かない。

<a id="indoor-measurement"></a>
## 7. 静止記録と距離倍率の検証

ソース直下の独立したスクリプトを使用する。既に受信を確認したグラフで実行し、センサーの起動や制御モード変更は行わない。モータ指令、停止指令、パラメータ変更は送らない。GNSSとEKFは使用しない。

### 静止試験

IMUの初期化が完了した状態で、全区間静止させる。

```bash
cd ~/ladrc_ws/src/path_ladrc
git pull --ff-only
python3 indoor_check.py static --seconds 30 --trial 1
```

開始時に4トピックの配信元と鮮度を確認する。RECORDING 表示から計測。Ctrl+Cは記録中止。保存先は ~/ladrc_trials/indoor/stationary/diagnostic/static_番号_UTC/ 。新たにビルドする必要はない。summary.json を表示・保存する。時刻逆行・配信重複・長い停止・不正な値では終了する。status.json が complete=true の試行のみ再解析できる。

|ファイル|確認項目|
|---|---|
|joint.csv|/joint_states の左右角速度と角位置、v、omega、effortの未換算値。右左は名前で識別|
|odom.csv|/odom の位置、姿勢、twist|
|imu.csv|/imu/spresense/inityaw の姿勢角とZ軸角速度|
|wheel_imu.csv|/odom/wheel_spimu の位置、姿勢、twist|

各行はメッセージ時刻 stamp_ns、受信ROS時刻 recv_ns、受信単調時計 mono_ns、受信ROS時刻とstampの差 latency [s] を含む。IMUは初期方位補正後の系列。SDは標本標準偏差、abs_p99 は絶対値の99パーセンタイル。yaw_relative_rad は最初の値からの変化量を折返し補正した系列。v [m/s] と omega [rad/s] の abs_max が 0.02 と 0.05 を超えると警告。これらは既存の到達条件に由来する仮閾値。effort の単位は未確認。欠落時は NaN とし有効数を出す。

### 既知距離の直進試験

静止試験を確認後、別途管理する手動試験でのみ使う。開始前後に各2秒以上静止する時間を確保する。車軸中点の始終点間の距離を地上標示などで独立に測定する。経路を往復した試行には使わない。スクリプト終了時も手動操縦系は別途停止が必要。

```bash
python3 indoor_check.py straight --seconds 45 --trial 1
# 表示された試行フォルダを指定。下記の2.000は独立に実測した場合の例
python3 indoor_check.py report "$TRIAL_DIR" --distance 2.000
```

保存先は ~/ladrc_trials/indoor/straight/diagnostic/straight_番号_UTC/ 。距離指定時は calibration.json に出力。同じ試行で再実行するとこの解析ファイルのみを更新する。

4系列の時刻が重なる範囲で評価する。各系列の最初と最後の実測点を使うため、端点での静止が必要。車輪半径0.064 m、輪距0.354 mで車輪角位置差からの距離、車輪速度の台形積分、/odom の速度積分・位置変位、/odom/wheel_spimu の位置変位を比較する。位置変位は始終点のユークリッド距離。wheel_spimu_odom が /odom の現在速度で直前区間を積分する実装に合わせて右端値積分 D を別途計算する。

- observed_scale = /odom/wheel_spimu の位置変位 ÷ D。既存処理でどれだけ縮尺が掛かったかを確認する。
- candidate_scale = 独立実測距離 ÷ D。値を自動適用しない。複数回で再現性を確認する。
- 先頭または末尾1秒の非静止、後退、初期方位から0.1 rad超の変化、各距離0.1 m未満、時刻間隔の異常では倍率を表示しない。暫定の間隔上限は joint と imu が30 ms、両オドメトリが80 ms。小さい欠測や上流の再送は残り得る。測定値は外部基準の精度や滑りの影響を受ける。

<a id="indoor-turn"></a>
## 8. 左右90°のその場旋回

v0.4.0 から専用launchで wheel_spimu_odom の scale_factor は1.0固定。引数 wheel_scale を省略でき、旧設定0.45の指定は拒否する。他のlaunchや既に実行中のノードの値は変わらない。既存のEKFやGNSSの倍率、車輪半径、輪距、LADRCゲインに変更はない。直進距離は従来通り独立実測値を使用する。旋回試験では並進の倍率を検証できない。

機体静止中に旧センサー専用launchを終了する。起動済みの同じノードを重複させない。既存のロボット用ROS環境で更新する。

```bash
cd ~/ladrc_ws/src/path_ladrc
git pull --ff-only
bash build_humble.sh
source ~/ladrc_ws/install/local_setup.bash
ros2 launch path_ladrc orange_sensors.launch.py imu:=true
```

別端末で初期化と受信を確認し、倍率が1.0であることを確認する。記録プログラムは倍率を書き換えない。

```bash
cd ~/ladrc_ws/src/path_ladrc
source ~/ladrc_ws/install/local_setup.bash
ros2 param get /wheel_spimu_odom scale_factor
ros2 run path_ladrc orange_probe --indoor --seconds 15
```

始点方向と左右90°の標示を用意し、各方向を別試行とする。既存の手動操作で低速旋回し、1回の記録に往復を含めない。RECORDING 表示後と終了前は各2秒以上静止する。自動走行、制動、停止指令は送らない。

```bash
python3 indoor_check.py turn --direction left --seconds 30 --trial 1
# 次の試行の開始姿勢を整えてから実行
python3 indoor_check.py turn --direction right --seconds 30 --trial 1
```

~/ladrc_trials/indoor/turn_left/diagnostic/ または turn_right/diagnostic/ の各試行にCSVと summary.json を出力する。左右は上から見て左旋回が正、右旋回が負。turn.angle_deg は符号付き角度。車輪角位置差から r(ΔφR−ΔφL)/ℓ を求め、車輪の角速度換算、odom姿勢・角速度、補正後IMU姿勢・ジャイロZ、統合姿勢と比較する。姿勢は隣接サンプルの角度差を折り返して累積する。統合姿勢とIMU姿勢は独立の基準ではない。turn.encoder_minus_imu_deg は車輪角位置による推定値からIMUの推定値を引いた値。理想的なその場90°旋回なら左右輪の符号は反対で、移動量の絶対値は約0.278 m。位置変位はオドメトリによる推定に限られる。

実際に外部基準で旋回角を測れた場合のみ、記録フォルダと符号付き角度を指定する。右旋回の例は実測値が−89.5°のとき。

```bash
python3 indoor_check.py report "$TRIAL_DIR" --angle-deg -89.5
```

calibration.json の error_deg は推定値から実測値を引いた値。角度を指定しない場合は誤差を算出しない。警告時は計測と方向を確認する。診断用の仮基準は中心速度絶対値0.05 m/s超、逆方向角速度0.05 rad/s超、車輪角位置またはIMU角度の目標差15°超。警告がなくても測定精度や走行安全を保証しない。自動的な輪距調整は行わない。
