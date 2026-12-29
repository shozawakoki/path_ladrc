# 屋外での直線と正方形

実機用の新しい入口は outdoor_route.py。以前の室内プログラムとシミュレーションの円はそのまま残す。実機での動作は未検証。室内1 m試行003は姿勢偏差で中止した。再現原因と修正効果を短距離で確認するまで10 mと正方形の通電走行は保留する。出力なしでは走行安定性を確認できない。

## 事前確認

ソース直下から実行する。既存Humble環境のインストール済みセンサーパッケージを使用。新規ビルド不要。

```bash
cd ~/path_dry_ws/src/path_ladrc
git pull --ff-only
python3 -m unittest discover -s test -q
python3 outdoor_route.py --route straight --trial 1
python3 outdoor_route.py --route square --trial 1
```

オプションなしの計算は理想モデルで200 Hz真値を制御に使用し、評価用位置を10 Hzで記録する。摩擦、EKF誤差、CAN遅延を含まない。速度上限は試験用に0.10 m/s、旋回は0.20 rad/s。直線10 mは187.5 s。正方形は一辺10 m、左90度旋回14.73 sを最後も含め4回行い808.92 s。両方とも終了後5 s制御継続。--side 0.3 または --side 1 で短縮可能。

## 屋外で使う3端末

従来のモータlaunch、ros2_control、wheel_odom.py、他のCAN送信元、別EKFを同時に使わない。can0は既存設定でTPDOが出ていること。停止時の電流ゼロは制動保証にならない。事前に非常停止担当、通信断停止、走行区域の確保と退避を確認。中庭内でも実際の開始地点で測位を再確認する。

端末1。UTC修正済みのローカル受信プログラムを使い、NTRIP設定は既存の値を環境変数に入れる。

```bash
cd ~/ros2_ws/src/UM982-RTK-GPS-Library
bash ~/path_dry_ws/src/path_ladrc/outdoor.sh receiver \
  --port /dev/sensors/GNSS_UM982 --duration 6000 --pretty \
  --ntrip-host "$NTRIP_HOST" --ntrip-port 443 --ntrip-mount "$NTRIP_MOUNT" \
  --ntrip-user "$NTRIP_USER" --ntrip-pass "$NTRIP_PASS"
```

端末2。静止してIMU初期化。実験版EKFは地理的除外なし。

```bash
cd ~/path_dry_ws/src/path_ladrc
bash outdoor.sh courtyard-sensors
```

端末3。まず静止状態でCAN送信なし。短距離の時間設定で確認。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92
cd ~/path_dry_ws/src/path_ladrc
python3 outdoor_route.py --route straight --side 0.3 --condition flat --shadow --trial 1
```

この端末がCAN受信から /path_ladrc/wheel_odom を配信する。終了すると配信も終了するため、次の独立試行では端末2を再起動し、基準方向を再確認する。shadowは静止が前提。ESO入力は0で指令は仮想値。実機の姿勢偏差判定は行わない。summary.json の tx_frames と counter_delta.tx_packets がともに0であること。

## 明示的に実機を許可する場合

既存のGNSS倍率1.675、EKFの向きと距離尺度、車軸位置への補正有無を既知の移動と照合する。--ekf-offset は車軸中点からEKF出力点への前方・左方向変位[m]。補正済みと確認できた場合だけ 0 0。GNSSアンテナ変位を重ねて引かない。初期EKF姿勢と補正後の初期車軸中点で座標変換を固定する。地上標示へ機体を合わせ、後から最適位置合わせしない。短距離から順に確認し、各試行で状態、経路、停止結果を確認。次の例は確認後の書式。変数未設定では実行しない。

```bash
python3 outdoor_route.py --route straight --side 0.3 --condition flat --trial 1 \
  --ekf-offset "${DX:?verified forward offset}" "${DY:?verified left offset}" --arm
```

--side 1、次に --side 10。正方形は --route square とし、旋回も短い辺から確認。--condition は flat, loaded, grass。--site は場所識別子。試行番号は --trial。表示された確認文字列を入力し、入力準備後30秒以内に GO で開始。1回限り。異常時は非常停止を優先。通常中断は端末3で Ctrl+C。ゼロ指令、無効化応答、静止、両軸無効を確認し、その後端末2、1を Ctrl+C。強制終了時にはソフト停止処理を保証できない。

実機は専用CAN所有者が200 Hz目標で左右一括送信。±8 A、変化率制限なし。10 Hz EKF間は車輪速度で補間予測。前周期の量子化後送信指令を直前区間のESO入力としてRK4で積分。送信成功はモータでの適用時刻を保証しない。実測電流は独立記録。進行方向偏差0.06 m、横偏差0.04 m、姿勢偏差0.15 radを超えると中断。旋回では目標姿勢との差を折り返して判定。周期20 ms超、位置飛び、入力異常、過速度、継続飽和、CAN競合検出時等も中断。プロセスロックと受信監視は他の送信者を物理的に排除しない。

## 解析

保存先は ~/ladrc_trials/outdoor_場所/経路/条件/auto_試行番号_UTC/。shadowは別接頭辞、模擬は synthetic_場所。meta.json は設定、固定変換、Git情報。status.json は保存完了状態。summary.json は最後の計算値、停止理由、実機停止確認。samples.csv の t は制御開始からの単調時刻[s]、ros_ns はPC時刻、dtと各ageは秒。sent=1のみ送信済み。終端行は観測のみ。rx.csv と tx.csv はCAN記録（停止処理中の受信は除外）。joint.csv は速度[rad/s]、ekf_map.csv は変換前、ekf.csv は車軸中点、gps.csv はUM982変換出力、gga.csv は品質と相対位置。CAN受信時刻はPC受信処理時刻。生のGPSは車軸補正が未確定のため主評価に使わない。

MATLABでリポジトリの matlab フォルダから次を実行し、試行フォルダを選択する。

```matlab
plot_outdoor_route
```

overview.png と実機autoの metrics.csv を同じフォルダに保存。理想経路と車軸中点EKFを使い、既存の evaluate_trial で評価。手動基準不要。中止はABORT。模擬・shadowを実機評価に混ぜない。開始前に中止してsamples.csvがない場合はsummary.jsonを確認。

## 10 m専用コマンドと同時計測

端末1と2は上記と同じ。端末3は field10.sh がHumble、ros2_ws、ローカルドメイン92を設定する。実験用センサーの他に従来モータlaunchや別のCAN書き込みプログラムを起動しない。開始地点と前方を地上標示に合わせる。0.3 mや1 mの設定と混同しないよう、以下は距離を10 mに固定している。

```bash
cd ~/path_dry_ws/src/path_ladrc
bash field10.sh straight --trial 1
bash field10.sh square --trial 1
```

上記は模擬。--shadow なら実センサーで静止・無送信。実機の書式は次の2通り。DXとDYは確認したEKF出力点の車体前方・左方変位[m]。室内での姿勢逸脱が未解決のため、設定と挙動を確認してから一度に一方だけ実行する。経路間の自動切替なし。

```bash
bash field10.sh straight --trial 1 --condition flat --arm --ekf-offset "${DX:?}" "${DY:?}"
```

```bash
bash field10.sh square --trial 1 --condition flat --arm --ekf-offset "${DX:?}" "${DY:?}"
```

各試行の開始時に経路名、距離、電流上限を含む表示文字列を入力する。入力待ちの後に GO の確認がある。走行中の追加計測に別の端末は不要。samples.csv は各制御周期の最新値を使用する。imu_delta_deg と encoder_delta_deg は開始時からの累積角で、計測時刻のずれを含む。imu_minus_encoder_deg はその差。fix_type と satellites はGGAの測位品質と衛星数。GNSSの実効距離倍率・アンテナ位置の自動校正は行わない。

停止後に checks.json と segments.csv を自動作成する。後者は計算行がある区間だけ出力する。line1～4、turn1～4、hold の単位で偏差・周期・入力経過時間・電流の最大絶対値を確認できる。checks.json は符号付きピークとその時刻、更新頻度、最大間隔、RTK FIX率、停止状態を収録。中断時は保存済み行の範囲のみで、異常判定時の値は summary.json も確認する。模擬やshadowの仮想指令を送信済み電流に含めない。走行評価のRMSEは既存のMATLABを使用する。
再集計には python3 field_checks.py 試行フォルダ を使う。試行フォルダのパスは開始時と集計後に表示する。
