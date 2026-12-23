# 電流インターフェースの模擬試験（ROS 2 Humble）

## 現機との対応

|対象|現機の基点|今回の差分|
|---|---|---|
|[hardware](https://github.com/shozawakoki/zlac8015d_hardware/tree/experiment/path-ladrc-current-dry-run)|experiment/wheel-independent-command-eso @ e18b84d|別ライブラリに PathDryController と PathDrySystem を追加。既存の実機プラグインは変更なし|
|[bringup](https://github.com/shozawakoki/zlac8015d_can_bringup/tree/experiment/path-ladrc-current-dry-run)|experiment/wheel-independent-continuous-adrc-pid @ 392bc2b|専用launch、URDF、YAML。ROSパッケージ名は zlac_can_bringup|
|path_ladrc|main @ 1709cda|Python照合、記録、テスト、ビルド補助、現機情報の更新|
|orange2026B / cxd5602pwbimu|66ca482 / 8723f11 と提示されたローカル差分|変更なし。実センサーは本試験の外。接続情報は [ORANGE.md](ORANGE.md)|

現機の実装では [Zlac8015dSystemHardware](https://github.com/shozawakoki/zlac8015d_hardware/blob/e18b84dbbea71ed329c239723fe425bcea44fe1c/src/zlac8015d_system.cpp) が Linux SocketCAN を直接使用する。独立した zlac8015d_can は今回不要。6071h の実装は左、右の順に −1000、+1000 を乗じて丸める。6077h は左、右に −0.1、+0.1 を乗じ effort に格納する。これは現機ソース上の換算で、現物の単位や符号を保証しない。

既存の diff_drive_controller は速度指令と /odom の双方を担う。模擬系では起動せず、車輪名から右、左の順に入力をそろえる。コントローラが左右の current_command_a と dry_sequence を占有し、模擬システムだけが受理する。/cmd_vel、velocity 指令、実機プラグイン、CAN、TFは使わない。計測側は /path_dry/dynamic_joint_states を読み、位置差から /path_dry/odom を生成する。制御側は内部で車輪位置を積分する。実機のEKF更新10 Hzと車輪予測200 Hzは別のPython試験で確認する。

## 初回準備

Ubuntu 22.04、Humble、ros2_control、ros2_controllers、control_msgs、colcon、Python 3、PyYAML、g++、git が必要。新規端末で実機側のワークスペースを読み込まず、未使用の ~/path_dry_ws を使う。既存のワークスペースで切り替えない。

```bash
mkdir -p ~/path_dry_ws/src
git clone --single-branch -b experiment/path-ladrc-current-dry-run \
  https://github.com/shozawakoki/path_ladrc.git ~/path_dry_ws/src/path_ladrc &&
bash ~/path_dry_ws/src/path_ladrc/prepare_current_dry.sh
```

補助スクリプトは兄弟ディレクトリにhardwareとbringupをクローンし、コミットを確認する。単体試験、定周期と変動周期での照合、合成データの再生、colcon build、パッケージパス確認まで行う。モータやシミュレータは起動しない。依存不足の場合は下記で不足パッケージを確認してから再実行する。

```bash
source /opt/ros/humble/setup.bash
cd ~/path_dry_ws
rosdep check --from-paths src --ignore-src
bash src/path_ladrc/prepare_current_dry.sh
```

## ROS模擬試験

実機用のプロセスや別の模擬系が動作していないローカル専用ドメイン91を使う。既存の zlac_can_bringup.launch.py は実機用。この試験では起動しない。2端末の両方で以下を実行する。

```bash
source /opt/ros/humble/setup.bash
source ~/path_dry_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
```

端末1で記録を開始し、Waiting for simulation が出てから90秒以内に端末2を起動する。

```bash
python3 ~/path_dry_ws/src/path_ladrc/dry_monitor.py --trial 1
```

端末2で模擬直進を開始する。

```bash
ros2 launch zlac_can_bringup path_current_dry.launch.py route:=straight
```

端末1で complete、missing 0、終端姿勢が概ね (0.5, 0, 0) となることを確認する。端末2は Ctrl+C で終了。中断時は両端末を Ctrl+C で終了する。別試行は前のlaunchを完全に終了し、端末1の --trial を増やしてから端末2で route:=left または route:=right を指定する。終端は (0, 0, ±π/2) 付近。自動再始動しない。

出力先は ~/ladrc_trials/synthetic/current/bench/dry_001_日時/ 。dry.csv に周期、指令番号、模擬位置・速度、目標、再計算したESO、左右の制限前後電流、照合誤差を保存する。meta.json は条件とGit版、status.json は完了状態、停止理由、ログエラー。実機解析の auto 試行に混ぜない。欠番時は missing が増え、以降の照合値を空欄とし incomplete_telemetry で終了する。端末1は記録と照合専用なので、その終了だけでは模擬ループを停止できない。

## 計算と時刻

- 模擬用に0.5 m直進（最大0.2 m/s）、左右90度旋回（最大0.4 rad/s）を用意した。五次軌道の時間は4.690 sと7.365 s。5 s保持後に終了する。10 mの本試験軌道と9条件の設定は変更しない。
- 検証用プラントは車輪角加速度18 I。電流上限0.5 A、変化率2 A/s、車輪速度の異常判定32 rad/s、周期上限25 msは模擬試験用の値である。実機の定格や保護設定には使わない。
- 各周期の read で前回受理した制限後電流を一定として車輪速度と角度を積分する。update では前後の姿勢を線形補間し、その区間と同じ電流でESOをRK4更新する。開始時は z1=(0.177,0)、z2=z3=0。write で新しい要求の番号と有限性を検査し、変化率と振幅を制限する。
- CSVの phase=1 で t は積分終了時刻。目標と rawR/L、simR/L は直前区間の開始 t−dt に対応し、車輪、位置、再計算した z は t に対応する。sim は模擬受理電流。実測電流は存在しない。phase=2 は終了通知で直前の番号を再掲し、電流を0にする。phase=3 は異常。異常や終了で積分を凍結する。
- 制限後電流が合うことは理想モデル上の検算である。0 A時の制動・保持、CAN断、プロセス停止時の独立停止、非常停止、連続許容電流、実配線、実際の電流単位、GNSS原点と倍率、EKF測位点は未確認。実機用 auto は無効。実機移行には実測に基づいた電流経路と独立した停止機能の検証、速度指令と独立なオドメトリの接続が必要になる。

## 保存済みCSVの周期・追従解析

このブランチの dry_monitor.py は正常終了してログを閉じた後に dry_summary.json を追加する。既に取得した試行にも適用できる。ROS起動や再ビルドは不要。次の例では直進の試行1をすべて個別に解析する。複数の試行ディレクトリを指定できる。

```bash
cd ~/path_dry_ws/src/path_ladrc
python3 dry_report.py ~/ladrc_trials/synthetic/current/bench/dry_001_*
```

不足・中断・非単調時刻・欠番・異常値のある試行は CHECK として除外する。入力は dry.csv、status.json、meta.json。再実行時は同じ試行の dry_summary.json を更新し、元ログには書き込まない。

|出力|意味|
|---|---|
|rate_Hz / dt_ms|有効周期数を積分時間で割った平均周波数と、模擬システムに渡された周期の最小・中央値・99パーセンタイル・最大。終了通知は除外|
|abs_jitter_ms / dt_over_10ms|公称5 msからの絶対偏差の分布と、周期が10 msを超えた回数。10 msは診断用の目安|
|ros_stamp_gap_ms|メッセージのヘッダ時刻の差。受信遅延、処理時間、スケジューラの保証は評価できない|
|motion_rmse|走行区間 [0,T] を5 ms刻みで評価。初期値は原点静止、状態は隣接時刻で線形補間。目標は評価時刻で解析的に再計算し、角度差を折り返す。center_m は時間同期した車軸中点の位置誤差であり、手動基準折れ線を使う Epath は対象外|
|end_pose / end_distance_m / end_yaw_error_deg|5秒の保持後の最終サンプルの姿勢、終点距離、符号付き姿勢誤差。実機主評価で使う最後の1秒間の平均とは区別する|
|wheels|右輪R・左輪Lの符号付き移動距離、制限前と模擬受理後の絶対ピーク、差が1e-9 Aを超えた周期数。移動距離は静止からの車輪速度を台形積分|
|max_current_residual_A|C++とPythonの電流計算差の絶対値の最大|
|reconstructed_eso|Pythonで再構成した注視点位置の推定誤差、推定速度、推定総外乱のノルムのピーク|

周期統計と電流・ESOのピークは保持を含む。p99は昇順で ceil(0.99 N) 番目。欠番0は連番の受信を示す。周期の変動は dt_ms と abs_jitter_ms で別に確認する。試行番号は直進1、左旋回2、右旋回3を例とする。旋回方向の判定はCSVの direction を使用する。

## ROSの欠番を調べる

既存の試行を解析する場合は path_ladrc の更新だけでよい。ROSの起動は不要。実機用のワークスペースは変更しない。

```bash
cd ~/path_dry_ws/src/path_ladrc
git pull --ff-only
python3 dry_diagnose.py ~/ladrc_trials/synthetic/current/bench/dry_00[23]_*
```

dry_diagnostics.json に欠番範囲と直前・直後の記録時刻を保存する。先頭欠番では t=0 を基準とし、最終周期欠番は終了通知の seq で検出する。span_ms は受信できた状態間の積分時間差で、複数周期にまたがり得る。終了通知のヘッダ時刻には通知までの時間も含まれる。observed_single_dt_ms には1周期分と確定した区間だけを算入する。平均レートは終了番号を終了時の積分時間で割って求める。過去の試行では controller が null になる。推測で空白を埋めず、status.json と dry.csv は変えない。欠測のあるROSログに通常の評価を適用しない。

## 新規試行で模擬モータとROSを別々に記録する

初回セットアップ済みなら、前の模擬launchを Ctrl+C で終了してから以下を実行する。コマンドは実験ブランチの専用ワークスペースに限る。bringup は従来の 31e27ef のまま使用する。

```bash
cd ~/path_dry_ws/src/path_ladrc
git pull --ff-only
git -C ../zlac8015d_hardware pull --ff-only
bash prepare_current_dry.sh
```

ビルド成功後は端末1つで実施可能。未使用のローカルドメイン91を確保し、同時に別のlaunchを起動しない。

```bash
cd ~/path_dry_ws/src/path_ladrc
source /opt/ros/humble/setup.bash
source ~/path_dry_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
python3 dry_monitor.py --trial 4 --capture left
python3 dry_monitor.py --trial 5 --capture right
```

--capture は専用の模擬launchを子プロセスとして起動し、試行後に停止する。中断は Ctrl+C。複数の配信元、旧版の混在、記録不能は再確認する。実機用launchを起動しない。従来の2端末手順では模擬モータの独立記録を有効にしない。

- 受信キューの深さを256に拡大した。BEST_EFFORT のままで、配信側のスキップや通信欠測の可能性は残る。
- controller/cycles.csv は模擬システムの read 直後に記録した車輪位置・速度、制限前後の電流、指令番号、時刻を含む。終了通知は1回だけ保存する。記録中は固定容量4096行のメモリに保管し、ファイル化は終了後に別スレッドで行う。
- dry_diagnostics.json の controller はC++側で連続した全周期から計算する。ROSで取得できた各行と同じ番号の時刻・速度・電流を照合し、全周期の電流をPythonでも検算する。read_steady_gap_ms は連続する read 内で取得した単調時計の差。dt_ms はプラントの積分周期。どちらもCPU実行時間やエンドツーエンド遅延とは異なる。
- ROS側の欠番は引き続き incomplete_telemetry、終了コード2となる。独立記録の欠番が0でもROSの状態は変更しない。controller の全周期が整合すれば、模擬モータには指令が連続して届いたと確認できる。配信処理と通信経路とPython受信のどこで欠けたかは、この比較だけでは一意に決まらない。

## 記録済みの実周期で電流指令の丸めを検証する

--capture で保存した試行専用。調査対象は模擬モータの制御周期と、既存hardwareの電流換算を参考にした場合の動作。新たにROSを起動する必要はない。専用ワークスペースにあるhardware（c9943a7）のヘッダとg++を使う。準備スクリプトは verify_capture.py の中でもこの演算を試験する。

```bash
cd ~/path_dry_ws/src/path_ladrc
git pull --ff-only
python3 dry_current_check.py ~/ladrc_trials/synthetic/current/bench/dry_00[45]_*
```

1. dry.csv と controller/cycles.csv の共通行を照合する。内部記録の欠損、時刻異常、電流の不一致があれば中止する。ROSで欠けた番号があれば captured_at_ros_gaps に対応する内部周期 dt_ms、その次の next_dt_ms と単調時計での read_gap_ms を出力する。元の欠測判定は変更しない。
2. 内部記録から積分区間と旋回方向を取り出し、初期静止から同じ理想プラントの閉ループ計算をやり直す。C++の CurrentGate に模擬状態を供給し、電流要求を制限してから [現機ソースの換算](https://github.com/shozawakoki/zlac8015d_hardware/blob/e18b84dbbea71ed329c239723fe425bcea44fe1c/src/zlac8015d_system.cpp) を参考に、左を符号反転、右をそのままとして1 Aあたり1000カウントに丸める。変化率の許容幅に収まる整数に制限する。保存先はメモリだけである。車体座標に戻した右、左の順の確定値を同じ区間のプラント積分とESOに使用する。
3. 各区間 [t_start,t_end) の先頭で前区間の周期を使い指令を制限する。初回は公称5 ms、初回指令はゼロ。区間終端の姿勢と速度を記録する。Pythonでも観測器と制限前後の指令を再計算し、1e-7 Aを超える差、左右や符号、整数換算、制限の不整合を拒否する。
4. 結果を試行ごとの dry_codes.csv、dry_codes.json に保存する。再実行でこの2ファイルを更新する。captured_ で始まる終端誤差は元の模擬ログ、quantized は丸めを入れた再計算。max_raw_or_limited_residual_A は実装間の誤差、max_code_rounding_A は丸めによる差。CSVの appliedR/L は量子化後の模擬指令である。

この試験は動作中のROSグラフやCANへの接続を行わない。保護条件とセンサー正常状態はテスト入力である。実機の許容電流、配線、非常停止、独立ウォッチドッグ、制動と保持、低電流域の摩擦、EKF接続は検証対象外である。模擬試行の結果を実機の保護設定に採用しない。
