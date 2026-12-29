# 屋内での専用電流モード検証

対象は実機で記録した online_shadow.py --axle の静止試行。今回の実装範囲は専用 controller と SystemInterface の間、および電流指令をメモリへ確定する処理まで。モータ・CAN・GNSS・IMU・既存bringupは起動しない。既存プロセスを停止する機能はない。屋外の実機用システムを終了してから機器を接続せずに行える。

## 手順（Humble、端末1つ）

機体PCの専用クローンで実行する。既存のワークスペースはビルドし直さない。g++、Python 3、PyYAML、colcon、Humbleのros2_controlを使用。

```bash
cd ~/path_dry_ws/src/path_ladrc
git branch --show-current
git pull --ff-only
TRIAL="$HOME/ladrc_trials/online_axle/straight/flat/shadow_004_20261229T034351827202Z"
bash check.sh && bash indoor_bench.sh "$TRIAL"
```

experiment/path-ladrc-current-dry-run 用。スクリプトは先にPythonとC++の全行照合を実行。PASS NO DRIVE の後に、新規の一時ワークスペースに必要なファイルだけをコピーし、独立したパッケージ axle_current_bench をビルドする。ROSの子シェルでは /opt/ros/humble とこのパッケージだけを読み込む。localhost ドメイン93に他ノードを検出したら中止。試行4では起動後約15秒で次の表示を確認して Ctrl+C。途中中断も Ctrl+C。再実行はスクリプトから行う。

```text
BENCH_COMPLETE memory_only rows=2877 stops=1
```

ビルド成功や spawner の成功のみでは未完了。表示が出ない、あるいは ERROR が出た場合は Ctrl+C で終了し、最初に表示された Bench directory 配下の ros.log を確認する。途中終了時は試験不成立。ROS終了コマンドの終了コードと照合結果は区別する。ROSを使わない場合は python3 indoor_current.py "$TRIAL" だけで照合可能。

## 記録と時刻

- 一括実行は ~/ladrc_trials/bench_XXXXXXXX/ros.log、同じディレクトリの UTC日時/summary.json、memory.csv、trace.txt。単独のPython実行では ~/ladrc_trials/indoor_current/UTC日時/。元のCSVは変更しない。
- memory.csv はオフライン照合時の値。ROS側は同じ期待値を各周期で検査し、完了時に件数を表示する。ROS実周期の計測ログではない。
- trace.txt は元ログの時刻、データ経過時間、10 Hz EKFを車輪で補間した姿勢、車輪速度、解析的目標と照合値。ROS時刻から得た各観測の経過時間を初出時に単調時計へ対応付け、同一観測の再利用時に時刻を更新しない。CSV読み込みは初期化時。200 Hzで1行ずつ処理し、演算には記録された可変周期を使う。
- 符号・単位の規約は hardware e18b84d の実装を参照。joint名で対応、ベクトルは右・左。専用指令は current_command_a と bench_sequence。速度指令、cmd_vel、CANソケット、実機切替フラグなし。ReplaySystem は両輪の連番・期待値を確認し PathCurrentPort に渡す。メモリ保存時は左負・右正の整数コード。実機配線の確認には使えない。
- k行のprevR/Lは直前行のsimR/L。観測を線形補間し姿勢差を折り返してRK4でESOを更新し、目標からrawR/Lを計算。振幅・変化率制限後のlimitedR/Lを整数化し、再制限したsimR/Lを次の区間に使用。初期入力ゼロ。最終行も照合し次の書込みで停止を1回記録。ファイルは実機への送信に使わない。
- 静止した実測位置に動く1 m目標を与える試験。0.5 A、2 A/s などは模擬条件。飽和回数は走行性能を示さない。元の静止保持用 hold_zero_input 列とは別。実測電流は欠測のため、保護用電流は模擬ゼロ。インターロック・指令所有権の信号も模擬。停止はメモリ上のラッチのみ。
- 実機用の送信は無効のまま。既存速度制御の停止・CAN単一所有、物理的な左右・符号・換算、許容電流、保護入力、プロセス停止時の独立停止、制動とゼロ電流の差、再起動条件は別途実機での確認対象。詳細は HARDWARE_INTEGRATION.md を参照。
