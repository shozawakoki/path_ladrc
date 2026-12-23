# 実機用電流指令の組み込み設計と無出力検査

この版では実機のドライバとlaunchは変更しない。PathCurrentPort はメモリ上の試験用出力にだけ接続済み。実機用 auto は無効。確認用のコマンドにROSノード起動・モータ操作・CANアクセスは含まれない。

## 現機にインストールされた構成の確認

模擬ワークスペースを読み込んでいない新しい端末を使う。必要な依存は Python 3、PyYAML、Git。終了コード2なら differences または CHECK の内容を確認する。既存の変更を消したり設定を自動修正したりする処理は含まない。

```bash
cd ~/path_dry_ws/src/path_ladrc
git pull --ff-only
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
python3 inspect_current.py --workspace ~/ros2_ws
```

指定した実機ワークスペースで、hardwareとbringupのGit版、追跡ファイルの変更、確認済み5ファイルのSHA-256、install側のlaunch・URDF・YAML、共有ライブラリのSHA-256と時刻、現在のシェルで優先されるパッケージと3個のZLAC環境変数を調べる。パッケージ検索は AMENT_PREFIX_PATH 内のマーカーを順に見る。shell_prefix が null なら検索元は未確認。既存プロセスの実行環境は読まない。ハッシュと時刻だけでは共有ライブラリがそのソースからビルドされたことを証明できない。未追跡ファイルは検査対象外。差分0も走行許可を意味しない。

## 既存コードとの対応

[hardware e18b84d](https://github.com/shozawakoki/zlac8015d_hardware/blob/e18b84dbbea71ed329c239723fe425bcea44fe1c/src/zlac8015d_system.cpp) と [bringup 392bc2b](https://github.com/shozawakoki/zlac8015d_can_bringup/tree/392bc2b71db01965e974aae47cb058ee720a2585) が照合元。

|箇所|現状|実機接続時の分離方針（未接続）|
|---|---|---|
|on_init・URDF|環境変数で既存モードを選択可能|専用URDFで電流モードを固定。既存速度系の選択・保護解除オプションとの混在は起動拒否。切替は停止と再初期化を経る|
|on_activate|通信設定、Quick Stop設定、ゼロ指令の後にサーボON要求まで進む|既存処理を自動実行しない。状態確認、許可と安全条件を満たすまで駆動無効。設定書き込みと停止成立を区別する|
|export_command_interfaces|速度指令のみ|専用モードは両輪の current_command_a と周期番号・時刻の組だけを単独で占有。/cmd_vel と diff_drive_controller は専用系で使用しない|
|read|車輪速度と電流の受信時刻が別。過速度確認にはモード条件あり|全受信フレームの過速度保護を維持。最後の値だけでは途中の過速度を検出できない。速度・実電流・測位を各時刻で監視する|
|write|複数の速度系と電流送信処理が存在|専用分岐で必ずreturn。単一所有者が左右同時に1回だけ確定。別ソケットを作らない。失敗時は適用値を無効化して停止をラッチ|
|オドメトリ|diff_drive_controller が /odom を発行|専用モードには指令権限を持たないオドメトリが必要。/path_dry/odom は模擬検査専用。既存EKFの実データ入力は未接続|
|停止|on_deactivate ではゼロ指令と制御ワード操作|通常完了、異常、通信断、制御プロセス消失を分ける。停止完了を独立に確認し、再起動で許可を引き継がない|

## 実装済みの境界

integration/path_current_port.hpp は joint 名から右左の対応を初期化し、両輪で一致した指令番号と単調時計の時刻を受ける。Signals の速度・実測電流はjoint順で車体前進正。姿勢時刻は受信を繰り返して古い推定値を新しく見せないこと。異なる時計の時刻を直接混ぜない。ekf_valid には鮮度以外の位置飛び・座標系異常も上流で反映する必要がある。

CurrentGate の制限後に左右の整数値を1組にする。出力前に整数化後の変化率と振幅を再確認し、commit_pair が成功した場合だけ車体座標の [R,L] に戻した電流を返す。これは送信側が確定した指令で、デバイスの受領や実電流を保証しない。ESOは直前の積分区間で確定した値を使用する。適用値不明の区間は継続しない。

試験用の MemoryOnly は実測機器を持たず、インターロックの状態を仮定する。姿勢更新時刻を10 Hzで模擬するが、姿勢は理想モデルの車輪位置積分。実機では専用の指令所有権、速度制御の休止、非常停止、独立停止機能、左右・符号・電流換算の確認を根拠なく true にしない。safe_stop はプロセス停止時には呼び出せない。実機での停止方式とドライバ側監視が不明なため、実機用 Owner、サーボ有効化、CAN送信を提供していない。実機の連続許容電流と保護設定、電流ゼロ時の挙動、独立停止手段、実際のEKF・測位点を確認するまで実機走行の判断には使用しない。

## オフライン検査

```bash
cd ~/path_dry_ws/src/path_ladrc
bash check.sh
python3 verify_capture.py ../zlac8015d_hardware
```

左右順の反転、重複joint、両輪の不一致、古い観測・未来時刻、指令競合、独立停止の不成立、電流・速度異常、確定失敗、停止後の再始動禁止を検査する。verify_capture は合成ログを一時ディレクトリで生成し、3軌道で電流換算とESO照合を試験する。既存試行のファイルを更新しない。
