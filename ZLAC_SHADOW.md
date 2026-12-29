# 現機版のドライバに専用モードを組み込む無出力試験

対象は hardware e18b84d と bringup 392bc2b。元の ~/ros2_ws は読み取りのみ。新規作業ディレクトリでドライバとURDFのコピーに変更を適用する。パッチを通常のワークスペースに適用しない。既存ドライバや車輪、GNSS、IMUの起動は不要。起動中の機器を止める機能はない。

## 実行

以前のlaunchを終了し、実機の駆動を無効にしたまま端末1つで実行する。Ubuntu 22.04、Humble、前回の検証環境に加えて git と nm を使用。

```bash
cd ~/path_dry_ws/src/path_ladrc
git branch --show-current
git pull --ff-only
TRIAL="$HOME/ladrc_trials/online_axle/straight/flat/shadow_004_20261229T034351827202Z"
bash zlac_shadow.sh "$TRIAL"
```

experiment/path-ladrc-current-dry-run 用。試行4は PASS NO DRIVE → PASS OFFLINE DRIVER → colcon build → localhost ドメイン94の専用launch。開始後約15秒で次の表示を確認して Ctrl+C。中断も Ctrl+C。再試験はコマンドから新規起動する。

```text
ZLAC_SHADOW_COMPLETE rows=2877 rpdo_checked=2877 stops=1 drive=disabled CAN_TX=0 Hz=... max_ms=... over10ms=...
```

最後の3項目は連続する書込処理の単調時計の実測値（平均周波数、最大間隔、10 ms超過数）。ESO積分には保存ログの周期を使用。25 ms超過時は模擬試験を中止。表示が出ない場合は合格としない。最初に表示される ~/ladrc_trials/zlac_shadow_XXXXXXXX/ 以下に ros.log、imports.txt、日時別のオフライン結果、ws/ 配下に検証用ソースとビルドを保存する。ros.log はビルド以降のみ。

## 実装と検証範囲

- stage_zlac.py は2リポジトリのHEADと対象ファイルのSHA-256を検査。専用のURDFではモードを path_current_shadow に固定。8 Aは既存の設定上限として維持。モータの銘板定格を示す値としては扱わない。入力計算の模擬上限は0.5 A、変化率は2 A/s。
- integration/zlac/disabled.patch は Zlac8015dSystemHardware の既存処理を検証用ビルドで除外し、on_activate のソケット作成、設定書き込み、サーボON、通常終了時の書き込みも除外。CAN送信を有効化するオプションはない。通常のドライバとは別のプラグイン名を使用する。速度指令やCAN設定を含む誤構成は初期化拒否。モード切替は別ビルド・別起動。
- 前回と同じコントローラの左右電流と連番を専有。メモリ上で確定した電流を現行ドライバの符号変換・整数化・RPDO0構成処理に通し、ID 0x201、長さ4、左負・右正の16ビット値をPythonの期待値と比較。失敗した試行は再開しない。CAN_TX=0 は設計上の無送信を示す固定表示で、バス上の実測値ではない。nm は共有ライブラリの直接参照だけを検査。
- 実測姿勢と車輪速度は保存済みデータ。電流・インターロックは模擬。物理的なチャンネル・電流換算・保護の動作は本試験では評価しない。担当者確認事項はCAN途絶時のドライバ単体停止、非常停止入力での制動、車輪を浮かせて機体を固定できること。ドライバの停止時間、解除後の再始動、ゼロ電流時の制動状態はこの結果からは判定できない。
