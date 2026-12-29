# can0 の受信確認

対象は e18b84d と 392bc2b の node_id 1。実機側で駆動無効を別途確認し、既存のbringupや指令送信元を停止した状態を対象とする。受信のために駆動を有効にしない。現在の状態で観測できない場合はその結果を記録する。

```bash
cd ~/path_dry_ws/src/path_ladrc
ip -details -statistics link show dev can0
python3 can_observe.py --interface can0 --seconds 15
```

CAN設定変更、ROS起動、SDO・NMT・電流・速度指令送信なし。インターフェース自体のlisten-only設定や他プロセスは変更しない。Ctrl+Cで中断。~/ladrc_trials/can_observe/UTC日時/ に before.txt、after.txt、frames.csv、summary.json を保存。通常終了後にまとめて書き出す。rx_elapsed_ns はユーザー空間の受信時刻。長い間隔や末尾の無受信は原因を別途調査する。

- 0x181 は速度 rad/s、0x281 は電流 A 相当、0x381 は生の位置カウント。現行ドライバの配置を仮定し速度と電流は左符号を反転。位置は符号反転・周回処理前。実際のマッピングと駆動状態はこの受信だけでは確定しない。
- NO_FRAMES、INCOMPLETE_TPDO は未確認。通常の起動時に行う通信設定やOperational遷移を省いているため未配信の場合がある。TPDO_OBSERVED は各候補を2件以上受信したという意味。判定には最大間隔、先頭・末尾の空白とエラー統計も確認する。
- BUS_ACTIVITY_REVIEW は制御関連ID候補またはインターフェースのTXパケット増加を観測。送信元は別途特定する。受信なしやTX増加なしでも指令権の排他性や停止は証明できない。診断結果を走行許可に使用しない。
