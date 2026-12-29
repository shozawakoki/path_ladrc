# 屋外静止時のオンライン演算

既存の静止試験の4系統を使用。既存ドライバ、UTC修正版のGNSS受信、outdoor.sh wheel-sensors、wheel_odom.py を各1回だけ起動した環境で、操縦・自動指令配信を停止し、機体を静止させる。ドライバはサーボON。診断の終了や異常はドライバを停止しない。EKFは既存 /odom 系のまま。専用オドメトリは比較のみ。

```bash
cd ~/path_dry_ws/src/path_ladrc
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1
bash outdoor.sh probe
python3 online_shadow.py --trial 1
```

6入力を最大30秒待ち、異なるFIX時刻の受信と車輪履歴の準備後に演算。/cmd_velの配信元、入力重複、移動、古い入力、周期異常で中断。グラフ確認は毎秒で物理的安全機能ではない。GGAはUTC更新の受信からの経過時間。ほかはヘッダ時刻基準。~/ladrc_trials/online_static/straight/flat に保存。異常時はstatus.jsonを確認。 samples.csv は実周期、各入力は個別CSV。1 mの仮想目標を9.375秒進め5秒保持、仮想制限0.5 A・2 A/s。適用電流はNaN。別の固定目標ESOは入力ゼロを仮定。どちらも実機電流値ではない。各姿勢は開始時基準、アンテナ補正なし。オドメトリ差は最新受信値同士で、同時刻の比較ではない。走行性能評価には使わない。
