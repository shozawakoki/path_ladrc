# 実機のCAN受信データと専用モードの接続準備

2026-12-29 の can_observe 試験では速度197.536 Hz、実測電流197.536 Hz、位置49.776 Hz、速度・電流の最大受信間隔10 ms未満、15秒のTX増分0。通信の初期化を再度行う必要はない。状態語・PDOの内部割付けは受信IDとDLCだけでは確定しない。

## 受信データをROSへ取り込む

機体を固定・非常停止状態とし、従来のドライバ・シミュレーションなどを起動せずに行う。通電の判断は実機担当者が行う。CANインターフェースの変更は行わない。

```bash
cd ~/path_dry_ws/src/path_ladrc
bash can_feedback.sh --seconds 15
```

localhostドメイン95の既存ノードを調べてから受信診断を実施。15秒で終了。CAN送信なし。生のフレームを全件記録し、受信時刻が別である3種の測定を別々のトピックに発行する。現在は診断名であり、従来のEKFや制御器に接続しない。

|トピック|型・単位|発行時刻|
|---|---|---|
|/joint_states|JointState の position [rad] のみ|0x381|
|/path_ladrc/can_velocity|JointState の velocity [rad/s] のみ|0x181|
|/path_ladrc/can_current|String、JSONの amps [A]、stamp_ns、names|0x281|
|/path_ladrc/wheel_odom|Odometry、車軸中点|位置フレームごとの独立積分|

JointStateには電流をeffortとして入れない。右輪、左輪の順でjoint名を付ける。位置は32ビット周回を処理し、現行ソースと同じ4096 counts/revと左符号反転を使用。絶対位置の校正ではない。時刻はユーザー空間の受信時刻でありセンサ内の時刻ではない。車輪オドメトリの初期位置は原点、TFなし。covarianceは未校正。車輪は静止させる。位置が飛んだ場合は積分を中止。速度・電流の30 ms、位置の120 msは診断用の監視値。受信間隔、先頭と末尾の空白、CAN指令候補、インターフェース統計を確認。ソフトウェアは停止指令を送らない。

~/ladrc_trials/can_feedback/UTC日時/ に frames.csv、feedback.csv、axle.csv、summary.json。summaryのpublishedはpublish呼び出し回数であり、受信側配送の保証ではない。FEEDBACK_OBSERVEDも駆動許可ではない。実際のPDO割付け・電流換算は現機の確認対象。

## CANopen状態語・割付けの読出し

次のコマンドはCAN上にSDO upload（読出し要求、0x601 / 0x40）を送る。受信だけの確認を継続する場合は実行しない。送信を行う唯一の箇所は固定した読出し許可リストに限定。サーボON、PDO指令、SDO download、NMT、故障リセット、通信設定変更を実装しない。既存制御や他のSDOクライアントが起動していないことを担当者が確認し、駆動無効・非常停止・機体固定状態でのみ実行する。スクリプトは駆動無効を物理確認できない。

```bash
python3 can_config_read.py --allow-read-requests
```

状態語6041:00、現在モード6061:00、605A:00、200F:00、RPDO0とTPDO0～2の割付けを読出す。先行する0.5秒の監視と問合せ中に他の制御関連フレームを検出したときは中断する。ただし送信元排他性の証明にはならない。タイムアウト・応答形式不一致で中断し再送しない。SDO abortは個別結果として記録。CONFIG_READ_COMPLETE は通信の完了であり適合の保証ではない。summary.jsonのmismatches、objects、状態語の生値、カウンタを確認する。状態語bit2は生ビットの値。停止状態・非常停止の物理的作用を単独で証明しない。メーカー/ファームウェア差異による非対応や値幅違いがあれば記録に基づいて確認し、書込みで合わせない。

~/ladrc_trials/can_config_read/UTC日時/summary.json。既存のe18b84dの設定値と比較する。設定を読出しても実際の配線・停止機能を確認したことにはならない。
