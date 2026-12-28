# 屋外での手押し測位試験

静止時のGNSS分散、実測区間の距離換算、IMU角度の診断用。制御PCからの駆動指令は一切出さない。運転中のドライバを停止したり、保持トルクや機械ブレーキを解除する機能はない。モータが駆動不能で手押し可能な状態を機体の手順に従って確認する。確認できない場合は静止計測まで。動力切断で保持が失われる場合もあるので平坦な場所で機体の逸走を防ぐ。停止入力や配線の変更は行わない。

## 起動

モータ用launch、orange_robot.launch.xml、従来のセンサーノード、同じポートを使う別の受信プロセスは併用しない。3端末とも同じPCを使用する。スクリプトは子シェルにHumbleと ~/ros2_ws のみを読み込み、ローカルドメイン92を使用する。92が未使用であることを事前に確認する。新しいlaunchはソースから直接実行する。colcon buildは不要。

1. UM982ライブラリの現機版のディレクトリで、普段の python3 examples/log_position.py を bash ~/path_dry_ws/src/path_ladrc/outdoor.sh receiver に置き換え、--port 以降はいつもと同じ設定を渡す。/gps_raw を発行する現機版が必要。Python仮想環境が必要なら別途その端末で普段の受信環境を用意し、ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92 を付けて従来のコマンドを直接実行する。受信機を開くのは1プロセスだけ。
2. 機体を静止させてIMUとGNSS変換を起動する。

```bash
cd ~/path_dry_ws/src/path_ladrc
bash outdoor.sh sensors
```

3. 別端末で静止記録を実施する。

```bash
cd ~/path_dry_ws/src/path_ladrc
bash outdoor.sh topics
bash outdoor.sh static --seconds 120 --trial 1
```

/gps_raw、/odom/UM982、/imu/spresense/inityaw が必要。GGA品質4かつ時刻が異なる3エポックを含む連続FIXと各系統の受信を待つ。90秒でタイムアウト。記録中に1秒超の受信停止や配信元重複があれば終了する。記録中断は Ctrl+C。センサーと受信機も各端末で Ctrl+C を使う。

## 手押し試験

静止結果を確認し、保持トルクがなく手押し可能な場合のみ実施する。地上の標示に車軸中点を合わせる。RECORDING から最初と最後の各10秒を静止し、始点と終点の向きをそろえる。60秒の例では10〜50秒に移動する。試行ごとに番号を変える。

```bash
bash outdoor.sh straight --distance 10 --seconds 60 --trial 2
bash outdoor.sh turn --seconds 45 --trial 3
bash outdoor.sh path --shape square --seconds 300 --trial 4
```

保存先は ~/ladrc_trials/outdoor/形状/handpush/ 。時刻、品質、最初の有効FIX基準の局所東北座標、UM982変換座標、IMU姿勢と角速度を gga.csv、gps.csv、imu.csv に保存する。絶対緯度経度や生の受信文字列は保存しない。UM982変換座標は位置情報として扱う。meta.json、status.json、正常終了後の summary.json も確認する。

- fix4_fraction は受信文字列に占める品質4の割合。distinct_fix_epochs は座標が有効な異なるFIX時刻の数。受信周期は測位周期と異なり得る。
- radius_p95_m は静止中の平均位置からの距離の95パーセンタイル。絶対測位精度の保証ではない。
- endpoint_displacement_m は先頭・末尾各5秒の平均位置間の距離。GGAは品質4だけを使用し、NMEA度分からWGS84局所平面を近似する。gps は既存の変換出力をそのまま使う。両者の差は換算の診断用。review や warning が出たら測位品質と欠測を確認する。
- 車輪オドメトリ・EKFはこの構成に含めない。turn と path は診断用で、アンテナオフセットの補正や共通原点での基準経路固定は行わない。実験評価用には測位点、座標とセンサー時刻の確認が別途必要。
