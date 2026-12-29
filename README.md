# path_ladrc 実機検証準備版 v0.4.0

[室内直進0.30 m専用のMIMO-LADRC試験（明示許可で接地走行）](INDOOR_LINE.md)

[車輪を浮かせた低電流回転試験（実機出力は明示許可のみ）](WHEEL_CURRENT.md)

[実機CANフィードバックと設定読出し診断](CAN_FEEDBACK.md)

[CAN受信状況の記録（指令送信なし）](CAN_OBSERVE.md)

[現機版ZLACドライバでの電流指令検証（送信無効）](ZLAC_SHADOW.md)

[屋内での専用電流モード検証（試行4、機器接続なし）](INDOOR_CURRENT.md)

**模擬電流指令の実験ブランチ**　[専用手順と実機との差分](CURRENT_DRY.md) を先に参照。以下の既存センサー系の起動は模擬試験には不要。

この版で実行可能な範囲はオフライン自動走行、ROS 2 の記録専用と無出力計算、ログ再生、MATLAB解析。実機用の軌道制御電流出力は接続していない。実機用 auto は起動拒否する。浮上回転試験と室内直進専用スクリプトは明示許可で実機出力可能。既存のリポジトリ、モータ設定、EKFには変更を加えていない。既存プロセスの駆動を止める機能もない。

[現機の構成照合と電流指令の組み込み設計](HARDWARE_INTEGRATION.md) に無出力での検査方法をまとめた。

## Orange2026B を使用する場合

[現機接続手順](ORANGE.md) に起動構成と受信確認をまとめた。GNSSを使用しない屋内では `ros2 run path_ladrc orange_probe --indoor --seconds 15`、全系統の確認には `ros2 run path_ladrc orange_probe --seconds 15` を使う。センサー起動用launchは既に動いているノードと併用しない。実機の auto は引き続き無効。

屋内での静止記録と距離倍率の検証は [屋内計測手順](ORANGE.md#indoor-measurement) に従う。ソース直下で `python3 indoor_check.py static --seconds 30` を実行できる。

[左右90°旋回の記録](ORANGE.md#indoor-turn) に対応。専用センサーlaunchの並進速度倍率は1.0に固定。

## クローン直後の試験

Ubuntu 22.04、Humble、git、python3-yaml、g++、colcon、rosdep を想定。実機への送信を行わずにクローン後の動作を確認する。

```bash
mkdir -p ~/ladrc_ws/src
git clone https://github.com/shozawakoki/path_ladrc.git ~/ladrc_ws/src/path_ladrc
cd ~/ladrc_ws/src/path_ladrc
bash check.sh
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -y
bash build_humble.sh
source ~/ladrc_ws/install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 python3 ros_smoke.py
```

最後は未使用のROS_DOMAIN_IDを選ぶ。ランダムな名前の合成センサーのみ配信、実用トピック・CANへの出力なし。異常終了時は表示された一時ディレクトリのstatus.jsonとtiming.pyで確認。Humble実行環境での動作は未確認。

## 10 Hz EKFと200 Hz制御

EKF自体と制御ゲインは維持。shadowでは predict.py が最新のEKFの姿勢をアンカーにして、そのstampから現在までの車輪速度を台形積分し、中点方位で並進を積分する。最初の部分区間は線形補間、最新車輪時刻以降は直近速度を保持。次のEKFで再びアンカーを更新し、同じ観測を重複加算しない。車輪履歴がEKF時刻を覆うまで開始を待つ。設定の ages は仮の有効期限。EKFや車輪が途絶すると終了する。入力むだ時間補償は行わない。

samples.csv の ekf_x,ekf_y,ekf_theta は座標変換後のEKF生値、ekf_new は新規観測フラグ、x,y,theta は制御に使った値。manualでは予測を使わない。MATLABの主評価は手動・自動とも指定した元センサーのログを使う。EKFの発行時刻が真の取得時刻と異なる影響、タイヤ滑り、車輪の量子化、受信遅れ、アンカー切替時の不連続は実機ログで要確認。実機の車輪配信周波数は未確認。


## 1. 参考実装との対応

現機チェックアウトは未提供。以下は experiment/wheel-independent-command-eso の調査時点。

|対象|確認内容|今回の扱い|
|---|---|---|
|[hardware](https://github.com/shozawakoki/zlac8015d_hardware/blob/e18b84dbbea71ed329c239723fe425bcea44fe1c/src/zlac8015d_system.cpp)|velocity 受信、内部で速度制御・SocketCAN送信。参考の左右電流格納は先頭が左の負符号、次が右の正符号、Aを1000倍し丸める|現機で照合するまで転用しない。モード依存の過速度ラッチや通信監視がある|
|[bringup](https://github.com/shozawakoki/zlac8015d_can_bringup/tree/5f873a07154314843af777b5953104700b821e8d)|launch/zlac_can_bringup.launch.py は diff_drive_controller と joint_state_broadcaster を起動。config/controllers.yaml は更新200 Hz、odom発行設定50 Hz、TF有効。urdf/orange_go_2025.urdf は左、右の順で指令はvelocity、effortは状態|既存の scripts/run_cmdvel_trial.py と run_cmdvel_trial_gps.py は速度試験用。今回は起動しない|
|添付 ekf_myself_gps(1).py|/odom/combine と /odom/UM982 を購読。/fusion/odom は odom 座標で0.1 sタイマ、発行時刻をstampに使用。TFは設定により odom → base_footprint。GNSSのcovariance[0]を衛星数として参照|現機の配信元と周波数を確認。TFは配信元を一つにする。GNSSの意味、アンテナ補正、姿勢原点、取得時刻は要照合。EKF twistは速度計測に使わない|
|LADRC15|ladrc15_config.m、private/reference_ladrc15.m、build_ladrc15.m、measure_ladrc15.m と付属3ログを参照|実機の経路距離は手動折れ線への距離。シミュレーションの同時刻目標中心誤差とは異なる|

現機での読み取り用。パスは実際のものに置換し、存在するソースだけ指定する。

```bash
bash inspect.sh ~/ros2_ws/src/zlac8015d_hardware ~/ros2_ws/src/zlac8015d_can_bringup ~/ros2_ws/src/zlac8015d_can
# 以下は既に安全に動作中のグラフがある場合だけ実行
ros2 node list
ros2 topic list -t
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic info -v "$EKF_TOPIC"
ros2 topic hz "$EKF_TOPIC"
ros2 topic echo "$JOINT_TOPIC" --once
```

実際の起動コマンド、overlayの順序、使用URDF、controllers.yaml、環境変数のうち制御設定、git diff HEAD と未追跡の変更内容、別CAN送信者の有無を確認する。pkg prefix だけでは稼働の証明にならない。共有前に座標や秘密情報を除く。

## 2. オフライン試験

ZIP展開後の path_ladrc ディレクトリで実行する。Python 3.10以降、PyYAML、C++17を想定。元ZIPも展開して reference_logs の場所を指定する。

```bash
python3 -m unittest discover -s test -v
g++ -std=c++17 -Wall -Wextra -Werror test/gate.cpp -o /tmp/path_gate && /tmp/path_gate
python3 verify.py ../reference_logs
python3 simulate.py /tmp/plant
python3 simulate.py /tmp/held --stride 20 --hold
python3 simulate.py /tmp/bridged --stride 20
python3 simulate.py /tmp/fixtures --fixtures
```

出力先は毎回新しい空ディレクトリを推奨。simulate.py は MemoryDrive のみを使い、ネットワークやROSに接続しない。通常は電流→車輪角加速度 18I の簡易モデルを積分、--stride 20 はEKFを20周期ごとに更新する。--hold は旧方式の単純保持を再現する。--fixtures は解析試験用に理想軌道をセンサー値として与え、模擬手動2回・模擬自動1回を各軌道に作る。制御性能の証拠には使えない。

## 3. ROS 2 Humble での導入

冒頭のクローンとビルドが完了したら設定をホームへコピーする。既存のロボットbringupを自動起動しない。

```bash
cd ~/ladrc_ws
source install/setup.bash
cp src/path_ladrc/config/trial.yaml ~/ladrc_trial.yaml
```

設定を確認するまで mode は disabled。許可フラグ permit は false のまま。管理者情報とライセンスはパッケージ用仮記載。配布前に置き換える。

- site は英数字、ハイフン、下線。trial は1以上。shape は straight / square / circle。condition は flat / payload / grass。plan.csv の9条件について反復数を事前決定する。5回なら45本。payload は質量kgと機体固定座標の取付位置[m]も記入する。
- repos は実際に使用したソースの絶対パス一覧。Git情報と各Pythonモジュールのハッシュを保存する。未コミット差分本体は別途保管する。
- frame と origin=[X0,Y0,yaw0] は共通地図上で事前に測る。地図が起動ごとに変わる場合は同一基準点と方向を復元するまで比較しない。位置は R(-yaw0)(地図位置−R(yaw)offset−原点)、角度は yaw−yaw0 を折り返す。offset は車軸中点から測位点への前・左[m]。補正済みなら [0,0]。GNSSとEKFの各姿勢が同時刻の機体方位を表すことを確認する。GNSSの進行方向しかない場合は、上流で時刻同期した機体方位に変換するまで補正に使わない。
- ekf、gps は同一固定frameの nav_msgs/Odometry。tf_child 指定時は ekf に tf2_msgs/TFMessage のトピックを指定。直接の親子変換のみ取得しTFチェーンの探索はしない。joint は sensor_msgs/JointState、names=[右joint名,左joint名]、signs は前進正にする各 ±1。全トピックは実測値を設定。受信は sensor_data QoS。
- current は検証済みのA単位を JointState.effort に格納した専用フィードバックにのみ対応する。一般のeffortをAとみなさない。current_signs も確認する。未設定時はNaN。quality は任意のNavSatFix。status、service、共分散を保存する。GNSS Odometry の cov0,7,35 も未変換で記録する。RTK状態は機種固有定義を確認する。実測電流や必要な品質を取得できない構成で本試験を行わない。
- ages は [EKF,GNSS,車輪] の許容時刻差[s]。設定中の周期、飛び量、電流、速度の閾値は出力なし試験の仮値。静止ログから見直す。vmax,wmax は shadow で明示し、各上限は1。side は短距離用に直線・正方形のみ変更可。円半径は5 m固定。

## 4. 手動記録 → 計算照合 → 再生

1. mode を manual にする。地上標示の始点で静止し、下記launchを実行。全入力の初回受信後に記録が始まる。既存の手動操縦系で低速走行し、終点で安全に停止してから別端末で finish を呼ぶ。手動運転系の停止は別操作。各場所・軌道で複数回、無積載で記録する。
2. MATLABで基準を固定する。積載試験も同じ平坦路基準を使う。
3. mode を shadow とし、静止状態から同じlaunchを実行。仮想制限後電流で計算するだけで機体は動かさない。既存運転中の実際の電流指令を表すものではない。T+5秒で終了。静止した機体へ移動目標を与えると指令が飽和し得る。
4. Ctrl+C は中止。入力欠測、時刻逆行、周期逸脱、位置飛び、ログキュー満杯等も終了し再起動しない。無通信の場合は開始待ち15秒で終了する。起動直後からの生データと時刻0以降の samples を区別する。

```bash
ros2 launch path_ladrc trial.launch.py config:="$HOME/ladrc_trial.yaml"
# 手動記録の正常終了。shadow中は中止扱い
ros2 service call /path_ladrc/finish std_srvs/srv/Trigger '{}'
# 実際の1試行のディレクトリを指定する
ros2 run path_ladrc replay "$TRIAL_DIR"
python3 ~/ladrc_ws/src/path_ladrc/timing.py "$TRIAL_DIR"
```

既定の保存先は ~/ladrc_trials/site/shape/condition/mode_番号_UTC/ 。meta.json は設定と版、status.json は終了理由と記録成否。欠落時は完了扱い禁止。samples.csv は制御周期ごとの t,dt [s]、ROS/単調時計[ns]、各センサー時刻・経過時間、車軸中点、速度、車輪、実測電流を保存。制御時はさらに目標、注視点、ESO、raw（制限前）、limited（計算上の制限後）、prev（直前区間）、applied（送信確定分のみ）を保存。電流はA。手動では制御列なし。ekf/gps/joint/current/quality.csv は各受信イベント。stamp_ns は発行側の時刻、recv_ns はコールバック実行時刻、gap は発行間隔、latency は両時刻の差。EKF入力側の取得時刻は別途追跡が必要。timing.py の閾値超過は欠測候補。キューから別スレッドで書くがPythonの200 Hz実時間性は保証しない。

## 5. 制御の時刻対応と専用モード

core.py の Route は5 ms単位で切り上げ、五次関数を解析微分。低速時は各区間を再計算。左90度旋回は中心を止めて4回。円は min(wmax,vmax/5)。保持中は目標微分ゼロ。各試行で z1=p、z2=z3=0。試行開始時の速度閾値に加え実験前に十分な静止を確認する。

各tick kで最新の推定姿勢を取得し、直前の2つのtickの観測姿勢を短い角度方向に線形補間して実測dtでESOをRK4積分する。全段で区間 [k−1,k) に対応する前回の制限・量子化後の指令を固定。次に現在姿勢、更新したz、時刻tの目標から次の電流を計算する。連続Simulinkの段内フィードバックと差がある。送信時刻とtickの一致が前提。実機で別周期・遅延がある場合は送信時刻と確定値を取得し区間を分割するまで使用不可。測定電流はESOに加えない。同定根拠は正の0.8～4 Aに限られ、逆転・微小電流・大電流で同じゲインは未検証。

実機接続時の設計。現時点では下記統合が未完了で、実機autoコマンドはない。

- 停止・駆動無効の状態で既存速度モードか位置電流モードのどちらか一方を選択。専用時は diff_drive_controller を起動せず、velocity指令権限を公開しない。代わりに左右の専用 current_command [A] と確認応答を用意する。オドメトリが既存速度コントローラ由来なら読取専用の車輪オドメトリを別途確保する。
- 既存hardwareのwrite内で専用分岐を排他的に選び、速度制御や始動補償へフォールスルーさせない。CAN送信主体は既存hardware一つにする。integration/current_gate.hpp はその分岐に組み込むC++17部品。PathCurrentPort が符号・丸めを処理し、Owner::commit_pair の成功時に右左順の確定値を返す。実機の配線と変換は要確認。制限と量子化の後も上限を超えないよう送信前に検証する。session.Trial のdriver.commitはこの確定値を同期して返す契約。模擬用MemoryDriveのみ提供。現機の制御周期に同期したアダプタと認可手順が必要。ROS 2の一般トピックでA値を速度として送らない。
- 明示許可、静止、電流上限、モータ連続定格、非常停止解除、指令権限、フィードバック鮮度を全て確認。既存ハード保護を残す。異常時は再始動禁止とし Owner::safe_stop を呼ぶ。実機ではゼロ電流、減速停止、ブレーキ保持、駆動無効の動作を区別して停止シーケンスを決定する。終了時にも同じ停止確認が必要。電流0 Aだけを制動保証に使わない。
- 更新停止は独立したhardware周期で連番・鮮度を監視。hardwareプロセス停止やCAN断は同じプロセス内のコードで対処できないため、ドライバ側通信監視と独立非常停止系の動作確認が必須。停止後は原因除去、手動確認、再許可を経て新しい試行で初期化。自動復帰禁止。
- 単体試験、保存ログ再生、無出力照合、車輪を浮かせ機体を安全に固定した符号確認、低電流・低速短距離、本試験の順。許可値を現機で決定する前に上限を使用しない。

## 6. MATLAB評価

MATLABでパッケージ直下から実行。以下の変数は実際の試行フォルダに置換。最初のtest_metricsは前述の合成ログで実行する。

```matlab
addpath('matlab')
test_metrics('/tmp/fixtures/synthetic')
dirs = {manualDir1,manualDir2,manualDir3};
freeze_path('flat_line.mat',dirs,0,'ekf') % 選定用の図
freeze_path('flat_line.mat',dirs,2,'ekf') % 事前選定した2本目を固定
row = evaluate_trial(autoDir,'flat_line.mat');
[trials,stats] = summarize_trials({autoDir,loadedDir},{'flat_line.mat','flat_line.mat'});
writetable(trials,'trials.csv')
writetable(stats,'stats.csv')
```

- 事前に標示との対応、測位品質、全区間の記録を確認して代表1本を決める。手動時刻・走行後の位置合わせを使わない。基準ファイルを上書きしない。gps も選択可。同一方式、原点、地図、補正、路面の一致を検査する。候補も測位誤差を含む。集計前に速度設定、試行番号の重複、錘条件、評価欠測閾値を統一する。
- 開始tickのROS時刻を原点にヘッダ時刻から5 ms等間隔へ線形補間。共通クロックが前提。先頭外挿なし。末尾のみ ages 以内の最後の値を保持する。長い間隙はNA。角度は制御で折返し、1周確認でunwrap。主区間は0～T両端を含む。Epathは線分射影を両端で制限し、重複点は点距離。EvとEomegaは車輪速度から計算し目標を独立再生成する。単位はm、m/s、rad/s、s。
- 終点距離≤0.05 m、|v|≤0.02 m/s、|ω|≤0.05 rad/s が201点連続した先頭を到達時刻とする。閉経路はTから判定。1周は暫定的に[0,T]で幾何中心の周りの累積角が2π±π/4以内（境界除外）とし、走行図でも確認する。閾値は事前に固定・検証する。最終距離は(T+4,T+5]の200点平均。DNFでも計算する。statusは到達判定で、各指標のNaNは個別欠測。中止はABORT。到達時間はOKのみ。標本標準偏差は2本未満でNaN。合成ログは通常集計から除外する。
