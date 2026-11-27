# 2本指EEによる房接近後の近接収穫

`vision_grab_harvest.launch.py` は、既存の房接近から2本指EEへ引き継ぐ構成です。初期値は模擬バックエンドです。実機ではID02がXM540-W270、ID03・04・05がXM430-W350として応答することを確認しました。

## 起動と操作

```bash
cd ~/hibikino_toms_ws
source ~/yolo26_env/bin/activate
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select ee_grab_pkg arm_controller_pkg vision_pkg harvest_task_pkg my_nav_package
source install/setup.bash
# 模擬環境で起動。sを入力するまで各機構は開始待ち。
ros2 launch vision_pkg vision_grab_harvest.launch.py
```

実機での起動確認用コマンドです。`s`でY/Z原点復帰と探索姿勢への移動が始まるため、各機構の移動範囲を確認して操作してください。

```bash
ros2 launch vision_pkg vision_grab_harvest.launch.py \
  backend:=can_mixed synthetic_camera:=false auto_start:=false show_window:=true
# 別端末
ros2 run harvest_task_pkg patrol_keys
```

`Space` は統括ノード、近接処理、EEに停止を要求します。近接アーム目標は0.4秒、EE指令は0.6秒の期限を持ち、期限切れで保持します。`r`による異常解除と`s`による再開は別操作です。終了はLaunch全体をCtrl+Cで停止してください。

巡回と組み合わせる場合は、新Launchに `mode:=navigation start_crawler:=true start_lidar:=true start_navigation:=true start_rviz:=true` を追加します。既存の巡回設定を `config_file:=.../patrol_approach.yaml`、追従設定を `tracking_config:=.../vision_xy_tracking.yaml` で指定できます。初期位置指定などのNavigation手順は `PATROL_FULL_EXPERIMENT_ja.md` を参照してください。

## ノードと制御権

| 実行名 | 処理 |
|---|---|
| `vision_service_realtime` | D405を開き、RGB・位置合わせ済み深度・内部パラメータ・マスク・熟度を同じ撮影時刻で配信 |
| `grab_patrol_supervisor` | 巡回と房接近を管理し、実測停止後に`GRABBING`へ移行 |
| `arm_grab_tracker` | CANのq1/q2、Dynamixelのq3、Y/Zを所有。近接中はY保持、各セグメントでZ補正後に平面アームを移動 |
| `ee_grab` | ID02ロールとID03・04左右指の位置・電流を監視し、開き・把持・保持を処理 |
| `grab_harvest` | 対象果選択、果径推定、指間隔、進入・再観測・引き戻し・放果の状態機械 |

U2D2を開くのは`arm_grab_tracker`内のCAN混在バックエンドです。`ee_grab_pkg.transport.SharedDxlServer`が同じポートをロックしてEE通信を処理し、EEノードはローカルソケット経由で要求します。EEへの指令はID02～04に限定し、ID05はアーム経路から操作します。新Launchは`can_mixed`と`sim`に対応します。

EE単体の調整時には、アームLaunchを終了してから次の通信所有ノードを使用できます。

```bash
ros2 run arm_controller_pkg ee_grab_bus --ros-args \
  -p tracking_config:=$HOME/hibikino_toms_ws/src/vision_pkg/config/vision_xy_tracking.yaml
# 別端末。通信と状態監視を開始し、明示的なenable/move要求を待つ。
ros2 run ee_grab_pkg ee_grab --ros-args -p backend:=shared
```

`/ee_grab/command`はJSONを入れた`std_msgs/String`です。`ee_boot`は直近の状態通知にある`boot`をそのまま返し、`stamp`は現在ROS時刻の秒、`token`は動作ごとに新しい文字列、`op`は`enable / move / grasp / stop`、`degrees`は`[ID02,ID03,ID04]`のサーボ角です。継続動作では期限内に最新時刻付きで再送します。`/ee_grab/state`の同じtokenの`done`で実測完了を確認します。サーボの電流制限付き位置制御モードへの準備はenable時に行います。必要なモード変更にトルクOFFが必要な場合は理由を返します。

## 動作フロー

1. 既存の接近完了判定と実測停止を通過すると、統括ノードがアーム制御を`GRAB`へ引き渡します。
2. 同じ房の枠内にある熟果を手前から評価します。マスク内の近距離深度クラスタを使って球面を当てはめ、手前面、中心、直径、残差を求めます。無効深度と背景の混入は保留理由になります。
3. CAD断面から、把持深さにおける内面間隔が果径＋`opening_margin_m`（現在10 mm）になる左右角を求めます。クッションは左右それぞれ約5 mmとして扱います。閉じても届かない小果には、別の把持深さを調べます。狙う高さは推定果実中心に `grasp_z_offset_m`（現在は上へ5 mm）を加えます。

把持指令後、左右指の電流が両方 `contact_current_ma` を `contact_confirm_sec` 以上超えた場合だけ負荷検出ありとして引き戻します。指が閉じ位置まで達しても両側の負荷が検出されない場合は、`grasp_no_contact_retries` 回まで開き直し、Zを `grasp_retry_lift_m` だけ上げて再把持します（既定は1回、5 mm）。再試行を使い切った場合やZ上限を超える場合は引き戻さず `BLOCKED` になります。EEの状態には左右別の `contact` と電流値が含まれます。過電流・通信異常は再試行対象にせず停止します。

把持負荷が確認された後は点群による干渉判定を行わず、進入方向を逆に `retreat_initial_pull_m`（既定50 mm）だけ一つの目標姿勢へ引き戻します。進入逆方向のY成分は、分担できる場合にYステージを使います。状態ログには後退量と進入開始姿勢へ復帰したときの誤差を出します。引き戻しの時間上限は `retreat_timeout_sec`（既定360秒）です。逆運動学、関節可動域、モーター保護、通信監視は維持します。
4. ヨー候補とロール候補について、IK、両指、サーボ、本体、カメラの経路を調べます。指と本体の干渉判定用のトマト点群は、房への接近を終えて静止した後の観測から登録します。選択した画像では検出番号、別の画像では登録した3D表面との一意な対応で把持対象のマスクを除外します。深度欠損や画面外の領域は、この判定では通過できます。進入経路はYステージ込みの `tracking_base` で補間し、IKの入力だけアーム基準に戻します。
5. 進入候補が成立しなければ、同じ果実の3D中心を基準に正面から＋20°、－20°の視点を順に調べます。視点移動の経路も干渉判定を通します。
6. 進入中は同じ果実の3D位置を対応付け、限定された移動量で後続目標を補正します。遮蔽時の見かけの果径縮小では指を閉じません。画像・対象・通信が無効になれば保持します。
7. 到達後、左右指を個別の電流で接触判定します。片側が接触したらその指を保持し、両側の確認を待ちます。
8. 把持前に、進入と逆向き50 mmの引き戻しと、放果後に進入開始姿勢へ直接戻る動作を計画します。Yステージの移動は各区間につき単一の目標位置を使います。
9. 引き戻した位置でID05を放果角265°（q3関節座標で約85°）へ回し、指を開いて放果します。開放完了後にヨーを放果前の角度へ戻し、続いて保存した関節・Y・Zの進入開始姿勢へ一回の目標指令で戻ります。Yステージが進入開始位置へ戻るのは放果とヨーの復帰が完了した後です。
10. 揺れの待機後、局所地図を更新して次の露出した熟果を調べます。処理済み対象を近接位置で記憶し、同じ対象への即時再試行を抑えます。終了・保留後の`c`で既存の復帰・巡回再開へ進みます。

離脱は電流や閉じ指令だけから確定しません。現在の結果には`detachment: unconfirmed`を記録し、観測できる熟果の欠如も「房全体に熟果なし」と断定しません。

## 設定

`ee_grab_pkg/config/grab.yaml`で左右・ロールの限界、速度、加速度、許容角度、接触電流、最大電流、電流超過時間、ストール時間、目標到達時間を設定します。

`vision_pkg/config/grab_harvest.yaml`でカメラ高さ110mm、下向き20°、クッション厚5mm、把持深さ、果径範囲、開き余裕、深度支持率、位置・干渉余裕、視点候補、再観測回数、放果角（ID05サーボ角）などを設定します。

新Launchは追従設定の有効コピーを作り、カメラ光学中心がJ3の真上になるようFKのLink4を差し引いた並進と、下向き20°の回転を適用します。q3はサーボ85～275°、関節角ではトリム0なら－95～95°です。有効設定は起動ログの`/tmp/*_grab_tracking.yaml`に表示されます。

CADでは指のホーン中心間が約28.976mm、指板厚4mmです。把持深さによって内面間隔が変わります。`j3_to_horn_m`はCADのコネクタ取付面を基準にした暫定値で、光学中心と実接触面を使った校正が必要です。CADはクッションを含む実機の誤差を完全には表しません。EE本体はCADから取った部品ごとの外接箱を使います。アームリンク・クローラ全体の衝突モデルは含みません。

実機の自動進入には`calibration_valid`、電流による把持にはEE設定の`force_calibration_valid`、放果には`release_calibration_valid`を用います。初期値はfalseです。単にtrueへ変更せず、次を測定して設定してください。

- 画像と実測関節角で投影した左右指が一致するカメラ・把持面変換と、その位置誤差。
- ダミー果に対する左右の接触電流、保持電流、圧縮量、連続通電時の温度。
- 果実を持った状態での引き戻し経路と、その終点でID05を放果角へ回したときのネットとの位置関係。

進入中に同じ果実が前回の推定から `maximum_correction_m`（現在4 mm）を超えてずれた場合は、開き余裕に `moving_opening_extra_m`（現在5 mm）を加えます。現在の設定では果径＋15 mmです。開く動作と補正した残りの経路を干渉判定に通し、指の実測到達と最新の果実観測を確認して進入を続けます。

直前の観測または現在の進入計画を作ったときの果実中心から `maximum_fruit_shift_m`（50 mm）を超えてずれた場合と、対象を確認できない状態が `entry_reobserve_timeout_sec` 続いた場合は、通過済みの目標姿勢を逆順にたどって進入開始姿勢へ戻ります。静止後に最新の観測を使い、最後に推定した果実中心から `replan_target_gate_m`（既定20 mm）以内に候補が一つだけある場合に再計画します。再計画による進入のやり直しは `maximum_entry_replans`（既定2回）までです。

## 診断と保存

| トピック | 内容 |
|---|---|
| `/grab/overlay` | RGB、果実番号、熟度、果径と手前面、青色クッション輪郭、計画指形状 |
| `/grab/state` | サイクル、状態、保留理由、果実ID、経路、指角、最小隙間、処理果数 |
| `/grab/timing` | 統括処理タイマーの周期・実行時間と、画像登録、点群融合、解析ジョブ、軌道確認、追従補正、画像描画などの所要時間 |
| `/grab/motion_state` | アームセグメントの実測完了・エラー |
| `/ee_grab/state` | 各軸角度、電流、接触・完了、保持理由 |
| `/patrol/state` | 既存の巡回、房接近、制御権、クローラ停止確認 |

```bash
mkdir -p ~/hibikino_toms_ws/grab_records
ros2 bag record -o ~/hibikino_toms_ws/grab_records/trial_01 \
  /grab/state /grab/overlay /grab/motion_state /ee_grab/state \
  /patrol/state /patrol/tracker_state /arm_xy/diagnostics \
  /harvest_hook/input/rgb /harvest_hook/input/depth \
  /harvest_hook/input/camera_info /harvest_hook/input/detections /tf /tf_static
```

収穫LaunchのコンソールログとROS bagを同じタイムスタンプでまとめて保存する場合は、ワークスペース直下から次を実行します。起動後のLaunch引数はそのまま追加できます。

```bash
cd ~/hibikino_toms_ws
./scripts/record_grab_harvest.sh
# 例: 実機カメラで起動する場合
./scripts/record_grab_harvest.sh mode:=stationary
```

`records/grab_harvest_<日時>.log`にノードログ、`records/grab_harvest_<日時>_bag/`にROS bag、`records/grab_harvest_<日時>_rosbag.log`に記録側ログ、`records/grab_harvest_<日時>_tegrastats.log`にJetsonのCPU・GPU・メモリ帯域・温度などが保存されます。bagには`/grab/timing`を含みます。停止は端末でCtrl+Cです。bagの保存完了表示まで待ってください。

`records/grab_harvest_<日時>_sweep.log`に、計画処理ごとの干渉判定件数と棄却内訳を保存します。棄却時は経路点番号、指または本体、最短距離と必要距離（mm）、双方の点（`tracking_base`、m）、トマトの撮影時刻とその画像内の検出番号を確認できます。実行中はLaunchログの `SWEEP_DIAG=`、bagでは `/rosout` にも同じ情報が入ります。

`/grab/timing`は通常50ms周期でJSONを発行します。`total_ms`はタイマーコールバック全体、`interval_ms`は前回コールバックからの実時間です。`steps_ms`には画像登録、ロボット点群除去、点群融合、非同期解析・軌道確認の完了処理、追従中の対象更新、overlay生成・配信などを分けて記録します。非同期ジョブ中は`async_job`と`async_job_age_ms`が進み、完了時には`analyse_wall_ms`または`sweep_wall_ms`が記録されます。100msを超えるコールバック実行または周期遅延は警告ログにも出します。監督ノードの状態期限は0.8秒なので、記録中にこの周期を超えた場合は、その直前の`/grab/timing`とLaunchログを照合してください。

単独で確認する場合:

```bash
ros2 topic echo /grab/timing
```

## 2026年11月26日の確認

記録はワークスペース直下の`grab_trials_20261126`です。

- 5パッケージのビルドと新Launchの実機起動を確認しました。自動開始はfalseで、D405の認識は約11～12fpsでした。
- EEの3軸を現在位置から各2°以内で動かしました。右指は約193.45°から191.51°へ、ロールは約174.11°から175.96°へ、左指は約181.41°から179.38°へ追従しました。最終状態はトルクを維持した位置保持です。指には電流上限約80mAを使用しました。最初の試験では実測最高速度が5.50°/秒となり、予告した3°/秒を超えました。Profile Velocityの換算を修正し、2°の往復で最高2.748°/秒を再確認しました。
- ID05へ駆動指令を送らず、EEとq3の共有ポート読取りを測定しました。1組の平均は約51.3ms、最大約130.4msで、ID05のトルクは0でした。10Hz制御では周期超過を診断で監視する必要があります。
- 固定した果実は推定直径約55.8mm、手前面約159mm、赤色率約0.196でした。熟度しきい値0.60で未熟判定でした。
- 青色クッションの3D点とCADの位置合わせでは、暫定取付値に対して約＋6.9、－5.5、－6.1mmの補正が得られました。残差中央値約1.8mm、95パーセンタイル約4.5mmでした。この1姿勢の結果は完全なハンドアイ校正の代わりにはできません。
- 実果の自動把持、引き離し、放果、密集房での連続収穫は未検証です。把持電流と放果経路の校正も未完了です。

既存の巡回テストを含む47件が通過しました。テストは次のコマンドで実行できます。

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q \
  src/vision_pkg/test/test_grab.py src/harvest_task_pkg/test/test_patrol.py
```

別ROSドメインでEEノードの模擬実行を行い、enable、実測角による移動完了、左右接触、指令期限切れによる保持を確認しました。模擬房接近の配置を下向き20°に合わせ、接近完了→GRABBING→進入空間未確認によるBLOCKED→c→RETURNING→PATROLを確認しました。Zの正常値文字列NONEを異常扱いしていた引き継ぎ時の判定も修正しました。近接収穫全体の正常完走は未検証です。

Dynamixelの電流単位と制御モードはメーカー資料に基づきます。[XM430-W350](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/)、[XM540-W270](https://emanual.robotis.com/docs/en/dxl/x/xm540-w270/) を参照してください。

## 主な変更ファイル

- `src/ee_grab_pkg/ee_grab_pkg/node.py`、`transport.py`、`config/grab.yaml` に把持EE制御と共有通信を追加しました。
- `src/vision_pkg/vision_pkg/grab/` の `node.py`、`geometry.py`、`planner.py`、`settings.py`、`supervisor.py` に認識・幾何・経路・状態機械を追加しました。
- `src/vision_pkg/launch/vision_grab_harvest.launch.py`、`config/grab_harvest.yaml` を追加しました。
- `src/arm_controller_pkg/arm_controller_pkg/arm_controller_grab_tracker.py`、`grab_bus_node.py` を追加し、`modules/can_mixed_backend.py` に共有通信とUART排他を追加しました。
- `src/my_nav_package/launch/patrol_approach.launch.py` に新方式の選択を追加しました。
- `arm_controller_patrol_tracker.py` と `modules/patrol_vision.py` に近接工程の制御モードを追加しました。
- `vison_sevice_realtime.py` は熟度を画像共有パケットにも含める順序へ変更しました。
- 関連する `setup.py`、`package.xml` と `test/test_grab.py` を更新しました。
