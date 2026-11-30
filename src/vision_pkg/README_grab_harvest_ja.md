# 2本指EEによる房接近後の近接収穫

`vision_grab_harvest.launch.py` は、既存の房接近から2本指EEへ引き継ぐ構成です。初期値は模擬バックエンドです。実機ではID02がXM540-W270、ID03・04・05がXM430-W350として応答することを確認しました。

このLaunchはD435の房探索、D405への粗位置合わせ、D405の再検出・追従、その後の近接収穫を一つの監督状態機械でつなぎます。旧 `vision_service_d435` は起動せず、`vision_service_realtime` だけがD405とD435を開きます。同じYOLOモデルを共有し、巡回中はD435を設定周期で推論、D405への粗位置合わせ後はD405の推論へ切り替えます。

## D435探索からD405粗位置合わせ

実カメラのときは、統合Launchが以下の順で処理します。

```text
PATROL
  D435で熟果を含む房候補を選択（中央ROI・複数フレーム・有効な深度が必要）
  → STOPPING_BASE（候補IDを固定し、Nav2キャンセルと実測停止を確認）
  → COARSE_ALIGNMENT（D435の房代表3D点へD405を向け、XY約300mm手前・房中心より50mm上へ）
  → D405_ACQUIRE（D405自身で熟果を再検出・安定選択）
  → APPROACH（従来のD405画像追従）
```

D435はシリアル `827312071693`、640×480@30fpsを使います。推論周期は既定5Hzです。D435のRGB・整列深度から各検出果実のマスク深度を取り、カメラ光学座標を `tracking_base` へ変換して、房内の有効な果実点の中央値を代表点とします。D435座標にはZ=5mmのZ原点から524.5mm上という取付値を使い、Yステージに追従する現在のY位置を加えます。Y位置が未原点化・古い場合、そのフレームの3D点を候補選択に使いません。

D435とD405の検出IDは照合しません。粗位置合わせ後、D405の独立した検出安定判定を待ってから追従を始めます。D435対象を見失った場合、Nav2停止中に別IDへ自動で切り替えず、現在の対象を保留または異常結果として扱います。D405の安定した熟果候補が20秒以内に得られなければ探索姿勢へ戻ります。

粗位置の初期値は `src/harvest_task_pkg/config/patrol_approach.yaml` の `scout_camera` にあります。

| 設定 | 既定値 | 意味 |
|---|---:|---|
| `serial_number` | `827312071693` | D435のシリアル番号 |
| `mount_translation_tracking_m` | `[0, 0, 0.5295]` | Z=5mm原点からのZ=524.5mmをtracking_baseへ換算した光学中心 |
| `mount_pitch_down_deg` | `20` | D435の下向き取付角 |
| `inference_rate_hz` | `5` | D435推論・房追跡の周期 |
| `d405_standoff_xy_m` | `0.30` | D435粗位置合わせでD405光学原点を房代表点から約300 mmに置く距離 |
| `d405_height_above_target_m` | `0.05` | D405光学原点を房代表点より上げる量 |
| `coarse_timeout_sec` | `90` | 粗位置合わせの上限時間 |

カメラ間の位置関係は、申告された取付寸法と既存の `camera_to_end_effector`、Link4、D405の深度原点オフセットを用いて計算します。外部校正を追加測定した値ではないため、初回はアームを動かさない模擬確認の後、低速・短い移動で実機の視野を確認してください。状態・採用点は `/patrol/state` の `d435_scout`、生の房候補は `/patrol/scout_scene` で確認できます。`scripts/record_grab_harvest.sh` はこのトピックもbagへ記録します。


房探索から300 mmの粗位置合わせが完了するまではD435で推論します。粗位置合わせ完了後はD405に切り替え、`vision_xy_tracking.yaml` の `target.desired_distance_m`（現在200 mm）まで追従し、収穫用の観測を続けます。CUDA使用時は各カメラの推論にFP16を適用します。探索に戻ると、記憶したD435の房位置ごとに、照合半径内で最も近い房を1つ除外してから、残りの候補を評価します。

実機カメラを使い、自動開始せずに起動する例:

```bash
cd ~/hibikino_toms_ws
./scripts/record_grab_harvest.sh d435_scout_enabled:=true
# MP4も保存する場合。映像はrecords/grab_harvest_<時刻>_camera.mp4へ保存。
./scripts/record_grab_harvest.sh --record-video d435_scout_enabled:=true
```

この起動スクリプトは `backend:=can_mixed synthetic_camera:=false auto_start:=false show_window:=true` を設定します。カメラ表示は1つのウィンドウにまとめ、D435探索中はD435、その後はD405を表示します。把持計画中は、手先の指先障害物サンプルを紫点で重ねます。`--record-video`を付けると、同じ表示フレームをMP4へ記録します。固定ベースの試験では別端末から停止確認サービスを呼び、キー操作を起動して`s`を押します。

```bash
source /opt/ros/humble/setup.bash
source ~/hibikino_toms_ws/install/setup.bash
ros2 service call /patrol/confirm_stationary std_srvs/srv/Trigger '{}'
ros2 run harvest_task_pkg patrol_keys
```

操作クライアントで`f`を押すと `/patrol/confirm_stationary` を呼びます。固定・停止を確認してから`f`、続けて`s`を押してください。`f`は操作者による固定確認を登録するだけで、台車を停止・リセットする指令ではありません。完全な移動ありの試験では、Navigation/LiDAR/クローラを使用する前にその起動オプションと安全範囲を別途確認してください。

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
| `vision_service_realtime` | D405とD435の画像を1つの画面に切り替えて表示し、追従情報・紫色の指先障害物点・任意のMP4録画を担当 |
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
3. 新しい直動指モデルから、現在のロール角に沿ったロバストな3Dマスク径＋`opening_margin_m`（現在5 mm）になる左右角を求めます。把持高さは推定果実中心（赤道付近、既定オフセット0 mm）です。旧フック用CAD/STLや本体外形は要求しません。

把持指令後、左右指の電流が両方 `contact_current_ma` を `contact_confirm_sec` 以上超えた場合だけ負荷検出ありとして扱います。把持確認は `grasp_stable_sec`（1秒）継続します。閉じ位置まで達しても負荷が検出されない場合は、初回を含む最大5回（`grasp_no_contact_retries: 4`）まで開き直して再試行します。房中心から50 mm以内ならZを上へ10 mm、離れていればYステージを止めたままX/Zの合成方向へ10 mm補正します。再試行後も負荷がなければソフトウェア角度上限まで閉じた結果を「把持未確認」と記録し、退避と放果シーケンスを続けます。過電流・通信異常は再試行対象にせず停止します。

進入は「Yステージ停止の新しいテレメトリ確認 → 実測関節角とYを保持したZ移動 → Zの実測停止 → Z停止後に撮影した新しいRGB-D画像でXY経路を再計画・再確認 → XY進入」の順です。Zの移動経路は点群で認証しません。把持処理後は点群による干渉判定を行わず、実際の進入方向を逆に `retreat_distance_m`（50 mm）だけ一つの目標姿勢へ引き戻します。続いてYステージを動かさず、アームだけでQ1方向へ最大 `retreat_q1_distance_m`（100 mm）引きます。到達できない場合は到達できる距離に短縮します。退避後、手先全体のYawを探索姿勢と同じ90度にしてEEを開き、保存した進入開始姿勢へ戻ります。引き戻しの時間上限は `retreat_timeout_sec`（既定360秒）です。逆運動学、関節可動域、モーター保護、通信監視は維持します。
4. ヨー候補とロール候補について、IK、角度限界、両指先の経路を調べます。干渉判定用の点群は、房への接近を終えて静止した後の観測から登録します。把持対象だけを除外し、別の画像では登録した3D表面との一意な対応を要求します。深度欠損や画面外の領域は未知として通行可能です。進入経路はYステージ込みの `tracking_base` で補間し、IKの入力だけアーム基準に戻します。
5. 進入候補が成立しなければ、同じ果実の3D中心を基準に正面から＋20°、－20°へ視点を移し、各位置で再観測します。角度は`vision_grab_harvest.yaml`の`harvest.reobserve_angles_deg`、回数上限は`harvest.maximum_reobservations`で設定します。視点移動の候補計画時も指先干渉を評価します。別視点を試しても候補がなく、軸とEEの状態が正常なら、EEを初期角へ戻して`TRUSS_SKIPPED`を通知します。統括ノードはこの房を今回の探索済みとして記憶し、Y/Z原点復帰と探索姿勢への実測復帰後に次の探索を再開します。対象中心がない場合も別視点を計画できないため同じ復帰経路へ進みます。
6. 進入中は同じ果実の3D位置を対応付け、限定された移動量で後続目標を補正します。遮蔽時の見かけの果径縮小では指を閉じません。画像・対象・通信が無効になれば保持します。
7. 到達後、左右指を個別の電流で接触判定します。片側が接触したらその指を保持し、両側の確認を待ちます。
8. 把持前に、進入と逆向き50 mmの退避、続くアーム単独のQ1方向最大100 mm移動、放果後に進入開始姿勢へ直接戻る動作を計画します。各区間は単一の目標位置です。
9. 手先全体のYawが90°となるようq3を調整してから指を開きます。その後、保存した進入開始姿勢へ一回の目標指令で戻ります。
10. 揺れの待機後、局所地図を更新して次の露出した熟果を調べます。`harvest.no_ripe_confirm_frames`で指定した数の異なる撮影フレーム（統合設定の既定値は5）で熟果なしが続くか、房あたりの進入上限10回に達すると、EEを初期角に戻して統括ノードへ軸復帰を要求します。房内で次の果実を取る間は進入開始姿勢へ戻ります。房を離れるときはY原点、Zの取り直し、探索姿勢への実測到達を確認してから、移動ありでは保存したNav2目標、移動なしではその場の探索へ戻ります。

離脱は電流や閉じ指令だけから確定しません。現在の結果には`detachment: unconfirmed`を記録し、観測できる熟果の欠如も「房全体に熟果なし」と断定しません。

## 設定

`ee_grab_pkg/config/grab.yaml`で左右・ロールの限界、速度、加速度、到達許容角度、通常の整定時間、把持確認時間（1秒）、接触電流、最大電流、電流超過時間、ストール時間、目標到達時間を設定します。

統合Launchで使う設定は`vision_pkg/config/vision_grab_harvest.yaml`です。`harvest`節でQ1基準のカメラ光学原点Z=-26mm、下向き20°、指長70mm、直線時の先端内面間隔28mm、果径範囲、把持深さ、開き余裕5mm、深度支持率、先端干渉余裕3mm、再試行回数・移動量、50mm退避、Q1方向の最大100mm移動、放果角（ID05サーボ角）、熟果なし確認フレーム数、別視点の角度と回数を設定します。Launchが各節を`grab_harvest`などのノード別設定へ展開します。

二本指収穫Launchは追従設定の有効コピーを作り、FKのLink4を差し引いてD405の位置をJ3基準に換算します。既定の取付は高さ−26 mm、深度原点が画像左へ9 mm、下向き20°です。D405のTFと近接時の再観測はこの取付設定を使います。q3は関節角−175～+175°、ID5の単回転モーター角は5～355°です。有効設定は起動ログの`/tmp/*_grab_tracking.yaml`に表示されます。

候補生成時の干渉形状は指先だけの1×1×3mm直方体で、障害物は把持対象以外の登録済みトマト・peduncle・main-stemに限ります。未知領域は通行可能として扱います。`j3_to_horn_m`とカメラ外部パラメータはユーザーが提示した取付寸法を使い、実機手先・カメラの再校正は未実施です。進入後の開口補正、把持、退避では点群干渉判定を繰り返しません。

現在の `grab_harvest.yaml` と `ee_grab_pkg/config/grab.yaml` では `calibration_valid`、`force_calibration_valid`、`release_calibration_valid` がtrueです。これは設定値が存在することを示し、今回の変更後寸法で実機校正済みであることは意味しません。実果へ進む前に次を実測してください。

- 画像と実測関節角で投影した左右指が一致するカメラ・把持面変換と、その位置誤差。
- ダミー果に対する左右の接触電流、保持電流、圧縮量、連続通電時の温度。
- 果実を持った状態での引き戻し経路と、その終点でID05を放果角へ回したときのネットとの位置関係。

進入中に同じ果実が前回の推定から `maximum_correction_m`（現在4 mm）を超えてずれた場合は、開き余裕に `moving_opening_extra_m`（現在5 mm）を加えます。果径の更新は前回値から急に小さくならないよう制限し、遮蔽でマスクが小さく見えても開口を狭めません。開口を調整して補正した経路を続けますが、初期候補選択後は点群による干渉判定を再実行しません。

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

ID2のロールはXM540-W270です。メーカー仕様の無負荷速度は12Vで30rpm（180°/s）ですが、これは実機機構を載せたときの速度保証ではありません。2026年11月29日の記録では、ソフト指令8°/sに対し実測は約6.5°/sで、10°の追従誤差上限に達しました。Profile Velocityの1段は1.374°/sなので、共有通信側は要求速度を下回らないよう段数を切り上げます。統合設定は6°/sとし、記録された実測速度に追従余裕を持たせています。実機での再確認後、必要なら再調整してください。

## 主な変更ファイル

- `src/ee_grab_pkg/ee_grab_pkg/node.py`、`transport.py`、`config/grab.yaml` に把持EE制御と共有通信を追加しました。
- `src/vision_pkg/vision_pkg/grab/` の `node.py`、`geometry.py`、`planner.py`、`settings.py`、`supervisor.py` に認識・幾何・経路・状態機械を追加しました。
- `src/vision_pkg/launch/vision_grab_harvest.launch.py`、`config/grab_harvest.yaml` を追加しました。
- `src/arm_controller_pkg/arm_controller_pkg/arm_controller_grab_tracker.py`、`grab_bus_node.py` を追加し、`modules/can_mixed_backend.py` に共有通信とUART排他を追加しました。
- `src/my_nav_package/launch/patrol_approach.launch.py` に新方式の選択を追加しました。
- `arm_controller_patrol_tracker.py` と `modules/patrol_vision.py` に近接工程の制御モードを追加しました。
- `vison_sevice_realtime.py` は熟度を画像共有パケットにも含める順序へ変更しました。
- 関連する `setup.py`、`package.xml` と `test/test_grab.py` を更新しました。
