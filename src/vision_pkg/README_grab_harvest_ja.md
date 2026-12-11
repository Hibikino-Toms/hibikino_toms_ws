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

D435での房探索とD405での再検出の採択範囲は、`vision_grab_harvest.yaml` の `patrol.selection.d435_roi_ratio` と `patrol.selection.d405_roi_ratio` でそれぞれ調整できます。順番は画像に対する左・上・右・下の比率です。各画面に使用中の採択範囲を表示します。従来の `selection.roi_ratio` だけを指定した設定では、その範囲を両カメラに適用します。

`patrol.selection.d435_max_distance_m` はD435の光学中心から房の代表3D点までの直線距離の上限です。統合設定では900 mm以上を採択候補から外します。観測した距離は `/patrol/scout_scene` の各房の `scout_distance_m` に出ます。

`vision_grab_harvest.yaml` の `tracking.ripeness` が共通の熟度設定です。D405は `tracking.ripeness.calyx_filter` にある調整値を使い、D435は `tracking.d435_ripeness.calyx_filter` でヘタ除外条件を指定します。`record_grab_harvest.sh` と、`config_file` を省略した `vision_service_realtime` のD405・D435単独起動にも適用されます。

除外した画素は画像に水色の輪郭で表示し、診断に `calyx_excluded_pixels` と `score_before_calyx_filter` を出します。各カメラの `calyx_filter.component_diagnostics` を `true` にすると、`/vision/servo_diagnostics` の `tomato_ripeness` に緑の連結領域ごとの形状と棄却理由も出ます。

D435とD405の検出IDは照合しません。粗位置合わせ後、D405の独立した検出安定判定を待ってから追従を始めます。D435対象を見失った場合、Nav2停止中に別IDへ自動で切り替えず、現在の対象を保留または異常結果として扱います。D405の安定した熟果候補が20秒以内に得られなければ探索姿勢へ戻ります。

D405では熟果が1個でも接近候補になります。追従中の果実は撮影時刻のアーム姿勢で3D位置をそろえ、`patrol.scout_camera.d405_locked_reacquire_sec` と `d405_locked_gate_m` の範囲で同じ果実を再照合します。対象が見えない間は保持します。同じ果実の新しい有効深度が取れたら、`tracking.target.image_approach.depth_confirm_window_sec` 内の観測も使って深度制御を再開します。速度上限は `depth_control_max_speed_m_s`、到達許容差は `patrol.arrival` で調整します。

`patrol.selection.d405_retarget` を有効にすると、元の果実が戻らない場合に、実測停止後に確認した近くの別の熟果へ追従を切り替えます。距離の基準は最初に追従した房の3D位置で、統合設定では半径100 mm、同じ房で最大2回です。切り替えの記録は `/patrol/navigation_event` の `d405_ripe_fruit_retarget` で確認できます。

`patrol.selection.stop_approach_limit` は一つの停止地点で接近する房の回数を制限します。統合設定では、新しい房を採択して停止要求を出すたびに1回と数え、最大2回です。D405で房内の果実を切り替えた場合は、同じ接近として扱います。移動ありでは上限後に探索姿勢へ復帰し、復帰地点から `/odom` のXY変位が0.4 mに達すると、その時点の検出から採択を再開します。走行中も検出と検出の安定判定は続きます。固定モードでは上限後に `/patrol/start` または `s` で次の2回を開始します。回数と変位は `/patrol/state` の `stop_approach_limit` に表示されます。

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

D435から切り替えた後、画面端などの条件で房を採択できなくても、D405の採択枠に熟果の中心が1個以上あればZだけを上げて探索します。`d405_z_search_speed_m_s` が上昇速度、`z_tracking.max_position_m` が上限です。途中で房が候補になれば停止後に再確認し、採択して追従へ移ります。

固定した台車で、実機カメラを使って探索開始を待つ例です。

```bash
cd ~/hibikino_toms_ws
./scripts/record_grab_harvest.sh d435_scout_enabled:=true
# MP4も保存する場合。映像はrecords/grab_harvest_<時刻>_camera.mp4へ保存。
./scripts/record_grab_harvest.sh --record-video d435_scout_enabled:=true
```

スクリプト起動後にアーム・Y・Z・EEを初期化し、探索姿勢と入力の準備がそろうと `READY_TO_START` を表示します。固定台車モードは物理的に固定した台車で使います。`--nav2` では実測停止、巡回経路、Nav2、地図上の自己位置がそろうまで準備待ちです。自己位置はRVizの **2D Pose Estimate** で設定できます。

`READY_TO_START` を確認してから、別端末で既存の開始サービスを送ります。

```bash
source /opt/ros/humble/setup.bash
source ~/hibikino_toms_ws/install/setup.bash
ros2 service call /patrol/start std_srvs/srv/Trigger '{}'
```

キー操作では `patrol_keys` の `s` でも開始できます。準備中の開始要求は予約されません。待機理由は `/patrol/state` の `preparation_blockers` に出ます。`prepare_on_launch:=false` で従来の手動初期化を使う場合は、固定台車モードで先に `/patrol/confirm_stationary` を送ります。

### 異常停止からの復旧

`record_grab_harvest.sh` で起動した構成は、次の1コマンドで復旧できます。既存のLaunchと記録を終了してから、直前の起動引数で一度だけ起動し直します。アーム・Y・Z・EEが初期化され、実測で `READY_TO_START` に達すると、`--resume` を付けた場合は巡回・探索の開始要求を送ります。

```bash
./scripts/record_grab_harvest.sh --recover --resume
```

`--recover` だけなら、準備完了後に開始要求を待ちます。起動記録がまだない場合は、`--recover --resume` の後ろに通常の起動引数を指定してください。全体を起動し直すので、Nav2ではRVizで現在位置を設定してから `READY_TO_START` になります。巡回はYAMLの経路から始まります。非常停止やモータードライバーのアラームが残る場合は、実機側で原因を除き、解除してから復旧コマンドを使います。初期化が再び `FAULT` になった場合は、その理由を表示して開始を保留します。

Y軸の `HOME_SWITCH_RELEASED_BEFORE_SETTLE` も `--recover` で解除できます。下限スイッチが解除され、軸が停止・駆動無効の状態を確認してからFaultを解除し、その後に通常の原点復帰を行います。

運転中の `NO_SPEED_PULSES` では、台車・アーム・Z・EEを停止してY軸の復旧要求を待ちます。
Y駆動部の電源や配線、移動範囲を確認し、`/patrol/state` の `tracker.y_recovery_ready` が `true` になったら実行します。

```bash
ros2 service call /patrol/recover_y std_srvs/srv/Trigger '{}'
```

停止状態で異常を解除し、最大400 msまたは12パルスでYのジョグ出力を止めます。停止後の惰走分も計数します。
SPEEDパルスが確認できた場合はY原点を取り直し、探索姿勢へ戻ります。運転中に中断した場合は探索を自動で再開し、初期準備中の場合は開始要求を待ちます。
起動前に同じ異常が残っている場合は、次の明示オプションでYのジョグを実行し、確認後に通常の初期化を起動します。

```bash
./scripts/record_grab_harvest.sh d435_scout_enabled:=true recover_y_no_speed_on_startup:=true
```

カメラ画面はD435探索中はD435、その後はD405に切り替わります。把持計画時は指先の干渉確認点を紫で重ねます。`--record-video` を付けると表示フレームをMP4へ記録します。

## 起動と操作

二指収穫の起動には MoveIt 2 Humble の軌道処理が必要です。新規環境ではビルド前に `sudo apt install ros-humble-moveit-core pybind11-dev python3-dev` を実行します。MoveIt 2 が探索姿勢・房追従・視点移動・退避・放果姿勢・復帰の関節軌道を時間付けします。最終進入も同じ軌道処理で時間付けします。進入経路の形状、画像補正、把持前の実測停止確認を収穫ノードが管理します。Q1〜Q3の通信・実測到達・停止はアーム制御ノードが担当します。

```bash
cd ~/hibikino_toms_ws
source ~/yolo26_env/bin/activate
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select toms_moveit_trajectory ee_grab_pkg arm_controller_pkg vision_pkg harvest_task_pkg my_nav_package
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

### 直進・後退で巡回する

```bash
./scripts/record_grab_harvest.sh --straight
```

統合 YAML の `patrol.navigation.straight_patrol` にある `distance_m`（片道距離）と `speed_m_s`（速度指令）を使います。前進指令 0.158 m/s での実機速度は約 0.069 m/s（LiDAR計測）でした。減速時の指令の下限は、前進が `min_forward_command_m_s`、後退が `min_reverse_command_m_s` です。距離をその起動だけ変える場合は `straight_distance_m:=3.0` を指定します。

`READY_TO_START` を確認してから、`patrol_keys` の `s` または `/patrol/start` で開始します。統合 YAML の `start_direction: 1` で前進から、`start_direction: -1` で後退から始まります。片道の設定距離に達したら停止を確認し、反対方向に走って起点に戻ります。起動時だけ方向を指定するには `straight_start_direction:=-1` を追加します。房に接近する間は停止し、探索姿勢に戻ると中断した区間を再開します。Nav2 で巡回する場合は `--nav2` を使います。

角度は `/livox/imu` を優先し、IMU が受信できない間は `/odom` の角度を使います。LiDAR を起動せずに使うには `start_lidar:=false` を追加します。オドメトリが途絶えた場合は停止し、`r` で解除した後に `s` で再開します。オドメトリが届いている間は、移動量が増えなくても現在の区間の指令を出し続けます。別起動のガードを使う場合は、ガードが遮断を解除すると巡回がその区間から再開します。距離はクローラのオドメトリで測定します。往復区間は前後ともに障害物のない場所を使ってください。

クローラだけで試す場合も同じ統合 YAML を読みます。他のクローラ起動を終了してから次を実行し、起動ログで片道距離を確認します。

```bash
ros2 launch my_nav_package straight_patrol.launch.py
# 別端末で操作
ros2 service call /straight_patrol/start std_srvs/srv/Trigger '{}'
ros2 service call /straight_patrol/stop std_srvs/srv/Trigger '{}'
# 異常停止の解除。解除後に改めて start を呼びます。
ros2 service call /straight_patrol/clear_fault std_srvs/srv/Trigger '{}'
```

## ノードと制御権

| 実行名 | 処理 |
|---|---|
| `vision_service_realtime` | D405とD435の画像を1つの画面に切り替えて表示し、追従情報・紫色の指先障害物点・任意のMP4録画を担当 |
| `grab_patrol_supervisor` | 巡回と房接近を管理し、実測停止後に`GRABBING`へ移行 |
| `arm_grab_tracker` | CANのq1/q2、Dynamixelのq3、Y/Zを所有。近接中はY保持、各セグメントでZ補正後に平面アームを移動 |
| `ee_grab` | ID02ロールとID03・04左右指の位置・電流を監視し、開き・把持・保持を処理 |
| `grab_harvest` | 対象果選択、果径推定、指間隔、進入・再観測・引き戻し・放果の状態機械 |

U2D2を開くのは`arm_grab_tracker`内のCAN混在バックエンドです。`ee_grab_pkg.transport.SharedDxlServer`が同じポートをロックしてEE通信を処理し、EEノードはローカルソケット経由で要求します。EEへの指令はID02～04に限定し、ID05はアーム経路から操作します。新Launchは`can_mixed`と`sim`に対応します。

統合Launchでは、`software_limits.dynamixel_limits_deg` をEEノードの通常指令・原点復帰と共有バス側の角度判定に共通で使います。ID03の上限とID04の下限は把持時の閉じ角にも反映します。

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
2. 同じ房の枠内の熟果を、果実マスクで有効な深度点の割合と隣果の推定表面間隔で絞ります。同じRGB-Dフレームのマスクから手前面、中心、直径、残差を求めます。無効深度と背景の混入は保留理由になります。
3. 新しい直動指モデルから、現在のロール角に沿ったロバストな3Dマスク径＋`opening_margin_m`（現在5 mm）になる左右角を求めます。把持高さは推定果実中心（赤道付近、既定オフセット0 mm）です。旧フック用CAD/STLや本体外形は要求しません。

統合YAMLでは、無負荷で指を閉じる速度を最大18°/秒とし、電流が接触しきい値に達した指は接触判定中に8°/秒へ落とします。Dynamixel内蔵プロファイルの加速度は `ee.profile_acceleration_deg_s2`、指令を実測角より先行させる最大角は `ee.command_lead_deg` で調整します。把持指令後、左右指の電流が両方 `contact_current_ma` を `contact_confirm_sec` 以上超えた場合だけ負荷検出ありとして扱います。把持確認は `grasp_stable_sec`（1秒）継続します。閉じ位置まで達しても負荷が検出されない場合は、初回を含む最大5回（`grasp_no_contact_retries: 4`）まで開き直して再試行します。房中心から50 mm以内ならZを上へ10 mm、離れていればYステージを止めたままX/Zの合成方向へ10 mm補正します。再試行後も負荷がなければソフトウェア角度上限まで閉じた結果を「把持未確認」と記録し、退避と放果シーケンスを続けます。過電流・通信異常は再試行対象にせず停止します。

EEは指ごとに接触時の指令角を保存し、アームの引き戻し・放果姿勢への旋回中も10 Hzで保持します。両指が接触した後、片指の電流絶対値が60 mA未満で、接触時の実測角より1°以上開いた状態が0.3秒続くと、その指だけ1°増し締めします。速度上限は2°/秒、1把持につき各指2回までで、把持指令の閉じ角が上限です。これらの試験初期値は統合YAMLの `ee.retighten_*` で調整できます。`/ee_grab/state` の `finger_contact_deg`、`finger_hold_target_deg`、`finger_retighten_steps` は順に接触時の実測角・保持目標角・増し締め回数で、各配列の順は右指、左指です。

両指の接触確認後は、指とアームの位置を保持したままID2を `grasp_twist_deg`（60°）だけ回します。`grasp_twist_before_pull_deg` の既定設定 `null` では、最大20°/秒でロールを回し、実測到達後に通常の到達安定時間 `ee.stable_sec`（0.3秒）を確認してからアームとYの引き戻しを始めます。ここに角度を指定すると、実測でその角度までひねった時点から残りのひねりと引き戻しを並行します。優先方向の可動域が足りない場合は反対方向も確認し、可動範囲内の角度を使います。放果はロールの到達とアームの退避完了を確認してから行います。`/grab/state` の `retreat.twist` で目標・実測ロール角を確認できます。

統合設定では `grasp_calyx_lift_m: 0.0` を使い、ロール到達後は把持した高さで引き戻します。

進入の初動は、登録済みの果実と茎に対して指先の通過範囲に余裕があれば、アーム・Y・Z・指の開きとロールを同時に指令します。各軸の速度差を考慮し、それぞれが任意の順で到達しても通過範囲が干渉しない候補を使います。アームとYを合わせた初動のXY移動は `parallel_entry_staging_m`（25 mm）以内です。同時動作の候補がなければ、EEを開いてからZを単独で高さ合わせします。初動の完了後は実測停止後の新しいRGB-Dで残りのXY経路を再確認して進入します。

把持処理後は点群による干渉判定を行わず、実際の進入方向を逆に `retreat_distance_m`（50 mm）だけ一つの目標姿勢へ引き戻す際に、アームとYを並行して指令します。続いてアームでQ1方向へ `retreat_q1_distance_m` を上限に引きます。到達できない場合は到達できる距離に短縮します。退避後、手先全体のYawを探索姿勢と同じ90度にしてから、指開きとロール復帰を始めます。両指が実測で開いたら、ロールの復帰を待つ間にアーム・Y・Zを房到達時の姿勢へ戻します。両方の完了を確認してから次の観測に進みます。引き戻しの時間上限は `retreat_timeout_sec`（既定360秒）です。逆運動学、関節可動域、モーター保護、通信監視は維持します。
4. ヨー候補とロール候補について、IK、角度限界、両指先の経路を調べます。干渉判定用の点群は、房への接近を終えて静止した後の観測から登録します。把持対象だけを除外し、別の画像では登録した3D表面との一意な対応を要求します。深度欠損や画面外の領域は未知として通行可能です。進入経路はYステージ込みの `tracking_base` で補間し、IKの入力だけアーム基準に戻します。
5. 手先に近く遮蔽の少ない熟果から進入経路を計画します。干渉とIKを確認できた候補は、両指先端の中央から果実表面までの距離、進入経路の長さ、経路全体の指先の隙間、関節余裕を合わせて比較します。果実表面の近傍にある隣果・茎の点は8 mmの区画にまとめ、周囲の密集度として評価に加えます。指先の隙間が `preferred_clearance_m`（25 mm）を超えた場合は、さらに広いことによる加点を打ち切ります。しきい値は `harvest.fruit_selection` で設定し、内訳は `SWEEP_DIAG` の `fruit_selection` で確認できます。
   `harvest.maximum_entry_replans` を1以上に設定して同じ果実の再試行を有効にした場合は、`harvest.side_view_on_entry_retry` により `harvest.entry_retry_view_angles_deg` の視点も比較できます。
   現視点で進入可能な果実がなければ、房を中心に `harvest.reobserve_angles_deg` の左右の視点を計画します。統合設定の候補は±12°、±20°、±35°で、経路が成立した別視点を最大3回まで試します。IKと指先干渉の確認を通った経路から遮蔽が少ないと見込める視点を選び、静止後のRGB-Dで果実形状と進入経路を再計算します。正面房軸を使って視点を選んだ場合も、その視点から進入できる熟果は房の左右を問わず候補にします。候補を使い切った場合や対象中心を特定できない場合は、EEを初期角へ戻して `TRUSS_SKIPPED` を通知します。統括ノードはY/Z原点と探索姿勢への復帰を実測で確認してから探索を再開します。

   把持を確認して放果したあと、既知の房の領域が画面内にあり、その領域の深度が有効な `harvest.no_ripe_confirm_frames` 枚の別々の観測で果実が見つからなければ、EEを初期化して `EXHAUSTED` を通知します。
6. 視点移動、XY進入、進入中断時の引き返しは、関節速度・加速度の上限内で経由点をつないで通過します。Zの移動後は実測停止と新しいRGB-D画像でXYを再確認し、把持前には進入終点で実測停止を確認します。進入中も対象果を照合し、経路の変更が必要なら減速停止して再観測します。引き返しでは通過済みの軌道を逆にたどります。同じ高さでつなぎ目の関節差が各0.003 rad以内なら一つの指令にまとめ、速度を落としてつなぎ、まとめた軌道の終点で実測停止を確認します。`/grab/motion_state` の `waypoint_index` は指令軌道の通過数、`measured_waypoint_index` は実測で確認した通過数です。
   `entry_require_mask_and_3d` が有効なら、前回の3D中心を現在の画像へ投影し、果実マスク内またはマスクから8 px以内にあり、推定3D中心同士の距離が `entry_strict_association_gate_m` 以内の候補だけを採用します。候補間の距離の差が `entry_target_association_ambiguity_m` 未満なら照合を保留します。一定数の経由点を実測で通過した後の一時的な対象消失は、既存の `entry_continue_after_segment` に従います。遮蔽時の見かけの果径縮小では指を閉じません。
7. 到達後、左右指を個別の電流で接触判定します。片側が接触したらその指を保持し、両側の確認を待ちます。
8. 把持前に、進入と逆向き50 mmの退避、続くアームのQ1方向への移動、放果後に房到達姿勢へ直接戻る動作を計画します。各区間は単一の目標位置です。
9. 手先全体のYawが90°となるようq3を調整してから指を開きます。その後、房到達後に停止を確認して保存したQ1〜Q3・Y・Zへ戻ります。同じ房を収穫する間はこの姿勢を使います。
10. 揺れの待機後、局所地図を更新して次の露出した熟果を調べます。`harvest.no_ripe_confirm_frames`で指定した数の異なる撮影フレーム（統合設定の既定値は5）で熟果なしが続くか、房あたりの進入上限10回に達すると、EEを初期角に戻して統括ノードへ軸復帰を要求します。房を離れるときはY・Zの原点復帰とアームの探索姿勢への移動を並行して進めます。全軸の完了を実測で確認してから、移動ありでは保存したNav2目標、移動なしではその場の探索へ戻ります。

離脱は電流や閉じ指令だけから確定しません。現在の結果には`detachment: unconfirmed`を記録し、観測できる熟果の欠如も「房全体に熟果なし」と断定しません。

### 正面房軸モード

通常の再観測・進入再試行・正面房軸モードの回り込みでは、腕だけの経路と、Yステージの現在位置から両方向へ `view_stage_step_m`（20 mm）ずつ `view_stage_max_shift_m`（60 mm）まで動かす経路を比較します。視点の見込みが同程度なら、Yの移動と反転待ちを含む推定時間が短い経路を選びます。指先の通過範囲に余裕があれば腕とYを同時に動かし、順番によって干渉する場合はYを先に動かせる経路も確認します。正面へ戻るときも、新しい観測で逆経路を確認します。視点に着いたら腕とYの実測停止後に再観測します。`view_stage_speed_m_s`（0.04 m/s）は時間比較用で、駆動設定は従来のYステージ設定で管理します。採択されたY位置・動作順と推定時間は `SWEEP_DIAG=` の `view_selection` で確認できます。

統合設定の `harvest.front_truss.enabled` で切り替えます。D405による追従の間、撮影時刻のTFで中央の `peduncLe` 候補を同じ座標系へ登録します。処理済み画像のうち50%以上かつ10枚以上が有効で、同じ軸を有効画像の25%以上かつ3枚以上が支持することが必要です。枝の信頼度は0.25以上です。到達時には、熟度を問わず果実が計3個以上、軸付近の未確定果を除いた左右比が1:2〜2:1、左右それぞれに実測深度のある果実があり、果実中心の奥行き中央値の差が50 mm以内ならモードに入ります。軸の候補が複数残る場合や観測が不足した場合は通常の果実選択を使います。

正面のカメラ姿勢を左右分類の基準に固定します。正面から指を開く動作と進入の両方に余裕がある熟果を先に採用します。該当する熟果がなければ、左の−45°、−20°、右の＋45°、＋20°の順に確認します。視点移動は測定した房中心を基準にし、各視点で停止後の画像を使って進入を計画します。指を前にそろえた状態で果実へ入るよう、進入終点から手先Yawの反対向きに直線開始点を置きます。視点経路と進入経路は別々に関節範囲・IK・指先干渉を確認します。

放果後は保存した正面姿勢に復帰し、同じ側に進入可能な熟果があれば続けます。視点を試して進入できない場合は、保存した視点経路を逆にたどれるか新しい観測で確認します。正面で停止してから房全体を撮り直し、次の候補を計画します。復帰経路が成立しなければ保持します。両側で候補が尽きた場合は同じ房の試行履歴と進入10回上限を引き継いで通常選択へ移り、その房では正面判定を繰り返しません。

`FRONT_TRUSS=` ログに正面判定、総枚数・有効枚数・軸の支持枚数、左右と視点角、移動・進入候補の採否、切り替え理由が出ます。個々の経路の詳細は `SWEEP_DIAG=`、モード中の側と視点角は `/grab/state` の `front_truss` を確認してください。

## 設定

Z停止後のXY経路は、最初に現在保持しているロール目標で確認します。通れない場合は現在の実測角からの回転量が小さい代替角を優先し、回転中の指先と進入経路を確認します。停止中に計画結果の画像が期限を超えた場合は、新しい画像で同一果・果実のずれ・必要開口・指先とXY経路の干渉を確認してから経路を使用します。

進入中は同一果のマスクと3D位置が一致した時点で、経路計算より先に照合結果を通知します。`/grab/timing` の `entry_match.age_ms` は撮影から照合通知受信までの時間、`entry_association.result_age_ms` は同じ撮影時刻から経路判定受信までの時間です。`capture_stamp` で対応付けられます。現在区間と次区間の確認が遅れた場合は `next XY segment validation overdue` が制動理由に出ます。

進入中の照合結果はROS bagの `/grab/timing` にある `entry_association` で確認できます。撮影時刻、果実ID、前回中心の投影位置、候補ごとのマスク支持と3D距離、採否の理由を記録します。元画像とマスクでも再検証する場合は `./scripts/record_grab_harvest.sh --record-rgbd` で起動し、D405のRGB・深度・カメラ情報・検出マスクを同じbagに保存します。

`ee_grab_pkg/config/grab.yaml`で左右・ロールの限界、速度、加速度、到達許容角度、通常の整定時間、把持確認時間（1秒）、接触電流、最大電流、電流超過時間、ストール時間、目標到達時間を設定します。

統合Launchで使う設定は`vision_pkg/config/vision_grab_harvest.yaml`です。`software_limits.joint_limits_deg`がQ1～Q3のソフトリミット、`joint_command_margin_deg`が指令範囲の内側余裕です。Q2の設定は−105～+130°で、2°の余裕を取った通常の指令範囲は−103～+128°です。一般の追従設定では`joint_limits_deg`、`joint_command_margin_deg`、`joint_recovery_allowance_deg`を使います。ホーム姿勢や探索姿勢が指令範囲を越える場合は、実行可能な内側の角度へ丸めてログに記録します。実測が指令範囲を外れた場合、アームの通常追従を保留して内側へ戻し、3回の連続した範囲内測定で復帰完了とします。その間、直動軸は現在受理済みの目標を継続し、新しい画像追従目標は送りません。実測の復帰許容幅は元のソフトリミットから原則2°（`joint_recovery_allowance_deg`）です。Q2の上側は `software_limits.joint_limits_deg.q2.upper_recovery_allowance_deg` で5°とし、実測135°まで内側への復帰を許可します。通常指令の上限は128°です。復帰許容範囲を超えた場合は保護停止します。

同YAMLの`harvest`節でQ1基準のカメラ光学原点Z=-26mm、下向き20°、指長70mm、直線時の先端内面間隔45mm、果径範囲、把持深さ、開き余裕5mm、深度支持率、先端干渉余裕、再試行回数・移動量、50mm退避、Q1方向の退避距離、放果角、熟果なし確認フレーム数、別視点の角度と回数を設定します。ホーン中心間29 mmに対し、`finger_tip_lateral_offset_m` は各ホーン中心から指先中心までの外向きの横ずれ9.5 mmです。Launchが各節を`grab_harvest`などのノード別設定へ展開します。

二本指収穫Launchは追従設定の有効コピーを作り、FKのLink4を差し引いてD405の位置をJ3基準に換算します。既定の取付は高さ−26 mm、深度原点が画像左へ9 mm、下向き20°です。D405のTFと近接時の再観測はこの取付設定を使います。q3は関節角−175～+175°、ID5の単回転モーター角は5～355°です。有効設定は起動ログの`/tmp/*_grab_tracking.yaml`に表示されます。

干渉形状は`finger_tip_box_m`で指定する左右の指先直方体（統合設定で3×5×5 mm）です。画像上の範囲は各直方体の8頂点で求め、干渉は直方体全体と点群の最短距離で確認します。障害物は把持対象以外の登録済みトマト・peduncle・main-stemに限ります。未知領域は通行可能として扱います。`j3_to_horn_m`とカメラ外部パラメータはユーザーが提示した取付寸法を使い、実機手先・カメラの再校正は未実施です。

`entry_check_finger_shafts` が `true` のときは、進入経路の終点と実測停止後の把持直前に、両指が閉じて果梗や主茎を挟むかも確認します。`peduncle`・`main-stem` の深度点を `grasp_stem_max_age_sec`（統合設定で10秒）まで使い、閉じる範囲に `grasp_stem_margin_m`（統合設定で1 mm）の余裕を加えます。把持直前に茎が入っていれば指を閉じずに引き返します。判定結果は `SWEEP_DIAG=` の `operation=grasp_clearance` で確認できます。

進入用の指先判定は、`entry_tip_contact_allowance_m`（1 mm）で直方体表面への浅い接触を許容します。点群と指先モデルの重なり量であり、接触力の設定値とは別です。許容した判定件数は `SWEEP_DIAG=` の `tolerated_tip_contacts` に記録します。茎を挟む空間にはこの許容値を適用しません。

現在の `grab_harvest.yaml` と `ee_grab_pkg/config/grab.yaml` では `calibration_valid`、`force_calibration_valid`、`release_calibration_valid` がtrueです。これは設定値が存在することを示し、今回の変更後寸法で実機校正済みであることは意味しません。実果へ進む前に次を実測してください。

- 画像と実測関節角で投影した左右指が一致するカメラ・把持面変換と、その位置誤差。
- ダミー果に対する左右の接触電流、保持電流、圧縮量、連続通電時の温度。
- 果実を持った状態での引き戻し経路と、その終点でID05を放果角へ回したときのネットとの位置関係。

XY移動中は、現在の区間の終点を起点として、別プロセスで果実位置と次の経路を確認します。採用中の経路に対する果実中心のXYずれが `entry_replan_shift_m`（10 mm）以上で、続く2観測が一致した場合や、次の区間に障害物が見つかった場合に、残りの経路を計画します。同一果を確認できている間は経路確認を `entry_sweep_max_age_sec`（1秒）まで待ちます。区間の実測到達後に、新経路がその姿勢につながることを確認して未実行の区間だけ差し替えます。Yステージ・Z・手先のヨーを保ちます。現在のロールで通れないときは `roll_candidates_deg` を試し、角度変更中の指先も通れる候補を区間の境界で実行します。Z方向のずれが `entry_replan_z_tolerance_m`（10 mm）を超える場合はその区間で再観測します。

進入判定用の障害物点群は撮影から `entry_obstacle_max_age_sec`（3秒）以内の観測を使います。把持対象と確認したマスクは、対応する観測が地図に残る間は障害物から除外します。

進入中は、前回の果実中心を新しい画像に投影し、候補マスクが一つで周辺の深度が登録済みの果実表面と一致すれば、同じ果実として現在の経路・開口を使います。表面との深度差は `entry_surface_gate_m`（8 mm）で調整できます。果実中心と現在のロール方向の果径は `entry_geometry_refresh_sec`（0.3秒）を目安に再計測します。候補マスクが重なる場合や果実中心がずれた場合は3D近似で確認します。果径＋`opening_margin_m`（5 mm）に必要な場合はXY移動中にも指を開きます。指先の通過範囲を確認して指令し、遮蔽で果径が小さく見えても開口を狭めません。把持前は開きの実測到達を確認します。

同じ果実を3Dで確認でき、XYずれが `entry_replan_shift_m` 以上で通常の再計画が失敗した場合は、`entry_replan_depth_filter_sd_m`（統合設定では4 mm）で同じ画像の果実マスク内の深度を処理し、一度だけ再推定します。周囲3×3の有効深度の標準偏差で外れ値を除き、果実の対応と高さが許容内でXYずれが減った場合は、登録済みの障害物点群と現在の指令ロールで経路を再確認します。設定を0にすると無効になります。採否、理由、XYずれ、処理時間は `SWEEP_DIAG` の `depth_filter_retry` で確認できます。

`entry_partial_surface_enabled` が有効な場合、球近似が失敗しても、保存済みの果実の表面と新しいマスク内の深度が一意に合えば、保存した中心と開口を使って経路の確認を続けます。複数候補が合う場合は照合を保留します。

対象が動いて再計画のために制動した場合、停止後の実測手先姿勢で、直前の対象果が両指の間の把持範囲にあるか確認します。観測が `entry_grasp_after_pause_max_age_sec`（2.5秒）以内で、開口と位置の条件を満たせば、退避経路の確認後にすぐ指を閉じます。通常の進入や把持の再試行でも、閉じる前の観測で対象果が実測の把持範囲内と確認できた場合は、隣果や茎による閉動作の棄却を省きます。見送った果実は選択時の静止観測の3D中心を保存し、再選択では `deferred_fruit_gate_m`（20 mm）以内の最も近い候補だけに対応付けます。

EEのDynamixel一括読み取りに不正パケットが来た場合は再読します。再読が続けて失敗した場合は新しい指令を保留し、0.35秒以内に3軸の位置と電流を再取得してから復帰します。通信異常が継続した場合やハードウェア状態が異常な場合は保護停止します。

XY進入で `entry_continue_after_segment`（既定6）区間の実測到達後に対象果を見失った場合は、区間境界で短く再観測し、腕と指の位置を確認して最後に確定した経路の残りを実行します。その後、既存の把持・退避・放果へ進みます。新しい干渉や経路・指の開きの問題が分かっている場合は保留します。

この区間数に達する前の対象消失では、XY停止後の新しい観測で `entry_confirmed_loss_sec`（1秒）にわたり同じ果実を確認できなければ引き返します。経路や指の開きを確定する一般の待ち時間は `entry_reobserve_timeout_sec`（3秒）です。通過済みの経路を逆にたどって進入開始姿勢へ戻り、次の熟果を探します。統合設定では中断後の同じ視点でのやり直しを `maximum_entry_replans: 0` とし、把持接触が確認できない場合の補正も `grasp_no_contact_retries: 1` としています。見送った果実の記録は視点ごとに持ち、別視点からは再候補にできます。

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
