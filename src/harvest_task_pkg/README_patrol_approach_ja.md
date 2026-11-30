# D405による巡回・房候補選択・接近・保持・巡回復帰

この基本Launchは従来どおりD405で房候補選択・接近・保持・巡回復帰を行います。2本指の統合Launch（`vision_grab_harvest.launch.py`）では、設定によりD435による先行房探索とD405への粗位置合わせを加え、その後D405の追従へ引き継ぎます。従来のNavigation、カメラ推論、アーム/Y/Zバックエンドは共用します。
新Launchは `my_nav_package patrol_approach.launch.py`、統括ノードは `harvest_task_pkg patrol_supervisor` です。
既存 `navigation_all.launch.py` / `crawler_auto_harvest.launch.py` / `vision_xy_tracking.launch.py` は従来の用途で使用できます。

実験時はワークスペース直下の[移動なしの手順書](../../PATROL_STATIONARY_EXPERIMENT_ja.md)または[全部ありの手順書](../../PATROL_FULL_EXPERIMENT_ja.md)を使用してください。
移動なしでもアーム・Y/Zは動きます。全部ありの実走行は、車輪とオドメトリの連結・較正後に行います。

## 動作と役割

```text
IDLE（s待ち、モーターポート未接続）
 → WAIT_BASE_STOP（走行停止確認）
 → INITIALIZING（Y/Z原点復帰、探索姿勢へ）
 → PATROL（巡回・房候補選択。経路未登録時はWAIT_ROUTE）
 → STOPPING_BASE（候補を固定、Nav2キャンセル、実測停止確認）
 → APPROACH（アームX・Yステージ前進・Z補正）
 → SETTLING（画像条件成立後、指令を保持して停止確認）
 → HOLD（接近完了、房内の1果をクリックしてh）
 → HOOK_OBSERVING（実測停止後5秒、照準を10件程度集約）
 → 不足・不一致ならHOOK_MOVING（正面基準+20°、次に-20°）→5秒観測
 → HOOK_CONFIRMED（照準を緑で表示、c待ち。全視点失敗ならHOOK_FAILED）
 → RETURNING（探索姿勢へ実測復帰）
 → PATROL（中断した同じNav2目標を再送）
```

2本指統合Launchで `d435_scout_enabled:=true` かつ実カメラを使う場合は、巡回中のD405候補選択をD435に置き換え、`STOPPING_BASE → COARSE_ALIGNMENT → D405_ACQUIRE → APPROACH` と進みます。D435房代表点は `/patrol/scout_scene`、状態内の `d435_scout` に出ます。D405との追跡ID照合はせず、粗位置到達後にD405で独立して熟果を選びます。基本の `patrol_approach.launch.py` はD405単独経路のままです。

巡回中に探索姿勢の保持条件が継続して外れた場合は、
`PATROL → STOPPING_FOR_POSTURE → RESTORING_EXPLORATION → PATROL`で自動補正する。
Nav2キャンセルと車輪の実測停止を確認してから既存RETURN処理を使い、補正後に同じ巡回目標へ戻る。

- 統括ノードはNav2の `NavigateToPose` Action Clientと状態機械、速度ゲートを所有します。推論・シリアル通信を行いません。
- `vision_service_realtime`（実装 `vison_sevice_realtime.py`）だけがD405を使用し、従来のYOLO/YOLOE推論、マスク深度、画像接近を実行します。`mission_enabled=true` の場合だけ新しい房候補処理を使います。
- `arm_patrol_tracker` は現在の `StageTracker` の派生実装です。モーターI/Oは既存と同じ制御タイマーだけから行います。新経路では通常のPoseStamped/Z観測トピックから接近を開始できません。
- `patrol_keys` は別端末から統括ノードへキーを送るだけの任意の操作クライアントです。
- `hook_observer` は共通D405のRGB-D・マスクをROSから受け、果実クリック・枝認識・照準集約・記録を担当します。追加の推論・モーター通信は行いません。
- 新Launchは旧アーム、旧 `vision_service`、EE、旧 `crawler_automation`、旧速度ゲートを起動しません。

新Launchを `my_nav_package` に置いたのは、既存のパッケージ依存が `my_nav_package → harvest_task_pkg` であるためです。逆向きの依存を追加してビルドの循環を作りません。

## 導入と模擬起動

端末ごとに以下を実行します。

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
colcon build --symlink-install --packages-select \
  y_axis_controller_pkg arm_controller_pkg vision_pkg harvest_task_pkg my_nav_package \
  cart_controller_pkg crawler_robot_pkg
source install/setup.bash
```

既定値は模擬モーター・模擬カメラ・固定ベースです。Navigation、クローラ、LiDARを起動しません。

```bash
ros2 launch my_nav_package patrol_approach.launch.py
```

別端末で共通setupを読み、操作クライアントを起動します。

```bash
ros2 run harvest_task_pkg patrol_keys
```

| キー | 動作 |
|---|---|
| `f` | `/patrol/confirm_stationary` を呼び、固定ベースであることを統括ノードへ通知 |
| `s` | IDLEから初期化・探索開始 |
| `h` | HOLDでクリックした果実のフック照準を観測開始 |
| `c` | HOOK_CONFIRMEDから探索姿勢へ戻り、中断した巡回目標へ再開 |
| `b` | HOOK_FAILEDから未確定のまま復帰 |
| Space | 全体を停止・保持。Navigationもキャンセル |
| `r` | 停止・異常の解除。IDLEに戻るだけで動作は開始しない |
| `q` | 停止要求を送り、操作クライアントを終了 |

既定で`hook_observation_enabled:=true`。`c`はHOOK_CONFIRMED以外で拒否し、予約しません。
従来のHOLD→cだけの経路は`hook_observation_enabled:=false`で維持しています。
GUIでは`s`/`h`/`c`/`b`/Space/`r`を操作できます。果実選択はHook observationウィンドウを使います。
模擬カメラの単純な丸には果柄がないため、既定の模擬画像だけでは照準確定できません。
保存実画像を使う検証は[フック観測README](../vision_pkg/README_hook_observation_ja.md#patrol_approachとの統合2026-11-24)を参照。
操作クライアントのCtrl+Cは停止要求を送って終了します。
1回目の接近後に同じ対象を再選択しないため、固定された単果の模擬環境では復帰後に探索待ちになります。
初期化にY/Zの実際の移動時間が必要です。既定のZ模擬初期値225mmでは、原点復帰だけでも約22秒かかります。

キーの代わりにサービスでも操作できます。

```bash
ros2 service call /patrol/start std_srvs/srv/Trigger '{}'
ros2 service call /patrol/continue std_srvs/srv/Trigger '{}'
ros2 service call /patrol/stop std_srvs/srv/Trigger '{}'
ros2 service call /patrol/clear_fault std_srvs/srv/Trigger '{}'
```

サービス成功は要求の受理です。動作完了は `/patrol/state` で確認します。
Launch終了はCtrl+Cです。保持トルクを自動でOFFにする処理は追加していません。

## Navigationを動かさずに実カメラ・実アームで試す手順

2026-11-23に実カメラ・実アーム/Y/Zで接近・保持・探索姿勢への復帰を確認しました。可動範囲・原点スイッチ・カメラ取付設定を確認してから使用します。
固定ベースモードは、走行部が動かないことを操作者が確認する試験用モードです。車輪の実測停止とは区別して診断へ記録します。

```bash
ros2 launch my_nav_package patrol_approach.launch.py \
  mode:=stationary backend:=can_mixed \
  synthetic_camera:=false show_window:=true
```

クローラを固定・停止したことを確認してから、別端末で操作クライアントを起動し、`f`、続けて`s`を押します。`f`は手動での固定確認を登録するだけで、台車を停止させたり、状態をリセットしたりしません。

```bash
ros2 run harvest_task_pkg patrol_keys
```

このLaunchはY/Zを含む現在のステージ構成を対象とします。`s`を押すと原点復帰と探索姿勢への移動を開始します。
起動時の `auto_start` は既定値falseです。実機検証ではfalseのまま使用してください。

## Navigationを含める起動

`src/harvest_task_pkg/config/patrol_approach.yaml` の `navigation.waypoints` に、使用する地図上の実際の巡回地点を登録します。
位置はm、yawはradです。空配列のままでは探索姿勢でWAIT_ROUTEになります。

```yaml
navigation:
  # 他のnavigation項目は残すこと
  waypoints:
    - {x: 1.0, y: 2.0, yaw: 0.0}  # 記入例。実地図に合わせて変更する
    - {x: 3.0, y: 2.0, yaw: 3.14159265}
```

```bash
ros2 launch my_nav_package patrol_approach.launch.py \
  mode:=navigation backend:=can_mixed \
  synthetic_camera:=false show_window:=true \
  map:=/home/ylab/hibikino_toms_ws/src/my_nav_package/maps/maps.yaml
```

この起動は既存の `navigation.launch.py`（Nav2/AMCL/点群→LaserScan/TF）、LiDAR専用の`patrol_lidar.launch.py`、クローラ通信、専用RVizを組み合わせます。
RViz設定は`my_nav_package/rviz/patrol_approach.rviz`。地図のQoSを`Reliable / Transient Local`にして、遅れて起動してもmap_serverの地図を受信します。
地図表示を確認し、`2D Pose Estimate`で実際の現在位置・向きを指定します。AMCLの`map → odom`が生成されると地図上へ点群・スキャンが表示され、Nav2の起動が完了します。
点群と地図の重なりを確認してから別端末の `patrol_keys` で`s`を押します。初期位置設定前の点群のキュー警告だけでLiDAR故障とは判断しません。
必要なら `start_crawler:=false start_lidar:=false start_navigation:=false start_rviz:=false` で起動済み部分を除外できます。
表示設定は`rviz_config`、Fixed Frameは`rviz_fixed_frame`（既定`map`）、LiDAR設定は`lidar_config`で変更できます。
起動順はセンサー取付TF・点群変換をNav2より先に登録し、Nav2 lifecycleと初期位置の設定で準備完了を判断します。固定時間の待機や仮の静的`map → odom`は追加していません。
使用するLaunch・地図・設定の存在はノード起動前に確認します。インストール側が古い場合は`my_nav_package`を再ビルドし、`install/setup.bash`を読み直してください。
ただし旧 `navigation_all.launch.py` は旧収穫ノードと速度ゲートも起動するため併用しません。

従来の `crawler_control.launch.py` はキーボードから `/cmd_vel_cr` へ直接指令するノードを含みます。
新Launchは同じ変換・通信ノードだけを起動し、走行指令を次の経路に限定します。

```text
Nav2 /cmd_vel → 統括ノードの許可・鮮度ゲート → /cmd_vel_cr
 → 既存Twist→PWM変換 → 既存クローラシリアルノード
```

別の `/cmd_vel_cr` 発信ノードを検出すると異常停止します。
停止判定には、既存クローラのエンコーダ由来 `/odom` の新鮮な速度を使用します。速度指令ゼロだけでは接近を許可しません。
エンコーダ推定は車輪の滑りを検出できません。実機の停止距離と許容速度は実測して調整します。

巡回中の探索姿勢保持は`exploration_ready`で監視します。不成立の周期は速度ゲートがゼロを出力し、
不成立が連続して`patrol.exploration_correction_confirm_sec`（既定1秒）に達すると自動補正を要求します。
補正中はクローラを止め、アームの関節空間の帰還経路・Y/Zの探索位置への復帰を実行します。
補正要求は既定3回までで、12秒間（`settle_timeout_sec`）連続して安定すると回数をリセットします。
停止待ち・帰還の時間制限、駆動通信・原点異常の停止は有効です。手動停止や駆動通信異常からは自動再開しません。
YAMLの`patrol.exploration_correction_enabled: false`では補正せず、継続不成立のタイムアウトで停止します。
復帰すると不成立時間はリセットします（巡回開始からの総時間ではありません）。
`/patrol/tracker_state`の`exploration_check`に関節・Y/Zの位置誤差と停止確認の診断、
`/patrol/state`の`exploration_not_ready_sec`に不成立の継続時間を送信します。

接近でNav2をキャンセルしても、`route_index` と `resume_goal` は保持します。
復帰完了後に同じ目標の位置・yawを再送し、その目標のSUCCEEDEDを受けてから次の巡回地点へ進みます。
中断と同時に遅れて届いたSUCCEEDEDも、巡回番号を進める理由にはしません。
この保存はノード動作中のものです。プロセス再起動をまたぐ経路状態の自動再開は行いません。

RVizから追加する場合は、標準PoseStampedを `/rviz_goal_pose` へ発信するようツールのトピックを設定します。
登録はIDLE/WAIT_ROUTEだけで受理します。Nav2の直接Action操作によるゴール変更は外部介入として扱います。

## 設定ファイルと調整値

| ファイル | 用途 |
|---|---|
| `src/harvest_task_pkg/config/patrol_approach.yaml` | 巡回経路、探索姿勢、房候補、完了判定、記憶、監視時間 |
| `src/vision_pkg/config/vision_xy_tracking.yaml` | 現在のモデル・カメラ・内部/外部パラメータ・画像接近・関節/速度制限・Y/Z通信 |

Launchの `config_file:=...` と `tracking_config:=...` で指定できます。インストール配置でも同じ形式を使用します。
探索姿勢の関節角は `mechanism.exploration_joints_deg`、ステージ位置は `exploration_y_m` / `exploration_z_m` です。
既定値は現在の初期姿勢 `[10,110,-30]deg`、Y=0m、Z=0.005mです。
関節角の和と追従設定の `target.goal_yaw_deg` が違う場合は起動時に拒否します。
カメラ変換用 `camera_reference_yaw_deg` は別の校正値なので、探索yawと同じ値に自動変更しません。

Y=0への復帰には原点復帰を使用します。普通の位置制御で下限へ突き当てません。
その際はアームとZを保持し、Yの原点完了後にアームの関節空間復帰とZ位置復帰を行います。
復帰開始では`YSTOP`送信後の新しいPico時刻・停止理由・IDLE・出力方向0を確認し、停止整定期間が終わるまで`YHOME`を送りません。通信初期化の`YDISARM`→`YCFG`にも同じ確認を行います。
Yの探索位置が0より大きい場合は通常の位置制御を使います。
復帰は関節空間の経路であり、手先の直線後退ではありません。工具や周辺物との衝突検査は含みません。

| 設定 | 既定値・意味 |
|---|---|
| `selection.rate_hz` | 1Hzで候補を採用。画像処理15Hzとは別 |
| `selection.roi_ratio` | `[.25,.15,.75,.85]`。画像幅/高さに対する左・上・右・下 |
| `clusters.edge_margin_px` | 15px。房を囲むbboxが端にかかる場合は候補から除外 |
| `selection.detection_window_sec` | 直近2秒間の画像を集計。検出ゼロの画像も分母に含める |
| `selection.detection_min_frames / detection_min_fraction` | 窓内の処理済み画像が6枚以上あり、その60%以上で同じ房を検出 |
| `selection.lost_timeout_sec` | 3秒見失ったら保持して再確認。隣の房へ自動変更しない |
| `selection.require_ripe` | 現在true。最新画像で房の中に `RIPE` が1個以上あれば候補になる。falseで熟度による選別を無効化 |
| `selection.center_weight / confidence_weight` | 複数候補は画像の目標点への近さと検出信頼度で順位付けする |
| `clusters.group_distance_diameters` | 果実の画像寸法で正規化した距離の上限1.8 |
| `clusters.group_diameter_diameters` | 房候補全体の最大広がり3.2。隣接条件を満たす密集した6果をまとめ、長い列が際限なく連結することを防ぐ |
| `clusters.depth_coherence_m` | 接近以降に使用。果実間の有効深度差70mmを超える場合は別グループ |
| `clusters.min_confidence / tracking_min_confidence` | 初回取得0.45、固定済み対象の追跡0.25。追跡時も位置・形状・分岐/結合の判定は維持。検出器自体の閾値未満の検出は復元しない |
| `clusters.fruit_gate_px / association_ambiguity_px` | 55pxの対応範囲、5px未満で競合する対応は保留 |
| `clusters.center_filter_alpha` | 房中心の平滑化0.35。構成果実の変化による目標ジャンプを抑制 |
| `clusters.max_center_step_px` | 70pxを超える急変では保持 |
| `arrival.horizontal_px / vertical_px / distance_m` | 左右8px、上下24px、距離8mm |
| `arrival.yaw_rad` | 停止後の実測yawが探索yawから0.035rad以内であることを確認 |
| `arrival.confirm_sec` | 上記と有効深度が0.6秒継続したら停止確認へ |
| `arrival.z_final_trigger_px / z_final_stop_px` | 目標距離付近でだけZの開始24px・停止16pxへ切替。遠方で1/10→1/20内に入った上下誤差が接近で拡大しても完了判定を妨げない |
| `arrival.exit_multiplier` | 停止確認中は1.5倍まで許容。外れた場合は接近へ戻る |
| `mechanism.stop_window_sec` | 0.5秒の位置履歴で停止を確認。関節幅0.007rad、Y/Z幅2.5mm以内、最大計測間隔0.5秒、各軸のbusyも確認 |
| `memory.visited_ttl_sec / failed_ttl_sec` | 接近確認済み90秒、失敗30秒の局所的な再選択抑制 |
| `mechanism.command_lease_sec` | 許可通知が0.6秒途絶えたら追従ノードが停止・異常保持 |

接近速度・加速度・無深度接近の時間/距離上限・目標距離は、追従設定の `target` / `target.image_approach`、各機構の速度・限界は同じ追従設定の各ブロックで調整します。

## 房候補の意味と限界

果実ごとのマスク中心（マスクがない場合bbox中心）を1対1で対応付けます。
候補選択までは、画像上の果実サイズに対する隣接距離と集合全体の広がりで `image_only_group` を作ります。候補の採否と順位付けも画像だけで決めます。
接近以降は同じ房の確認に深度の整合性も使います。深度欠損時は `provisional_visual_group`、全果実に整合した深度がある場合は `depth_supported_visual_group` と表示します。
通知の `botanical_connection_verified` はfalseです。共通の果柄への接続は確認していません。
別の房が同じ奥行きで密接している場合は区別できない可能性があります。果柄の接続を確定する後段認識は今後の収穫処理で必要です。

固定した房の構成果実が複数の候補へ分かれた場合、別の既知候補と結合した場合、果実対応が曖昧な場合は保持します。
結合後の次フレームだけで自動的に曖昧さを解除しません。
短い遮蔽では残っている構成果実を用い、見えた隣の房への自動乗換えは行いません。

目標画像座標は構成果実中心の平均を平滑化したものです。3Dの房の体積中心とは区別します。
代表深度は **有効な各果実マスク内深度のうち最も手前の値** です。最奥や背景を目標にして進入しすぎることを避けます。
マスク深度が無効な場合に、その外側の背景で穴埋めしません。

再選択抑制は、近いオドメトリ位置・向き、近いアーム/Y/Z姿勢、画像位置、果実数・熟度特徴を照合します。
カメラからmapへの完全な校正が未確認のため、推測したmap上の果実座標は使用しません。
記憶は時間・位置・視点を限定したものです。周回後の同一果実を永続的に識別する保証はありません。

## トピック・連携入口

主な診断トピックは `std_msgs/msg/String` のJSONです。

```bash
ros2 topic echo /patrol/state --field data --full-length
ros2 topic echo /patrol/scene --field data --full-length
ros2 topic echo /patrol/tracker_state --field data --full-length
ros2 topic echo /patrol/result --field data --full-length
ros2 topic echo /patrol/navigation_event --field data --full-length
```

| トピック | 内容 |
|---|---|
| `/patrol/state` | 工程、理由、サイクル、保存中Nav2目標、巡回番号、走行許可、停止確認の根拠 |
| `/patrol/scene` | 房ID・果実ID・各検出中心・中心の算出元・深度・熟度・暫定性・対象対応の理由 |
| `/patrol/tracker_state` | 関節・Y/Z位置、初期化、探索姿勢到達、停止、実測更新時刻、IK/通信異常 |
| `/patrol/result` | `approach_complete` / `approach_checked` / `target_unidentifiable` / `unreachable` / `approach_timeout` / `communication_error` / `motion_fault` / `interrupted` |
| `/patrol/navigation_event` | 実際に送信したNav2目標、巡回番号、token、受理・キャンセル・終端結果 |
| `/patrol/command` | 内部専用の工程許可と有効期限。session/cycle/request、各ノードboot ID、対象IDを含む |
| `/patrol/visual_command` | 内部専用の最新画像からのXY/yaw目標とZ観測。古いサイクル・古い時刻を拒否 |
| `/arm_xy/diagnostics` / `/vision/servo_diagnostics` | 従来の詳細誤差、速度・IK結果、処理時間 |

追従座標は `tracking_base`、ROS位置/角度はm/radです。`/arm_xy/actual` は従来どおり移動するアーム根元基準の `arm_base`、`/arm_xy/world_actual` がYステージを含む `tracking_base` です。
`tracking_base` はNavigationのmapと同一ではありません。

将来の収穫処理は `/patrol/result` の `approach_complete` と、同じsession/cycleのHOLDを入口にできます。
結果通知には対象房・撮影時刻・vision epoch・機構姿勢も含みます。フック観測有効時は照準確定後の`c`が`/patrol/continue`に対応します。収穫成功とは記録しません。
`approach_checked` は接近確認済みであり、収穫成功ではありません。

## 異常・復旧

Spaceまたは `/patrol/stop` でNavigationキャンセルと全体保持を要求します。
STOPPEDからの`r`はIDLEへ戻すだけです。`s`で探索姿勢へ復帰してから巡回します。
カメラ・観測の一時欠落、対象消失、計画上の到達不能、Nav2の一時失敗は`RECOVERING`で保持し、上限付きで回復します。
`recovery`設定の既定値は回復待ち20秒、新鮮画像3件・0.6秒、同種3回、対象再確認8秒です。
確定できない対象・接近上限に達した対象は`target_skipped`として探索姿勢へ戻し、同じ巡回目標へ再開します。
回復上限では`RECOVERY_REQUIRED`となり、`r → s`で明示的に再開始します。
駆動通信断・原点喪失・実測リミット／可動域違反・過大な追従誤差・停止不能・制御所有権競合はFAULTを保持します。
新旧の停止条件、変更した数値、維持した保護の一覧は[停止条件監査](../../PATROL_FULL_EXPERIMENT_ja.md#停止条件の監査と緩和2026-11-24)を参照してください。
アーム側に異常がラッチされた場合は全Launchを終了し、原因を取り除いて再起動します。
統括ノードが停止しても、アーム側の許可期限と既存下位層の通信監視が作用します。ROS/PC停止時に物理的な停止距離が十分かは実機で確認が必要です。
初期化の既存ハードウェア通信には有限の待ち時間があり、その間も統括ノードと状態通知は動作します。測定値の更新時刻を別に記録し、状態通知だけで実測値が新しいとは扱いません。

## 初期実装時の模擬検証

以下は実機確認前の模擬検証です。追加した実機確認と最新のテスト結果は後の節を参照してください。
模擬テストは独立したROS_DOMAIN_IDと模擬バックエンドを使用します。

2026-11-23の検証結果：関連5パッケージをビルドし、関連74テストが通過しました。
対象消失、分割・結合、無効深度、端の検出、到達不能、通信断、手動介入、停止・解除、古い通知の拒否を含みます。
操作クライアントは擬似端末とROS通信を用い、`c`送信とCtrl+C時の停止要求・正常終了も確認しました。

| 閉ループ試験 | 完了サイクル | 制御周期平均 / 最大 | 制御計算最大 | 模擬画像処理レート |
|---|---:|---:|---:|---:|
| 単果・固定ベース | 2 | 100.001 / 105.43ms | 18.04ms | 15.00Hz |
| 密集6果を含む候補 | 2 | 100.003 / 108.38ms | 16.94ms | 15.00Hz |
| 遠方の深度なし→近傍の深度あり | 2 | 100.000 / 101.56ms | 17.16ms | 15.00Hz |
| 模擬Nav2と同じ巡回目標への復帰 | 1 | 100.001 / 102.29ms | 19.86ms | 15.00Hz |

計算時間が100msを超えた回数は全試験0回です。周期間隔が100msをわずかに超えた回数は別に記録し、順に244/261/253/143回でした。
平均約10Hzで動作しましたが、各周期が必ず100ms以内となる保証ではありません。
追従中の目標の古さは試験全体で最大約99msでした。
模擬Nav2に送信した先頭2目標は、位置(1,2)m・yaw=0.3radで一致し、その到達完了後に次の(3,4)mへ進みました。

今回見つけて修正した点：Y=0への通常位置指令による下限異常、密集果実の対応付けで使用済み候補を誤って競合扱いする問題、Zの開始帯と到達許容幅の隙間で完了しなくなる問題、通信待ち中の状態通知が一時的に実測姿勢を欠損扱いする問題です。
既存の `realtime_detector.yaml` にあったコメント記号欠落も修正しました。モデル・調整値は維持しています。

```bash
source /opt/ros/humble/setup.bash
source ~/hibikino_toms_ws/install/setup.bash
source ~/yolo26_env/bin/activate
cd ~/hibikino_toms_ws
python src/harvest_task_pkg/test/run_patrol_sim.py
python src/harvest_task_pkg/test/run_patrol_sim.py --multiple
python src/harvest_task_pkg/test/run_patrol_sim.py --blind
python src/harvest_task_pkg/test/run_patrol_sim.py --navigation
```

模擬Nav2は本物のNav2 Actionインターフェースに対するテスト用サーバーです。地図上の経路計画、障害物回避、実走行の検証ではありません。
固定3D点を、模擬モーターの関節実測値から計算したFKとY/Z位置で撮影し直す閉ループです。
模擬画像の処理FPSはYOLOの実推論速度を示しません。
出力はワークスペース直下の `patrol_validation_20261123/` にまとめます。
検証用コピーでは初期化を短縮し、固定ベース複数サイクル試験だけ記憶TTLを0.5秒へ変更して同じ対象を再利用します。本番設定の90秒は維持しています。

実機で確認する項目：探索姿勢と復帰経路の干渉、Y/Z原点復帰、クローラの停止距離・オドメトリの鮮度、密集房のグループ分け、揺れ/遮蔽下のID継続、D405外部校正、実推論FPSと各軸の追従誤差。


## 2026-11-23 実機で見つかった問題と修正

- `HOME_REQUIRES_IDLE_AND_RELEASED_SWITCH`: `YSTOP`は停止済みでもPicoを一度STOPPINGへ移す。停止前のキャッシュを使った`YHOME`を禁止し、送信後の停止完了通知を待つ。
- `CONFIG_REJECTED`: 接続時の`YDISARM`直後にも同じ競合があった。新しいDISABLED/IDLE通知と整定完了後にだけ`YCFG`を送る。
- 検出が1個あるのに`locked_group_lost`: 検出信頼度が取得閾値0.45を下回り続ける場面を実測した。取得と追跡の閾値を分けた。`/patrol/scene.association_diagnostics`に取得数・採用数・除外理由・固定果実IDを記録する。
- `/patrol/navigation_event`でNav2の送信目標、token、巡回番号、受理、キャンセル要求、終端結果を比較できる。
- クローラ関連ノードのCtrl+C時にROS contextの二重終了・無効contextへのpublishが発生したため、停止指令後にcontextを終了する順序を修正した。

実機の固定ベース試験では、目標150mmに対して深度145.9mm、画像誤差X=+4.0px/Y=-17.7pxで接近完了。`c`要求から約19.3秒でY=0m、Z=5mm、関節約[9.99,110.01,-30.20]度へ復帰し、実測到達・停止を確認した。

### 今回のクローラ検証の制約

操作者確認により、車輪とオドメトリ機構は機械的に未連結だった。車輪が回ってもオドメトリはほぼ変化しないため、ゼロ速度を実測停止の証明として使えない。
**連結・較正・車輪ごとのカウント方向・停止応答を確認するまで、実走行の統合Launchを使用しないこと。** 浮上中の固定点群では、地図上の実移動・AMCL精度・走行到達も検証できない。
Nav2通信試験で使うodom基準の仮想目標・障害物層を持たないベンチ設定は、ワークスペース直下`patrol_hardware_validation_20261123/`内に限定し、製品設定へは反映していない。これは実地図でのNavigationの検証ではない。

### 修正後の検証結果

関連7パッケージのビルド、80テストを完了。STOPPING中のYHOME拒否、停止前の古いIDLE通知、Pico時刻の周回、接続時の停止通知待ち、低信頼度の取得拒否と固定対象の追跡継続を含む。模擬Nav2による中断目標の再送・到達後の次地点への遷移も再検証した。

| 実機試験 | 結果 | 実画像処理平均 | 追従計算の記録最大 |
|---|---|---:|---:|
| 固定ベース | 接近・保持・探索姿勢へ復帰 | 13.58fps | 70.84ms |
| 車輪駆動を切り離したNav2連携 | 接近・保持・復帰・同一目標再受理 | 13.72fps | 79.94ms |

統括タイマーの記録周期は両試験で平均100.000ms、最大101.58/101.75ms。100ms超の周期は339/341回で、追従計算時間の100ms超は記録上0回だった。この周期は統括ノードの測定値で、モーターの物理応答周期ではない。
2回目は深度147.4mm、画像誤差X=+4.2px/Y=-12.9pxで完了。実Nav2はodom基準の同一目標(x=0.6m,y=0,yaw=0)をtoken=1で受理・CANCELED、その後token=2で再受理した。巡回番号0を維持し、次地点への誤遷移はなかった。試験終了時の停止要求もCANCELEDを確認した。
この試験ではTwist→PWM変換ノードを起動せず、Nav2から車輪への指令を切り離した。実走行の目標到達と停止判定の検証には数えない。

記録・試験用設定・結果はワークスペース直下`patrol_hardware_validation_20261123/`。試験ノードは終了し、クローラへゼロ指令を送って終了した。アームの保持トルクを自動OFFする変更は行っていない。
