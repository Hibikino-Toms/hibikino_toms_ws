# 実験手順：Navigation・クローラ・認識・アーム/Y/Zを統合

更新日：2026-11-24。

## 1. この試験の範囲と現在の条件

| 機能 | 使用 |
|---|---|
| Navigation・AMCL・地図 | 巡回地点へ移動 |
| クローラ・オドメトリ | 走行・実測停止確認 |
| LiDAR・LaserScan・TF | 自己位置推定・障害物認識 |
| D405・認識・房候補選択 | 探索姿勢で観測、候補を固定 |
| アーム・Yステージ・Z昇降 | 原点復帰・接近・保持・探索姿勢へ復帰 |
| EEの収穫・切断 | 今回は含まない。HOLD後にフック照準を観測し、確定後`c`を待つ |

**現状は車輪とオドメトリ機構が未連結。この実走行手順は連結・較正後に実施する。**
値がゼロでも、車輪の停止を確認したことにはならない。
浮かせた状態では点群が移動に伴って変化せず、実地図での走行到達・自己位置推定を評価できない。
現在試す場合は[クローラ移動なしの手順](PATROL_STATIONARY_EXPERIMENT_ja.md)を使用する。

2026-11-23の確認は、実アーム/Y/Zの接近・保持・復帰と、**車輪への指令を切り離した実Nav2の目標受理・キャンセル・同一目標再受理**まで。
実走行での到達・停止は未検証。検証用の`nav2_suspended_bench.yaml`を地上運転に使用しない。

## 2. 実走行前の準備

1. 車輪とオドメトリ機構を連結し、左右の回転に対応したカウント・速度・方向・停止応答を確認する。
2. 使用する地図と実際の場所を一致させる。
3. 探索姿勢・Y/Z原点復帰・アーム復帰経路の干渉を確認する。
4. 他の走行・収穫・アーム・カメラ操作ノードを終了する。
   旧`navigation_all.launch.py`、`crawler_auto_harvest.launch.py`、`crawler_control.launch.py`、`vision_xy_tracking.launch.py`と併用しない。
5. トマトを固定し、巡回中の探索姿勢から観測できる位置に置く。

## 3. 共通準備・ビルド

使用する端末ごとに実行する。

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
source ~/yolo26_env/bin/activate
```

コード変更後は、一度ビルドする。

```bash
colcon build --symlink-install --packages-select \
  y_axis_controller_pkg arm_controller_pkg vision_pkg harvest_task_pkg \
  my_nav_package cart_controller_pkg crawler_robot_pkg
source install/setup.bash
```

## 4. 地図・巡回地点・探索姿勢を設定

| ファイル | 設定 |
|---|---|
| [patrol_approach.yaml](src/harvest_task_pkg/config/patrol_approach.yaml) | `navigation.waypoints`、探索姿勢、候補選択、到達判定 |
| [vision_xy_tracking.yaml](src/vision_pkg/config/vision_xy_tracking.yaml) | モデル、カメラ変換、目標距離、画像目標、各軸設定 |
| [nav2_params.yaml](src/my_nav_package/config/nav2_params.yaml) | Navigation・AMCL・costmap等 |
| [maps.yaml](src/my_nav_package/maps/maps.yaml) | 使用する地図画像、解像度、原点 |

`patrol_approach.yaml`の`navigation.waypoints`に実地図の地点を登録する。
次は書式例であり、実験場所の座標ではない。他の`navigation`項目を削除しない。

```yaml
navigation:
  frame_id: map
  # 他の設定項目は残す
  waypoints:
    - {x: 1.0, y: 2.0, yaw: 0.0}
    - {x: 3.0, y: 2.0, yaw: 3.14159265}
```

位置はm、yawはrad。未登録の`waypoints: []`では探索姿勢到達後に`WAIT_ROUTE`で待つ。
最後の地点に到達すると先頭へ戻る巡回となる。
探索姿勢の既定値は関節`[10,110,-30]`度、Y=`0m`、Z=`0.005m`。

現在の実験設定は`map`座標の`{x: 5.0, y: -0.45, yaw: 0.0}`の1地点。
Publish Pointの`(5.0, -0.45, 0.0)`はXYZ位置で、最後の0は高さであり向きではない。到着yawは別に0radを設定した。
YAMLの変更は次回Launch起動時に読み込む。起動中の`/rviz_goal_pose`は地点の追加なので、置換のつもりで繰り返し送信しない。

## 5. 端末A：全部入りLaunchを起動

第1・2節の条件を満たしてから実行する。

```bash
ros2 launch my_nav_package patrol_approach.launch.py \
  mode:=navigation backend:=can_mixed \
  synthetic_camera:=false show_window:=true \
  auto_start:=false \
  start_crawler:=true start_lidar:=true start_navigation:=true \
  config_file:=$HOME/hibikino_toms_ws/src/harvest_task_pkg/config/patrol_approach.yaml \
  tracking_config:=$HOME/hibikino_toms_ws/src/vision_pkg/config/vision_xy_tracking.yaml \
  map:=$HOME/hibikino_toms_ws/src/my_nav_package/maps/maps.yaml \
  nav_params:=$HOME/hibikino_toms_ws/src/my_nav_package/config/nav2_params.yaml
```

このLaunchがD405、追従ノード、統括ノード、クローラ通信・変換、LiDAR、Navigation、専用RVizを起動する。
既定で自動開始はしない。別の手動走行ノードを追加しない。

再起動は、前のLaunchを起動した端末でCtrl+Cを押し、全ノードの終了を待ってから行う。
画像認識ノードやRVizのウィンドウだけを閉じても、統括・クローラ通信・LiDARなどは残る。
二重起動すると同じシリアルポートとTFを複数ノードが使用し、オドメトリ異常やNav2の異常終了を起こす。
残っているかは次で確認する。表示される既存Launchを終了してから再起動する。

```bash
pgrep -af '[r]os2 launch my_nav_package patrol_approach.launch.py'
```

## 6. 開始前にNavigation・認識を確認

1. 専用の`patrol_approach.rviz - RViz`で地図と`Map: Status: Ok`を確認する。
   地図の受信設定は`Reliable / Transient Local`。RVizがmap_serverより後に起動しても地図を受信できる。
2. `2D Pose Estimate`を選び、地図上の実際の現在位置から向いている方向へドラッグする。
   AMCLが`map → odom`を生成した後に、地図上へ点群・スキャンが重なり、Nav2の起動が完了する。
   初期位置設定前の`queue is full`はTF待ちでも発生する。点群受信だけで自己位置が確定したとは判断しない。
   点群が壁と重なるか確認し、ずれていれば実際の位置・向きを指定し直す。
3. D405の映像・認識を確認する。
4. 共通準備をした別端末で、必要な情報が出ることを確認する。

   ```bash
   ros2 topic echo /odom --once
   ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable --field info
   ros2 topic echo /livox/lidar --once --qos-reliability best_effort --field header
   ros2 topic echo /scan --once --qos-reliability best_effort --field header
   ros2 action list -t
   ros2 run tf2_ros tf2_echo map base_link
   ```

   `/navigate_to_pose`が存在すること、TFが更新されることを確認する。
   `/odom`が届くことだけではエンコーダの機械的な連結・正常動作の確認にはならない。

表示用の主なLaunch引数：

| 引数 | 既定値・用途 |
|---|---|
| `start_rviz` | `true`。既存RVizを使う場合は`false` |
| `rviz_config` | `my_nav_package/rviz/patrol_approach.rviz` |
| `rviz_fixed_frame` | `map`。初期位置設定後に地図と点群を比較する |
| `lidar_config` | `livox_ros_driver2/config/MID360_config.json`。MID360とホストIPの設定 |

LiDAR受信は`patrol_lidar.launch.py`、表示は専用RVizへ分離している。従来の地図作成Launchは別構成のまま。
変更後は`my_nav_package`をビルドし、`source install/setup.bash`してから起動する。

専用RVizには`Global Costmap`（`/global_costmap/costmap`）と`Local Costmap`（`/local_costmap/costmap`）も表示する。
Map型・Color Scheme=`costmap`・Reliable / Transient Localで購読する。
起動中のRVizへ設定だけ反映する場合は、File → Open Configで
`~/hibikino_toms_ws/src/my_nav_package/rviz/patrol_approach.rviz`を開く。別の統合Launchを重ねて起動しない。

現在の障害物認識経路は`/livox/lidar`（3D点群）→`pointcloud_to_laserscan`→`/scan`（2D）→AMCL・local/global costmap。
画像上の3D点群表示と、走行に使う2Dコストマップは別の表示である。
変換対象は`livox_frame`の高さ0.1〜1.5m、距離0.8〜20mで、各方位の近い点をスキャンにまとめる。
コストマップの障害物登録距離は2.5m、消去用raytraceは3m。
この高さ範囲外の障害物や0.8m未満の新しい観測は含まれないので、実走行時に必要な障害物の高さ・近距離検出を実測して見直す。
コストマップが配信されているだけで、全ての障害物を検出できる保証にはならない。

2026-11-24の実機表示確認：8秒間で点群83件・スキャン82件を受信し、地図表示、`map → livox_frame`、Nav2各サーバーのactiveを確認した。
`auto_start:=false`のIDLEで行い、クローラ速度指令・PWMはゼロ。走行到達の検証は含まない。

別件として現在の`nav2_params.yaml`は`inflation_radius: 0.15`が内接半径約0.225mより小さいという警告が出る。
表示は可能だが、実走行前にlocal/global costmapの両方を機体寸法・通路幅に合わせて見直すこと。この表示修正では走行パラメータを変更していない。

**RVizからNav2へ直接ゴールを送らず、巡回目標は統括ノードへ登録する。**
通常は第4節のYAMLを使う。RVizで追加する場合はPoseStampedの出力先を`/rviz_goal_pose`に設定し、IDLEまたはWAIT_ROUTEで登録する。

## 7. 端末B：操作と確認順序

共通準備後、操作クライアントを起動する。

```bash
ros2 run harvest_task_pkg patrol_keys
```

Navigationモードでは`/patrol/confirm_stationary`を使わない。新鮮なオドメトリで停止を確認する。

1. `s`を押す。
2. `WAIT_BASE_STOP → INITIALIZING`でクローラ停止、Y/Z原点復帰、探索姿勢到達を待つ。
3. `PATROL`で巡回地点へ走行する。アーム・Y/Zは探索姿勢を保持する。
4. 中央付近の安定した房候補を採用すると、`STOPPING_BASE`でNav2をキャンセルする。
5. Nav2の終端結果と実測停止の両方を確認してから`APPROACH`へ進む。
6. `SETTLING → HOLD`、理由`approach_complete`を確認する。この段階では収穫しない。
7. Hook observation画面で房内の1果をクリックして`h`。停止後5秒撮影し、照準10件以上の集約を試す。
   不足／不一致なら正面基準+20°、次に−20°へ可能な範囲で移り、各停止後に5秒撮影する。
   `HOOK_CONFIRMED`と緑の`AIM CONFIRMED`を確認して`c`を押す。`RETURNING`で探索姿勢へ戻る。
   全視点失敗時は`HOOK_FAILED`で保持し、`b`で未確定として復帰する。収穫は実行しない。
8. 実測復帰完了後に`PATROL`へ戻り、**中断していた同じ目標地点へ再開する**。
9. その目標の`SUCCEEDED`を受けてから、次の巡回地点へ進む。

`c`はHOOK_CONFIRMEDだけで有効。Spaceで停止、`r`は解除してIDLEへ戻るだけ、`q`は停止要求を送って操作クライアントを終了する。
従来のHOLD→cだけの試験には`hook_observation_enabled:=false`を指定する。
観測設定・記録・未検証の側方移動については[固定ベース手順](PATROL_STATIONARY_EXPERIMENT_ja.md#観測設定と保存先)を参照。
対象が見つからなければ巡回を継続する。接近確認済み対象の再選択抑制は既定90秒間。

## 8. 端末C：巡回再開・状態を確認

共通準備後、必要なトピックを別々の端末で確認する。

```bash
ros2 topic echo /patrol/state --field data --full-length
```

```bash
ros2 topic echo /patrol/navigation_event --field data --full-length
```

```bash
ros2 topic echo /patrol/result --field data --full-length
```

| 確認箇所 | 正常時の見方 |
|---|---|
| 接近前 | Nav2キャンセルの`goal_result.status=5`（CANCELED）と、`base_stopped=true`を確認 |
| 接近完了 | `state=HOLD`、`reason=approach_complete`、`tracker.stopped=true` |
| 復帰完了 | `tracker.exploration_ready=true`の後に`PATROL` |
| 中断目標の復帰 | 前後の`goal_sent.goal`のx/y/yawが一致し、`route_index`が同じ。`token`は新しくなる |
| 次地点への移行 | 再開した目標の`goal_result.status=4`（SUCCEEDED）後にだけ巡回番号が進む |

`base_stopped`は正常なエンコーダが前提。指令ゼロや壊れたオドメトリで代用しない。
巡回状態の保存はノード動作中だけ。Launch再起動をまたいで、中断した地点を自動復元する仕様ではない。

### `exploration_posture_drift`で巡回を中止した場合

探索姿勢の条件は、各関節が指定角度から1度以内、Y/Zが指定位置から4mm以内、さらに0.5秒の計測窓で停止が確認できること。
停止確認は各関節の変動幅0.007rad（約0.40度）以内、Y/Zの変動幅2.5mm以内、計測間隔0.5秒未満、YがIDLE・出力ゼロ、Zが非動作中を要求する（値は`mechanism`設定）。
走行中に条件が外れた周期はクローラへの出力をゼロにする。
2026-11-24修正：以前は巡回開始からの経過時間を使っていたため、開始8秒後以降は一時的な条件不成立でも即FAULTになっていた。
現在は継続時間を使い、保持条件が1秒外れ続けたら自動補正へ移る。

```text
PATROL
 → STOPPING_FOR_POSTURE（同じ巡回目標を保存、Nav2キャンセル、車輪の実測停止）
 → RESTORING_EXPLORATION（既存のRETURN処理でアーム・Y/Zを探索姿勢へ補正）
 → PATROL（実測到達・停止確認後、中断した同じ目的地へ再開）
```

単に停止して操作待ちにはせず、自動的に補正・再開する。補正のためにクローラを一時停止する。
関節は既存の速度・加速度制限付き関節空間経路で探索角度へ戻し、Y/Zは探索位置へ戻す。
Y探索位置が0mで下限位置にいなければ、既存のリミット離脱・原点復帰処理を使用する。
補正ではEEを動かさず、Zの移動速度・可動範囲や関節制限は既存の設定を使う。

| `patrol`の設定 | 既定値・意味 |
|---|---|
| `exploration_correction_enabled` | `true`。`false`では継続不成立が`settle_timeout_sec`を超えるとFAULT |
| `exploration_correction_confirm_sec` | `1.0`秒。不成立の継続時間。モード切替後の0.5秒の停止計測窓を考慮 |
| `exploration_correction_max_attempts` | `3`回。同じ不安定状態に対する補正要求の上限 |
| `settle_timeout_sec` | `12.0`秒。保持がこの時間連続して安定した後に補正回数をリセット。接近後の整定待ちにも使用 |

補正開始前の停止待ちは`navigation.stop_timeout_sec`、補正移動は`mechanism.return_timeout_sec`で打ち切る。
補正回数上限では`RECOVERY_REQUIRED`で保持する。カメラ・観測の一時欠落は下記の回復処理を使う。
駆動通信異常・原点喪失・実測停止失敗など、位置と停止を保証できない異常はFAULTを維持する。
Spaceによる中断はSTOPPEDとなり、古い補正要求から自動再開しない。
補正の途中では房候補の新規採用・接近を行わない。経路番号は補正で進めず、Nav2の到達成功後に進める。
新たな監視値は次で確認できる。

```bash
ros2 topic echo /patrol/tracker_state --field data --full-length
ros2 topic echo /patrol/state --field data --full-length
```

`tracker_state.exploration_check.blocking_conditions`に、位置誤差か停止未確認かを表示する。
`joint_error_rad`、`y_error_m`、`z_error_m`は設定姿勢との差。
`exploration_check.stop`に、計測窓の変動幅・最大計測間隔・Y/Zの動作状態を記録する。
`/patrol/state`の`exploration_not_ready_sec`はPATROLで継続した不成立時間、`exploration_correction_attempts`は補正要求回数。
`/patrol/navigation_event`に`posture_correction_requested`と`posture_correction_complete`を送信する。
FAULT直前の診断はログと`/patrol/result`の`mechanism_pose`にも残る。
位置ずれと停止計測の揺らぎは診断で区別する。今回の実装変更後の実機補正・再走行は未確認。

### 停止条件の監査と緩和（2026-11-24）

対象はこの巡回Launchの統括・`arm_patrol_tracker`・画像処理と、それらが使うバックエンド。
旧アーム・通常収穫・単独EE制御の停止条件は変更しない。Picoファームウェアの追加書き換えは不要。

| 条件 | 従来 | 現在の処理 |
|---|---|---|
| 探索姿勢・停止確認の揺らぎ | 巡回開始8秒後以降は一瞬の不成立でもFAULT | 継続不成立1秒で補正。停止計測の関節変動幅0.0035→0.007rad、直動1.5→2.5mm、計測間隔0.3→0.5秒 |
| 接近画像が古い | 0.25秒超で指令を保留 | 巡回経路だけ0.4秒へ。0.4秒超の画像では移動指令を作らない。姿勢同期差0.12→0.15秒 |
| カメラ画像が1秒届かない | 即FAULT、初期化中も中断 | `RECOVERING`で保持して再接続待ち。新しい画像3件・0.6秒以上の回復を確認して再開 |
| 初期化・探索復帰中のカメラ途絶 | 初期化中断→アーム異常ラッチ | カメラを使わない既定経路・原点復帰はモーター実測監視下で完了し、画像回復まで巡回を許可しない |
| オドメトリ／モーター計測時刻の一時的な古さ | 即FAULT | ドライバー通信が正常な場合、保持して新鮮な実測値・停止確認を待つ。実際の駆動通信異常は下段の保護を維持 |
| 対象の一時消失・房の分割／結合 | 1.5秒でFAULT | 消失許容3秒。その後保持して同じIDを最大8秒再確認。確定できなければ見送り・探索姿勢へ復帰 |
| IK到達不能 | 1周期でFAULT | その周期は保持。1秒継続すれば今回の対象を見送り、探索姿勢へ戻って巡回再開 |
| 無深度接近の距離・時間上限 | 全体FAULT | 前進上限は維持し、今回の対象を見送って探索姿勢へ戻る。前進量を自動で追加しない |
| Z画像補正の時間／移動量上限・予定目標がZ範囲外 | 全体FAULT | Zを止めて今回の対象を見送り、探索姿勢へ戻る。実際のリミット作動・原点喪失は緩和しない |
| 接近90秒で未到達 | FAULT | 対象を見送り、探索姿勢へ戻る。収穫成功として記録しない |
| 接近後に整定しない | 8秒でFAULT | 12秒待つ。その後は同じ対象の画像に基づく位置合わせを上限付きで再開 |
| Nav2サーバー待ち／応答／feedback | 15／3／3秒 | 30／5／6秒。目標拒否・終端ABORT・feedback途絶は停止・キャンセル確認後に同じ目的地へ再試行 |
| フック観測プロセスの一時的な通知欠落 | 即FAULT | 保持して回復待ち。古い照準を無効化して再撮影 |
| フック視点の到達時間超過 | 全体FAULT | 保持して次の設定視点を試す。視点数上限後はHOOK_FAILED |
| 回復待ち20秒／同種回復3回を超過 | 直ちにFAULTとなることが多い | `RECOVERY_REQUIRED`で保持。原因確認後に`r → s`で明示的に再開始 |

`RECOVERING`中はNav2をキャンセルし、クローラの実測停止とアーム/Y/Zの保持を確認する。
観測は異なる撮影時刻で数え、同じ画像や状態heartbeatを3件として数えない。
対象ID、サイクル、関節基準を引き継げる場合に限って再開する。別の果実への自動切替は行わない。
回復後も無深度接近の累計移動量・時間と、同じZ補正サイクルの移動量・動作時間を保持する。
新しい果実・新しいサイクルとして偽装して上限を補充しない。回復待ち中の旧指令は受理しない。
対象を見送った場合は失敗記憶へ登録し、既存の`failed_ttl_sec`に従って再選択を抑制する。
カメラのUSB切断自体を直したものではない。物理的な切断が続けば回復待機・操作待ちになる。

調整は`src/harvest_task_pkg/config/patrol_approach.yaml`の`recovery`と`patrol`、`mechanism`、`navigation`で行う。
`recovery.enabled: false`では従来の異常停止方針へ戻る。位置・速度の単位はm/rad/s。

| `recovery`設定 | 既定値 |
|---|---:|
| `wait_timeout_sec` | 20秒（回復待ち上限） |
| `stable_sec` / `fresh_samples` | 0.6秒／3件（再開確認） |
| `target_reacquire_sec` | 8秒（同じ対象の再確認） |
| `retry_delay_sec` | 1秒（再試行の最小待ち） |
| `max_attempts` | 同種3回（12秒の安定した巡回でリセット） |
| `observation_max_age_sec` / `pose_sync_tolerance_sec` | 0.4秒／0.15秒 |
| `unreachable_confirm_sec` | 1秒（到達不能の継続確認） |

`/patrol/state.recovery`に理由・段階・経過時間・観測数・再開先を表示する。
`/patrol/navigation_event`に`recovery_requested`／`recovery_complete`、`/patrol/result`に`target_skipped`／`recovery_required`を記録する。
回復待ちでもSpaceは有効。停止操作・Nav2の外部キャンセルは自動再開せず、`r → s`を要求する。

#### 停止保護を維持する条件

- ドライバーが報告するモーター異常フラグ・電圧異常、過大な関節追従誤差（0.15rad）。過電流等の検出は既存ドライバーの通知能力に依存し、新しい電流センサーや独立ストール検出器を追加したわけではない。
- CAN／Dynamixel／Y・Zの実際の通信異常、原点喪失、破損・非数値のセンサー値、所有権競合、制御ノードの再起動・リース失効。位置・停止状態が保証できないため自動で異常解除しない。
- 実測関節角の可動域外、Y/Zの物理リミット作動・推定範囲逸脱、原点復帰の不整合・探索距離上限、YのSPEED停止（ストールの疑い）、停止不能、Yの無指令パルス累計11以上。
- 速度・加速度・一周期移動量の上限、無深度接近・Z移動量の上限そのもの。計画目標が実現できない場合は保持・見送りへ変更するが、範囲を超える指令は送らない。
- アーム動作中の実測ベース移動。機構の干渉回避に必要な停止条件として維持する。
- Nav2の応答／結果が不明で、目標の取消・終了を確認できない場合。別目標を重ねて送らない。

これらの保護は異常検出後の動作を保証する測定の前提であり、閾値を一律に拡大しない。停止時の自動トルクOFFも追加していない。

#### 今回の確認結果

- `arm_controller_pkg`、`vision_pkg`、`harvest_task_pkg`、`my_nav_package`のビルド成功。
- オフラインで回復処理21項目を確認。同じ対象の再確認、異なる画像3件、実測停止前の再開拒否、見送り復帰、Nav2同一目標、回復上限、手動停止、重大異常ラッチ、Z予算の維持を確認した。
- 既存の房認識・到達・記憶・所有権・古い指令拒否の単体テスト25件が成功。
- 模擬アームFK・模擬カメラ・模擬Nav2の閉ループで、初期化→巡回→接近→保持→復帰→同じ巡回目標の再受理→次地点→停止を約30.8秒で確認した。模擬カメラ約15Hz、制御周期平均約100ms。実画像推論の速度測定ではない。
- 実機の補正動作、再接続中の保持、ケーブル引き回し、停止距離、電流・もぎ取り動作は今回未検証。実機モーター・ファームウェアはこの変更で操作していない。

再確認のコマンド（共通setup・venv有効化後、実機Launchを停止した状態）：

```bash
# 環境のpytest/anyioプラグイン競合を避け、このテストだけ実行する。
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q src/harvest_task_pkg/test/test_patrol.py
# 独立したROS_DOMAIN_ID、模擬バックエンド。カメラ・車輪・LiDAR・RVizは実機起動しない。
python src/harvest_task_pkg/test/run_patrol_sim.py --navigation
```

回復処理21項目のローカルスクリプト・結果は`patrol_display_trials_20261124/recovery_policy/`、
閉ループ結果は`patrol_validation_20261123/navigation/summary.json`に保存した（Git対象外）。
変更反映はLaunchを終了して`source install/setup.bash`後、同じ起動コマンドを使用する。新しい操作キーは不要。

## 9. 停止・終了・復旧

1. 操作クライアントでSpaceを押す。サービスでも停止できる。

   ```bash
   ros2 service call /patrol/stop std_srvs/srv/Trigger '{}'
   ```

2. Navigationのキャンセルと、実際のクローラ・アーム/Y/Zの停止を確認する。
3. 端末AのLaunchをCtrl+Cで終了する。操作クライアントは`q`で終了する。

STOPPEDからの再開は、停止と原因解消を確認して`r → s`。
追従ノード側にラッチされた通信・機構異常ではLaunchを終了し、原因を除去して再起動する。
Yステージの`UNCOMMANDED_SPEED_PULSES`は、修正版Picoでは方向不明のパルスを累計10まで許容し、11で異常停止する。
許容分を推定位置へ加算せず、正常なY原点復帰または明示的な異常解除で累計をリセットする。10パルスは約1.57mm相当。
この変更はPicoへの書き込み後に有効となる。詳しくは[YステージREADME](src/y_axis_controller_pkg/README_ja.md#配線換算)を参照。
復帰失敗時に巡回を手動で再開しない。停止時の自動トルクOFFは追加していない。

詳しいパラメータ、房候補の制約、検証結果は[構成・設定説明](src/harvest_task_pkg/README_patrol_approach_ja.md)を参照。
