# 実験手順：Navigation・クローラ・認識・アーム/Y/Zを統合

更新日：2026-11-23。

## 1. この試験の範囲と現在の条件

| 機能 | 使用 |
|---|---|
| Navigation・AMCL・地図 | 巡回地点へ移動 |
| クローラ・オドメトリ | 走行・実測停止確認 |
| LiDAR・LaserScan・TF | 自己位置推定・障害物認識 |
| D405・認識・房候補選択 | 探索姿勢で観測、候補を固定 |
| アーム・Yステージ・Z昇降 | 原点復帰・接近・保持・探索姿勢へ復帰 |
| EEの収穫・切断 | 今回は含まない。HOLDで`c`を待つ |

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

このLaunchがD405、追従ノード、統括ノード、クローラ通信・変換、LiDAR、Navigationを起動する。
既定で自動開始はしない。別の手動走行ノードを追加しない。

## 6. 開始前にNavigation・認識を確認

1. RVizで地図・点群/スキャン・ロボット位置を確認する。
2. RVizの`2D Pose Estimate`で地図上の初期位置・向きを設定し、AMCLの位置を確認する。
   LiDAR表示用の画面だけの場合は、Map・TF・LaserScan等を追加して地図基準で確認する。
3. D405の映像・認識を確認する。
4. 共通準備をした別端末で、必要な情報が出ることを確認する。

   ```bash
   ros2 topic echo /odom --once
   ros2 topic echo /scan --once --field header
   ros2 action list -t
   ros2 run tf2_ros tf2_echo map base_link
   ```

   `/navigate_to_pose`が存在すること、TFが更新されることを確認する。
   `/odom`が届くことだけではエンコーダの機械的な連結・正常動作の確認にはならない。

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
7. `c`を押す。`RETURNING`で探索姿勢へ戻る。
8. 実測復帰完了後に`PATROL`へ戻り、**中断していた同じ目標地点へ再開する**。
9. その目標の`SUCCEEDED`を受けてから、次の巡回地点へ進む。

`c`はHOLDだけで有効。Spaceで停止、`r`は解除してIDLEへ戻るだけ、`q`は停止要求を送って操作クライアントを終了する。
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

## 9. 停止・終了・復旧

1. 操作クライアントでSpaceを押す。サービスでも停止できる。

   ```bash
   ros2 service call /patrol/stop std_srvs/srv/Trigger '{}'
   ```

2. Navigationのキャンセルと、実際のクローラ・アーム/Y/Zの停止を確認する。
3. 端末AのLaunchをCtrl+Cで終了する。操作クライアントは`q`で終了する。

STOPPEDからの再開は、停止と原因解消を確認して`r → s`。
追従ノード側にラッチされた通信・機構異常ではLaunchを終了し、原因を除去して再起動する。
復帰失敗時に巡回を手動で再開しない。停止時の自動トルクOFFは追加していない。

詳しいパラメータ、房候補の制約、検証結果は[構成・設定説明](src/harvest_task_pkg/README_patrol_approach_ja.md)を参照。
