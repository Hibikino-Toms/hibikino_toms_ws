# 実験手順：クローラ移動なしで房へ接近・保持・復帰

更新日：2026-11-23。

## 1. この試験で動くもの

| 機能 | 使用 |
|---|---|
| D405・認識・房候補選択 | 実機 |
| アーム（CAN q1/q2・Dynamixel q3） | 実機で動く |
| Yステージ・Z昇降 | 実機で原点復帰・接近・復帰する |
| クローラ・Navigation・LiDAR | 起動しない |
| EEの収穫・切断 | 実行しない |

**「移動なし」はクローラ移動なしという意味。アーム・Y/Zは動く。**
車輪とオドメトリが未連結の現在は、このモードで接近・復帰を試す。
2026-11-23に実カメラ・実アーム/Y/Zで接近・保持・探索姿勢への復帰を確認済み。

## 2. 起動前の準備

1. クローラを固定・停止し、走行しない状態にする。
2. アーム・Y/Zの電源、下限スイッチ、可動範囲を確認する。起動後の初回`s`で原点復帰する。
3. トマトを固定し、探索姿勢からカメラに入る位置に置く。
4. 他のD405利用プログラム、アーム/Y/Z操作ノードを終了する。
   `vision_xy_tracking`、旧収穫Launch、手動操作Launchとの同時使用はしない。

## 3. 共通準備・ビルド

使用する端末ごとに実行する。

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
source ~/yolo26_env/bin/activate
```

コード変更後は、端末Aで一度ビルドする。

```bash
colcon build --symlink-install --packages-select \
  y_axis_controller_pkg arm_controller_pkg vision_pkg harvest_task_pkg \
  my_nav_package cart_controller_pkg crawler_robot_pkg
source install/setup.bash
```

## 4. 端末A：実機Launchを起動

```bash
ros2 launch my_nav_package patrol_approach.launch.py \
  mode:=stationary backend:=can_mixed \
  synthetic_camera:=false show_window:=true \
  auto_start:=false \
  config_file:=$HOME/hibikino_toms_ws/src/harvest_task_pkg/config/patrol_approach.yaml \
  tracking_config:=$HOME/hibikino_toms_ws/src/vision_pkg/config/vision_xy_tracking.yaml
```

カメラ映像・検出が表示されることを確認する。起動だけではモーター動作を開始しない。
このモードでは`start_crawler`等の指定によらず、クローラ・Navigation・LiDARは起動しない。

## 5. 端末B：固定確認・操作

共通準備後、クローラが動かないことを確認して実行する。

```bash
ros2 service call /patrol/confirm_stationary std_srvs/srv/Trigger '{}'
ros2 run harvest_task_pkg patrol_keys
```

`success=True`は固定確認要求の受理であり、車輪センサーによる停止確認ではない。
キーは**操作クライアントの端末**へ入力する。表示中のカメラウィンドウでも操作できる。

| 入力 | 操作 |
|---|---|
| `s` | 初期化・探索姿勢への移動・対象選択・接近を開始 |
| `c` | 接近完了のHOLDから探索姿勢へ戻す |
| Space | 停止・保持 |
| `r` | STOPPED/解除可能なFAULTからIDLEへ。動作は再開しない |
| `q` | 停止要求を送り、操作クライアントを終了 |

### 通常の確認順序

1. `s`を押す。
2. `INITIALIZING`でY/Z原点復帰・アーム探索姿勢への到達を待つ。
3. `PATROL`で候補を選び、`STOPPING_BASE → APPROACH`へ進む。
   固定モードの`PATROL`は認識・候補選択の待機で、走行はしない。
4. 遠方では画像による接近、近傍では有効深度による距離調整を確認する。
5. `SETTLING → HOLD`、理由`approach_complete`になったことを確認する。
6. そのまま待ち、画像目標でアーム・Y/Zが再移動しないことを確認する。
7. `c`を押す。`RETURNING`でY原点復帰、アーム・Zの探索姿勢への復帰を待つ。
8. `PATROL`と探索姿勢到達を確認する。

同じ対象への繰り返し接近を抑える記憶は、既定で90秒間有効。
復帰直後に同じトマトへ再接近しなくても正常。対象がない場合も`PATROL`で待機する。
`c`はHOLDだけで受理し、他の状態で押した入力を予約しない。

## 6. 端末C：状態確認

共通準備後、必要なものを別々の端末で表示する。

```bash
ros2 topic echo /patrol/state --field data --full-length
```

```bash
ros2 topic echo /patrol/scene --field data --full-length
```

```bash
ros2 topic echo /patrol/tracker_state --field data --full-length
```

確認する項目：

- 完了時：`state=HOLD`、`reason=approach_complete`、`tracker.stopped=true`。
- 復帰時：`state=PATROL`、`tracker.exploration_ready=true`。
- 追跡：`target_id`、画像の`pixel_error`、`depth_m`、`association_reason`。
- 除外理由：`association_diagnostics.rejected`。検出数があっても信頼度・形状などで除外されることがある。

## 7. 調整する設定

| 設定ファイル | 主な項目 |
|---|---|
| [patrol_approach.yaml](src/harvest_task_pkg/config/patrol_approach.yaml) | `mechanism.exploration_joints_deg`、`exploration_y_m`、`exploration_z_m`、`selection`、`clusters`、`arrival` |
| [vision_xy_tracking.yaml](src/vision_pkg/config/vision_xy_tracking.yaml) | モデル、カメラ変換、画像目標、目標距離、関節制限、各軸速度・通信 |

探索姿勢の現在値は関節`[10,110,-30]`度、Y=`0m`、Z=`0.005m`。
関節角の和と追従設定の`target.goal_yaw_deg`を一致させる。カメラ校正用の角度基準とは別の設定。
位置はROS上でm、角度はrad。ただし`*_deg`は度。
設定変更後はLaunchを終了して起動し直す。詳細は[構成・設定説明](src/harvest_task_pkg/README_patrol_approach_ja.md)を参照。

## 8. 停止・復旧

1. 操作クライアントでSpaceを押す。サービスでも停止できる。

   ```bash
   ros2 service call /patrol/stop std_srvs/srv/Trigger '{}'
   ```

2. 状態と実機の停止を確認する。FAULT時は理由を確認し、自動再試行しない。
3. 端末AのLaunchをCtrl+Cで終了する。操作クライアントは`q`で終了する。

STOPPEDからは`r → s`で再開する。追従ノード側にラッチされた通信・機構異常は、原因を除去してLaunchを再起動する。
停止・終了をトルクOFFとは扱わない。電源を切る場合は別途機構を支持する。

## 9. 実機を一切動かさない模擬起動

端末Aは次に置き換える。端末Bは固定確認サービスが不要で、`patrol_keys`から`s`を押す。

```bash
ros2 launch my_nav_package patrol_approach.launch.py \
  mode:=stationary backend:=sim synthetic_camera:=true show_window:=true
```

模擬試験と実機試験は同時に起動しない。
