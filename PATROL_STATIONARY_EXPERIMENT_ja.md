# 実験手順：クローラ移動なしで房へ接近・保持・復帰

更新日：2026-11-24。到達後のフック観測を追加（この追加分は実機未検証）。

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
ros2 run harvest_task_pkg patrol_keys
```

`patrol_keys`が起動したら、固定ベースを確認した後に`f`を押すと上記サービスを呼び出せます。その後`s`で初期化・探索を開始します。`f`は台車を停止する機能ではなく、操作者の停止確認を登録します。

`success=True`は固定確認要求の受理であり、車輪センサーによる停止確認ではない。
キーは**操作クライアントの端末**へ入力する。表示中のカメラウィンドウでも操作できる。

| 入力 | 操作 |
|---|---|
| `s` | 初期化・探索姿勢への移動・対象選択・接近を開始 |
| `h` | HOLDで果実をクリック後、5秒間のフック照準観測を開始 |
| `c` | 照準確定のHOOK_CONFIRMEDから探索姿勢へ戻す |
| `b` | 全視点で照準が得られないHOOK_FAILEDから、未確定のまま戻す |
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
7. **Hook observation READ ONLY**の画面で、接近した房の中の1果をクリックする。
8. `h`を押す。停止確認後に`HOOK_OBSERVING`で5秒間撮影・照準集約する。
   既定で異なる撮影時刻の候補を10件以上集め、80%以上が半径5mmに入れば採用する。
9. 集まらない／ばらつく場合は、`HOOK_MOVING`で房内の選択果を回り込む＋20°視点、
   次に元の正面から−20°視点へ移り、**各視点で実測到達・停止後に5秒撮影**する。
   Y/Zはこの移動中保持する。＋20°は+Zから見た周回の正方向。単に手首を20°回す動作ではない。
   関節制限などで移れない視点は実行せず、次の視点を試す。工具全体の干渉回避は未検証なので、側方も含め移動範囲を空ける。
10. 画面に緑の`AIM CONFIRMED`、状態`HOOK_CONFIRMED`が出たら`c`を押す。
    `RETURNING`でY原点復帰、アーム・Zの探索姿勢への復帰を待つ。EEの展開・押込み・収穫は行わない。
11. 全視点でだめなら`HOOK_FAILED`で保持。`c`は受理しない。`b`で未確定として復帰、またはSpaceで停止する。
12. `PATROL`と探索姿勢到達を確認する。Navigation使用時も中断した同じ目標へ戻る。

同じ対象への繰り返し接近を抑える記憶は、既定で90秒間有効。
復帰直後に同じトマトへ再接近しなくても正常。対象がない場合も`PATROL`で待機する。
`c`は`HOOK_CONFIRMED`だけで受理し、他の状態で押した入力を予約しない。
従来の「HOLD→c→RETURNING」だけを試すときは、起動引数に`hook_observation_enabled:=false`を付ける。

### 観測設定と保存先

`src/harvest_task_pkg/config/patrol_approach.yaml`の`hook_observation`で、撮影時間・件数・集約半径・採用率・視点移動の速度を調整する。
枝認識のHSV・深度・`peduncLe`専用しきい値は`src/vision_pkg/config/hook_observation.yaml`。
統合経路のモデル・解像度・通常の検出しきい値は、共通の`vision_xy_tracking.yaml`を使う。
`peduncLe`だけはhook側の`detector.peduncle_confidence`（既定0.05）を共通の1回の推論へ反映する。

処理したRGB-D・マスク・撮影時刻TFはワークスペース直下の
`hook_trials_20261124/patrol_observations/<session>_cycle..._view..._request.../frames/`へ保存。
`consensus.json`には各候補・採否・件数・設定を保存する。全30fps画像を記録する動画ではなく、観測処理したフレームの記録。
`/patrol/hook_state`で件数・経過時間・採否、`/patrol/state`で状態と視点を確認できる。

今回の検証結果・条件と再実行コマンドは[フック観測README](src/vision_pkg/README_hook_observation_ja.md#patrol_approachとの統合2026-11-24)を参照。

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
