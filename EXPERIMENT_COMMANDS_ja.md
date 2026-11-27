# 実験用コマンド集

更新日：2026-11-23。現在のワークスペースにある実装・モデルを基準に記載。

## 早見表

| 目的 | 使用するプログラム | 実機の移動 |
|---|---|---|
| YOLO26のライブ検出・セグメンテーション | `test/jetson_model_bench.py --yolo ...` | なし |
| YOLOEのテキスト指定ライブ検出・セグメンテーション | 同上 `--yoloe ...` | なし |
| SAM3のテキスト指定ライブセグメンテーション | 同上 `--sam3 ...` | なし |
| 現在のトマト追従 | `vision_xy_tracking.launch.py` | アーム・Yステージ・Z昇降 |
| D405による巡回・房候補接近・保持・復帰 | `my_nav_package patrol_approach.launch.py` | 既定は模擬。実機・巡回は明示指定 |
| 地図作成 | `mapping_all.launch.py` | クローラの手動操作で移動 |

検出単独の3コマンドはROS目標を送らず、映像表示と推論・性能計測を行う。
**D405を使うプログラムは1つずつ実行する。** モデル実験と追従Launchは、先に起動したものを終了してから切り替える。

### 巡回・接近の実験手順書

- **[移動なし：クローラ固定・実カメラ・実アーム/Y/Z](PATROL_STATIONARY_EXPERIMENT_ja.md)** — 現在のエンコーダ未連結状態で試す構成。アーム・Y/Zは動く。
- **[全部あり：Navigation・LiDAR・クローラ・実カメラ・実アーム/Y/Z](PATROL_FULL_EXPERIMENT_ja.md)** — エンコーダ連結・較正後の実走行手順。EE収穫は含まない。

## 1. 共通準備

使用する各ターミナルで実行する。

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
source ~/yolo26_env/bin/activate
```

ソースやlaunchを変更した後にビルドする場合：

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
colcon build --symlink-install --packages-select \
  y_axis_controller_pkg arm_controller_pkg vision_pkg harvest_task_pkg \
  my_nav_package cart_controller_pkg crawler_robot_pkg
source install/setup.bash
```

地図作成には既存のクローラ、Livox、SLAM Toolbox、Nav2 map server等の導入・ビルドも必要。
上のビルドコマンドは、それらの外部依存関係をインストールするものではない。

### 別の実験機へブランチを配置する場合

ソース・設定・手順書と、モデル重み・Python環境は別に用意する。
モデル重み、venv、ビルド結果、ROSBAG、実験ログはこの実験ブランチに含めない。

- 現在の追従・巡回で使用する重み：`test/yolo26l_tomato_bigsizev2-100.pt`。同じ学習済みファイルを別途コピーする。
- YOLOE/SAM3を試す場合は、各節で指定した重み・テキストエンコーダも別途配置する。
- `~/yolo26_env`に必要な推論依存関係を用意する。リアルタイム実行名はこのvenvのPythonを使用するため、シェルのactivateだけで不足する環境を補えるわけではない。
- ROS2 Humbleと各パッケージの依存関係を用意してから、上記のビルドを実行する。
- シリアル番号、CAN/Dynamixelの角度基準、リンク寸法、カメラ変換、地図と巡回地点を実験機に合わせて確認する。

実機で確認済みの範囲と未確認事項は、[巡回接近README](src/harvest_task_pkg/README_patrol_approach_ja.md)を参照。
特に、現在の車輪とオドメトリの未連結はソースの切替では解消しない。

## 2. YOLO26：学習済み3クラスをライブ表示

共通準備後に実行する。

```bash
cd ~/hibikino_toms_ws/test
python jetson_model_bench.py \
  --yolo yolo26l_tomato_bigsizev2-100.pt \
  --source realsense --serial 230322272057 \
  --width 640 --height 480 --fps 30 \
  --device 0 --imgsz 640 --conf 0.25 \
  --out ../experiment_results/yolo26
```

- モデル：`test/yolo26l_tomato_bigsizev2-100.pt`。
- 学習済みクラスは `tomato`、`peduncLe`、`main-stem`。
- このモデルではテキストプロンプトでクラスを増やせない。
- 表示はこの比較プログラムの描画。追従ノードの熟度表示・対象追跡とは別の処理。

## 3. YOLOE：テキストプロンプトでライブ表示

```bash
cd ~/hibikino_toms_ws/test
python jetson_model_bench.py \
  --yoloe yoloe-26l-seg.pt \
  --prompt "tomato,calyx,pedicel,peduncle,main stem" \
  --source realsense --serial 230322272057 \
  --width 640 --height 480 --fps 30 \
  --device 0 --imgsz 640 --yoloe-conf 0.25 \
  --out ../experiment_results/yoloe
```

- モデル：`test/yoloe-26l-seg.pt`。
- **`test` ディレクトリから実行する。** ローカルのテキストエンコーダ `mobileclip2_b.ts` もこのフォルダにある。
- `--prompt` のカンマ区切り文字列を変更して認識対象を比較できる。
- YOLOEの信頼度は `--yoloe-conf`。YOLO用の `--conf` とは別。

プロンプトの意味：

| 英語 | 意味 |
|---|---|
| `tomato` | トマトの果実 |
| `calyx` | ヘタ |
| `pedicel` | 個々の果実につながる小果柄 |
| `peduncle` | 房を支える花序・果房の柄 |
| `main stem` | 主茎 |

これらの語を指定しても、細い小果柄や主茎との接続関係を正しく認識できる保証にはならない。

## 4. SAM3：テキストプロンプトでライブ表示

```bash
cd ~/hibikino_toms_ws/test
python jetson_model_bench.py \
  --sam3 sam3.pt \
  --prompt "tomato,calyx,pedicel,peduncle,main stem" \
  --source realsense --serial 230322272057 \
  --width 640 --height 480 --fps 30 \
  --device 0 --sam-imgsz 1008 --sam-conf 0.40 \
  --out ../experiment_results/sam3
```

- モデル：`test/sam3.pt`。既存プログラムの `SAM3SemanticPredictor` を使用する。
- `--prompt` で対象を変更する。`--sam-conf` はSAM3側の信頼度。
- `--sam-imgsz 1008` はSAM3の入力サイズ。カメラ画像の640×480とは別。
- 処理速度を比較するなら `--sam-imgsz 560` 等、14の倍数へ変更できる。縮小時の認識結果も併せて比較する。
- 既定ではFP16を試す。精度形式に起因する問題を切り分ける場合は `--no-half` を追加する。
- 初回に追加のトークナイザ資産等が必要になる場合がある。

**ライブ入力を継続処理するコマンドであり、SAM3が10〜20fpsで動く保証ではない。**
ウィンドウのFPS・推論時間と保存結果で比較する。
現在のROS `vision_service_realtime` のモデル選択は `yolo` / `yoloe` のみで、SAM3を選択して追従させる機能はない。

## 5. 3モデルを1つのウィンドウで切り替える

```bash
cd ~/hibikino_toms_ws/test
python jetson_model_bench.py \
  --yolo yolo26l_tomato_bigsizev2-100.pt \
  --yoloe yoloe-26l-seg.pt \
  --sam3 sam3.pt \
  --start yolo \
  --prompt "tomato,calyx,pedicel,peduncle,main stem" \
  --source realsense --serial 230322272057 \
  --width 640 --height 480 --fps 30 \
  --device 0 --imgsz 640 --sam-imgsz 1008 \
  --conf 0.25 --yoloe-conf 0.25 --sam-conf 0.40 \
  --out ../experiment_results/model_comparison
```

カメラウィンドウにフォーカスして操作する。

| キー | 操作 |
|---|---|
| `s` | YOLO26 → YOLOE → SAM3の順に切替。旧モデルを解放して次をロード |
| `r` | 現在のモデルで性能評価をやり直す |
| `q` / Esc | 終了 |
| ターミナルのCtrl-C | 終了 |

既定ではウォームアップ5秒、その後60秒を評価する。評価完了後も画面表示・推論は継続する。
`--duration 120` で評価時間を変え、`--exit-after-eval` で評価後に終了する。
画面を使わずに計測する場合は `--no-show --duration 60` を追加する。この場合は評価後に自動終了する。

結果は指定した `--out` 以下へJSON・フレーム別CSVとして保存する。
上記の例では、すべてワークスペース直下の `experiment_results/` にまとまる。
`--fps 30` はカメラ設定であり、モデルの推論FPSを30へ固定する指定ではない。
この比較プログラムでは、追従用YAMLの設定値は読み込まない。

## 6. 現在の追従Launch：アームX＋Yステージ＋Z昇降

検出単独プログラムを終了し、共通準備を行ったターミナルで実行する。

### 実機

```bash
cd ~/hibikino_toms_ws
ros2 launch vision_pkg vision_xy_tracking.launch.py \
  backend:=can_mixed startup_mode:=configured \
  synthetic_camera:=false show_window:=true \
  y_stage_enabled:=true \
  z_tracking_enabled:=true \
  harvest_cycle_enabled:=false auto_harvest_enabled:=false
```

**このコマンドは実機を動かす。** 起動時はアーム現在角を保持してY/Z原点を確立し、
アームhome/demoへ移動した後、追従を開始する。

- X：アームで左右を合わせる。必要な範囲でアームを展開する。
- Y：アームを載せた直動ステージで前後距離を合わせる。
- Z：上下画素誤差に応じて昇降する。追従中はYステージ・アームと同時に動く。
- 房中心：当面は追跡対象トマトの画像中心と、その位置の有効深度。
- EE収穫動作：起動しない。

### 実機を使わない模擬追従

```bash
cd ~/hibikino_toms_ws
ros2 launch vision_pkg vision_xy_tracking.launch.py \
  backend:=sim startup_mode:=configured \
  synthetic_camera:=true show_window:=true \
  y_stage_enabled:=true \
  harvest_cycle_enabled:=false auto_harvest_enabled:=false
```

### 停止

別ターミナルで共通準備後に実行する。

```bash
ros2 service call /arm_xy/stop std_srvs/srv/Trigger '{}'
```

全軸停止を要求する。再開にはlaunchの再起動が必要。終了はlaunch端末のCtrl-C。
アームやZの自動トルクOFFは行わない。

### 設定ファイルと確認トピック

設定は [src/vision_pkg/config/vision_xy_tracking.yaml](src/vision_pkg/config/vision_xy_tracking.yaml)。
詳細は [README_realtime_ja.md](src/vision_pkg/README_realtime_ja.md)。

| 設定箇所 | 用途 |
|---|---|
| `detector.weights / model_type` | 追従Launchで使うモデル。現在は学習済みYOLO26 |
| `detector.display_classes` | YOLOE選択時のテキスト対象。学習済みYOLOでは表示対象 |
| `target.desired_distance_m` | カメラと対象表面の目標距離[m] |
| `target.target_pixel_offset_x_px / target_pixel_offset_y_px` | 画像中心から狙い位置をずらす量[px] |
| `startup.home_joints_deg / demo_joints_deg` | アーム初期姿勢[deg] |
| `y_stage_tracking` | Yストローク、許容、原点復帰、アーム展開の許容範囲等。実機Y速度はドライバー側 |
| `z_tracking` | Z速度、原点復帰速度、上下画素誤差の開始・停止幅等 |
| `visualization.show_segmentation` | マスク表示ON/OFF。実行中は画像ウィンドウのMでも切替 |

```bash
ros2 topic echo /vision/servo_diagnostics --field data
```

```bash
ros2 topic echo /arm_xy/diagnostics --field data
```

```bash
ros2 topic echo /arm_xy/y/state --field data
```

```bash
ros2 topic echo /arm_xy/z/state --field data
```

上記は別々の確認コマンド。`--field data` を付けてJSON全体を表示する。
認識単独用の `realtime_detector.yaml` と追従Launchの統合YAMLは別ファイル。
**モデル比較の `--prompt` や `--conf` を変えても、この追従Launchの設定は変わらない。**

## 7. 地図作成：クローラ＋Livox MID360＋SLAM

共通準備後に実行する。

```bash
cd ~/hibikino_toms_ws
ros2 launch my_nav_package mapping_all.launch.py
```

起動するもの：

1. `cart_controller_pkg/crawler_control.launch.py`：クローラ制御とキーボード用xterm。
2. `livox_ros_driver2/rviz_MID360_launch.py`：LiDARとRViz。
3. `my_nav_package/slam.launch.py`：点群→`/scan`変換、SLAM Toolbox、センサー取付TF。

クローラのキーボード端末で操作する。`teleop_twist_keyboard` の画面に出るキー案内に従い、
停止はその端末の `k` またはSpace。通常は `i` が前進、`,` が後退、`j` / `l` が旋回。
RVizではFixed Frameを `map` にし、Map表示に `/map` を指定する。

クローラ・LiDARが既に別端末で起動している場合だけ、省略するものを指定する。

```bash
ros2 launch my_nav_package mapping_all.launch.py \
  start_crawler:=false start_lidar:=false
```

### 地図保存（SLAM動作中、別ターミナル）

共通準備後に実行する。日時付きの保存先で既存の地図と区別する。

```bash
mkdir -p ~/hibikino_toms_ws/experiment_maps
ros2 run nav2_map_server map_saver_cli \
  -f "$HOME/hibikino_toms_ws/experiment_maps/map_$(date +%Y%m%d_%H%M%S)" \
  --ros-args -p save_map_timeout:=10.0
```

同じ名前の `.pgm` と `.yaml` が保存される。
既存Navigationが参照する標準地図を更新したい場合の保存先は次のとおり。
**この保存先には同名地図があれば上書きする。**

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/hibikino_toms_ws/src/my_nav_package/maps/maps \
  --ros-args -p save_map_timeout:=10.0
```

地図保存後にクローラを停止し、一括launchをCtrl-Cで終了する。

### 停止したまま地図生成だけ確認する場合

**端末A：** クローラを起動せず、LiDAR＋SLAMを起動。

```bash
ros2 launch my_nav_package mapping_all.launch.py start_crawler:=false
```

**端末B：** 共通準備後、停止位置専用の固定TFを配信。

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id odom --child-frame-id base_link \
  --ros-args -r __node:=mapping_stationary_test_odom
```

この固定TFは、`odom → base_link` の他の配信元がない停止試験専用。
**走行する場合には使わず、クローラ起動前に終了する。**
終了時は端末AとBの両方をCtrl-Cで止める。

### 地図が出ない場合の確認

共通準備済みの別ターミナルで、必要なコマンドを1つずつ実行する。

```bash
ros2 topic hz /livox/lidar
```

```bash
ros2 topic hz /scan
```

```bash
ros2 topic echo /map --once --field info
```

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

点群・スキャンが出ていても、`odom → base_link` のTFがなければ地図生成は進まない。
走行時はクローラ側のオドメトリTFを使う。詳細はワークスペースの [README.md](README.md) を参照。

## 8. D405での巡回・房候補選択・接近・保持・復帰

起動から停止までの手順は、以下を使用する。

| 実験 | 手順書 |
|---|---|
| クローラ移動なし。アーム/Y/Zで接近・保持・復帰 | [移動なしの実験手順](PATROL_STATIONARY_EXPERIMENT_ja.md) |
| Navigationで巡回し、停止・接近・復帰後に中断目標へ再開 | [全部ありの実験手順](PATROL_FULL_EXPERIMENT_ja.md) |

現在は車輪とオドメトリが未連結のため、実走行の全部あり試験は連結後に行う。
構成・全パラメータ・検証結果は [README_patrol_approach_ja.md](src/harvest_task_pkg/README_patrol_approach_ja.md) を参照。

### 実機を動かさない模擬試験

既定値は固定ベース・模擬カメラ・模擬モーター。起動後、別端末の操作クライアントで`s`を押すと開始する。

```bash
ros2 launch my_nav_package patrol_approach.launch.py
```

```bash
ros2 run harvest_task_pkg patrol_keys
```

既定は到達後にHook observation画面で果実をクリックし、`h`で5秒観測。
照準確定`HOOK_CONFIRMED`後の`c`で探索姿勢へ戻す。候補不成立時は+20°、−20°視点を試す。
Spaceで停止。従来の到達後`c`だけの試験には`hook_observation_enabled:=false`を付ける。

---

この文書更新では、既存コードの引数・設定・モデル配置を確認した。
実機の確認結果は上記READMEに記載。今回の手順書作成に伴う実機の起動は行っていない。


## 1果フック収穫の観測・進入候補表示（実機は動かさない）

[専用手順書](src/vision_pkg/README_hook_observation_ja.md)。新規 `hook_observer` のみで、モーター制御は起動しません。D405を使う他のvisionを終了してから：

```bash
source ~/yolo26_env/bin/activate
source ~/hibikino_toms_ws/install/setup.bash
ros2 launch vision_pkg hook_observation.launch.py source:=camera
```

果実クリックで対象固定。`i` は20 mmマーカーのプレビューのみ。Spaceで観測停止、`r`で再開、`q`／Ctrl+Cで終了。未校正の場合は進入判定を保留します。この単独カメラ起動ではRVizのFixed Frameを `d405_color_optical` に自動設定します。
