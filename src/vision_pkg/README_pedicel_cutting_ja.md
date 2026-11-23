# 房接近から小果柄切断への引き継ぎ（開発中・実機校正待ち）

新しい入口は `vision_pedicel_cutting.launch.py`。従来の `vision_xy_tracking.launch.py` と通常収穫はそのまま利用できます。同時には起動しません。

**実機での切断はまだ有効にしていません。** 現在はスポンジで押さえる構造で、刃は未装着です。開口の隙間20mm、残す小果柄の希望長さ約5mmを設定に反映しました。有効切断範囲と工具外形は刃の装着後に測定が必要です。実機の動作確認やファームウェア書込みは行っていません。

## 起動

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
colcon build --symlink-install --packages-select arm_controller_pkg end_effector_pkg vision_pkg
source install/setup.bash
# 模擬アーム・EE・固定3D房の投影。実機ポートを開かない。
ros2 launch vision_pkg vision_pedicel_cutting.launch.py mode:=sim
# 切断後の隙間を模擬画像へ明示的に発生させ、退避まで試す。
ros2 launch vision_pkg vision_pedicel_cutting.launch.py mode:=sim simulate_severance:=true
# 実D405で観測のみ。アーム/EEノードを起動せず、動作指令を送らない。
ros2 launch vision_pkg vision_pedicel_cutting.launch.py mode:=observe
```

画面で果実マスク内をクリックします。重なりで一意に選べないクリックは拒否。選択IDは接近・保持・切断で引き継ぎ、消失時に隣の果実を自動選択しません。Mでセグメンテーション表示切替。候補小果柄を紫線、切断候補を十字、判断理由を画面下に表示します。

GUIなしで指定する場合（画素は実画像座標）：

```bash
ros2 topic pub --once /harvest_cut/select std_msgs/msg/String '{data: "[320,240]"}'
```

Spaceまたは次のサービスで全工程を中断し、EE停止とアーム保持を要求します。中断では勝手に退避しません。Ctrl+Cはノード終了。アームのトルクOFFを追加していません。

```bash
ros2 service call /harvest_cut/abort std_srvs/srv/Trigger '{}'
ros2 topic echo /harvest_cut/state --field data --full-length
ros2 topic echo /harvest_cut/result --field data --full-length
```

次の果実は、退避完了後のc入力で再接近し、新たにクリックします。進入中の異常は停止保持となり、状態確認・機構の回収後に再起動してください。

キーボードなしで次のサイクルを要求する場合は `ros2 topic pub --once /end_effector/auto/key std_msgs/msg/String '{data: "c"}'`。原点復帰済み・直動収納・開放・ロール復帰・停止が実測で確認できなければ受理しません。

画像ウィンドウでもSpace/cを受け付けます。`mode:=observe`では画像表示と解析だけを行い、これらのキーや画像欠損からアーム/EE操作を送信しません。通常追従と併用する場合も、同じD405を二つのノードで開かないでください。実機観測を終えるときはCtrl+Cです。

模擬実行を既存ROSグラフから分けたい場合は、別ターミナルも含めて `export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1` を設定してください。以下の自動検証スクリプトはこの分離を自身で設定します。

## 実機から確認できたこと

- カメラは先端直動・ロールに追従せず、直動と平行。
- 直動収納（ENC4=0）・ロール初期（pot1=1900）で開口中心はカメラよりX=0、前方Y=150mm、下方Z=125mm。
- ENC4=-50で120mm伸長。従って1count=2.4mm。旧許容4countは9.6mmなので切断の精密到達には流用しない。
- 実機画面では収納時の開口は映らず、伸ばすと白いPLA部品が見える。
- 現在はスポンジによる保持で、刃はこれから装着。20mmはスポンジ間の隙間であり、刃の有効切断幅へ自動流用しない。
- Z位置はパルス積算の推定値。独立したZエンコーダや力/切断センサはない。
- 既存EEはroll=pot1、rail=enc4、フック=servo_fb。pot2ピッチは現在の構成にない。

保存済みD405内部パラメータ（640×480、fy≈433.72、cy≈241.29）で概算すると収納時開口v≈603px、約80mm伸長でようやく下端です。レンズ歪み・外形の余裕も必要です。初期の短い進入上限24mmでは開口を画像で確認できず、実機では `tool_sweep_outside_image` 等で停止する可能性があります。上限だけを広げて解決したと扱わず、刃が映る位置・周囲果実との干渉を測定してください。模擬環境の開口は**別の仮想取付（画像内、カメラから前方150mm）**で、実機取付の成功を示しません。

## ファイルと接続

|ファイル|役割|
|---|---|
|`config/pedicel_cutting.yaml`|既存統合YAMLを参照し、切断専用設定と未校正項目を追加|
|`vision_pkg/cutting/perception.py`|対象マスクの対応付け、果実接続部→最初の分岐の枝抽出、複数領域深度・時間整合|
|`vision_pkg/cutting/geometry.py`, `camera.py`|座標変換、RealSense歪みを含む投影/逆投影、工具空間の深度確認|
|`vision_pkg/cutting/scene.py`|次の短い位置合わせ/進入/閉動作の許可、見直し・退避可否、視覚的分離の証拠|
|`arm_controller_cut_tracker.py`|既存XYTrackerを継承。唯一のアーム/Z通信所有者として切断用短距離指令を実行|
|`pedicel_harvest_node.py`|既存EEの原点復帰・センサ/PWM制御を再利用。EE通信所有者と切断工程管理|
|`vision_pkg/cutting/simulation.py`|固定3D果実/小果柄を模擬FKカメラ姿勢から投影|

`HarvestCycle.step()`の接近完了時に `arrival_target`（ID、vision epoch、撮影時刻、bbox）を保存。`/arm_xy/harvest/state` に含めます。`PedicelHarvest._handover()` が、新しいAPPROACHを自身で観測した後の `approach_complete`、`hold_ready`、対象ID/epoch一致を確認して開始します。`/harvest_cut/start` は同じ入口を手動要求するサービスです。応答は要求受理で、結果は別トピック。ノード再起動時の残存HOLD通知からは始まりません。

- `/harvest_cut/scene`: 撮影時刻、対象ID、候補、深度支持数、可否理由、許可する一回の小移動。
- `/harvest_cut/arm_command`, `/harvest_cut/arm_state`: session/id付き指令と実測完了。古い指令を蓄積しない。
- `/harvest_cut/state`, `/harvest_cut/result`: 工程・対象・周期/処理時間・結果。`blade_closed`、`pedicel_severed`、`fruit_fallen`を別々に扱う。
- `/end_effector/auto/state`: 生センサ値、送信PWM、目標、センサの古さ。
- 既存 `/arm_xy/actual`, `/arm_xy/diagnostics`, `/arm_xy/command_joints` も継続。

記録が必要な場合はワークスペース直下にまとめます（観測と操作に使うターミナルと同じROS_DOMAIN_IDにします）。

```bash
cd ~/hibikino_toms_ws
mkdir -p pedicel_trials
ros2 bag record -o "pedicel_trials/cut_$(date +%Y%m%d_%H%M%S)" \
  /harvest_cut/scene /harvest_cut/intent /harvest_cut/state /harvest_cut/result \
  /harvest_cut/arm_command /harvest_cut/arm_state \
  /vision/servo_diagnostics /arm_xy/goal /arm_xy/actual /arm_xy/diagnostics \
  /arm_xy/command_joints /arm_xy/harvest/state /end_effector/auto/state
```

## 判断方式と制約

`peduncLe`は小果柄と共通軸を区別する専用ラベルではありません。果実の上部に一意に接するマスクを起点に骨格をたどり、最初の分岐や別果実/主茎との接触より前だけを候補にします。これは**幾何学的接続仮説**です。ヘタ専用モデルはありません。つながりが隠れた・複数ある・枝が短い場合に閉じません。接続の外観が似た密集房の誤対応率は実画像で評価が必要です。

深度は枝の3領域で複数のマスク内画素を確認し、外れ値・飛び・長い欠損を拒否します。果実や背景の深度を代入しません。カメラ外部パラメータでarm_baseへ変換し、連続した観測で安定を確認します。小果柄の点1つだけでは進入しません。

固定yaw・初期ロールを維持し、XYと昇降を**別々に**短い距離ずつ動かして開口を合わせ、最後に直動のみを伸ばします。ロールの角度換算が未測定のため自動ロール姿勢変更は行わず、刃に対する茎の角度が合わなければ進入不能です。再観測は視野・工具通過範囲が確認できた小さな横移動のみ、回数上限付き。

工具は測定した球群で保守的に包み、開いた工具の移動範囲と閉じる刃の範囲を分けて確認します。深度欠損・視野外・奥に隠れた空間は自由空間としません。全ロボット/未観測環境の衝突安全を保証するものではありません。実機の工具外形、停止距離、見えている空間、ケーブル等の干渉の確認が必要です。

進入・閉動作中に対象/接続/観測が失われたら停止。校正されていない盲目的進入は許可しません。退避も現在観測で閉じた工具の通路を確認できる場合のみ直動を収納します。確認不能なら保持し結果に理由を付けます。閉じた時点では切断成功にしません。元の切断位置に、分離した2本の茎と背景が複数フレーム見えた場合だけ `CUT_CONFIRMED_VISUAL`、それ以外は `CUT_RESULT_UNKNOWN`。落下判定は現状未実装でnullとし、落下が見えないことから再切断しません。

直動収納・開放後には、位置合わせ時の実測姿勢列を逆順にたどって房接近完了時の姿勢へ戻ります。各区間で改めて画像と工具通過範囲を検査し、XYとZを同時に動かしません。これは接近完了点への短い退避であり、通常のホーム姿勢への大きな復帰は呼び出していません。対象消失や通路未確認なら、その位置で停止して結果を返します。

`simulate_severance:=false`（既定）では茎が残るため、閉じた工具の退避が妨げられる場合に保持して結果不明を返します。`true`は**模擬画像に約15mmの分離を注入する試験用条件**で、切断力や実際の茎の分離量を再現していません。果実が隣果に支えられて動かない条件では、実機の退避可否が別途必要です。

## 校正・設定

`cutting.calibration` のnull/falseは未測定です。最低限、以下が必要です。

1. 装着する刃の開口幅・有効切断位置/向き、開閉時の工具外形。
2. 希望する小果柄5mmを残せる刃の位置・誤差余裕。`retained_pedicel_m: 0.005`は希望値であり、達成の実測結果ではない。
3. カメラ→アームの外部パラメータ。既存YAMLの並進0は測定済みと扱わない。
4. マスク内深度、取付、Zパルス積算、railのガタ/慣性、関節実測誤差を含む位置誤差上限。
5. 実房での小果柄接続、工具侵入時の遮蔽、ネットへの回収。

`motion`の速度・移動上限は模擬実装の初期値で、刃の寸法を根拠に決定した実機値ではありません。設定後も実機成功は未確認です。`hardware_motion_enabled=true`だけでは動かず、校正項目の完了が必要です。`mode:=hardware backend:=can_mixed`は校正を検査後、EE原点復帰とアーム/Z初期化を開始します。

| 主な設定 | 意味 |
|---|---|
| `calibration.observed_open_gap_m: 0.020` | 確認済みのスポンジ間隔。切断許可の寸法には使わない |
| `calibration.retained_pedicel_m: 0.005` | 観測した果実接続部から枝に沿った切断候補までの希望長 |
| `calibration.opening_half_size_m` | 校正した有効切断範囲の半寸法。全開口20mmから推測しない |
| `body_spheres_m` / `closed_spheres_m` | 開いた工具外形 / 刃の閉動作が掃く空間を覆う球群 |
| `perception.stable_frames` / `stable_position_m` | 独立した撮影時刻で候補が安定する回数 / 位置の変動上限 |
| `perception.depth_*` | 枝マスク内の深度支持数・ばらつき・欠損の許容。背景の代用なし |
| `motion.align_step_m` / `max_alignment_travel_m` | 一回 / 一サイクルの位置合わせ上限 |
| `motion.insertion_step_m` / `max_insertion_m` | 直動の段階進入 / タスク全体の進入上限 |
| `motion.speed_m_s` | 切断用Z移動速度。直動の速度換算値ではない |
| `motion.joint_speed_rad_s` / `joint_acceleration_rad_s2` | 切断用XY関節の速度 / 加速度上限 |
| `motion.rail_pwm` | 直動のPWM。実際の速度・惰走・停止距離の実測が必要 |
| `motion.yaw_tolerance_rad` / `roll_tolerance_counts` | 固定yawとロール基準からの許容差。外れると閉じない |
| `motion.lease_timeout_sec` / `command_timeout_sec` | 指令所有者の通知切れ / 一動作の時間上限 |
| `motion.max_reobservations` / `max_cycle_sec` | 再観測回数 / 工程全体の時間上限 |

視覚的な切断確認は現在、切断位置の両側10mmに見える茎を探索します（`verification_probe_m`）。残す長さ5mmでは果実側の探索点が果実に入ることがあり、結果不明になる場合があります。切断成功を保証する検出器ではありません。刃の取付後に実画像から探索距離・欠損許容を評価する必要があります。

## 参考

- [Vrochidou et al., An Overview of End Effectors in Agricultural Robotic Harvesting Systems (2022)](https://www.mdpi.com/2077-0472/12/8/1240): 作物・機構・センサの制約を併せて評価する設計手順を参考にしました。ネット受けなので新たな果実把持は追加していません。
- [Yoshida et al., Fast Detection of Tomato Peduncle Using Point Cloud with a Harvesting Robot (2018)](https://doi.org/10.20965/jrm.2018.p0180): 果柄の3D観測による切断位置推定を参考にしました。今回は単果の末端枝を対象にし、共通軸に進まない条件と深度欠損時の拒否を追加しています。
- [Semantic segmentation-based observation pose estimation method for tomato harvesting robots (2025)](https://www.sciencedirect.com/science/article/pii/S0168169925000018): 観測姿勢を変えて小果柄の見え方を改善する考え方を参考にしました。全文は取得できていないため詳細手法の再現とは扱わず、本装置で可能な横方向の小移動に限定しています。

## 実機を使わない検証（2026-11-20）

3パッケージ `arm_controller_pkg` / `end_effector_pkg` / `vision_pkg` のsymlinkビルド成功。Python環境のパッケージ変更はしていません。追加依存は `python3-skimage`（骨格抽出）で、現在の環境では利用可能でした。

単果・5果の固定3Dシーンから撮影画像を作り、模擬アームの実測関節FK、Z推定、直動フィードバックに応じて次画像を変える閉ループを確認しました。YOLO出力は合成マスクです。この検証で実画像の小果柄検出精度やGPU推論速度を測定したとは扱いません。

| 条件 | 確認結果 |
|---|---|
| 単果 / 密集5果の対象選択と位置合わせ | 同じIDを保持して3mm以下のXY/Z補正、段階進入、閉許可まで到達 |
| 模擬画像へ分離を注入 | 閉鎖確認→別々の茎と背景の確認→直動収納→開放→位置合わせ経路の退避が完了 |
| 分離を注入しない | 閉鎖だけでは成功にせず、茎が退避通路を塞ぐ場合は保持して `CUT_RESULT_UNKNOWN` |
| 閉鎖開始時に停止要求 | `ABORTED`。自動退避・再閉鎖なし |
| 進入開始後に画像プロセスを一時停止 | 古い観測を使い続けず `ABORTED`。刃は閉じない |
| 対象消失・別果への近接・複数接続 | 別果への自動切替なし、接続不明で閉許可なし |
| 枝の深度欠損・障害物・工具視野外 | 背景深度を代入せず、進入/閉鎖を拒否 |
| 旧完了通知、未停止HOLD、再起動、ID再使用 | 新しい接近完了・対象一致・実測保持なしでは開始しない |
| 関節補間とyaw | 各周期の送信FKも診断出力。経路誤差・関節制限はアダプタで確認 |

64件のテストが成功しました。新しい判定に加え、既存の保持・復帰・関節補間・EE原点復帰も対象です。

最終の全工程試験ではアーム状態更新9.9997Hz、最大間隔104.02ms、制御処理の平均1.99ms/最大6.45msでした。100msを厳密に超えた間隔は309回で、平均10Hzと全周期100ms以内は別です。yawの最大値と最小値の差は0.000441rad（約0.025°）、画像診断の更新は約10.47Hz、終了後のEE指令は `[0,0,0,0]`。全工程約65.9秒。この結果は模擬バックエンドの測定で、実機の通信時間・追従性能を保証しません。

手順を再実行する場合：

```bash
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
source install/setup.bash
# スクリプト内部でROS_DOMAIN_ID=92、実機ポートなしの模擬launchを使用。
python src/vision_pkg/test/run_pedicel_sim_validation.py --severed
python src/vision_pkg/test/run_pedicel_sim_validation.py
python src/vision_pkg/test/run_pedicel_sim_validation.py --abort-at CLOSING
python src/vision_pkg/test/run_pedicel_sim_validation.py --stale-at INSERTING
# ROSを使う単体試験は、実行中の模擬launchとも分ける。
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
PYTHONPATH=src/vision_pkg:src/end_effector_pkg:src/arm_controller_pkg:$PYTHONPATH \
python -m pytest -q \
  src/vision_pkg/test/test_pedicel_cutting.py \
  src/end_effector_pkg/test/test_pedicel_harvest.py \
  src/arm_controller_pkg/test/test_cut_tracker.py \
  src/arm_controller_pkg/test/test_harvest_cycle.py \
  src/arm_controller_pkg/test/test_joint_startup.py \
  src/end_effector_pkg/test/test_auto_harvest_homing.py
```

テストでは旧設定値を固定していた期待値を現設定に追従させ、既存の保持待ち条件も試験に含めました。実機で未確認なのは、刃の装着/校正、密集した実房での単果と小果柄の誤対応率、深度と停止位置の誤差、刃/PLAによる遮蔽、実切断・果実のネット回収です。
