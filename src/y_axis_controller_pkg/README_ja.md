# Yステージ制御（Pico 2W、最新目標追従）

## 構成

アームを載せたステージのY方向直動を扱います。旧 `arm_extension_controller_pkg` やクローラー制御は変更しません。

| 実行名 | 用途 | 起動ノード数 |
|---|---|---:|
| `y_axis_controller` | 収穫ノード等から最新の絶対Y位置目標を受信する制御用 | 1 |
| `y_axis_check` | 状態表示・キー操作・原点復帰を単独で行う動作確認用 | 1 |

両者は共通実装を使い、同時起動しません。確認用ノードもPicoを直接操作するため、制御用ノードを別に起動する必要はありません。シリアルは排他で開き、通信は各ノードの1つの周期処理だけが所有します。

参考資料は `module/pico_programs/y_axis_motor/bench_limit_check.ino`、`bench_speed_check.ino` と既存のアーム伸縮制御です。2026-11-19にユーザーが450mmストロークと下記換算条件を確認しました。

## 配線・換算

| 接続 | 意味 |
|---|---|
| GP14 → C1815 → PDBA-30F CN2-1 F/CW | 下限へ戻す方向、ROSでは−Y |
| GP15 → C1815 → CN2-2 R/CCW | 下限から離れる方向、ROSでは＋Y |
| GP16 ← 下限COM–NC–GND | INPUT_PULLUP。通常LOW、押下／断線でHIGH |
| GP17 ← SPEED変換回路 | 外部3.3Vプルアップ、RISINGで計数。CN2のSPEEDへ直接接続しない |
| USB | 115200bps、Y専用シリアル `747F540D5ED71B75` |

EE用 `A437E4B324D4447A` と取り違えないでください。Bus/Device番号とttyACM番号は再接続で変わります。

換算は `π × モジュール2mm × 15歯 ÷ (減速比50 × モーター1回転12パルス)` で、**1パルス約0.1570796mm**です。SPEEDは単相で方向を検出できず、指令方向から符号を推定します。停止後の惰走も最後の方向で数え、パルスが静まるまで反転しません。推定範囲逸脱は原点を無効にし、異常停止します。脱調・バックラッシュ・モーターとステージの滑りを検出する独立リニアエンコーダではありません。

2026-11-24変更：方向不明の無指令パルスは累計10パルスまで許容し、11パルス目で`UNCOMMANDED_SPEED_PULSES`を保持して停止・原点無効化します。
許容分は方向を推測して推定位置へ加算しません。実際の動きだった場合、10パルスは約1.57mmの位置不確かさに相当します。
累計は電源起動、明示的な`YCLEAR`（単独確認の`c`）、または正常な原点復帰完了でリセットします。通常の停止・移動開始・再接続ではリセットしません。
許容値はPicoソース`UNCOMMANDED_PULSE_TOLERANCE=10`で設定します。ROS YAMLの変更だけではPicoの判定は変わらず、書き込みが必要です。
`YINFO`への応答に`YNOISE,<累計>,<許容値>`を追加しました（累計は11で飽和）。既存`YSTATE`のフィールド数は維持しています。

この回路には正逆転ON/OFFだけを実装しています。**実機の回転速度はドライバー側で設定します。** F/R線へ未確認のPWMや速度指令を追加していません。停止指令後の惰走・停止距離は実機で測定が必要です。

## ビルド

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select y_axis_controller_pkg
source install/setup.bash
```

Picoの新プログラムは `module/pico_programs/y_axis_motor/y_stage_realtime/` です。元の参考コードはそのまま残しています。

```bash
~/.platformio/penv/bin/pio run -d module/pico_programs/y_axis_motor/y_stage_realtime
```

書き込み前はYドライバーの電源をOFFにし、関連ノード・シリアルモニターを終了します。対象シリアルを照合してから実際のポートを指定します。プログラムのUSB製品名は `Y_STAGE_V1` です。自動書き込みモード移行で見失った場合は対象PicoだけをBOOTSEL接続し、USB位置も照合してUF2を転送します。

```bash
python3 -m serial.tools.list_ports -v
~/.platformio/penv/bin/pio run \
  -d module/pico_programs/y_axis_motor/y_stage_realtime \
  -t upload --upload-port /dev/ttyACM1  # 接続確認したY Picoのポートへ置換
```

書き込み直後は停止・操作無効・原点未設定です。起動・接続確認・heartbeatだけではモーターを回しません。

## 単独の動作確認

模擬バックエンド（USBを開かない）:

```bash
ros2 run y_axis_controller_pkg y_axis_check --ros-args -p backend:=sim
```

実機（起動だけでは動かない）:

```bash
ros2 run y_axis_controller_pkg y_axis_check --ros-args -p backend:=serial
```

| キー | 操作 |
|---|---|
| `e` | 操作を有効化。これだけでは動かない |
| `w` | ＋Yへ短時間ジョグ |
| `s` | −Yへ短時間ジョグ |
| `h` | 下限スイッチまで−Y移動し原点を設定 |
| Space / `d` | 停止・操作無効化 |
| `c` | 原因解消・停止確認後の異常解除。解除後も操作無効 |
| `q` / Ctrl-C | 停止・操作無効化して終了 |

最初はドライバー速度を低くし、動作余裕を確認してからドライバー電源を入れ、`e`、`w`/`s`で方向とSPEED・リミットを確認します。1キーのジョグは既定100msまたは12パルスで停止指令を出し、後続入力をキューへためません。キーを長押しして連続送りする方式ではありません。原点未設定でも短時間ジョグは可能ですが、絶対位置と上端ソフト制限は保証できません。

下限スイッチが既に作動しているときは、`h`や−Yジョグを拒否します。配線断線と実際の押下を確認し、`w`で短く離してスイッチが解除されたことを確認してから `h` を要求します。最初からHIGHという理由だけで原点0とは判断しません。初期状態の押下から離れる＋Yジョグは許可しますが、動作中に新たにリミットが作動すれば両方向とも停止します。

原点復帰はパルスを確認しながら下限へ移動し、スイッチ作動でF/R出力を落として、パルス停止・スイッチ保持を確認後に推定位置を0とします。固定時間sleepだけで完了としません。断線と押下はNC1入力では完全には区別できません。

## 収穫側からのROS連携

制御用の1ノードを起動します。動作確認用ノードは終了しておきます。

```bash
ros2 launch y_axis_controller_pkg y_axis.launch.py backend:=serial
```

制御用にも同じサービスがあり、キーボードは不要です。

```bash
ros2 service call /y_axis/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /y_axis/home std_srvs/srv/Trigger '{}'
ros2 topic echo /y_axis/state
```

サービス成功は要求受理です。`homed=true`、`phase=IDLE`、新しい `command_id` と `reason=HOME_COMPLETE` を確認してから位置目標を送ります。既に下限作動中なら `/y_axis/jog_positive` で短く離し、必要な反転待機後に原点復帰します。

| インターフェース | 型・意味 |
|---|---|
| `/y_axis/goal` | `geometry_msgs/PointStamped`、`frame_id=y_stage_base`、`point.y`が下限からの絶対位置[m]、x/zは0、撮影／生成時刻付き |
| `/y_axis/actual` | 同型、原点が有効かつ通信正常な場合だけ推定位置を送信 |
| `/y_axis/joint_states` | `sensor_msgs/JointState`、`stage_y_joint`、直動[m]と推定速度[m/s] |
| `/y_axis/state` | `std_msgs/String`のJSON。原点・リミット・出力方向・目標・パルス数・推定位置・位置有効性・異常・周期・処理時間・目標年齢 |
| `/y_axis/reached` | `std_msgs/Bool`、最新目標と停止後推定位置が許容内。停止指令を出しただけではtrueにしない |
| `/y_axis/enable` | `std_srvs/SetBool`、有効化／無効化。trueだけでは移動しない |
| `/y_axis/stop` | `std_srvs/Trigger`、停止・無効化 |
| `/y_axis/home` | `Trigger`、原点復帰要求 |
| `/y_axis/jog_positive` / `jog_negative` | `Trigger`、短時間ジョグ要求 |
| `/y_axis/clear_fault` | `Trigger`、停止後の異常解除。通信異常はノード再起動が必要 |

例えば原点から20mmへの目標を10Hzで送るには:

```bash
ros2 topic pub -r 10 /y_axis/goal geometry_msgs/msg/PointStamped \
  '{header: {stamp: now, frame_id: y_stage_base}, point: {x: 0.0, y: 0.020, z: 0.0}}'
```

目標受信は検証して最新1件を置き換え、制御周期で送ります。到達待ちで次の目標受信を止めません。古い／重複／未来時刻・異なるframe・非有限値・範囲外は拒否します。目標送信停止時には停止要求を送り、新しい有効目標まで保持します。ファームウェア自身も位置目標の経過300ms、ホスト通信250msを監視します。

`y_stage_base`の原点はステージ下限で、`arm_base`の手先座標とは別です。今回、収穫ノードへ自動移動を組み込んだり、アームのTFやIKへステージ移動を自動加算したりはしていません。収穫側はこのインターフェースで要求・完了を確認し、アームとの排他や座標変換を明示的に管理できます。

## 設定と実装上の限界

設定は `config/y_axis.yaml`。別ファイルは `--ros-args -p config_file:=/絶対パス/...yaml` またはlaunchの `config_file:=...` で指定します。

| 項目 | 既定値・意味 |
|---|---|
| `max_position_m` / `upper_margin_m` | 機構450mm、上端余裕10mm。パルスへ丸めるため実際の目標上限は約439.8mm |
| `position_tolerance_m` | 1mm。パルス単位へ切上げて判定 |
| `stop_advance_m` | 目標手前1mmで停止要求。実機の惰走を測って調整する値 |
| `control_rate_hz` | 10Hz、受信キュー深さ1。Picoの監視ループとは別 |
| `goal_timeout_sec` | 0.30秒。目標の送信間隔・生成時刻の許容経過時間 |
| `communication_timeout_sec` | 0.50秒。途絶時は故障を保持し自動再接続しない |
| `settle_sec` | 0.20秒、SPEEDパルスが途切れたことを確認する時間 |
| `reversal_rest_sec` | 5秒。参考コードの反転待機を維持。減らす前にドライバー仕様と停止挙動を確認する |
| `jog_duration_sec` / `jog_max_pulses` | 0.10秒／12パルスのどちらか早い方でジョグ停止要求 |
| `stall_timeout_sec` | 1秒、駆動中のパルス無変化を異常とする |
| `home_max_travel_m` | 450mm相当の最大探索パルス。原点復帰には経過時間による上限を設けない。通常の位置移動にはPico固定10秒の連続駆動上限がある |
| `sim_speed_m_s` | 模擬時だけの速度。実機の速度指令ではない |

位置目標が進行方向のまま変われば、毎周期更新して継続できます。逆向きの目標では停止・パルス整定・反転待機を優先し、その間も最新目標を更新します。待機中に古くなった目標は実行しません。短時間ジョグと原点復帰は動作中に追加しません。

参考回路は固定速度のON/OFF制御なので、関節サーボと同じ滑らかな速度・加速度制限や10Hzの位置追従精度を保証しません。目標停止後に同一目標を繰り返し受けても、自動で前後に往復して誤差を追い込みません。停止後誤差が許容外なら `reached=false` のままです。SPEEDの方向推定、惰走、停止精度、反転時間、定規による距離校正、下限停止・通信断停止は実機で確認が必要です。上端物理リミットはなく、ソフト制限を機械安全の保証とは扱いません。

## 作業結果（2026-11-19）

### 原点復帰の時間上限を撤廃

約440mm位置からの原点復帰が10秒で `RUN_TIMEOUT` になったログに基づき、
Picoと模擬バックエンドで原点復帰中だけ10秒の連続駆動上限を適用しないよう変更しました。
下限リミットで停止・整定後に原点を確定します。ホスト通信監視、パルス無変化監視、
`home_max_travel_m` の探索距離上限、停止確認失敗の監視は引き続き適用します。
2026-11-19にY用Pico `747F540D5ED71B75` へ更新版を書き込み、Flash照合OK、
設定応答OK、停止状態で `fault=NONE` を確認しました。原点復帰・走行は実行していません。

### 停止直後に出るFAILED_TO_STOPの修正

旧ファームウェアでは、ループ冒頭の時刻より後に `stop()` が停止時刻を記録すると、
符号なし整数の引き算が桁あふれし、停止直後にも3秒超過と誤判定できる不具合がありました。
SPEED割り込み時刻と古い現在時刻の比較にも同じ問題があり、時刻の取得順序を修正しました。
停止確認200ms、実際の停止失敗の監視、リミット、可動範囲は維持します。
2026-11-19にY用Pico `747F540D5ED71B75` へ修正版を書き込み、Flash照合OKを確認しました。
ドライバー電源OFFで4秒間の停止状態照会を行い、設定応答OK、`fault=NONE`、
出力方向0、`enabled=false`、`homed=false` を確認しました。修正後の走行は未検証です。
他の基板への反映には `y_stage_realtime` のPicoファームウェアを再度書き込む必要があります。

- ROS2パッケージとPico 2W用ファームウェアのビルドが完了しました。
- Y専用Pico `747F540D5ED71B75`（USB位置 `1-4.1.3`）へ書き込み、Flash照合OKと再起動後のUSB製品名 `Y_STAGE_V1` を確認しました。EE用Picoは書き換えていません。
- 状態照会・停止無効化・設定送信だけで通信確認し、設定応答OK、`enabled=false`、`homed=false`、出力方向0、`fault=NONE` を確認しました。その時点の下限入力は非作動でした。
- モーターのジョグ・原点復帰・位置追従は実行していません。実機での移動方向、停止距離、換算精度、10Hz更新時の動きは未測定です。
