# 1果ずつのフック収穫：観測・候補生成・可視化

単独の`hook_observation.launch.py`は読み取り専用です。
巡回への統合では、以下の[patrol_approachとの統合](#patrol_approachとの統合2026-11-24)を使用します。
統合経路は統括ノードの許可後、既存アーム制御で観測視点を移動します。EEは動かしません。

## 今回の到達範囲

新規 `hook_observer` は **読み取り専用** の1ノードです。保存RGB-D、D405単独、既存認識からのROS画像を同じ処理に入力できます。果実をクリックして固定し、A/B/Cの比較、枝の接続仮説、20 mm押込みの開始・終了姿勢をRGBとRVizに出します。モーターへのpublisher、サービスclient、シリアル接続はありません。`i` はマーカーのプレビューです。

**実機でフックを展開・押込み・閉鎖・引張りする機能は、今回の読み取り専用ノードには接続していません。** 掛かり・離脱の確認手段はなく、これらを成功と判定しません。候補を生成できても、実機進入許可とは別です。

従来の追従／収穫Launchの既定動作は維持します。`vision_service.py` は変更していません。既存の `vison_sevice_realtime.py` への追加は、既定OFFの観測データ配信だけです。

## 調査で分かったことと設計

- 実チェックポイント `test/yolo26l_tomato_bigsizev2-100.pt` は **segment**、クラスは `tomato`、`peduncLe`、`main-stem`。実コードはマスク多角形を元画像座標に戻しています。このデコードを再利用しました。
- 現EEはロール・直動・開閉サーボ。独立したピッチ指令はありません。高い位置から房中心を向く理想視点は、そのまま実現できません。
- アームは平面3R、リンク中心間200/180 mm。Yステージ、Z軸があります。J3→光学中心の並進は `[0,0,0.120] m` と確認済みです。取付回転は未測定です。ロールは操作者確認の90°と受信値から概算換算を記録しました（追記参照）。FKの末端150 mmをカメラ校正値と同一視していません。
- 既知の収納位置で、カメラ光学座標（右・下・前）から開口中心は `[0,0.125,0.150] m`。直動とロールでカメラは動きません。現状、収納時の開口は画面外になり得ます。
- 既存のY接近処理と巡回統括が停止・保持を所有します。観測ノードは停止済み状態を読むだけです。新ノードがYステージを再制御することはありません。

処理は `待機→新しい停止済み接近通知の確認→果実クリック→静止観測→枝仮説→別視点での対応確認→進入候補表示`。曖昧なら観測を要求します。通知だけで物理動作を始めません。

### 論文から取り入れた点

[de Haanほか：Geometry-Based Grasping of Vine Tomatoes (2021)](https://arxiv.org/abs/2103.01272) の色抽出・細線化・分岐グラフを参考にしました。同論文の房全体を把持する最長経路は採用せず、対象果の付近から最初の分岐までの終端枝を調べます。論文の固定高さ仮定も流用しません。

[Wangほか：Multiple object tracking with multi-view active vision (2025)](https://doi.org/10.1016/j.compag.2025.110266) と [Rapado-Rincónほか：multi-view perception and 3D multi-object tracking](https://arxiv.org/abs/2211.02760) を参考に、共通座標の果実対応と独立視点の確認を分けました。今回は学習済みの次視点選択器を実装したわけではありません。観測済み点群による遮蔽の予測と、未解決の枝断片の見え方から次視点を採点します。予測した視線を観測済みの自由空間とは扱いません。

## ビルド

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
colcon build --symlink-install --packages-select vision_pkg my_nav_package
source install/setup.bash
```

新しい設定は `src/vision_pkg/config/hook_observation.yaml`。旧追従のYAMLとは分離しています。Python環境は既存の `~/yolo26_env` を使用し、ROS実行ファイルもこのPythonへ切り替えます。

## 最初に試す：保存データで観測、実機は動かさない

フォルダ名の先頭は全角の **ｔomato** です。STLは392,438三角形。実STLの三角形を包む球による保守的な表面距離の下界と、既知幅だけの20 mm軌道との近接を `metadata.cad_check` に記録します。これは工具全体・内部空間の非干渉認証ではありません。レンダリングは部品パラメータからの楕円体／管の近似で、実画像・実検出結果ではありません。CADの隠れた枝も推定形状です。

```bash
mkdir -p ~/hibikino_toms_ws/hook_trials_20261124
ros2 run vision_pkg hook_tools fixture \
  --model-folder ~/hibikino_toms_ws/ｔomato \
  --kind isolated --output ~/hibikino_toms_ws/hook_trials_20261124/isolated
ros2 launch vision_pkg hook_observation.launch.py \
  source:=dataset dataset:=$HOME/hibikino_toms_ws/hook_trials_20261124/isolated
```

画像で赤い果実をクリックします。再生終了後も最後の画像をクリックして再評価できます。ヘッドレス環境では `show_window:=false rviz:=false`、選択は次のトピックで行えます（画像640×480の例）。

```bash
ros2 topic pub --once /harvest_hook/key std_msgs/msg/String "{data: 'select:319:239'}"
```

- クリック：その1果を固定。消失時に隣果へ自動切替しません。
- `i`：20 mmの軌道上をマーカーだけ移動。実機は動きません。
- Space：観測・プレビューを停止。`r`：観測を再開。`q`／Ctrl+C：終了。
- RViz：点群、開口20 mm（シアン）、外幅27 mm（橙）、捕捉17×20 mmの輪郭（紫）、押込み軌道（黄）、引張り**方向だけ**（桃）、理想視点（青）。灰色の湾曲爪は写真を参考にした中心線の模式図で、干渉判定には使いません。輪郭の4 mm厚や爪の湾曲全体を認証した表示ではありません。
- `source:=camera` はRVizのFixed Frameを `d405_color_optical` に自動設定します。ROS／保存データのローカル表示では `rviz_fixed_frame:=d405_color_optical` を指定します。共通座標に登録したデータは `hook_map` を使います。

6果、吊下げ0°／ロボット側へ45°の比較：

```bash
ros2 run vision_pkg hook_tools fixture --model-folder ~/hibikino_toms_ws/ｔomato \
  --kind r1 --tilt-deg 45 --output ~/hibikino_toms_ws/hook_trials_20261124/r1_45
ros2 run vision_pkg hook_tools evaluate \
  --dataset ~/hibikino_toms_ws/hook_trials_20261124/r1_45 \
  --output ~/hibikino_toms_ws/hook_trials_20261124/r1_45_eval
```

`--tilt-deg 0` が鉛直下向き。房軸の切断端→果実中心平均の方向を下向きへ合わせ、45°はロボット側へ傾けます。単純な上下反転ではありません。机上モデル→map変換を各レコードに保存します。R1の理想撮影は高さ+80 mmから房中心を向きますが、これは現実機のピッチ自由度では実現できないため、認識のオフライン比較専用と明記しています。保存データのマスクを使います。実モデルで再推論する表示試験はLaunchに `use_detector:=true` を追加します。全レコードへ同じA/B/Cを適用し、JSONL、重畳画像、summary.jsonを保存します。

## D405だけを読み取る

### RGB動画をMP4で録画する

D405を使う他のノード・RealSense Viewerを終了して、次を実行します。
ビルド不要で、640×480・30 fpsのRGB動画を録画します。

```bash
cd ~/hibikino_toms_ws
~/yolo26_env/bin/python src/vision_pkg/vision_pkg/record_d405.py
```

プレビューの `q`／Esc、ウィンドウを閉じる、または端末のCtrl+Cで保存・終了します。
保存先は `recordings/d405_日時.mp4`。動画にはプレビューのREC文字を入れません。
RGBだけを保存し、深度・検出・TFは含みません。ROSやモーターノードは起動しません。

```bash
# 30秒で自動終了。画面を出さずに録画する場合は --no-preview を追加。
~/yolo26_env/bin/python src/vision_pkg/vision_pkg/record_d405.py --duration 30
# 保存先を指定（既存ファイルの上書きは拒否）
~/yolo26_env/bin/python src/vision_pkg/vision_pkg/record_d405.py --output recordings/sample.mp4
```

明るすぎる場合は、自動露出から手動露出へ切り替えます。
`--exposure` はマイクロ秒（µs）、`--gain` はゲインです。

```bash
~/yolo26_env/bin/python src/vision_pkg/vision_pkg/record_d405.py --exposure 5000 --gain 16
```

まだ明るければ `--exposure 2500`、暗ければ `--exposure 10000` のように調整します。
ゲイン16はD405の最小値です。露出時間を半分にすると取り込む光量もおおむね半分になります。
`--exposure` を省略して起動すると自動露出に戻ります。
起動時に適用された自動露出・露出時間・ゲインを端末へ表示します。

### RGB-D観測

D405を使う既存visionを終了してから起動します。このLaunchはアーム・Y/Z・EE・Navigationを起動しません。

```bash
ros2 launch vision_pkg hook_observation.launch.py source:=camera
```

TFがなければカメラ座標内の単一観測として表示し、**複数方向の点群統合・世界座標の視点計画は行いません**。画像を動かしただけで共通座標に揃ったと扱うことはありません。正しい撮影時刻のTFがあれば登録します。TF必須にするには `allow_camera_local:=false`。

保存だけを行う場合：

```bash
ros2 run vision_pkg hook_tools capture --frames 10 \
  --output ~/hibikino_toms_ws/hook_trials_20261124/real_rgbd
```

最大60秒で終了します。これはカメラローカル、未登録のデータです。実機を動かして撮影する場合の軌道実行は今回実装していません。

## 既存の接近からの引継ぎ・カメラの共有

D405を二重オープンしないため、既存 `vision_service_realtime` に `publish_hook_observations:=true` を指定し、観測側を `source:=ros` にします。既存の `vision_xy_tracking.launch.py` と `my_nav_package/patrol_approach.launch.py` に同名Launch引数を追加しました。**これらの従来Launchは実機設定では初期化・移動を行います。読み取り専用試験のためには起動しないでください。**

```bash
# 既に共有配信を有効にして接近処理を起動した後、別ターミナルで：
ros2 launch vision_pkg hook_observation.launch.py source:=ros
```

`/harvest_hook/input/{rgb,depth,camera_info,detections}` は同じ撮影時刻。RGB/深度/内部パラメータ/マスクを完全一致の時刻で組み、最新だけを処理します。撮影時刻の `fixed_frame → d405_color_optical` TFが必要です。既存の近似カメラ基準yaw設定だけで、未測定のJ3取付TFを捏造しません。

巡回経路では `/patrol/state` の新しい `HOLD`、`reason=approach_complete;...`、実測停止、Navigation停止を確認し、`/harvest_hook/result` に `OBSERVATION_READY` を返します。cycle/sessionを記録し、起動前の通知と同一サイクルを再受理しません。房から具体的な1果を決めるのはクリックです。通常追従だけの起動にはこの巡回通知がないため、画像を見て手動選択できます。

観測結果は `/harvest_hook/diagnostics`。次視点の提案は `/harvest_hook/view_request` で、到達可否・未観測候補・観測回数上限を明示します。提案は運動要求ではありません。`/patrol/key` のSpaceと統括の新しいSTOPPED/FAULTで観測も停止し、再開は `r` の明示入力を要します。将来の工程への入口はこの停止済み通知と結果で、`motion_permitted` は常にfalseです。既存の `c`、復帰、通常EE動作を新ノードが横取りすることはありません。

## 処理条件と設定の意味

YOLOで再推論するときのクラス別しきい値は以下です。

```yaml
detector:
  confidence: 0.25
  peduncle_confidence: 0.05
```

`peduncLe`（大小文字を区別しない）は0.05、`tomato`と`main-stem`は0.25です。
推論時に0.05まで候補を残し、クラス別に検出枠とマスクを一緒にフィルターします。
専用設定を省略／nullにすると全クラス共通に戻ります。モデルにpeduncleクラス自体がなくてもHSVの方式Bは継続します。
適用先は `source:=camera` と、保存画像を `use_detector:=true` で再推論する場合です。
通常の保存マスク再生は再推論しません。`source:=ros` では配信元のしきい値が適用され、
配信元ですでに除外された0.05〜0.25の検出を観測ノード側だけで復元することはできません。

| 設定／処理 | 既定値と意味 |
|---|---|
| `detector.confidence` | peduncle専用設定以外のクラスは0.25 |
| `detector.peduncle_confidence` | peduncLeだけ0.05。専用推論経路で適用 |
| `views.distance_m` | 現在120 mm、許容100〜200 mm。初回試験は280 mm。120 mmの全房再試験では悪化（末尾参照） |
| `views.height_offsets_m` | +80/+60/+100 mmの理想観測位置 |
| `views.azimuths_deg` | 正面、左右20°、左右40°。実行指令ではない |
| `perception.hsv_lower/upper` | 緑～茶色。[12,40,25]〜[95,255,255]、Hは0〜179 |
| `fruit_body_enabled` / `fruit_body_opening_ratio` | 細い突出部を除いた本体を推定。開処理半径は最大内接半径の22% |
| `root_band_px` / `roi_margin_px` | 本体近傍5 px／マスク周辺65 pxを探索。付け根は輪郭内部にも置ける |
| `min_branch_pixels` | 12 px未満の短い葉状経路を棄却 |
| `retained_distance_m` | 接続仮説の根元から7.5 mm。果実中心からではない |
| `min/max_branch_length_m` | 局所的に観測した支持長12〜65 mm。新方式は最大25 mm程度の局所経路を探索 |
| `branch_depth_gate_enabled` / `branch_depth_margin_m` | 本体深度の10～90%分位に前後35 mmを加えた範囲を使用。背景を除外し、欠測を埋めない |
| `attachment_outside_px` / `attachment_trace_m` | 本体外へ8 px以上続く観測を要求／局所支持経路25 mm。押込み20 mmとは別 |
| `attachment_score_margin` | 順位差0.15未満の異なる候補は曖昧として保留 |
| `calyx_endpoint_advantage_ratio` | 分岐群より内側の終端を付け根とする差の目安。本体内接半径の25% |
| `attachment_jump_m` / `attachment_reacquire_frames` | 果実可視面に対する付け根の5 mm超の急変は照準を消し、3観測の安定確認後に再取得 |
| `attachment_hint_max_age_sec` / `attachment_hint_gate_m` | 直近1秒の付け根を対応付けの補助に使用。今回の骨格画素と実測深度が4 mm以内で一致する必要がある |
| `attachment_reference_alpha` | 対応付けの基準位置の更新率0.35。小さいほど基準が緩やかに変化する |
| `min_depth_samples` | 枝の根元・中間・先端の3領域で計10点以上。4 px超の連続欠測は保留 |
| `depth_discontinuity_m` | 隣接3D点の8 mm超の跳びは重なり／背景疑い |
| `depth_band_m` | 枝根元と対象果表面の接続確認の基本幅4 mm。画像離散化分3 mmを加算 |
| `line_residual_m` / `axis_max_deviation_deg` | 局所近似残差4 mm／残差と支持長から求める角度の広がり35°。実測角度精度の保証ではない |
| `min_independent_views` / `min_view_baseline_deg` | 8°以上離れた2視点で接続位置・枝方向が一致。連続同視点は数えない |
| `tracking.gate_m` / `ambiguity_m` | 果実3D対応は35 mm以内、別候補との差8 mm未満は曖昧 |
| `scene_motion_m` | 12 mm超の変化で過去点群・枝証拠を破棄。揺れ・離脱後の古い位置を使わない |
| `max_age_sec` / `max_pose_gap_sec` | 読み取り専用表示の画像期限0.65秒、撮影姿勢との許容差0.08秒 |
| `hook.opening_width_m` | 果柄が入る有効開口20 mm |
| `hook.outer_width_m` | 爪を含む外幅27 mm。開口判定とは別 |
| `hook.insertion_m` | 押込み20 mm。許容10〜30 mm。引張量へ流用しない |
| `hook.capture_width/depth_m` | 写真の縦17 mm＝爪間、横20 mm＝押込み方向の捕捉範囲 |
| `hook.claw_thickness_m` / `barb_tip_radius_m` | 爪4 mm／返し先端R3 mm。写真を根拠に他寸法を推定しない |
| `position/depth_uncertainty_m` | 各3 mmは**試験用仮定**。実測校正するまで認証しない |
| `clearance_margin_m` / `sweep_sample_m` | 追加2 mm余裕、1 mm刻みで全20 mmを評価 |

Aは可視果実の位置と隣果の偏りから、次に観測する側だけを示します。果実マスクの深度から可視面重心と球近似中心を別に記録し、見えている果実中心の平均を**暫定**房中心にします。最前面距離は果実表面点までの距離の5%分位で別に出します。

Bは本体推定→緑～茶色の抽出→果実付近の深度選別→細線化の順です。本体上の分岐群または内側の端点から付け根候補を作り、観測できた線をたどって本体の外へ続く区間を評価します。接触点が本体上に残る候補、主茎・隣果近傍、深度の飛び、曖昧な別経路は棄却します。未観測の隙間をつなぎません。輪郭や色だけで解剖学的なヘタを確定するものではなく、接続**仮説**です。`fruit_body_enabled: false` で従来の輪郭接続方式を使えます。

CはBと同じ観測経路に `peduncle` の信頼度を加えて順位付けします。未検出でも色・形状・深度から探索します。果実外への支持と局所形状を合わせて評価し、順位差が小さければ保留します。`main-stem` はB/C共通の回避対象です。

進入姿勢は接触点・枝軸・開口幅方向・押込み方向・開始／終了姿勢・反対の引張方向を別々に持ち、m/rad、frame_id、撮影stampを付けます。開口前面が果柄に達しただけでは返しの内側に掛かったことにはならず、`capture_proven=false` を返します。

点群は撮影時TFで統合した占有面だけです。RVizの隙間は観測点群サンプルとの距離であり、工具全体と実表面の厳密な最小隙間ではありません。1 mmボクセルの対角長も差し引きます。未観測、深度欠損、遮蔽後方を自由空間にしません。全体形状の球集合（収納・展開掃引・閉鎖後）、正確な返し捕捉区間、引張距離が未設定なら、それぞれ判定保留になります。27 mm輪郭の隙間を「工具全体が通る」と表示しません。IKは手眼校正がある場合の終点候補のみを検査し、経路・関節速度・工具干渉の認証は別に必要です。

## 保存形式・ROSBAG・評価

1観測は `00000.json`（時刻・内部パラメータ・歪み・`T_map_camera`・検出情報）、PNG（BGR読込み）、NPZ（float32 m深度、各マスク）の組です。JSONの行列は**撮影時の光学座標→共通座標**。TFを後の時刻のものに置き換えないでください。外部注釈 `metadata.ground_truth` がなければ正解率はnullです。

```bash
# 既存配信を録画。全データはワークスペース直下の同じ実験フォルダへ。
ros2 bag record -o ~/hibikino_toms_ws/hook_trials_20261124/rosbag \
  /harvest_hook/input/rgb /harvest_hook/input/depth \
  /harvest_hook/input/camera_info /harvest_hook/input/detections \
  /tf /tf_static /patrol/state /harvest_hook/diagnostics /harvest_hook/result

# 再生時、実機の追従／モーターノードは起動しない。
ros2 launch vision_pkg hook_observation.launch.py source:=ros use_sim_time:=true
# 別ターミナル：
ros2 bag play ~/hibikino_toms_ws/hook_trials_20261124/rosbag --clock

PYTHONPATH=src/vision_pkg:$PYTHONPATH python -m unittest discover \
  -s src/vision_pkg/test -p test_hook_observation.py -v
```

観測者の推論・認識・点群・計画時間を分離して出します。D405歪み補正用の画素レイを初回にキャッシュするため、実データの初回点群処理では約1.9秒かかりました。ライブ入力が処理中に古くなれば候補を破棄し、更新が途絶えた場合も古い進入マーカーを消します。アーム移動時間は未実行なのでnull。正しい枝の割合・誤枝数・保留率は候補単位と母数を保存します。20 mm進入、接触、掛かり、離脱は実機試行がなければ0試行／率null。単なる閉指令完了を掛かり・離脱成功へ変換しません。

## 実機へ進む前に必要な情報

- J3軸→D405光学中心の並進は上120 mm（XY差0）を反映済み。取付回転と並進精度の確認が必要。取付ゼロyawと既存のcamera_reference_yawを混同しない。
- pot1→ロール角は1900→3250でCCW90°の概算値を記録。繰り返し精度と、開口の基準回転を確認する。
- 爪・台座・収納形状の奥行き、爪の厚み方向、開閉で通る全体形状、正確な返し位置。写真と既知27/20/17/4 mmだけでは全工具の干渉認証にならない。
- 収納→展開の開口中心変化、閉鎖時の果柄位置、捕捉区間。前面中央と返し内側は別。
- 深度誤差と手眼誤差、実際の房のRGB-D／多視点TF。現在のB/Cは密集房で高保留率であり、実画像での調整が必要。
- ダミーフックで20 mm（許容10〜30 mm）の進入、周囲非接触、狙った枝だけ入ること。その後に引張距離・速度・力の条件を決める。引張りは押込みと逆向き、その後ホーム復帰・EE初期化へ接続する。

掛かり／離脱の専用センサがない現段階では、将来の実機工程も「閉鎖→設定した引張り→ホーム→EE初期化」のシーケンス完了として返し、実収穫成功を断定しません。1果の操作後は静止確認・再観測を行い、果実IDを継承できても前回の掛け位置を流用しません。

## 今回の確認結果（2026-11-24）

- `vision_pkg`、`my_nav_package` のビルド成功。
- 新規22件を含む74件の対象テストが通過。別途、既存 `test_realtime_gui.py` は12件失敗・1件通過。変更前HEADを読み込んでも同じ12件が失敗することを確認し、今回の回帰とは分離しています（古いmock属性とZインターフェースの期待）。環境のpytestプラグイン衝突は `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` で避け、Python環境は変更していません。
- ROS保存データ試験で、候補、RGB、点群、マーカーを受信。出力にモーター目標トピックがないことを確認。
- ROS入力の同一撮影stamp・静的な仮想TF・観測通知を通し、古い接近完了を無視、新しい停止済み通知を1回受理。これは模擬入力です。
- RGBウィンドウとRVizを実際に起動し、両方の正常終了を確認。
- D405（230322272057）から5組を読み取り保存。推論単体58〜89 ms（約11〜17回/秒相当、5回の小標本、連続検出fpsの保証ではない）。実映像は室内で、房が映っていません。実果柄の選択性能は未検証です。
- 明瞭な仮想単果ではB/Cが枝仮説を生成。密集6果・吊下げ0°と45°では選択した果実の枝が遮蔽／曖昧となり、全て保留。誤った枝を選んで進入できたとは報告しません。数値と母数は `hook_trials_20261124/*_eval/summary.json` を参照。
- 物理押込み・周囲接触・掛かり・離脱・アーム移動は0試行で、成功率は未検証（null）。
- ソース配置とinstall配置のどちらからも、同一のモデルファイルを解決できることを確認しました。

再現用のROS入出力試験（他の機器と分離したdomain）：

```bash
ROS_DOMAIN_ID=173 PYTHONPATH=src/vision_pkg:$PYTHONPATH \
  python src/vision_pkg/test/run_hook_ros_validation.py
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src/vision_pkg:$PYTHONPATH \
  python -m pytest -q src/vision_pkg/test/test_hook_observation.py \
  src/vision_pkg/test/test_image_servo.py src/vision_pkg/test/test_pedicel_cutting.py \
  src/vision_pkg/test/test_z_projection.py src/vision_pkg/test/test_manual_hand_target.py
```

### 主な変更ファイル

- `vision_pkg/hook/{data,io,mapping,perception,planning,pipeline,node}.py`：保存／読込、単独D405／既存認識共有、果実ID、A/B/C、観測と進入計画、RGB／RViz。
- `vision_pkg/hook/{fixture,cad,evaluate,tools,entry,cut_intrinsics}.py`：R1近似レンダリング、実STL距離下界、比較・評価、CLI、venv起動、歪み復元。
- `config/hook_observation.yaml`、`launch/hook_observation.launch.py`、`rviz/hook_observation.rviz`：新規経路専用設定。
- `vison_sevice_realtime.py`、従来追従／巡回Launch：既定OFFのRGB-D共有配信のみ追加。
- `setup.py`、`package.xml`：実行名／依存／データ登録。旧の手動EE・Pico・モーターバックエンドは変更なし。
- `test/test_hook_observation.py`、`test/run_hook_ros_validation.py`：再現可能な読み取り専用試験。


## 密集房への改善：②断片統合 → ③次視点選択 → ④曲線（2026-11-24追試）

3機能を順に有効化して、同じ保存RGB-Dと追加の3果密集条件を比較しました。`hook_tools dense-trials` で再現できます。**進入候補の認識評価**であり、物理的な20 mm押込み、掛かり、離脱を成功とした結果ではありません。

| 段階 | 変更内容 | 確認できた改善 |
|---|---|---|
| baseline | 従来の画像内経路＋全体直線、固定視点順 | R1の対象果では全保留 |
| ② `fragment_fusion_enabled` | 短いHSV細線断片も3Dで保持し、実際に観測した辺のグラフを統合 | 深度欠測を分散させた3果条件で、画像単独では得られない候補を生成 |
| ③ `active_selection_enabled` | 未解決断片に向かう視線を観測済み点群で評価。遮蔽、視点の新しさ、観測回数を使って次視点を選択 | 45°の6果R1で正面→−40°→−20°の3視点から候補を生成。追加3果条件は3→2視点 |
| ④ `curve_enabled` | 曲線に沿った7.5 mmの掛け位置と、そこでの局所接線を使う | 曲がった枝の3果条件で20°超だった方向誤差を約6〜9°へ低減 |

断片の接続は実際の画像内の隣接辺だけを使います。深度欠測や3 mm超の3D段差では断片を分離します。別視点の点は1.5 mm以内・接線差35°以内で照合し、連鎖的な統合で枝全体が1点へ潰れないよう統合群の直径も制限します。同じ位置の連続撮影を独立視点として数えません。根元と掛け位置の支持が8°以上離れた2視点で必要です。複数の有効な根元経路が残れば保留します。

次視点の遮蔽予測は観測済み点群に基づく仮説です。予測上遮らない視線も、未観測空間の自由を証明しません。実機の未校正・ピッチ不足・干渉の保留条件は維持し、提案には `motion_permitted=false` を付けます。RVizでは選択した枝を緑、次視点を紫で表示します。RGBの `MULTIVIEW projection` は過去視点の観測を投影した線で、現在の画像で全区間が見えているという意味ではありません。

曲線は4 mmの区間で向きの変化を確認し、45°超の急曲がり・推定半径6 mm未満・折り返しを保留します。方向は掛け位置の前後計8 mmで推定します。これらの値は模擬試験用で、実機の誤差や対象形状の測定で調整する必要があります。

### 比較結果と制約

下表の「正しい候補」は、外部注釈に対して根元誤差8 mm未満、掛け位置誤差8 mm未満、**掛け位置の局所方向誤差20°未満**を満たした観測数です。同じ静止視点の複数フレームを含み、独立した収穫回数ではありません。候補をレビューできると探索を打ち切るため、段階によって評価母数が変わります。

| 入力 | baseline：正しい候補／評価観測 | 最終：正しい候補／評価観測 | 最終の保留 | 観測視点数 baseline→最終 |
|---|---:|---:|---:|---:|
| 明瞭な単果 | 6/6 | 4/4 | 0 | 3→2 |
| 6果R1・鉛直 | 0/10 | 0/10 | 10 | 5→5 |
| 6果R1・45° | 0/10 | 2/6 | 4 | 5→3 |
| 追加3果・分散した深度欠測 | 0/6 | 2/4 | 2 | 3→2 |
| 追加3果・曲がった果柄 | 0/6 | 4/4 | 0 | 3→2 |

45°R1の候補は根元誤差約1.87 mm、掛け位置約1.54 mm、局所方向約1.39°。曲がった枝では、旧注釈の「根元の1区間の方向」を掛け位置の正解方向として使うと誤採点になるため、**採点時だけ**CADパラメータの全ポリラインから掛け位置と接線を求めるよう修正しました。アルゴリズムへ正解枝、果実番号、将来画像を渡して視点や枝を選ぶことはしていません。

追加の3果条件は、接する球状果実と果柄の制御された仮想場面です。分散欠測は意図的に入れた深度欠損であり、実D405の性能測定ではありません。すべて既知マスクを使用し、YOLO認識精度は測っていません。観測した条件で別枝を選んだ件数は0ですが、実画像への一般化は未確認です。

**未解決:** 鉛直R1は全保留です。さらに高さ60/80/100 mmの理想視点を選べる条件でも試し、0°／45°とも12視点の上限まで保留しました。視点を増やすと断片グラフの分岐が増え、観測順で候補成立が変わる課題があります。これは3視点で得た候補を全房・全視点で安定して再構成できたことを意味しません。高さを変えて房中心を向く理想姿勢は、現実機のピッチ自由度では実行できません。

今回の対象テストは新規11件を含む85件通過。断片の欠測を橋渡ししない、別枝を統合しない、2本の接続候補は保留、同じ視点を重複確認にしない、急曲がりは保留、対象変更で証拠を破棄する条件を含みます。ROSでも45°R1の保存データを読み込み、融合枝・RGB・点群・RViz用マーカーを確認しました。実モーターへ指令は出していません。以前からのGUIテスト12件の失敗については前節の記録を参照してください。

### J3→カメラとロールの追加情報

`calibration.j3_to_camera_translation_m: [0,0,0.120]` はJ3基準XYZ、m。XYは同じ位置、Zは上120 mmです。光学座標のY下向きと混同しません。取付回転が未確定なので、完全な `j3_to_camera_matrix` と `hand_eye_verified` は未確定のままです。

EE Pico `A437E4B324D4447A` の `/dev/ttyACM0` を115200 baudで約3秒受信しました。送信バイトは0。POT1中央値3250、最小3216、最大3273、PWMは全軸0でした。操作者確認の「1900付近から、カメラ側→フック先端を見る向きでCCW90°」を用いて、`roll_radians_per_count = π/2 / 1350 ≈ 0.00116355`（約0.0667°/count）を記録しました。正の角度の軸は光学座標の `[0,0,-1]` です。これは2点からの概算で、繰り返し精度と開口の基準回転は未検証です。現行EE設定のpot1上限3200を約50カウント上回る読取状態でした。EEの可動制限や実機姿勢は変更していません。

受信原文と値は `hook_trials_20261124/roll_calibration/ccw_90_reading.json`。今回の校正メモは観測用YAMLへ反映し、通常収穫のEE設定には自動転記していません。

### 再実行と、改善後の観測順を再生する方法

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
colcon build --symlink-install --packages-select vision_pkg
source install/setup.bash

# ②→③→④の比較を再計算。元のisolated/r1_0/r1_45を使う。
ros2 run vision_pkg hook_tools dense-trials \
  --trial-root ~/hibikino_toms_ws/hook_trials_20261124

# 高さ60/80/100mmの追加比較も行う場合：
ros2 run vision_pkg hook_tools dense-trials \
  --trial-root ~/hibikino_toms_ws/hook_trials_20261124 \
  --height-search --model-folder ~/hibikino_toms_ws/ｔomato

# 改善後の45°R1：正面→−40°→−20°。
# 明示した画素で最初から対象を固定し、断片を順に蓄積する。
ros2 launch vision_pkg hook_observation.launch.py \
  source:=dataset \
  dataset:=$HOME/hibikino_toms_ws/hook_trials_20261124/dense_improvements/ablations/step4_curves/r1_45/replay \
  selection_pixel:=319.5,239.5
```

`selection_pixel` は保存データ専用の明示選択です。未指定なら従来どおりクリックします。最後の画像で初めてクリックした場合、その前の視点の枝断片は対象に蓄積されていません。密集房で今回の結果を再現するときは、上記の選択付き再生を使ってください。`i` は引き続きマーカーだけの20 mmプレビューです。

`r1_45/replay` を `dense_fragmented/replay` または `dense_curved/replay` に変更すると、追加3果条件を再生できます。比較JSON、各入力、重畳画像、再生データは `hook_trials_20261124/dense_improvements/`。`ablations/comparison.json` に各段階、`height_comparison.json` に高さ変更試験を保存します。ROS再生試験は `ros_replay_validation.json` です。

追加実装は `hook/fragments.py`（観測辺の統合）、`planning.rank_views`（次視点）、`perception.fit_branch`（局所曲線）、`dense_trials.py`（段階比較と採点）です。各機能はYAMLの上記3フラグで個別に切替できます。


## 120mm設定での再試験

現在YAMLの房中心距離120mmで、0°／45°の6果R1を再生成して比較しました。前回と同じT4では両条件とも全保留。中央のT3に出た候補も、ヘタから約17.2mmの掛け位置となり希望の5〜10mmを外れました。鉛直では1917ノードで上限1800を超える例もありました。近づくだけでは房全体の観測は改善しませんでした。

`detail_distance_range_m`の上下限逆転は操作者確認により80〜140mmへ修正。実YOLOを合成画像10視点へ適用しましたが、peduncLeは0.05でも0件で、実画像の精度は未検証です。撮影姿勢は理想カメラで、機構の実機到達や物理進入は未確認です。

[今回の設定・比較・再生コマンド](../../hook_trials_20261124/rerun_20261124_093146/README_ja.md)に保存しました。

## 実物の固定カメラ記録での照準調整（2026-11-24）

`hook_trials_20261124/real_20261124_100154/frames` の83組・約40秒を使用しました。
撮影マスクには果柄やがくを含む突出部があり、付け根は輪郭の内側に写っていました。
本体推定と内部の連結部分から付け根を推定する方式へ変更し、H=18などの茶色を抽出対象に追加しました。
本体深度に近い画素だけを使い、約130 mmの枝に約640 mmの背景が混在する箇所は除外します。
背景深度や果実深度による穴埋めは行いません。

方向は局所軸の広がり35°までを表示用の許容値としました。`branch_axis_agreement_deg` も35°です。
掛け位置は推定付け根から7.5 mm、許容設定は5～10 mmです。
`retained_distance_m` が `retained_range_m` 外なら設定エラーにします。
旧撮影設定の3 mmは範囲外なので、再生時は下記の修正済み設定を使ってください。

| 明示選択 | 調整前の候補出現 | 調整後の照準出現 |
|---|---:|---:|
| 下側の果実 `(280,392)` | 33/80 | 75/80 |
| 上側の果実 `(378,295)` | 42/80 | 73/80 |

最初の静止確認3フレームを除く80フレームの出現頻度です。生物学的な正解率・実機進入成功率・収穫成功率ではありません。
調整前は3 mmの掛け位置、調整後は7.5 mmなので、しきい値だけの比較ではありません。
修正後の採用経路の深度は、下側116～121 mm、上側129～133 mmでした。
果実外の深度を640 mmへ置き換えた確認と、主茎マスクで覆った確認では両果とも候補0件でした。
実機の移動・押込みは実行していません。

ウォームアップ後の観測処理中央値は約0.26秒（YOLO推論・描画・ディスク保存を含まない）です。
ライブ表示の期限を0.65秒へ変更しました。実測ライブfpsは今回未検証です。
再生は画像期限判定を除外するため、ライブでの出現率と同一ではありません。
カメラ位置が未登録なら複数視点の統合処理を省き、`REVIEW_SINGLE_VIEW_AIM` または
`NEED_BETTER_SINGLE_VIEW` を返します。固定視点を複数方向の確認として数えません。

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
colcon build --symlink-install --packages-select vision_pkg
source install/setup.bash

# 上側の果実。下側は selection_pixel:=280,392 に変更。
ros2 launch vision_pkg hook_observation.launch.py \
  source:=dataset \
  dataset:="$PWD/hook_trials_20261124/real_20261124_100154/frames" \
  config_file:="$PWD/src/vision_pkg/config/hook_observation.yaml" \
  selection_pixel:=378,295 \
  rviz_fixed_frame:=d405_color_optical

# D405単独のライブ表示。他のカメラ使用ノードを終了してから実行。
ros2 launch vision_pkg hook_observation.launch.py source:=camera \
  config_file:="$PWD/src/vision_pkg/config/hook_observation.yaml"
```

水色の十字が掛け位置の照準、紫が付け根推定、緑が観測した枝です。
`i` は20 mm進入のマーカー表示のみ。`Space` は観測停止、`r` は再開、`q` またはCtrl+Cで終了します。
形状・校正・別枝の巻込み・掛かりは未確定で、`motion_permitted=false` のままです。
黄色い未熟果、他の照明、より密集した実房、別視点での汎化は追加確認が必要です。

解析JSONL、重畳画像、修正設定は
`hook_trials_20261124/real_20261124_100154/aim_tuning_20261124/`。
`run_aim_tuning.py` は保存マスクを再利用して同じ比較を実行します。

変更実装は `hook/support.py`（本体と深度選別）、`attachment.py`（内部の付け根・外向き経路）、
`perception.py`（局所軸と順位付け）、`fragments.py`（同じ付け根を使う統合）、
`pipeline.py`（位置急変の保留・十字照準・単一視点表示）、`planning.py`（接触付近の幅）、
`data.py`（設定整合性検査）です。`vision_pkg` のビルドと、保存データを入力したROS起動・照準トピック受信・正常終了を確認しました。

### 同じ実記録での時間方向の安定化

上記の処理に、果実可視面に対する付け根の対応付けを追加しました。
履歴は次の付け根を探す補助に使い、照準の根元・枝の3D点・掛け位置は今回のRGB-Dが支持する経路から作ります。
4 mm以内に対応する骨格画素がない、深度が取れない、枝の経路が曖昧な場合は照準を消します。
選択変更、対象消失、停止、画像期限切れでは参照を解除します。
TF未登録ではカメラ座標内の同一対象の対応付けを行い、世界座標への複数視点統合は行いません。

今回の固定カメラ83組で、選択後80フレームを評価しました。比較には保存時のマスクを使用しています。
安定性の確認基準は、出現率95%以上、連続して照準があるフレーム間の位置変動の95%点2 mm以下、
軸方向変動の95%点15°以下としました。この2果の記録についての基準です。

| 項目 | 下側 | 上側 |
|---|---:|---:|
| 照準出現 | 79/80（98.75%） | 78/80（97.5%） |
| 位置変動の95%点 | 約1.23 mm | 約1.79 mm |
| 軸方向変動の95%点 | 約4.2° | 約13.3° |
| 最大連続消失 | 1フレーム | 1フレーム |

同じ記録での時間対応前は75/80・73/80、位置変動の95%点は約1.07 mm・2.67 mm、
軸方向は約4.1°・18.3°でした。下側は出現フレームが増え、上側は出現率と変動幅が改善しています。
値は推定点のフレーム間変動です。実測のヘタ位置に対する誤差や収穫成功率は未検証です。

照準が出た157フレームは、枝の画素・深度を元NPZと照合し、今回の観測経路から生成されていることを確認しました。
動画は元画像の再生で、再生速度は固定2 fpsです。ライブ処理fpsを示すものではありません。

- [上下の照準を並べた実記録の再生動画](../../hook_trials_20261124/real_20261124_100154/aim_stability_20261124/real_record_aim_review.mp4)
- [元RGB-Dとの照合・安定性・異常入力の検証結果](../../hook_trials_20261124/real_20261124_100154/aim_stability_20261124/verification.json)
- [ROSの照準・マーカー・停止表示の確認](../../hook_trials_20261124/real_20261124_100154/aim_stability_20261124/ros_display_check.json)

```bash
# 上記の環境をsourceしたワークスペース直下で実行。実機へ指令は出さない。
PYTHONPATH=src/vision_pkg:$PYTHONPATH python \
  hook_trials_20261124/real_20261124_100154/run_aim_tuning.py \
  --output aim_stability_20261124 --all-overlays
PYTHONPATH=src/vision_pkg:$PYTHONPATH python \
  hook_trials_20261124/real_20261124_100154/verify_real_aim.py
ROS_DOMAIN_ID=186 python \
  hook_trials_20261124/real_20261124_100154/verify_ros_display.py
```

停止時と入力期限切れ時は、RVizの照準を消し、RGBも元画像から描き直して古い十字を消します。
再描画した画像も `/harvest_hook/overlay` へ配信します。`i` は引き続きマーカーのプレビューです。

## patrol_approachとの統合（2026-11-24）

### 操作フロー

```text
HOLD（接近・実測停止完了）
  → Hook observation画面で、接近した房の中の1果をクリック
  → h
  → HOOK_OBSERVING：正面で5秒撮影・集約
  → 不成立ならHOOK_MOVING：元の正面基準+20°へ回り込み
  → 実測到達・停止 → 同じ対象を5秒観測
  → 不成立なら元の正面基準-20°へ回り込み → 停止 → 5秒観測
  → 成立：HOOK_CONFIRMED／緑のAIM CONFIRMED／採用点に緑の十字
  → c → RETURNING → 探索姿勢へ実測復帰 → 同じ中断Nav2目標で巡回再開
```

全視点で不足・不一致なら`HOOK_FAILED`で保持し、`b`で未確定として復帰できます。
`c`は照準確定時だけ受理します。動作中のキーは予約しません。Spaceは全体停止です。
`h`はHOLD・房内のクリック選択・新しい有効RGB-D/撮影時TF・各軸停止がそろった場合だけ受理します。
選択果が消えても隣果へ自動変更しません。目標は房接近→房内のクリックした1果へ引き継ぎます。

照準確定は**観測値がまとまった**という意味です。開口への進入、工具の干渉回避、掛かり、収穫成功を保証しません。
校正・工具形状が未確定という既存の判定は残し、`motion_permitted=false`のままです。
フック展開・20mm押込み・閉鎖・引張りはこの経路から実行しません。

### 起動・設定

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
colcon build --symlink-install --packages-select arm_controller_pkg vision_pkg harvest_task_pkg my_nav_package
source install/setup.bash
ros2 launch my_nav_package patrol_approach.launch.py \
  mode:=stationary backend:=can_mixed synthetic_camera:=false \
  show_window:=true hook_observation_enabled:=true \
  config_file:=$HOME/hibikino_toms_ws/src/harvest_task_pkg/config/patrol_approach.yaml \
  tracking_config:=$HOME/hibikino_toms_ws/src/vision_pkg/config/vision_xy_tracking.yaml \
  hook_config:=$HOME/hibikino_toms_ws/src/vision_pkg/config/hook_observation.yaml
```

**上は実機アーム/Y/Zが動くコマンドです。**固定確認・キー操作・停止・復旧は
[固定ベース手順](../../PATROL_STATIONARY_EXPERIMENT_ja.md)に従ってください。
初回`s`で初期化し、到達後にクリック→`h`、確定後に`c`です。
Navigationありの場合も同じフック工程を使い、既存の速度ゲートと保存済み巡回目標を維持します。
従来のHOLD→cだけの動作には`hook_observation_enabled:=false`を指定します。
単独のhook_observerを同時に追加起動しないでください。

| 場所 | 設定・役割 |
|---|---|
| `harvest_task_pkg/config/patrol_approach.yaml`の`hook_observation` | 時間・集約条件・移動上限・保存先 |
| `capture_sec: 5.0` | 最初の有効撮影時刻から5秒観測。10件が早く集まっても終了しない |
| `minimum_samples: 10` | 異なる撮影時刻から最低10件。1画像の3進入方向は1件と数える |
| `sample_interval_sec: 0.2` | 採用観測の最小間隔。同じ撮影の再処理を重複カウントしない |
| `consensus_radius_m: 0.005` / `minimum_fraction: 0.80` | 5mm以内の集団が全候補の80%以上、かつ10件以上あること |
| `capture_wait_timeout_sec: 10.0` | 撮影準備等を含め15秒で結果が出なければ次視点へ。ノード通知断は異常停止 |
| `angles_deg: [0,20,-20]` | 初回正面を基準とする周回角。+20からさらに-20移動する意味ではない |
| `view_velocity_rad_s: 0.10` / `view_acceleration_rad_s2: 0.30` | 関節の視点移動制限。共通制御設定が厳しければその値を優先 |
| `maximum_view_displacement_m: 0.200` / `view_timeout_sec: 90` | 視点移動量と全体の実測到達待ち上限 |
| `minimum_view_distance_m: 0.080` / `maximum_view_distance_m: 0.400` | 選択果の推定点を中心とした水平周回半径の許容範囲 |
| `multiview_fragment_fusion: false` | 各視点の現在画像で枝を検出。重い断片グラフ再構成は既定で省略。点群と果実IDの共通座標登録は継続 |
| `vision_pkg/config/hook_observation.yaml` | HSV・枝の長さ・深度の除外・フック寸法。`peduncle_confidence: 0.05`もここ |
| `vision_pkg/config/vision_xy_tracking.yaml` | カメラの解像度・使用モデル・通常の検出しきい値・従来の角度基準 |

採用点は密な集団の中心となる**実際の観測候補**を選びます。平均で未観測の枝を作りません。
枝の向きはこの集約では一致条件にしません。既存の1画像内の深度・枝の妥当性確認は残します。
最後に新しい照準が得られない場合は、前半の候補だけで確定しません。

### カメラ共有と観測視点

D405・モデル推論の所有者は`vision_service_realtime`の1つです。
そのRGB-D・マスクを`/harvest_hook/input/*`で渡し、`hook_observer source:=ros`で処理します。
`peduncLe`の低しきい値は共有推論に反映し、他クラスの通常しきい値は維持します。

`arm_patrol_tracker`の新しい`VIEW`モードで、選択果の推定3D点を中心とする水平周回を実行します。
Yステージ・Z・EEは保持し、カメラ位置と手先yawを同時に変え、水平面内で果実を向くようにします。
この工程だけ手先yawは変化します。復帰後のyawは従来の探索姿勢へ戻ります。
独立したピッチ軸がないため、カメラ高さや俯仰角は自動変更しません。
+20°は+Zから見た反時計回りの周回角です。例えばカメラが房の手前(-Y側)にあるときは+X側へ回り込みます。

各経路を2°以下で区切ってIK・関節制限・解の連続性・移動量を事前確認し、
共有の速度・加速度制限を使う関節空間の滑らかな補間で移動します。
移動できない視点は送信せず、理由を出して次へ進みます。途中の通信・追従異常は停止し、自動再試行しません。
**工具全体と房の衝突を認証した経路ではありません。**実機試験では収納状態の工具も含め側方の通り道を確認してください。

撮影時TFは`tracking_base → d405_color_optical`です。
カメラ位置はFK末端から150mmの工具長を引いたJ3中心に、実測のZ+120mmを加えます。
高さは`camera_height_above_j3_m: 0.120`。回転は既存の`camera_reference_yaw_deg: 100`と
`camera_to_end_effector`の回転を再利用しています。画像時刻のTF補間が得られなければ待ち、最新TFで代用しません。
**取付回転の実測校正は未完了**なので、実機の左右観測角・注視ずれは別途測定が必要です。

### 記録・検証

`/patrol/state`に工程・視点角・件数、`/patrol/hook_state`に件数・経過時間・採否、
`/harvest_hook/overlay`に照準と確定表示を配信します。
共通の映像ウィンドウにも確定状態を表示します。
各視点の処理済みRGB-D・マスク・TFと`consensus.json`（全候補、採用点、設定）は
ワークスペース直下`hook_trials_20261124/patrol_observations/`にまとめます。
処理途中の最新画像を利用するため、カメラの全30fpsを保存する動画記録ではありません。

実機・カメラを起動しない再検証：

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source ~/yolo26_env/bin/activate
source install/setup.bash
python src/vision_pkg/test/verify_patrol_hook.py
# フック無効時の従来経路と同じNav2目標への復帰
python src/harvest_task_pkg/test/run_patrol_sim.py --navigation
```

検証データは`hook_trials_20261124/real_20261124_100154/frames/`と
`aim_stability_20261124/{lower_fruit,upper_fruit}.jsonl`を使用します。
元の撮影時刻で5秒ずつ評価した12区間中11区間で成立。1区間は9件のため採用せず再観測となりました。
ROS連携検証は保存済み実RGB-Dを時刻を付け替えて再生し、静的TF・模擬機構通知を使用しています。
照準確定→c→RETURNING、早いcの拒否、+20→-20の順序、全失敗時の保持、Space停止、保存した巡回目標の維持を確認します。
アームの実VIEW制御タイマーと模擬バックエンドでも、実測停止・Y/Z固定・速度/加速度の範囲を確認します。

結果：`hook_trials_20261124/patrol_integration_20261124/summary.json`、
確認画像`confirmed_overlay.jpg`、模擬の関節指令`simulated_view_commands.json`。
既存Navigation模擬試験の結果は`patrol_validation_20261123/navigation/summary.json`。
実機の左右移動、実房の視点間ID維持、工具との隙間は今回未検証です。保存映像は固定カメラなので、実際の±20°観測の代わりにはしていません。
