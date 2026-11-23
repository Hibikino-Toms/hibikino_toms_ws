# Hibikino-Toms/hibikino_toms_wsにプログラムの変更を反映する場合 #
ワークスペース内（hibikino_toms_ws）でコードを変更した際、以下の３つのコマンドを実行するだけでgithubに更新を反映できる。
```
cd ~/hibikino_toms_ws/
git add .
git commit -m "変更内容のメモ"
git push origin main
```



# デモ起動手順 #
## 動作のみデモ ##
```
cd ~/hibikino_toms_ws/
source install/setup.bash
ros2 launch harvest_task_pkg crawler_auto_harvest.launch.py
```

## ipad映像ストリーミングのセットアップ ##
```
sudo systemctl mask wpa_supplicant
sudo systemctl stop wpa_supplicant
sudo systemctl unmask hostapd dnsmasq
sudo systemctl enable hostapd dnsmasq

sudo reboot # 再起動コマンド

sudo systemctl status hostapd dnsmasq
（activeでOK）
sudo systemctl status wpa_supplicant
（inactiveでOK）
sudo ip addr add 192.168.249.1/24 dev wlan0
```
(SSID : toms_jetson_AP, password : ylab_ipad_stream)
```
cd
cd hibikino_toms_ws/
source install/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml 
```
```
cd ~/webui
python3 -m http.server 8080
```
検索エンジンの入力欄に以下を入力する．
（ここはjetson側で見ても良いし，ipadやスマホのsafariやgoogleでも良いよ）
192.168.249.1:8080
(ipad_img_move_rev3.htmlが最新)

ここでロボットの非常停止を解除
```
cd
cd ~/hibikino_toms_ws/
source install/setup.bash
ros2 launch harvest_task_pkg ipad_demo_rev2.launch.py 
```
```
cd
cd ~/hibikino_toms_ws/
source install/setup.bash
ros2 launch cart_controller_pkg crawler_control.launch.py 
```
### 終了手順 ###
プログラム類をctrl+c
```
sudo systemctl stop hostapd dnsmasq
sudo systemctl mask hostapd dnsmasq
sudo systemctl unmask wpa_supplicant
sudo systemctl enable wpa_supplicant
```
```
sudo reboot # 再起動コマンド
```


## デバッグ用　Ipad用プログラムでのプロセス呼び出し ##
### 1. トマト検出を実行（ターゲット座標を記憶させる） ###
```
ros2 service call /detect_tomato toms_msg/srv/DetectTomato "{}"
```
### 2. 収穫を実行（アーム移動 → 吸引 → カット → ボックスへ移動　→ アームEE初期化） ###
```
ros2 service call /harvest_tomato toms_msg/srv/HarvestTomato "{}"
```
## カメラがbusy状態になった時用 ##
```
pkill -9 -f cam_pub_service
pkill -9 -f vision_service
```

# 自律移動実行手順（cdやsourceは割愛） #

既存Launchをまとめて呼び出す一括起動コマンドを追加しました。
既存Launchの内容は変更していません。

## 初回・一括起動Launchを変更した後 ##

ワークスペース直下でビルドし、使用する各ターミナルで環境を読み込みます。
各機器のパッケージは従来どおりビルド済みであることが前提です。

```bash
colcon build --packages-select my_nav_package
source install/setup.bash
```

## SLAM地図作成（一括起動） ##

```bash
ros2 launch my_nav_package mapping_all.launch.py
```

次の3つを起動します。

- `cart_controller_pkg crawler_control.launch.py`（teleopの端末を含む）
- `livox_ros_driver2 rviz_MID360_launch.py`（LiDARとRViz）
- `my_nav_package slam.launch.py`

teleopでクローラを移動させて地図を作成します。
RVizは既存のLiDAR Launchが開きます。SLAM用の地図表示が必要な場合は
RVizでFixed Frameを`map`にし、Map表示（トピック`/map`）を追加してください。

## 地図保存（別ターミナル） ##

SLAMが動いている間に実行します。同じ保存名の地図があれば上書きされます。

```bash
ros2 run nav2_map_server map_saver_cli -f ~/hibikino_toms_ws/src/my_nav_package/maps/maps
```

`maps.pgm`と`maps.yaml`が保存されます。
地図が配信されているのに`Failed to spin map subscription`で保存に失敗する場合は、
待ち時間を延ばして再実行してください。

```bash
ros2 run nav2_map_server map_saver_cli -f ~/hibikino_toms_ws/src/my_nav_package/maps/maps --ros-args -p save_map_timeout:=10.0
```

保存成功後、一括起動したターミナルの`Ctrl+C`で地図作成一式を終了します。
その後、次の自律移動コマンドを実行してください。

## 保存した地図を用いた自律移動（一括起動） ##

```bash
ros2 launch my_nav_package navigation_all.launch.py
```

次の5つを起動します。

- `cart_controller_pkg crawler_control.launch.py`
- `livox_ros_driver2 rviz_MID360_launch.py`
- `harvest_task_pkg crawler_auto_harvest.launch.py`
- `crawler_robot_pkg crawler_control_vel`（`ros2 run`相当）
- `my_nav_package navigation.launch.py`

新しい一括起動では、既定で
`~/hibikino_toms_ws/src/my_nav_package/maps/maps.yaml`をNavigationに渡します。
既存の`navigation.launch.py`を直接起動した場合の既定値
（`/home/ylab/hibikino_toms_ws/src/my_nav_package/maps/maps_20261008.yaml`）はそのままです。
保存先を直接読むため、地図を保存し直した後に地図ファイルの再ビルドは不要です。
ワークスペースが別の場所にある場合も、次の`map`引数で指定してください。

```bash
ros2 launch my_nav_package navigation_all.launch.py map:=/absolute/path/to/map.yaml
```

起動後はRVizで設定します（現在地・目的地を一括起動側で設定する処理はありません）。
RVizの地図表示が未設定の場合はFixed Frameを`map`にし、Map表示（`/map`）と
普段使用しているNav2用の操作ツールを設定してください。

1. 「2D Pose Estimate」でマップ上の現在位置・姿勢を設定する。
2. 「2D Goal Pose」で目的地・姿勢を設定する。
3. 経路が表示され、移動が開始する。

終了は一括起動したターミナルで`Ctrl+C`です。

## クローラ・LiDARを別途起動済みの場合 ##

両方の一括起動コマンドで`start_crawler`・`start_lidar`を指定できます。
既定値はどちらも`true`です。別ターミナルで起動済みのものだけ`false`にして、
二重起動を避けてください。

```bash
ros2 launch my_nav_package mapping_all.launch.py start_crawler:=false start_lidar:=false
ros2 launch my_nav_package navigation_all.launch.py start_crawler:=false start_lidar:=false
```

上の2行はそれぞれの起動例です。SLAMとNavigationは同時に起動せず、
切り替え前にSLAMを終了してください。
`mapping_all.launch.py`で起動したクローラ・LiDARは、その一括Launchを終了すると
一緒に停止するため、通常の切り替えでは`false`指定は不要です。

SLAMには`odom → base_link`のTFも必要です。このTFはクローラの
`crawler_controller_serial`が配信するため、クローラを省略し、他にも配信元がない場合は、
点群・スキャンが届いていても地図は生成されません。

## クローラを起動せず、停止状態で地図生成だけ確認する場合 ##

ロボットを停止させたまま、次のコマンドでLiDAR・RViz・SLAMを起動します。

```bash
ros2 launch my_nav_package mapping_all.launch.py start_crawler:=false
```

別ターミナルで、検証中だけ停止位置を原点とする固定TFを配信します。
各ターミナルで事前に`source install/setup.bash`を実行してください。

```bash
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 --frame-id odom --child-frame-id base_link --ros-args -r __node:=mapping_stationary_test_odom
```

RVizで周囲の地図が生成されることを確認します。
保存も確認する場合は、さらに別ターミナルで実行します。
検証用の地図は`/tmp`に保存します。

```bash
ros2 run nav2_map_server map_saver_cli -f /tmp/stationary_map --ros-args -p save_map_timeout:=10.0
```

終了時は、一括Launchと固定TFの両方を`Ctrl+C`で停止してください。
この固定TFは停止状態の検証専用です。クローラを起動する前に必ず終了し、
走行を伴う地図作成やNavigationには使用しないでください。

2026-11-23に実機LiDARで上記の構成を確認しました。
15秒間に`/map`を14回受信し、111×125セル・解像度5cmの地図に
障害物と空き領域が含まれること、PGM/YAMLを保存できることを確認済みです。
クローラの起動および走行中の地図作成・Navigationの実機確認は行っていません。
固定TFを追加する前は`odom → base_link`がなく、地図は生成されませんでした。

## 今後のLaunch変更方法 ##

一括起動の構成は、以下の2ファイルに記述しています。

- [地図作成](src/my_nav_package/launch/mapping_all.launch.py)
- [自律移動](src/my_nav_package/launch/navigation_all.launch.py)

`IncludeLaunchDescription`で既存Launchをそのまま読み込んでいるため、
既存Launch内のノードや設定の変更を、一括起動側へコピーする必要はありません。
各パッケージで必要なビルド・環境読み込みを行うと、その変更が反映されます。
呼び出すLaunch自体を変更・追加する場合は、一括起動ファイルのpackage名・ファイル名や
`launch_arguments`を編集してください。`ros2 run`相当の追加は`Node`で記述します。

Navigationのパラメータファイルは、コマンドからも変更できます。

```bash
ros2 launch my_nav_package navigation_all.launch.py params_file:=/absolute/path/to/nav2_params.yaml
```

利用可能な引数の確認（機器は起動しません）：

```bash
ros2 launch my_nav_package mapping_all.launch.py --show-args
ros2 launch my_nav_package navigation_all.launch.py --show-args
```
