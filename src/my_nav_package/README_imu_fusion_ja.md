# Nav2 のLivox IMU融合

Nav2のオドメトリ方式は起動引数で選べます。

- 車輪オドメトリ: クローラのエンコーダから `/odom` と `odom -> base_link` TFを配信
- IMU融合: `/wheel/odom` の並進・旋回速度とLivoxのZ軸角速度をEKFで融合し、融合後の `/odom` と `odom -> base_link` TFをNav2へ渡す

IMU融合では、起動時にクローラが停止している間、LivoxジャイロのZ軸バイアスを1秒間計測します。補正後のIMUをEKFに渡します。初回起動時は、RVizで初期位置を設定して走行指令を出すまで静止させてください。

## `record_grab_harvest.sh`

```bash
scripts/record_grab_harvest.sh --nav2       # 車輪オドメトリ
scripts/record_grab_harvest.sh --nav2-imu   # Livox IMU融合
```

## Launchから起動

クローラ、MID360、Nav2、RVizをまとめて起動する場合:

```bash
ros2 launch my_nav_package navigation_with_crawler.launch.py use_imu_fusion:=true
```

Nav2単体の `navigation.launch.py` にも同じ引数があります。

```bash
ros2 launch my_nav_package navigation.launch.py use_imu_fusion:=true
```

このLaunchはNav2側だけを起動します。外部のクローラノードもIMU融合用に設定し、`/wheel/odom` を発行して `odom -> base_link` TFを出すのを止めてください。クローラも含む一括起動には `navigation_with_crawler.launch.py` を使います。

統合パトロールと既存の全体Launchでも同じ `use_imu_fusion:=true|false` 引数を使えます。デフォルトは `false` です。

## 依存パッケージ

Ubuntu 22.04 / ROS 2 Humbleでは、初回にEKFパッケージを導入してからワークスペースを再ビルドします。

```bash
sudo apt install ros-humble-robot-localization
cd ~/hibikino_toms_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select crawler_robot_pkg my_nav_package
source install/setup.bash
```

EKFはエンコーダ速度も融合し、IMUが途切れた場合もクローラの旋回オドメトリを利用します。

## EMCL2による地図上の自己位置推定

地図と `/scan` の照合には既定でEMCL2を使います。AMCLに切り替える場合は `localization:=amcl` を指定します。オドメトリ側の `use_imu_fusion` も独立して指定できます。

```bash
ros2 launch my_nav_package navigation_patrol.launch.py
ros2 launch my_nav_package waypoint_survey.launch.py use_imu_fusion:=true
scripts/record_grab_harvest.sh --nav2-imu
scripts/record_grab_harvest.sh --nav2-imu localization:=amcl
```

RVizの **2D Pose Estimate** で実際の位置と向きを指定すると自己位置を出し始めます。既存RVizの表示に合わせて推定位置は `/amcl_pose`、EMCL2の粒子は PoseArray の `/particlecloud`、スキャンと地図の一致度は `/alpha` に出ます。調整項目は `config/nav2_params.yaml` の `emcl2.ros__parameters` にあります。照合に渡すスキャンの距離と高さは、同ファイルの `pointcloud_to_laserscan` で設定します。

### 別の端末・機体に初めて導入するとき

ワークスペースのルートで実行します。パッチはLivox由来のBest Effortのスキャンを購読できるようにし、初期姿勢を受け取るまで地図上の位置を発行しないようにします。

```bash
source /opt/ros/humble/setup.bash
vcs import src < emcl2.repos
git -C src/emcl2_ros2 apply ../my_nav_package/patches/emcl2-humble.patch
colcon build --packages-select emcl2 my_nav_package vision_pkg --symlink-install
source install/setup.bash
```
