# 2本指EEの把持力調整

`ee_grab_tune` は、ID3/ID4の指をキーボードで少しずつ開閉し、両指のDynamixel電流上限を調整する実機用ツールです。ID2ロールやアーム関節は動かしません。

## 起動

収穫Launch、アーム制御ノード、EEノードを停止してから起動します。U2D2を開くプロセスは同時に1つだけです。

```bash
cd ~/hibikino_toms_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run arm_controller_pkg ee_grab_tune --ros-args \
  -p config_file:=$HOME/hibikino_toms_ws/src/vision_pkg/config/vision_grab_harvest.yaml
```

`config_file` を省略した場合も、統合設定 `vision_grab_harvest.yaml` を読みます。Dynamixelの接続情報・指の角度制限・電流上限・指の寸法はこのYAMLから読み取ります。分割設定を明示して使う構成も互換のため残しています。

## キー

| キー | 動作 |
|---|---|
| `o` | 指を2°開く（ID3は角度減、ID4は角度増） |
| `c` | 指を2°閉じる（ID3は角度増、ID4は角度減） |
| `-` | 両指の電流上限を10mA下げる |
| `=` | 両指の電流上限を10mA上げる |
| `i` | 角度・実測電流・上限を表示 |
| `Space` / `q` | 現在角度を保持して終了 |

初期電流上限は100mAです。調整幅は既定で30mAからEE設定の `maximum_current_ma` までです。キー操作は1回ごとの指令です。端末のキーリピートでも連続指令できます。

ログにはサーボの実測角度と指令角度から推定した指先の内幅を `tip opening measured/goal` にmmで表示します。統合YAMLでは直線時の内幅45 mm、ホーン中心から指先中心まで70 mm、片側の横オフセット9.5 mmを使います。

`current cap` は指令した電流上限、`current` はサーボが報告した実測電流です。電流上限を変更しても把持力そのものを直接測定するわけではありません。

## 終了

終了時は実測角度を目標位置として保持します。トルクはOFFにしません。アームや収穫用の制御を再開する前に、このプロセスが終了してU2D2の所有が解放されたことを確認してください。
