# NejiQuad ROS 2

NejiQuad は 3D プリンター部品で作る 12 自由度の 4 足歩行ロボットです。

- **M3 のボルトとナットだけで組めます。** インサートナットや圧入は使いません。
- **安価な RC サーボ DS3218 で組めます。** 1 脚 3 個 × 4 脚の 12 個です。

<p>
  <img src="docs/images/legs_closeup.png" alt="NejiQuad の脚まわり(Fusion 360)" width="49%">
  <img src="docs/images/neutral_pose_side.png" alt="全サーボ 1500µs の中立姿勢を左から見た図" width="49%">
</p>

左: 脚まわり。右: 全サーボ 1500µs(中立)で組んだときの立ち姿勢(左から見た図、単位 mm)。どちらも Fusion 360 の設計画面で、開発中のものです。

このリポジトリは NejiQuad の ROS 2 ソフトウェアです(ROS 2 Jazzy / Ubuntu 24.04)。

## 構成

```
Raspberry Pi 5 ── ros2can(USB) ── XIAO STM32C5 ── I2C ── PCA9685 ── DS3218 × 12
                                     └ IMU (LSM6DS3TR-C)
LD19 LiDAR ── USB-UART ── Raspberry Pi 5
```

| パッケージ | 内容 |
|:---|:---|
| `nejiquad_description` | URDF/xacro、RViz 設定 |
| `nejiquad_hardware` | ros2_control の実機プラグイン(ros2can のトピックでサーボと IMU をやり取り) |
| `nejiquad_gait` | 脚の逆運動学と歩行生成(Python) |
| `nejiquad_bringup` | 実機の起動ファイル、コントローラ・キャリブレーション・ros2can の設定 |
| `nejiquad_gazebo` | Gazebo Harmonic でのシミュレーション |

STM32 との通信は RRST の [ros2can](https://github.com/RRST-NHK-Project/ros2can) を NejiQuad 用に
フォークした [ros2can-nejiquad](https://github.com/KouTashi/ros2can-nejiquad) を使います。
STM32C5 のファームウェアもそちらにあります。スロット割り当ては [docs/ros2can_slots.md](docs/ros2can_slots.md) を参照してください。

## ビルド

```bash
mkdir -p ~/nejiquad_ws/src && cd ~/nejiquad_ws/src
git clone https://github.com/KouTashi/nejiquad_ros2.git
vcs import < nejiquad_ros2/nejiquad.repos
cd ~/nejiquad_ws
rosdep install --from-paths src --ignore-src -y --skip-keys ament_python
colcon build --symlink-install
source install/setup.bash
```

## 使い方

```bash
# モデルを RViz で確認(関節スライダー付き)
ros2 launch nejiquad_description display.launch.py

# シミュレーション
ros2 launch nejiquad_gazebo sim.launch.py

# 実機(ros2can を --nogui で起動。GUI で見たいときは ros2can_gui:=true)
ros2 launch nejiquad_bringup robot.launch.py
```

`/dev/ttyACM*` を使うには `sudo usermod -aG dialout $USER` が必要です(初回のみ、再ログイン後に有効)。

## 状態

開発中です。URDF の寸法(`properties.xacro` の TODO)は仮の値で、Fusion 360 のモデルから取り直す予定です。
歩行は今のところ座り姿勢から立ち上がるだけです。

## ライセンス

MIT
