# NejiQuad ROS 2

NejiQuad は 3D プリンター部品で作る 12 自由度の 4 足歩行ロボットです。

- **M3 のボルトとナットだけで組めます。** インサートナットや圧入は使いません。
- **安価な RC サーボ DS3218 で組めます。** 1 脚 3 個 × 4 脚の 12 個です。

![NejiQuad 全体(Fusion 360)](docs/images/oblique.png)

<p>
  <img src="docs/images/front.png" alt="NejiQuad を前方から見た図(LD19 側)" width="49%">
  <img src="docs/images/side.png" alt="NejiQuad を真横から見た図" width="49%">
</p>

Fusion 360 の設計画面です(開発中、サーボは非表示)。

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

# 歩行を RViz で確認(物理なし、ros2_control なし)
ros2 launch nejiquad_gait preview.launch.py

# シミュレーション(gui:=false でサーバーだけ)
ros2 launch nejiquad_gazebo sim.launch.py

# キーボードで歩かせる(上の preview / sim / 実機のどれでも)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 実機(ros2can を --nogui で起動。GUI で見たいときは ros2can_gui:=true)
ros2 launch nejiquad_bringup robot.launch.py

# 実機 + GUI + ジョイスティック
ros2 launch nejiquad_bringup robot.launch.py ros2can_gui:=true joy:=true
```

ros2can の GUI(NejiQuad 専用)では、関節ごとの角度操作とキャリブレーションができ、
保存すると `nejiquad_bringup/config/calibration.yaml` が書き換わります(`colcon build --symlink-install`
でビルドしておくと src 側のファイルに保存されます。反映は ros2_control の再起動後)。
ジョイスティックは LB+スティックで `cmd_vel`、RB+スティックで `body_pose`(胴体の傾き・高さ)、B で E-STOP です。
詳しくは [ros2can-nejiquad のマニュアル](https://github.com/KouTashi/ros2can-nejiquad/blob/main/docs/index.md)。

## 歩行

`nejiquad_gait` の `gait_node` が `cmd_vel` と `body_pose` を受け、トロット(対角の脚を交互に振る)で
歩かせます。脚の逆運動学から 12 関節の角度を出し、`leg_controller/commands` へ送ります。

| トピック | 型 | 内容 |
|:---|:---|:---|
| `cmd_vel` | `geometry_msgs/Twist` | `linear.x` 前後・`linear.y` 左右 [m/s]、`angular.z` 旋回 [rad/s]。0.5 秒届かないと 0 |
| `body_pose` | `geometry_msgs/Pose` | 立ち姿勢からの胴体のずれ。`position.z` が高さ(+で上)[m]、`orientation` がロール・ピッチ・ヨー。次の指令まで保持 |
| `gait/state` | `std_msgs/String` | `stand_up` / `stand` / `walk` |

起動すると座り姿勢から 3 秒で立ち上がり、全関節が中立(1500 µs)の姿勢で止まります。
速度・胴体姿勢・関節の可動域・サーボの速さの上限は `gait_node` の中でかけるので、ジョイスティック以外の
送り元(キーボード、将来の Nav2)でも同じ制限がかかります。前脚はロールを外へ開くほど後ろへ振れる角度を
狭めます(Fusion で見つかった大腿とロールホルダーの干渉対策)。設定は `nejiquad_gait/config/gait.yaml`。

![Gazebo で前進・旋回・横歩き・胴体の姿勢を試したところ](docs/images/gazebo_walk.gif)

Gazebo での確認結果(2026-12-11、平地、摩擦係数 1)です。前進と旋回は指令の 6 割ほどの速さで進み、
横歩きはほとんど進みません。足の滑りと開ループ(接地検出・IMU なし)のためで、調整はこれからです。

`/dev/ttyACM*` を使うには `sudo usermod -aG dialout $USER` が必要です(初回のみ、再ログイン後に有効)。

## 状態

開発中です。URDF の寸法(`properties.xacro` の TODO)は仮の値で、Fusion 360 のモデルから取り直す予定です。
歩行は Gazebo で前進・旋回できるところまでで、実機では未確認です。関節 0 の姿勢(中立、全サーボ 1500 µs)と
脚の長さは Fusion のアセンブリ(horn1.2)と照合済みです。

## ライセンス

MIT
