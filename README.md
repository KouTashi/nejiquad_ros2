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
| `nejiquad_description` | URDF/xacro、メッシュ(Fusion 360 のアセンブリから生成)、RViz 設定 |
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

起動すると座り姿勢から 3 秒で立ち上がり、胴体を足より 1.5 cm 前へ寄せた姿勢
(`body_x_offset`)で止まります。0 にすると全関節が中立(1500 µs)の姿勢になります。
速度・胴体姿勢・関節の可動域・サーボの速さの上限は `gait_node` の中でかけるので、ジョイスティック以外の
送り元(キーボード、将来の Nav2)でも同じ制限がかかります。ロールは ±60° まで使えます。前脚はロールを外へ
20° より開くと後ろへ振れる角度を狭め、30° 以上では 30° までにします(Fusion で見つかった、前脚と胴体中央の
前側との干渉対策)。設定は `nejiquad_gait/config/gait.yaml`。

![Gazebo で前進と旋回を試したところ](docs/images/gazebo_walk.gif)

Gazebo で前進(0.12 m/s)と旋回(0.6 rad/s)を指令したところです(2026-12-17、実機寸法のモデル、
足の摩擦係数 0.4、当時の歩行設定 = 周期 1.0 秒・足上げ 30 mm)。Gazebo が計算したリンクの位置を、同じメッシュで描き直した動画です。

| 指令(10 秒) | 進んだ量(指令比) |
|:---|:---|
| 前進 0.1 m/s | 46 %(摩擦係数 1.0 では 60 %) |
| 後退 0.1 m/s | 57 % |
| 横 0.06 m/s | 約 50 % |
| 旋回 0.5 rad/s | 54 % |

足の滑りと開ループ(接地検出・IMU なし)のためで、調整はこれからです。足の摩擦係数は
`ros2 launch nejiquad_gazebo sim.launch.py foot_mu:=0.6` のように変えられます(PLA の足とフローリングを
0.4 と見積もっていますが、実測ではありません)。

`/dev/ttyACM*` を使うには `sudo usermod -aG dialout $USER` が必要です(初回のみ、再ログイン後に有効)。

## 状態

開発中です。実機はフローリングで前進できています(2026-12-17)。

URDF は Fusion 360 のアセンブリ `Quadruped_v1_assembly_C2`(現行の実機)から取りました(2026-12-17)。
関節の位置・可動域、印刷部品の形状(見た目のメッシュ)、質量・重心・慣性が CAD どおりです。サーボと
ホーンは自作の簡易モデルで、CAD と同じ位置に置いています(ホーンの 1.2 mm の浮きも同じ)。質量のうち
印刷部品の密度(インフィル)・ボルト・電装は推定で、合計は約 2.45 kg です。実機を量ったら
`nejiquad_description/tools/build_description.py` の値を直して作り直してください(手順は同じフォルダの README)。
IMU の位置はまだ仮の値です。

## ライセンス

MIT
