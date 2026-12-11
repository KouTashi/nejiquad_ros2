# ros2can スロット割り当て (NejiQuad)

Pi 5 と XIAO STM32C5 は [ros2can](https://github.com/KouTashi/ros2can-nejiquad) の
24 スロット(int16)フレームでやり取りします。ros2can がシリアルを持ち、ROS 側には
`serial_tx_<ID>` / `serial_rx_<ID>`(`std_msgs/Int16MultiArray`)として見えます。
既定のデバイス ID は **50** です。

この表と `src/nejiquad_hardware/include/nejiquad_hardware/ros2can_slots.hpp`、
ファームウェアの定数は必ずそろえてください。

## serial_tx_50(Pi → STM32)

| スロット | 内容 | 単位 |
|---:|:---|:---|
| 0–11 | サーボのパルス幅(PCA9685 の ch0–11) | µs。0 = その ch の PWM 停止 |
| 12 | モード | 0 = 全サーボ脱力、1 = 有効 |
| 13–23 | 予約(0) | |

関節とチャンネルの対応、回転方向、中立値は `nejiquad_bringup/config/calibration.yaml` にあります。
ros2can の途絶監視(tx_watchdog)や E-STOP は全スロット 0 を送るので、サーボは脱力します。
STM32 は指令が 500ms 途絶えると自分でも脱力し、その後は一度モード 0 を受けるまでモード 1 を無視します
(通信が戻っただけで勝手に動き出さないため。ros2can の MODE_DAMIAO / MODE_ROBSTRIDE と同じ決まり)。
STM32 の起動直後も同じ状態から始まるので、最初にモード 0 を送る必要があります
(`nejiquad_hardware` は関節指令がそろうまでモード 0 を送るので、そのまま動きます)。
ファームウェアは ros2can-nejiquad の `firmware/xiao-stm32c5_nejiquad/` にあります。
ros2can 側のデバイスプロファイルは `nejiquad_stm32c5` です。

## serial_rx_50(STM32 → Pi)

| スロット | 内容 | 単位 |
|---:|:---|:---|
| 0–3 | 姿勢クォータニオン w, x, y, z(IMU チップの座標系。ヨーはドリフトする) | ×10000 |
| 4–6 | 角速度 x, y, z | mrad/s |
| 7–9 | 加速度 x, y, z | cm/s² |
| 10 | サーボ電源電圧 | mV(基板の分圧回路が決まるまでは 0) |
| 11 | 状態フラグ | 下表 |
| 12–23 | 予約(0) | |

| ビット | 意味 |
|---:|:---|
| 0 | PWM 有効 |
| 1 | 起動直後か指令途絶で PWM を止めている(一度モード 0 を受けるまで再開しない) |
| 2 | サーボ電源の低電圧 |
| 3 | IMU エラー |
| 4 | PCA9685 エラー |
