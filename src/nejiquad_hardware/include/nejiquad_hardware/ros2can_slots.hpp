#pragma once
// Slot layout of the 24 x int16 ros2can frame used by NejiQuad.
// Keep in sync with docs/ros2can_slots.md and the STM32C5 firmware in the ros2can fork.

#include <cstddef>

namespace nejiquad_hardware::slots
{

constexpr std::size_t kNumSlots = 24;
constexpr std::size_t kNumServos = 12;

// serial_tx_[ID]  (Pi -> STM32)
constexpr std::size_t kTxServoBegin = 0;   // 0..11: servo pulse width [us], 0 = PWM off
constexpr std::size_t kTxMode = 12;        // 0 = disable (all PWM off), 1 = enable
constexpr short kModeDisable = 0;
constexpr short kModeEnable = 1;

// serial_rx_[ID]  (STM32 -> Pi)
constexpr std::size_t kRxQuatW = 0;        // 0..3: orientation w,x,y,z x 10000
constexpr std::size_t kRxGyroX = 4;        // 4..6: angular velocity [mrad/s]
constexpr std::size_t kRxAccelX = 7;       // 7..9: linear acceleration [cm/s^2]
constexpr std::size_t kRxServoMv = 10;     // servo supply voltage [mV]
constexpr std::size_t kRxFlags = 11;       // status flags (below)

constexpr double kQuatScale = 1.0 / 10000.0;
constexpr double kGyroScale = 1.0e-3;
constexpr double kAccelScale = 1.0e-2;

// Status flags (kRxFlags)
constexpr unsigned kFlagEnabled = 1u << 0;
constexpr unsigned kFlagTimeout = 1u << 1;      // MCU stopped PWM on command loss; latched until mode 0
constexpr unsigned kFlagUndervoltage = 1u << 2;
constexpr unsigned kFlagImuError = 1u << 3;
constexpr unsigned kFlagPca9685Error = 1u << 4;

}  // namespace nejiquad_hardware::slots
