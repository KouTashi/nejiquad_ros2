#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"

#include "nejiquad_hardware/calibration.hpp"

namespace nejiquad_hardware
{

/// ros2_control system for NejiQuad that talks to the STM32C5 through ros2can.
///
/// ros2can owns the USB serial port and bridges it to
///   serial_tx_<device_id>  (std_msgs/Int16MultiArray, 24 slots, Pi -> MCU)
///   serial_rx_<device_id>  (std_msgs/Int16MultiArray, 24 slots, MCU -> Pi)
/// Slot layout: nejiquad_hardware/ros2can_slots.hpp.
///
/// * Servos are open loop: the position state interface echoes the last command.
/// * PWM stays disabled until every joint has received a finite command, so the
///   robot never jumps to an arbitrary default pose on activation.
class NejiQuadSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(NejiQuadSystem)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void publish_command(short mode);
  void on_rx(const std_msgs::msg::Int16MultiArray::SharedPtr msg);
  /// Check and apply calibration text. Returns false (and keeps the old values) on error.
  bool apply_calibration_text(const std::string & text, bool quiet);
  void maybe_reload_calibration(double dt);

  rclcpp::Logger logger_{rclcpp::get_logger("NejiQuadSystem")};

  int device_id_{50};
  std::string calibration_file_;
  // Calibration saved by the ros2can GUI is applied without restarting ros2_control:
  // the file is read every calibration_reload_period_s_ (0 = off) and applied when its text
  // differs from the last text seen. The text, not the modification time, is compared: the GUI
  // truncates the file and then writes it, and both can get the same (coarse) mtime, so a
  // half-written read would have hidden the final save and left the old values in use.
  double calibration_reload_period_s_{1.0};
  double since_calibration_check_s_{0.0};
  std::string calibration_text_;
  double send_period_s_{0.02};
  double rx_timeout_s_{0.5};

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr tx_pub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr rx_sub_;

  std::mutex rx_mutex_;
  std::vector<int16_t> rx_latest_;
  bool rx_new_{false};
  double since_rx_s_{0.0};
  bool rx_stale_reported_{false};

  double since_send_s_{0.0};
  bool enabled_{false};

  std::vector<JointCalibration> joint_cal_;
  std::vector<double> hw_commands_;
  std::vector<double> hw_positions_;

  // IMU: orientation xyzw, angular velocity xyz, linear acceleration xyz
  std::array<double, 10> imu_{};
  std::string imu_name_;
  unsigned mcu_flags_{0};
};

}  // namespace nejiquad_hardware
