#include "nejiquad_hardware/nejiquad_system.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "nejiquad_hardware/ros2can_slots.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nejiquad_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
namespace s = slots;

namespace
{
std::string param_or(const hardware_interface::HardwareInfo & info, const std::string & key,
  const std::string & fallback)
{
  auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? fallback : it->second;
}

bool read_text(const std::string & path, std::string & out)
{
  std::ifstream f(path);
  if (!f) {
    return false;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  out = ss.str();
  return true;
}
}  // namespace

CallbackReturn NejiQuadSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  try {
    device_id_ = std::stoi(param_or(info_, "device_id", "50"));
    const double hz = std::stod(param_or(info_, "send_rate_hz", "50"));
    rx_timeout_s_ = std::stod(param_or(info_, "rx_timeout_sec", "0.5"));
    calibration_reload_period_s_ = std::stod(param_or(info_, "calibration_reload_period_sec", "1.0"));
    if (!std::isfinite(calibration_reload_period_s_) || calibration_reload_period_s_ < 0.0) {
      throw std::invalid_argument("calibration_reload_period_sec must be 0 (off) or positive");
    }
    if (hz <= 0.0) {
      throw std::invalid_argument("send_rate_hz must be positive");
    }
    send_period_s_ = 1.0 / hz;
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "invalid hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  calibration_file_ = param_or(info_, "calibration_file", "");
  if (calibration_file_.empty()) {
    RCLCPP_FATAL(logger_, "hardware parameter 'calibration_file' is required");
    return CallbackReturn::ERROR;
  }

  if (info_.joints.size() != s::kNumServos) {
    RCLCPP_FATAL(logger_, "expected %zu joints, got %zu", s::kNumServos, info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(logger_, "joint '%s' must have exactly one position command interface",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  if (info_.sensors.size() == 1) {
    imu_name_ = info_.sensors[0].name;
  }

  const double nan = std::numeric_limits<double>::quiet_NaN();
  hw_commands_.assign(info_.joints.size(), nan);
  hw_positions_.assign(info_.joints.size(), nan);
  imu_.fill(0.0);
  imu_[3] = 1.0;  // identity quaternion (w)
  return CallbackReturn::SUCCESS;
}

CallbackReturn NejiQuadSystem::on_configure(const rclcpp_lifecycle::State &)
{
  joint_cal_.clear();
  if (!read_text(calibration_file_, calibration_text_)) {
    RCLCPP_FATAL(logger_, "cannot read calibration file: %s", calibration_file_.c_str());
    return CallbackReturn::ERROR;
  }
  if (!apply_calibration_text(calibration_text_, true)) {
    return CallbackReturn::ERROR;
  }
  since_calibration_check_s_ = 0.0;

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__node:=nejiquad_hardware_" + std::to_string(device_id_)});
  options.use_global_arguments(false);
  node_ = rclcpp::Node::make_shared("nejiquad_hardware", options);
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  tx_pub_ = node_->create_publisher<std_msgs::msg::Int16MultiArray>(
    "serial_tx_" + std::to_string(device_id_), rclcpp::QoS(10));
  rx_sub_ = node_->create_subscription<std_msgs::msg::Int16MultiArray>(
    "serial_rx_" + std::to_string(device_id_), rclcpp::QoS(10),
    [this](const std_msgs::msg::Int16MultiArray::SharedPtr msg) {on_rx(msg);});
  (void)qos;

  RCLCPP_INFO(logger_, "using ros2can topics serial_tx_%d / serial_rx_%d", device_id_, device_id_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn NejiQuadSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  rx_sub_.reset();
  tx_pub_.reset();
  executor_.reset();
  node_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn NejiQuadSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // Do not enable PWM here: wait until a controller has written every joint.
  std::fill(hw_commands_.begin(), hw_commands_.end(), std::numeric_limits<double>::quiet_NaN());
  enabled_ = false;
  since_send_s_ = send_period_s_;
  since_rx_s_ = 0.0;
  rx_stale_reported_ = false;
  publish_command(s::kModeDisable);
  return CallbackReturn::SUCCESS;
}

CallbackReturn NejiQuadSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  enabled_ = false;
  publish_command(s::kModeDisable);
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> NejiQuadSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
  }
  if (!imu_name_.empty()) {
    static const char * names[10] = {
      "orientation.x", "orientation.y", "orientation.z", "orientation.w",
      "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
      "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};
    for (std::size_t i = 0; i < imu_.size(); ++i) {
      out.emplace_back(imu_name_, names[i], &imu_[i]);
    }
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> NejiQuadSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]);
  }
  return out;
}

bool NejiQuadSystem::apply_calibration_text(const std::string & text, bool quiet)
{
  std::vector<std::string> names;
  for (const auto & joint : info_.joints) {
    names.push_back(joint.name);
  }
  try {
    auto cal = resolve_calibration(parse_calibration(text, calibration_file_), names);
    if (!quiet) {
      for (std::size_t i = 0; i < cal.size() && i < joint_cal_.size(); ++i) {
        const auto & a = joint_cal_[i];
        const auto & b = cal[i];
        if (a.channel != b.channel || a.neutral_us != b.neutral_us || a.direction != b.direction ||
          a.us_per_rad != b.us_per_rad || a.min_us != b.min_us || a.max_us != b.max_us)
        {
          RCLCPP_INFO(logger_, "calibration %s: channel %d -> %d, neutral %.0f -> %.0f us%s",
            names[i].c_str(), a.channel, b.channel, a.neutral_us, b.neutral_us,
            a.direction != b.direction ? ", direction flipped" : "");
        }
      }
      RCLCPP_INFO(logger_, "reloaded calibration from %s", calibration_file_.c_str());
    }
    joint_cal_ = std::move(cal);
    return true;
  } catch (const std::exception & e) {
    if (quiet) {
      RCLCPP_FATAL(logger_, "failed to load calibration: %s", e.what());
    } else {
      // Also seen for a moment while the GUI is still writing; the finished file differs again.
      RCLCPP_WARN(logger_, "calibration file changed but was not applied (keeping the old values): %s",
        e.what());
    }
    return false;
  }
}

void NejiQuadSystem::maybe_reload_calibration(double dt)
{
  if (calibration_reload_period_s_ <= 0.0) {
    return;
  }
  since_calibration_check_s_ += dt;
  if (since_calibration_check_s_ < calibration_reload_period_s_) {
    return;
  }
  since_calibration_check_s_ = 0.0;
  std::string text;
  if (!read_text(calibration_file_, text) || text == calibration_text_) {
    return;  // missing for a moment, or unchanged
  }
  calibration_text_ = text;  // report each broken version once; the next save differs again
  apply_calibration_text(text, false);
}

void NejiQuadSystem::on_rx(const std_msgs::msg::Int16MultiArray::SharedPtr msg)
{
  if (msg->data.size() < s::kNumSlots) {
    return;
  }
  std::lock_guard<std::mutex> lock(rx_mutex_);
  rx_latest_.assign(msg->data.begin(), msg->data.end());
  rx_new_ = true;
}

return_type NejiQuadSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (executor_) {
    executor_->spin_some(std::chrono::nanoseconds(0));
  }

  std::vector<int16_t> rx;
  {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    if (rx_new_) {
      rx.swap(rx_latest_);
      rx_new_ = false;
    }
  }

  if (rx.empty()) {
    since_rx_s_ += period.seconds();
    if (since_rx_s_ > rx_timeout_s_ && !rx_stale_reported_) {
      RCLCPP_WARN(logger_, "no data on serial_rx_%d for %.1f s (is ros2can running?)",
        device_id_, since_rx_s_);
      rx_stale_reported_ = true;
    }
  } else {
    since_rx_s_ = 0.0;
    rx_stale_reported_ = false;
    imu_[3] = rx[s::kRxQuatW] * s::kQuatScale;      // w
    imu_[0] = rx[s::kRxQuatW + 1] * s::kQuatScale;  // x
    imu_[1] = rx[s::kRxQuatW + 2] * s::kQuatScale;  // y
    imu_[2] = rx[s::kRxQuatW + 3] * s::kQuatScale;  // z
    for (std::size_t i = 0; i < 3; ++i) {
      imu_[4 + i] = rx[s::kRxGyroX + i] * s::kGyroScale;
      imu_[7 + i] = rx[s::kRxAccelX + i] * s::kAccelScale;
    }
    const unsigned flags = static_cast<uint16_t>(rx[s::kRxFlags]);
    if ((flags & s::kFlagUndervoltage) && !(mcu_flags_ & s::kFlagUndervoltage)) {
      RCLCPP_WARN(logger_, "servo supply undervoltage: %d mV", rx[s::kRxServoMv]);
    }
    if ((flags & s::kFlagTimeout) && !(mcu_flags_ & s::kFlagTimeout)) {
      RCLCPP_WARN(logger_, "MCU PWM is latched off (MCU boot or command loss); it re-enables only after mode 0 is sent, e.g. deactivate/activate the hardware");
    }
    mcu_flags_ = flags;
  }

  maybe_reload_calibration(period.seconds());

  // Open loop: report the last command as the joint position.
  for (std::size_t i = 0; i < hw_positions_.size(); ++i) {
    if (std::isfinite(hw_commands_[i])) {
      hw_positions_[i] = hw_commands_[i];
    }
  }
  return return_type::OK;
}

return_type NejiQuadSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  since_send_s_ += period.seconds();
  if (since_send_s_ < send_period_s_) {
    return return_type::OK;
  }
  since_send_s_ = 0.0;

  if (!enabled_) {
    bool all_set = true;
    for (double c : hw_commands_) {
      all_set = all_set && std::isfinite(c);
    }
    if (all_set) {
      enabled_ = true;
      RCLCPP_INFO(logger_, "all joints commanded: enabling servo PWM");
    }
  }
  publish_command(enabled_ ? s::kModeEnable : s::kModeDisable);
  return return_type::OK;
}

void NejiQuadSystem::publish_command(short mode)
{
  if (!tx_pub_) {
    return;
  }
  std_msgs::msg::Int16MultiArray msg;
  msg.data.assign(s::kNumSlots, 0);
  if (mode == s::kModeEnable) {
    for (std::size_t i = 0; i < joint_cal_.size(); ++i) {
      const auto & c = joint_cal_[i];
      msg.data[s::kTxServoBegin + c.channel] =
        static_cast<int16_t>(std::lround(c.to_pulse(hw_commands_[i])));
    }
  }
  msg.data[s::kTxMode] = mode;
  tx_pub_->publish(msg);
}

}  // namespace nejiquad_hardware

PLUGINLIB_EXPORT_CLASS(nejiquad_hardware::NejiQuadSystem, hardware_interface::SystemInterface)
