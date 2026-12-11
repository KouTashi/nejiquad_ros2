#include "nejiquad_hardware/calibration.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <stdexcept>

namespace nejiquad_hardware
{

double JointCalibration::to_pulse(double angle_rad) const
{
  const double pulse = neutral_us + direction * us_per_rad * angle_rad;
  return std::clamp(pulse, min_us, max_us);
}

std::unordered_map<std::string, JointCalibration> load_calibration(const std::string & path)
{
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node joints = root["joints"];
  if (!joints || !joints.IsMap()) {
    throw std::runtime_error("calibration file has no 'joints' map: " + path);
  }
  std::unordered_map<std::string, JointCalibration> out;
  for (const auto & kv : joints) {
    JointCalibration c;
    const YAML::Node & n = kv.second;
    c.channel = n["channel"].as<int>();
    if (n["neutral_us"]) {c.neutral_us = n["neutral_us"].as<double>();}
    if (n["us_per_rad"]) {c.us_per_rad = n["us_per_rad"].as<double>();}
    if (n["direction"]) {c.direction = n["direction"].as<int>() >= 0 ? 1 : -1;}
    if (n["min_us"]) {c.min_us = n["min_us"].as<double>();}
    if (n["max_us"]) {c.max_us = n["max_us"].as<double>();}
    if (c.channel < 0 || c.channel > 11) {
      throw std::runtime_error("channel out of range for " + kv.first.as<std::string>());
    }
    out.emplace(kv.first.as<std::string>(), c);
  }
  return out;
}

}  // namespace nejiquad_hardware
