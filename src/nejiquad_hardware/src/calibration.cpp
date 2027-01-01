#include "nejiquad_hardware/calibration.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <fstream>
#include <sstream>
#include <cmath>
#include <set>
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
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("cannot open calibration file: " + path);
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_calibration(ss.str(), path);
}

std::unordered_map<std::string, JointCalibration> parse_calibration(
  const std::string & yaml_text, const std::string & source)
{
  const YAML::Node root = YAML::Load(yaml_text);
  const YAML::Node joints = root["joints"];
  if (!joints || !joints.IsMap()) {
    throw std::runtime_error("calibration file has no 'joints' map: " + source);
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

std::vector<JointCalibration> resolve_calibration(
  const std::unordered_map<std::string, JointCalibration> & cal,
  const std::vector<std::string> & joint_names)
{
  std::vector<JointCalibration> out;
  std::set<int> channels;
  for (const auto & name : joint_names) {
    auto it = cal.find(name);
    if (it == cal.end()) {
      throw std::runtime_error("no calibration for joint '" + name + "'");
    }
    const JointCalibration & c = it->second;
    if (c.channel < 0 || c.channel > 11 || !channels.insert(c.channel).second) {
      throw std::runtime_error("channel of '" + name + "' is out of range or used twice");
    }
    const bool finite = std::isfinite(c.neutral_us) && std::isfinite(c.us_per_rad) &&
      std::isfinite(c.min_us) && std::isfinite(c.max_us);
    if (!finite || c.us_per_rad <= 0.0 || c.min_us >= c.max_us ||
      c.neutral_us < c.min_us || c.neutral_us > c.max_us)
    {
      throw std::runtime_error("invalid pulse settings for '" + name + "'");
    }
    out.push_back(c);
  }
  return out;
}

}  // namespace nejiquad_hardware
