#pragma once

#include <string>
#include <unordered_map>
#include <vector>

namespace nejiquad_hardware
{

/// Per-joint mapping from joint angle [rad] to servo pulse width [us].
/// pulse = neutral_us + direction * us_per_rad * angle, clamped to [min_us, max_us].
struct JointCalibration
{
  int channel{0};          ///< servo channel on the MCU (0..11)
  double neutral_us{1500.0};
  double us_per_rad{424.4};  ///< 270 deg over 2000 us -> 2000 / (1.5 pi)
  int direction{1};        ///< +1 or -1 (right legs are mirrored)
  double min_us{500.0};
  double max_us{2500.0};

  double to_pulse(double angle_rad) const;
};

/// Load calibration from YAML:
///   joints:
///     fl_hip_roll_joint: {channel: 0, neutral_us: 1500, direction: 1, ...}
std::unordered_map<std::string, JointCalibration> load_calibration(const std::string & path);

/// Same as load_calibration, from the YAML text itself. source is only used in error messages.
std::unordered_map<std::string, JointCalibration> parse_calibration(
  const std::string & yaml_text, const std::string & source);

/// Pick the calibration of each joint in joint_names order and check it can be used as a whole:
/// every joint present, channels unique and 0..11, us_per_rad > 0, min_us < max_us,
/// neutral_us inside [min_us, max_us], all values finite. Throws std::runtime_error otherwise.
std::vector<JointCalibration> resolve_calibration(
  const std::unordered_map<std::string, JointCalibration> & cal,
  const std::vector<std::string> & joint_names);

}  // namespace nejiquad_hardware
