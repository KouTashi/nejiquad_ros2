#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>

#include "nejiquad_hardware/calibration.hpp"

using nejiquad_hardware::JointCalibration;

TEST(Calibration, NeutralAndDirection) {
  JointCalibration c;
  c.us_per_rad = 400.0;
  EXPECT_DOUBLE_EQ(c.to_pulse(0.0), 1500.0);
  EXPECT_DOUBLE_EQ(c.to_pulse(0.5), 1700.0);
  c.direction = -1;
  EXPECT_DOUBLE_EQ(c.to_pulse(0.5), 1300.0);
}

TEST(Calibration, Clamped) {
  JointCalibration c;
  c.min_us = 1000.0;
  c.max_us = 2000.0;
  EXPECT_DOUBLE_EQ(c.to_pulse(10.0), 2000.0);
  EXPECT_DOUBLE_EQ(c.to_pulse(-10.0), 1000.0);
}

TEST(Calibration, LoadYaml) {
  const char * path = "test_calibration_tmp.yaml";
  {
    std::ofstream f(path);
    f << "joints:\n  fr_knee_joint: {channel: 5, neutral_us: 1480, direction: -1}\n";
  }
  auto cal = nejiquad_hardware::load_calibration(path);
  ASSERT_EQ(cal.count("fr_knee_joint"), 1u);
  EXPECT_EQ(cal.at("fr_knee_joint").channel, 5);
  EXPECT_DOUBLE_EQ(cal.at("fr_knee_joint").neutral_us, 1480.0);
  EXPECT_EQ(cal.at("fr_knee_joint").direction, -1);
  std::remove(path);
}

namespace
{
std::unordered_map<std::string, JointCalibration> two_joints()
{
  JointCalibration a;
  a.channel = 0;
  JointCalibration b;
  b.channel = 1;
  return {{"a", a}, {"b", b}};
}
}  // namespace

TEST(Calibration, ResolveInJointOrder) {
  auto cal = two_joints();
  auto v = nejiquad_hardware::resolve_calibration(cal, {"b", "a"});
  ASSERT_EQ(v.size(), 2u);
  EXPECT_EQ(v[0].channel, 1);
  EXPECT_EQ(v[1].channel, 0);
}

TEST(Calibration, ResolveRejectsUnusableFiles) {
  using nejiquad_hardware::resolve_calibration;
  auto cal = two_joints();
  EXPECT_THROW(resolve_calibration(cal, {"a", "missing"}), std::runtime_error);

  cal.at("b").channel = 0;  // duplicate channel
  EXPECT_THROW(resolve_calibration(cal, {"a", "b"}), std::runtime_error);

  cal = two_joints();
  cal.at("b").neutral_us = 2600.0;  // outside [min_us, max_us]
  EXPECT_THROW(resolve_calibration(cal, {"a", "b"}), std::runtime_error);

  cal = two_joints();
  cal.at("b").min_us = 2000.0;
  cal.at("b").max_us = 1000.0;
  EXPECT_THROW(resolve_calibration(cal, {"a", "b"}), std::runtime_error);

  cal = two_joints();
  cal.at("b").us_per_rad = std::nan("");
  EXPECT_THROW(resolve_calibration(cal, {"a", "b"}), std::runtime_error);
}
