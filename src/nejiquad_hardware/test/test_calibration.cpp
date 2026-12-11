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
