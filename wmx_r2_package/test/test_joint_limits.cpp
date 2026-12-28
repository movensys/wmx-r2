// Copyright 2026 Movensys Corporation.
// Licensed under the MIT License. See LICENSE.txt for details.

#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "joint_position_controller.hpp"

namespace
{
bool expand(std::vector<double> & limits)
{
  std::string message;
  const bool ok = expandLimits("max_velocity", 6, limits, message);
  EXPECT_EQ(ok, message.empty());
  return ok;
}
}  // namespace

TEST(JointLimits, OneValueAppliesToEveryAxis)
{
  std::vector<double> limits{0.5};
  EXPECT_TRUE(expand(limits));
  EXPECT_EQ(limits, std::vector<double>(6, 0.5));
}

TEST(JointLimits, KeepsOneValuePerAxisAndZero)
{
  const std::vector<double> given{1.0, 2.0, 0.0, 4.0, 5.0, 6.0};
  std::vector<double> limits = given;
  EXPECT_TRUE(expand(limits));
  EXPECT_EQ(limits, given);
}

TEST(JointLimits, RejectsInvalidLists)
{
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<std::vector<double>> invalid{
    {},
    {1.0, 1.0, 1.0, 1.0, 1.0},
    {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0},
    {-1.0},
    {1.0, 1.0, -1.0, 1.0, 1.0, 1.0},
    {1.0, 1.0, inf, 1.0, 1.0, 1.0},
    {1.0, 1.0, nan, 1.0, 1.0, 1.0}};
  for (size_t i = 0; i < invalid.size(); ++i) {
    std::vector<double> limits = invalid[i];
    EXPECT_FALSE(expand(limits)) << "case " << i;
  }
}
