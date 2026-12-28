// Copyright 2026 Movensys Corporation.
// Licensed under the MIT License. See LICENSE.txt for details.

#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include "joint_position_controller.hpp"

namespace
{
const std::map<std::string, size_t> kIndexByName{
  {"joint1", 0}, {"joint2", 1}, {"joint3", 2}, {"joint4", 3}, {"joint5", 4}, {"joint6", 5}};
}  // namespace

TEST(JointNames, MapsAnyOrder)
{
  std::vector<size_t> indices;
  std::string message;
  EXPECT_TRUE(
    mapJointNames(
      {"joint6", "joint1", "joint3", "joint2", "joint5", "joint4"}, kIndexByName, indices,
      message));
  EXPECT_EQ(indices, (std::vector<size_t>{5, 0, 2, 1, 4, 3}));
}

TEST(JointNames, RejectsRepeatedName)
{
  std::vector<size_t> indices;
  std::string message;
  EXPECT_FALSE(
    mapJointNames(
      {"joint1", "joint2", "joint3", "joint4", "joint5", "joint5"}, kIndexByName, indices,
      message));
  EXPECT_EQ(message, "joint 'joint5' is named more than once");
}

TEST(JointNames, RejectsUnknownName)
{
  std::vector<size_t> indices;
  std::string message;
  EXPECT_FALSE(
    mapJointNames(
      {"joint1", "joint2", "joint3", "joint4", "joint5", "joint7"}, kIndexByName, indices,
      message));
  EXPECT_EQ(message, "joint 'joint7' is not in joint_name");
}
