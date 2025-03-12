// Copyright (c) 2025 PAL Robotics S.L. All rights reserved.
//
// Unauthorized copying of this file, via any medium is strictly prohibited,
// unless it was supplied under the terms of a license agreement or
// nondisclosure agreement with PAL Robotics SL. In this case it may not be
// copied or disclosed except in accordance with the terms of that agreement.
//
// Author: Jose Carlos Garcia

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "skill_navigate_to_zone/skill_navigate_to_zone.hpp"


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<navigation_skills::SkillNavigateToZone>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();

  return 0;
}
