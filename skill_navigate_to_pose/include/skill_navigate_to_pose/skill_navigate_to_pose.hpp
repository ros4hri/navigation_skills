// Copyright (c) 2025 PAL Robotics S.L. All rights reserved.
//
// Unauthorized copying of this file, via any medium is strictly prohibited,
// unless it was supplied under the terms of a license agreement or
// nondisclosure agreement with PAL Robotics SL. In this case it may not be
// copied or disclosed except in accordance with the terms of that agreement.
//
// Author: Antonio Brandi

#ifndef SKILL_NAVIGATE_TO_POSE__SKILL_NAVIGATE_TO_POSE_HPP_
#define SKILL_NAVIGATE_TO_POSE__SKILL_NAVIGATE_TO_POSE_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_util/lifecycle_node.hpp"

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "navigation_skill_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

namespace navigation_skills
{
class SkillNavigateToPose : public nav2_util::LifecycleNode
{
public:
  using NavigateToPoseSkill = navigation_skill_msgs::action::NavigateToPose;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;

  explicit SkillNavigateToPose(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~SkillNavigateToPose();

protected:
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const NavigateToPoseSkill::Goal> goal);

  void handle_accepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPoseSkill>> goal_handle);

  void navigate_to_pose(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPoseSkill>> goal_handle);

  void publishDiagnostics();


  rclcpp_action::Server<NavigateToPoseSkill>::SharedPtr navigate_to_pose_skill_server_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr navigate_to_pose_client_;
  std::shared_ptr<rclcpp::TimerBase> diagnostics_timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
};
}  // namespace navigation_skills

#endif  // SKILL_NAVIGATE_TO_POSE__SKILL_NAVIGATE_TO_POSE_HPP_
