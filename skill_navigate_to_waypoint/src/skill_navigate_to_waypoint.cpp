// Copyright (c) 2025 PAL Robotics S.L. All rights reserved.
//
// Unauthorized copying of this file, via any medium is strictly prohibited,
// unless it was supplied under the terms of a license agreement or
// nondisclosure agreement with PAL Robotics SL. In this case it may not be
// copied or disclosed except in accordance with the terms of that agreement.
//
// Author: Martina Annicelli

#include <chrono>
#include <thread>

#include "skill_navigate_to_waypoint/skill_navigate_to_waypoint.hpp"
#include "diagnostic_updater/diagnostic_status_wrapper.hpp"

namespace navigation_skills
{
SkillNavigateToWaypoint::SkillNavigateToWaypoint(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("skill_navigate_to_waypoint", "", options)
{
  RCLCPP_INFO(get_logger(), "Creating SkillNavigateToWaypoint");
}

SkillNavigateToWaypoint::~SkillNavigateToWaypoint()
{
}

nav2_util::CallbackReturn SkillNavigateToWaypoint::on_configure(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring SkillNavigateToWaypoint");
  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 1);
  diagnostics_timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::seconds(1),
    std::bind(&SkillNavigateToWaypoint::publishDiagnostics, this));

  navigate_to_waypoint_client_ = rclcpp_action::create_client<NavigateToWaypoint>(
    this,
    "navigate_to_waypoint");

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToWaypoint::on_activate(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating SkillNavigateToWaypoint");
  navigate_to_waypoint_skill_server_ = rclcpp_action::create_server<NavigateToWaypointSkill>(
    shared_from_this(),
    "skill_navigate_to_waypoint",
    std::bind(
      &SkillNavigateToWaypoint::handle_goal, this, std::placeholders::_1,
      std::placeholders::_2),
    nullptr,
    std::bind(&SkillNavigateToWaypoint::handle_accepted, this, std::placeholders::_1));

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToWaypoint::on_deactivate(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating SkillNavigateToWaypoint");
  navigate_to_waypoint_skill_server_.reset();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToWaypoint::on_cleanup(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning SkillNavigateToWaypoint");
  diagnostics_timer_.reset();
  diagnostics_pub_.reset();
  navigate_to_waypoint_client_.reset();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToWaypoint::on_shutdown(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Shutting down SkillNavigateToWaypoint");
  return nav2_util::CallbackReturn::SUCCESS;
}

rclcpp_action::GoalResponse SkillNavigateToWaypoint::handle_goal(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const NavigateToWaypointSkill::Goal>/*goal*/)
{
  RCLCPP_INFO(get_logger(), "SkillNavigateToWaypoint received a new goal");
  if (!navigate_to_waypoint_client_->action_server_is_ready()) {
    RCLCPP_INFO(get_logger(), "NavigateToWaypoint action is not available! Cannot execute skill");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void SkillNavigateToWaypoint::handle_accepted(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToWaypointSkill>> goal_handle)
{
  std::thread{std::bind(
      &SkillNavigateToWaypoint::navigate_to_waypoint, this,
      std::placeholders::_1),
    goal_handle}.detach();
}

void SkillNavigateToWaypoint::navigate_to_waypoint(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToWaypointSkill>> goal_handle)
{
  const auto skill_goal = goal_handle->get_goal();
  auto skill_result = std::make_shared<NavigateToWaypointSkill::Result>();

  pal_nav2_msgs::action::NavigateToWaypoint::Goal nav_goal;
  nav_goal.waypoint_name = skill_goal->waypoint_name;

  auto future = navigate_to_waypoint_client_->async_send_goal(nav_goal);
  if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
    skill_result->skill_result.error_code = std_skills::msg::Result::ROS_EOTHER;
    skill_result->skill_result.error_msg =
      "NavigateToWaypoint action server is not available or rejected the goal";
    RCLCPP_WARN(get_logger(), skill_result->skill_result.error_msg.c_str());
    goal_handle->abort(skill_result);
    return;
  }

  auto nav_goal_handle = future.get();
  if (!nav_goal_handle) {
    skill_result->skill_result.error_code = std_skills::msg::Result::ROS_EOTHER;
    skill_result->skill_result.error_msg =
      "NavigateToWaypoint action server did not return a valid goal handle";
    RCLCPP_WARN(get_logger(), skill_result->skill_result.error_msg.c_str());
    goal_handle->abort(skill_result);
    return;
  }

  auto result_future = navigate_to_waypoint_client_->async_get_result(nav_goal_handle);
  rclcpp::Clock clock;
  while (rclcpp::ok() &&
    result_future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready)
  {
    RCLCPP_INFO_THROTTLE(get_logger(), clock, 1000, "Waiting for NavigateToWaypoint to finish...");
  }

  auto result_nav = result_future.get();
  if (result_nav.code != rclcpp_action::ResultCode::SUCCEEDED) {
    skill_result->skill_result.error_code = std_skills::msg::Result::ROS_EOTHER;
    skill_result->skill_result.error_msg = "NavigateToWaypoint action server returned code: " +
      std::to_string(static_cast<int>(result_nav.code));
    RCLCPP_WARN(get_logger(), skill_result->skill_result.error_msg.c_str());
    goal_handle->abort(skill_result);
    return;
  }

  skill_result->skill_result.error_code = std_skills::msg::Result::ROS_ENOERR;
  skill_result->skill_result.error_msg = "Skill completed successfully";
  skill_result->result = result_nav.result->result;
  RCLCPP_INFO(get_logger(), skill_result->skill_result.error_msg.c_str());
  goal_handle->succeed(skill_result);
}

void SkillNavigateToWaypoint::publishDiagnostics()
{
  diagnostic_updater::DiagnosticStatusWrapper status;
  status.name = "/skills/skill_navigate_to_waypoint";
  status.hardware_id = "none";
  status.summary(
    diagnostic_msgs::msg::DiagnosticStatus::OK,
    "skill skill_navigate_to_waypoint is running");
  status.add("Module name", "skill_navigate_to_waypoint");
  status.add("Current lifecycle state", get_current_state().label());

  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = get_clock()->now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
}

}  // namespace navigation_skills
