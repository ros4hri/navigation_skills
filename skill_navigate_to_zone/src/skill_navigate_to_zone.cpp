// Copyright (c) 2025 PAL Robotics S.L. All rights reserved.
//
// Unauthorized copying of this file, via any medium is strictly prohibited,
// unless it was supplied under the terms of a license agreement or
// nondisclosure agreement with PAL Robotics SL. In this case it may not be
// copied or disclosed except in accordance with the terms of that agreement.
//
// Author: Jose Carlos Garcia

#include <chrono>
#include <thread>

#include "skill_navigate_to_zone/skill_navigate_to_zone.hpp"
#include "diagnostic_updater/diagnostic_status_wrapper.hpp"

namespace navigation_skills
{
SkillNavigateToZone::SkillNavigateToZone(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("skill_navigate_to_zone", "", options)
{
  RCLCPP_INFO(get_logger(), "Creating SkillNavigateToZone");
}

SkillNavigateToZone::~SkillNavigateToZone()
{
}

nav2_util::CallbackReturn SkillNavigateToZone::on_configure(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring SkillNavigateToZone");
  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 1);
  diagnostics_timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::seconds(1),
    std::bind(&SkillNavigateToZone::publishDiagnostics, this));

  navigate_to_zone_client_ = rclcpp_action::create_client<NavigateToZone>(this, "navigate_to_zone");

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToZone::on_activate(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating SkillNavigateToZone");
  navigate_to_zone_skill_server_ = rclcpp_action::create_server<NavigateToZoneSkill>(
    shared_from_this(),
    "skill_navigate_to_zone",
    std::bind(
      &SkillNavigateToZone::handle_goal, this, std::placeholders::_1,
      std::placeholders::_2),
    nullptr,
    std::bind(&SkillNavigateToZone::handle_accepted, this, std::placeholders::_1));

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToZone::on_deactivate(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating SkillNavigateToZone");
  navigate_to_zone_skill_server_.reset();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToZone::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning SkillNavigateToZone");
  diagnostics_timer_.reset();
  diagnostics_pub_.reset();
  navigate_to_zone_client_.reset();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SkillNavigateToZone::on_shutdown(
  const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Shutting down SkillNavigateToZone");
  return nav2_util::CallbackReturn::SUCCESS;
}

rclcpp_action::GoalResponse SkillNavigateToZone::handle_goal(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const NavigateToZoneSkill::Goal>/*goal*/)
{
  RCLCPP_INFO(get_logger(), "SkillNavigateToZone received a new goal");
  if (!navigate_to_zone_client_->action_server_is_ready()) {
    RCLCPP_INFO(get_logger(), "NavigateToZone action is not available! Cannot execute skill");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void SkillNavigateToZone::handle_accepted(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToZoneSkill>> goal_handle)
{
  std::thread{std::bind(&SkillNavigateToZone::navigate_to_zone, this, std::placeholders::_1),
    goal_handle}.detach();
}

void SkillNavigateToZone::navigate_to_zone(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToZoneSkill>> goal_handle)
{
  const auto skill_goal = goal_handle->get_goal();
  auto skill_result = std::make_shared<NavigateToZoneSkill::Result>();

  pal_nav2_msgs::action::NavigateToZone::Goal nav_goal;
  nav_goal.zone_name = skill_goal->zone_name;
  nav_goal.succeed_on_zone_entry = skill_goal->succeed_on_zone_entry;

  auto future = navigate_to_zone_client_->async_send_goal(nav_goal);
  if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
    skill_result->skill_result.error_code = std_skills::msg::Result::ROS_EOTHER;
    skill_result->skill_result.error_msg =
      "NavigateToZone action server is not available or rejected the goal";
    RCLCPP_WARN(get_logger(), skill_result->skill_result.error_msg.c_str());
    goal_handle->abort(skill_result);
    return;
  }

  auto nav_goal_handle = future.get();
  if (!nav_goal_handle) {
    skill_result->skill_result.error_code = std_skills::msg::Result::ROS_EOTHER;
    skill_result->skill_result.error_msg =
      "NavigateToZone action server did not return a valid goal handle";
    RCLCPP_WARN(get_logger(), skill_result->skill_result.error_msg.c_str());
    goal_handle->abort(skill_result);
    return;
  }

  auto result_future = navigate_to_zone_client_->async_get_result(nav_goal_handle);
  rclcpp::Clock clock;
  while (rclcpp::ok() &&
    result_future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready)
  {
    RCLCPP_INFO_THROTTLE(get_logger(), clock, 1000, "Waiting for NavigateToZone to finish...");
  }

  auto result_nav = result_future.get();
  if (result_nav.code != rclcpp_action::ResultCode::SUCCEEDED) {
    skill_result->skill_result.error_code = std_skills::msg::Result::ROS_EOTHER;
    skill_result->skill_result.error_msg = "NavigateToZone action server returned code: " +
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

void SkillNavigateToZone::publishDiagnostics()
{
  diagnostic_updater::DiagnosticStatusWrapper status;
  status.name = "/skills/skill_navigate_to_zone";
  status.hardware_id = "none";
  status.summary(
    diagnostic_msgs::msg::DiagnosticStatus::OK,
    "skill skill_navigate_to_zone is running");
  status.add("Module name", "skill_navigate_to_zone");
  status.add("Current lifecycle state", get_current_state().label());

  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = get_clock()->now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
}

}  // namespace navigation_skills
