cmake_minimum_required(VERSION 3.8)
project(skill_navigate_to_waypoint)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_util REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(navigation_skill_msgs REQUIRED)
find_package(pal_nav2_msgs REQUIRED)

include_directories(SYSTEM
  include
)

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  nav2_util
  diagnostic_msgs
  diagnostic_updater
  navigation_skill_msgs
  pal_nav2_msgs
)

add_library(${PROJECT_NAME} SHARED src/skill_navigate_to_waypoint.cpp)
ament_target_dependencies(${PROJECT_NAME} ${dependencies})

add_executable(skill_navigate_to_waypoint_node src/main.cpp)
target_link_libraries(skill_navigate_to_waypoint_node ${PROJECT_NAME})
ament_target_dependencies(skill_navigate_to_waypoint_node ${dependencies})

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS skill_navigate_to_waypoint_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies})
ament_package()
