cmake_minimum_required(VERSION 3.8)
project(navigation_skills)
# The following flag is used to disable the [-Wfloat-equal] Warning.
# A package named with a _msgs (or _interfaces) suffix is conventionally an "interface package".
# It usually contains only .msg, .srv, and .action files and no custom C++ source code in a src/ directory.
# As such, given that this package doesn't include the _msgs suffix, the build system might not be able to
# automatically determine that it is an interface package.
set(DISABLE_PAL_FLAGS true)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_skills REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Navigate.action"
  "action/NavigateToPose.action"
  "action/NavigateToWaypoint.action"
  "action/NavigateToZone.action"
  DEPENDENCIES action_msgs std_msgs geometry_msgs builtin_interfaces std_skills
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
