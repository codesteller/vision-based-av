cmake_minimum_required(VERSION 3.11)
project(adas_interfaces)

cmake_policy(SET CMP0148 OLD)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)

find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/BatteryFeedback.msg"
    "msg/BrakeCommand.msg"
    "msg/BrakeFeedback.msg"
    "msg/CalibrationCommand.msg"
    "msg/CalibrationFeedback.msg"
    "msg/DioCommand.msg"
    "msg/DioFeedback.msg"
    "msg/SteeringCommand.msg"
    "msg/SteeringFeedback.msg"
    "msg/SystemCommand.msg"
    "msg/SystemFeedback.msg"
    "msg/ThrottleCommand.msg"
    "msg/ThrottleFeedback.msg"
    "msg/VehicleFeedback.msg"
     DEPENDENCIES std_msgs
 )

include_directories(include)

install(
  DIRECTORY include/adas_interfaces
  DESTINATION include/adas_interfaces
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
