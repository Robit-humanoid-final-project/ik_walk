cmake_minimum_required(VERSION 3.8)
project(ik_walk)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(pinocchio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(humanoid_interfaces REQUIRED)
find_package(dynamixel_hardware_msgs REQUIRED)

# for Lifecycle
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rcl_lifecycle REQUIRED)
find_package(rcutils REQUIRED)

include_directories(
  include/ik_walk
  include/
  ${humanoid_interfaces_INCLUDE_DIRS}
)

set(headers
  include/ik_walk/ik_walk.hpp
  include/ik_walk/imu_position_control.hpp
  include/ik_walk/kick_module.hpp
  include/ik_walk/pid_control_float.hpp
  include/ik_walk/solve_kinematics.hpp
  include/ik_walk/walk_pattern.hpp
  include/ik_walk/zmp_position_control.hpp
)

set(sources
  src/ik_walk.cpp
  src/imu_position_control.cpp
  src/kick_module.cpp
  src/pid_control_float.cpp
  src/solve_kinematics.cpp
  src/walk_pattern.cpp
  src/zmp_position_control.cpp
  src/pinociho_solver.cpp
)
add_executable(ik_walk ${sources}) #${headers}

target_compile_features(ik_walk PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set_source_files_properties(src/pinociho_solver.cpp PROPERTIES COMPILE_OPTIONS "-O1;-pipe")
endif()

target_link_libraries(ik_walk
  pinocchio::pinocchio_default
)

ament_target_dependencies(ik_walk
  rclcpp
  rclcpp_lifecycle
  std_msgs
  humanoid_interfaces
  dynamixel_hardware_msgs
)

install(TARGETS
  ik_walk
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config  
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
