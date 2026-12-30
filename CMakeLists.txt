cmake_minimum_required(VERSION 3.10)
project(apm_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

include_directories(include)

# XFrobot 云台驱动 (私有协议, 支持 C-20S/C-40D/C-200T)
add_library(xfgimbal STATIC
  src/gimbal.cpp
  src/serial/serial.cc
  src/serial/unix.cc
  src/serial/list_ports_linux.cc
)
target_link_libraries(xfgimbal
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  sensor_msgs::sensor_msgs
  tf2_geometry_msgs::tf2_geometry_msgs
)

# Betaflight custom-link bridge: 与定制化 Betaflight 固件的专用二进制链路
# (USE_CUSTOM_LINK, serial/TCP-SITL) 桥接; 云台经私有协议直驱 (默认 C-20S)。
add_executable(custom_link_bridge_node
  src/custom_link_vehicle_node.cpp
  src/camera_intrinsics.cpp
  src/airsim_gimbal.cpp
  src/gimbal_factory.cpp
  src/strapdown_gimbal.cpp
  src/custom_link/sitl_transport.cpp
  src/custom_link/client.cpp
  src/custom_link/transport.cpp
)
target_link_libraries(custom_link_bridge_node
  rclcpp::rclcpp
  std_msgs::std_msgs
  geometry_msgs::geometry_msgs
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  sensor_msgs::sensor_msgs
  vision_msgs::vision_msgs
  quadrotor_msgs::quadrotor_msgs
  mavros_msgs::mavros_msgs
  nav_msgs::nav_msgs
)

target_link_libraries(custom_link_bridge_node xfgimbal)

set(AIRSIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../cosys_airsim" CACHE PATH
    "Cosys-AirSim checkout containing rpclib sources for the gimbal API")
option(APM_BRIDGE_AIRSIM "Build AirSim gimbal API support in CustomLinkVehicleNode" OFF)
if(APM_BRIDGE_AIRSIM)
  if(NOT EXISTS "${AIRSIM_ROOT}/external/rpclib/rpclib-2.3.1/CMakeLists.txt")
    message(FATAL_ERROR "AIRSIM_ROOT must contain external/rpclib/rpclib-2.3.1")
  endif()
  # Compile with the ROS toolchain: Unreal's prebuilt libc++ SDK has a different ABI.
  add_subdirectory("${AIRSIM_ROOT}/external/rpclib/rpclib-2.3.1" airsim_rpc EXCLUDE_FROM_ALL)
  target_compile_definitions(custom_link_bridge_node PRIVATE APM_BRIDGE_AIRSIM)
  target_link_libraries(custom_link_bridge_node rpc)
endif()

# 云台协议自检 harness: 供 test/gimbal_pysim_test.py 在 pty 上做协议级仿真验证
add_executable(gimbal_selftest test/gimbal_selftest.cpp)
target_link_libraries(gimbal_selftest
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  sensor_msgs::sensor_msgs
)
target_link_libraries(gimbal_selftest xfgimbal)

# 云台真机驱动端到端验收: 完整驱动闭环对真实云台断言发布位姿方向 (带外工具, 不进 ctest)
add_executable(gimbal_driver_e2e test/gimbal_driver_e2e.cpp)
target_link_libraries(gimbal_driver_e2e xfgimbal rclcpp::rclcpp tf2_ros::tf2_ros sensor_msgs::sensor_msgs)

install(TARGETS
  custom_link_bridge_node
  gimbal_selftest
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  parameters
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS scripts/sitl_motor_calibration.py
  DESTINATION lib/${PROJECT_NAME} RENAME sitl_motor_calibration)
install(FILES scripts/sitl_support.py scripts/propulsion_model.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/bench_pid_tuner.py
  DESTINATION lib/${PROJECT_NAME} RENAME bench_pid_tuner)
install(FILES scripts/bench_pid_core.py DESTINATION lib/${PROJECT_NAME})

# quadratic_thrust_model_manual.md 整机拉力测试 (§2) 与推力-油门建模 (§3) 台架工具 (custom_link_bridge; AirSim/SITL 兼容):
# thrust_test_node 按 SOP 采集并拟合 motor_parameters (依赖 propulsion_model.py),
# scale_reader_node 读台秤, motor_check_node 链路/电机冒烟。
install(PROGRAMS scripts/thrust_test_node.py
  DESTINATION lib/${PROJECT_NAME} RENAME thrust_test_node)
install(PROGRAMS scripts/scale_reader_node.py
  DESTINATION lib/${PROJECT_NAME} RENAME scale_reader_node)
install(PROGRAMS scripts/motor_check_node.py
  DESTINATION lib/${PROJECT_NAME} RENAME motor_check_node)

if(BUILD_TESTING)
  add_executable(quadratic_thrust_model_test
    test/quadratic_thrust_model_test.cpp test/quadratic_thrust_model_odr.cpp)
  add_test(NAME quadratic_thrust_model_test COMMAND quadratic_thrust_model_test)
  add_executable(throttle_ramp_test test/throttle_ramp_test.cpp)
  add_test(NAME throttle_ramp_test COMMAND throttle_ramp_test)
  add_executable(telemetry_stamp_guard_test test/telemetry_stamp_guard_test.cpp)
  add_test(NAME telemetry_stamp_guard_test COMMAND telemetry_stamp_guard_test)
  # 落地判定 (landed_state.h): 旧参数下与旧代码逐次一致、新输入量的定义、仿真气压噪声下的行为
  add_executable(landed_state_test test/landed_state_test.cpp)
  target_include_directories(landed_state_test PRIVATE include)
  add_test(NAME landed_state_test COMMAND landed_state_test)
  add_executable(frame_time_test test/frame_time_test.cpp)
  target_include_directories(frame_time_test PRIVATE include)
  add_test(NAME frame_time_test COMMAND frame_time_test)
  add_executable(gimbal_tracking_test test/gimbal_tracking_test.cpp)
  add_test(NAME gimbal_tracking_test COMMAND gimbal_tracking_test)
  add_executable(camera_intrinsics_test test/camera_intrinsics_test.cpp)
  target_include_directories(camera_intrinsics_test PRIVATE include)
  add_test(NAME camera_intrinsics_test COMMAND camera_intrinsics_test)
  add_executable(target_los_test test/target_los_test.cpp)
  target_include_directories(target_los_test PRIVATE include)
  target_link_libraries(target_los_test tf2_geometry_msgs::tf2_geometry_msgs)
  add_test(NAME target_los_test COMMAND target_los_test)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(sitl_bridge_test test/sitl_bridge_test.py)
  ament_add_pytest_test(thrust_model_test test/thrust_model_test.py)
  ament_add_pytest_test(thrust_test_fit_test test/thrust_test_fit_test.py TIMEOUT 60)
  ament_add_pytest_test(bench_pid_test test/bench_pid_test.py TIMEOUT 240)
  ament_add_pytest_test(bench_angle_link_test test/bench_angle_link_test.py TIMEOUT 30)
  # Fourteen node-level tests with wall-clock waits: 55-70 s once they all pass (TIMEOUT 120
  # leaves the margin; the limit was 60 while there were eight).
  ament_add_pytest_test(gimbal_node_test test/gimbal_node_test.py TIMEOUT 120)
  set_tests_properties(gimbal_node_test PROPERTIES
    ENVIRONMENT "APM_BRIDGE_TEST_BINARY=$<TARGET_FILE:custom_link_bridge_node>")
  # The node's exit while a CLI request is in flight (the link-up motor_idle query; a /fpv/cli
  # request the FC never answers; the connect-time bind): three cases, the timeout at 5 s where one
  # is awaited; the exit must take far less than the request's timeout.
  ament_add_pytest_test(cli_exit_test test/cli_exit_test.py TIMEOUT 60)
  set_tests_properties(cli_exit_test PROPERTIES
    ENVIRONMENT "APM_BRIDGE_TEST_BINARY=$<TARGET_FILE:custom_link_bridge_node>")
  ament_add_pytest_test(gimbal_protocol_test test/gimbal_pysim_test.py TIMEOUT 45)
  set_tests_properties(gimbal_protocol_test PROPERTIES
    ENVIRONMENT "GIMBAL_SELFTEST=$<TARGET_FILE:gimbal_selftest>")
  # Parameter files: the MISSION window is the camera's pitch relative to the body in both the
  # vehicle's and the simulator's profile, and the simulator flies the vehicle's mount.
  ament_add_pytest_test(gimbal_mount_window_test test/gimbal_mount_window_test.py TIMEOUT 30)
  add_executable(sitl_relay_test
    test/sitl_relay_test.cpp src/custom_link/sitl_transport.cpp
    src/custom_link/transport.cpp src/custom_link/client.cpp)
  target_link_libraries(sitl_relay_test xfgimbal rclcpp::rclcpp)
  add_test(NAME sitl_relay_test COMMAND sitl_relay_test)
  set_tests_properties(sitl_relay_test PROPERTIES TIMEOUT 10)
  # The custom link's CLI stop, on an in-process fake transport: a request in flight returns at
  # once, later requests are refused, start() lets the CLI run again.
  add_executable(custom_link_cli_stop_test
    test/custom_link_cli_stop_test.cpp src/custom_link/transport.cpp src/custom_link/client.cpp)
  target_link_libraries(custom_link_cli_stop_test xfgimbal rclcpp::rclcpp)
  add_test(NAME custom_link_cli_stop_test COMMAND custom_link_cli_stop_test)
  set_tests_properties(custom_link_cli_stop_test PROPERTIES TIMEOUT 30)
  add_executable(gimbal_interface_test
    test/gimbal_interface_test.cpp src/gimbal_factory.cpp src/airsim_gimbal.cpp src/strapdown_gimbal.cpp)
  target_link_libraries(gimbal_interface_test xfgimbal rclcpp::rclcpp tf2_geometry_msgs::tf2_geometry_msgs)
  if(APM_BRIDGE_AIRSIM)
    target_compile_definitions(gimbal_interface_test PRIVATE APM_BRIDGE_AIRSIM)
    target_link_libraries(gimbal_interface_test rpc)
  endif()
  add_test(NAME gimbal_interface_test COMMAND gimbal_interface_test)
  # About 75 s on the development machine since 2026-12-14 (two-mount MISSION window gate, AIM
  # angle wrap, HORIZON travel limit, the upright-mount AirSim MISSION case), all of it
  # wall-clock closed loops.
  set_tests_properties(gimbal_interface_test PROPERTIES TIMEOUT 180)
  if(APM_BRIDGE_AIRSIM)
    # Its own process: it adds wall-clock, and boresightElevation() in the main run is sensitive
    # to what precedes it.
    add_test(NAME gimbal_world_orientation_test COMMAND gimbal_interface_test --world-orientations)
    set_tests_properties(gimbal_world_orientation_test PROPERTIES TIMEOUT 30)
  endif()
  # The guidance node's MISSION rate command through the executors (hardware PTY loops in every
  # build, the AirSim loops only with the SDK): its own process, since its loops are wall-clock
  # closed loops and the main run's boresightElevation() is sensitive to what precedes it.
  add_test(NAME gimbal_external_command_test COMMAND gimbal_interface_test --external-command)
  set_tests_properties(gimbal_external_command_test PROPERTIES TIMEOUT 120)
  option(APM_BRIDGE_AIRSIM_LIVE_TEST "Enable read-only reconstruction test against a running AirSim instance" OFF)
  if(APM_BRIDGE_AIRSIM AND APM_BRIDGE_AIRSIM_LIVE_TEST)
    add_test(NAME gimbal_airsim_live_test COMMAND gimbal_interface_test --airsim-live)
    set_tests_properties(gimbal_airsim_live_test PROPERTIES TIMEOUT 30)
  endif()
endif()

ament_package()
