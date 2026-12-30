cmake_minimum_required(VERSION 3.16)
project(climbot_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(climbot_description REQUIRED)
find_package(geometry_msgs REQUIRED)
# Linked explicitly: the wall transform is a static library, so its yaml-cpp
# symbols have to be resolved again by whoever links it.
find_package(yaml-cpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz_gui_vendor REQUIRED)
find_package(gz-gui8 REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Qml Quick)
find_package(gz_rendering_vendor REQUIRED)
find_package(gz-rendering8 REQUIRED)

add_library(ClimbotFanVisuals SHARED src/fan_visuals_gui.cpp
  include/climbot_gazebo/fan_visuals_gui.hpp gui/ClimbotFanVisuals.qrc)
set_target_properties(ClimbotFanVisuals PROPERTIES AUTOMOC ON AUTORCC ON)
target_compile_features(ClimbotFanVisuals PRIVATE cxx_std_17)
target_include_directories(ClimbotFanVisuals PRIVATE include)
target_link_libraries(ClimbotFanVisuals PRIVATE gz-gui8::gz-gui8
  gz-rendering8::gz-rendering8 gz-transport13::core gz-plugin2::register
  Qt5::Core Qt5::Qml Qt5::Quick)
install(TARGETS ClimbotFanVisuals LIBRARY DESTINATION lib)

add_library(ClimbotWorldStats SHARED src/compact_stats_gui.cpp
  include/climbot_gazebo/compact_stats_gui.hpp gui/ClimbotWorldStats.qrc)
set_target_properties(ClimbotWorldStats PROPERTIES AUTOMOC ON AUTORCC ON)
target_compile_features(ClimbotWorldStats PRIVATE cxx_std_17)
target_include_directories(ClimbotWorldStats PRIVATE include)
target_link_libraries(ClimbotWorldStats PRIVATE gz-gui8::gz-gui8
  gz-transport13::core gz-plugin2::register Qt5::Core Qt5::Qml Qt5::Quick)
install(TARGETS ClimbotWorldStats LIBRARY DESTINATION lib)

add_library(climbot_vacuum_system SHARED src/vacuum_system.cpp src/vacuum_io.cpp)
target_compile_features(climbot_vacuum_system PUBLIC cxx_std_17)
target_link_libraries(climbot_vacuum_system PRIVATE vacuum_core
  wall_surface_core gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::core)
target_include_directories(climbot_vacuum_system PRIVATE include)
install(TARGETS climbot_vacuum_system LIBRARY DESTINATION lib)
add_library(climbot_load_recorder SHARED src/load_recorder.cpp)
target_compile_features(climbot_load_recorder PUBLIC cxx_std_17)
target_include_directories(climbot_load_recorder PRIVATE include)
target_link_libraries(climbot_load_recorder PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
install(TARGETS climbot_load_recorder LIBRARY DESTINATION lib)
add_executable(vacuum_sim_probe src/vacuum_sim_probe.cpp)
target_compile_features(vacuum_sim_probe PRIVATE cxx_std_17)
target_include_directories(vacuum_sim_probe PRIVATE include)
target_link_libraries(vacuum_sim_probe PRIVATE gz-sim8::gz-sim8 yaml-cpp::yaml-cpp)
install(TARGETS vacuum_sim_probe RUNTIME DESTINATION lib/${PROJECT_NAME})

# Independent T0 observer for actual vertical collision placement and normals.
add_executable(wall_surface_probe src/wall_surface_probe.cpp)
target_compile_features(wall_surface_probe PRIVATE cxx_std_17)
target_link_libraries(wall_surface_probe PRIVATE gz-sim8::gz-sim8 yaml-cpp::yaml-cpp)
install(TARGETS wall_surface_probe RUNTIME DESTINATION lib/${PROJECT_NAME})

# Single surface implementation for offline assets and future runtime queries.
add_library(wall_surface_core src/wall_surface.cpp src/sphere_envelope.cpp src/seal_channels.cpp)
target_compile_features(wall_surface_core PUBLIC cxx_std_17)
target_include_directories(wall_surface_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(wall_surface_core PUBLIC yaml-cpp::yaml-cpp)
set_target_properties(wall_surface_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
pybind11_add_module(_climbot_surface SHARED src/wall_surface_bindings.cpp)
target_link_libraries(_climbot_surface PRIVATE wall_surface_core)
install(TARGETS _climbot_surface DESTINATION "${PYTHON_INSTALL_DIR}")
install(TARGETS wall_surface_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)

# S2 physics core deliberately has no ROS, Gazebo or YAML dependencies.
add_library(vacuum_core src/vacuum_core.cpp src/pressure_sensor.cpp)
target_compile_features(vacuum_core PUBLIC cxx_std_17)
target_include_directories(vacuum_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(vacuum_core PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(vacuum_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_executable(vacuum_core_probe src/vacuum_core_probe.cpp)
target_compile_features(vacuum_core_probe PRIVATE cxx_std_17)
target_link_libraries(vacuum_core_probe vacuum_core yaml-cpp::yaml-cpp)

add_library(total_station_model_core src/total_station_model.cpp)
target_compile_features(total_station_model_core PUBLIC cxx_std_17)
target_include_directories(total_station_model_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(total_station_sim_node src/total_station_sim_node.cpp)
target_compile_features(total_station_sim_node PUBLIC cxx_std_17)
target_link_libraries(total_station_sim_node total_station_model_core)
ament_target_dependencies(total_station_sim_node
  rclcpp nav_msgs geometry_msgs climbot_description)
# After ament_target_dependencies, not before: the wall transform arrives as a
# static library and the linker only resolves its yaml-cpp symbols against a
# library that follows it on the command line.
target_link_libraries(total_station_sim_node yaml-cpp::yaml-cpp)

add_library(clock_throttle_core src/clock_throttle.cpp)
target_compile_features(clock_throttle_core PUBLIC cxx_std_17)
target_include_directories(clock_throttle_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(clock_throttle_node src/clock_throttle_node.cpp)
target_compile_features(clock_throttle_node PUBLIC cxx_std_17)
target_link_libraries(clock_throttle_node clock_throttle_core)
ament_target_dependencies(clock_throttle_node rclcpp rosgraph_msgs)

add_library(wall_wheel_odom_adapter_core src/wall_wheel_odom_adapter.cpp)
target_compile_features(wall_wheel_odom_adapter_core PUBLIC cxx_std_17)
target_include_directories(wall_wheel_odom_adapter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(wall_wheel_odom_adapter_core geometry_msgs nav_msgs)

add_executable(wall_wheel_odom_adapter_node src/wall_wheel_odom_adapter_node.cpp)
target_compile_features(wall_wheel_odom_adapter_node PUBLIC cxx_std_17)
target_link_libraries(wall_wheel_odom_adapter_node wall_wheel_odom_adapter_core)
ament_target_dependencies(wall_wheel_odom_adapter_node nav_msgs rclcpp sensor_msgs)

add_library(wall_imu_adapter_core src/wall_imu_adapter.cpp)
target_compile_features(wall_imu_adapter_core PUBLIC cxx_std_17)
target_include_directories(wall_imu_adapter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(wall_imu_adapter_core sensor_msgs)

add_executable(wall_imu_adapter_node src/wall_imu_adapter_node.cpp)
target_compile_features(wall_imu_adapter_node PUBLIC cxx_std_17)
target_link_libraries(wall_imu_adapter_node wall_imu_adapter_core)
ament_target_dependencies(wall_imu_adapter_node rclcpp sensor_msgs)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY config launch media worlds
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  vacuum_core
  vacuum_core_probe
  total_station_model_core
  total_station_sim_node
  clock_throttle_core
  clock_throttle_node
  wall_imu_adapter_core
  wall_imu_adapter_node
  wall_wheel_odom_adapter_core
  wall_wheel_odom_adapter_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

install(
  FILES
    models/climbot/components.sdf.xacro
  DESTINATION share/${PROJECT_NAME}/models/climbot
)

install(
  PROGRAMS
    scripts/calibrate_wall_slip.py
    scripts/camera_distortion_adapter.py
    scripts/evaluate_localization.py
    scripts/evaluate_coverage_execution.py
    scripts/evaluate_g1_camera.py
    scripts/evaluate_g2_inspection.py
    scripts/evaluate_slip_compensation.py
    scripts/gz_sim_supervisor.py
    scripts/measure_normal_loads.py
    scripts/measure_turn_band.py
    scripts/measure_turn_slip.py
    scripts/plot_wall_slip.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  ament_add_gtest(test_wall_surface_core test/test_wall_surface_core.cpp)
  target_link_libraries(test_wall_surface_core wall_surface_core)
  ament_add_gtest(test_vacuum_core test/test_vacuum_core.cpp)
  target_link_libraries(test_vacuum_core vacuum_core)
  ament_add_gtest(test_pressure_sensor test/test_pressure_sensor.cpp)
  target_link_libraries(test_pressure_sensor vacuum_core)
  ament_add_pytest_test(test_startup_readiness test/test_startup_readiness.py)
  ament_add_pytest_test(test_calibration_target test/test_calibration_target.py)
  ament_add_pytest_test(test_gui_observer_shutdown test/test_gui_observer_shutdown.py)
  ament_add_pytest_test(test_native_clock_observer test/test_native_clock_observer.py)
  # This suite repeatedly builds complete SDF/URDF models and contact meshes.
  # Shared CI runners can exceed ament's 60 s default under the eight-worker run.
  ament_add_pytest_test(test_vacuum_assets test/test_vacuum_assets.py TIMEOUT 180)
  ament_add_pytest_test(test_vacuum_native test/test_vacuum_native.py TIMEOUT 90)
  ament_add_pytest_test(test_vacuum_bridge test/test_vacuum_bridge.py TIMEOUT 120
    ENV ROS_DOMAIN_ID=96)
  ament_add_gtest(test_wall_wheel_odom_adapter test/test_wall_wheel_odom_adapter.cpp)
  target_link_libraries(test_wall_wheel_odom_adapter wall_wheel_odom_adapter_core)
  target_include_directories(test_wall_wheel_odom_adapter PRIVATE include)
  ament_add_gtest(test_wall_imu_adapter test/test_wall_imu_adapter.cpp)
  target_link_libraries(test_wall_imu_adapter wall_imu_adapter_core)
  target_include_directories(test_wall_imu_adapter PRIVATE include)
  ament_add_gtest(test_total_station_model_cpp test/test_total_station_model.cpp)
  target_link_libraries(test_total_station_model_cpp total_station_model_core)
  target_include_directories(test_total_station_model_cpp PRIVATE include)
  ament_add_gtest(test_clock_throttle test/test_clock_throttle.cpp)
  target_link_libraries(test_clock_throttle clock_throttle_core)
  target_include_directories(test_clock_throttle PRIVATE include)
  # climbot_gazebo owns domain 95 onward; see the range note in
  # climbot_control/CMakeLists.txt and the uniqueness test in climbot_bringup.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_total_station_clock.py TIMEOUT 90 ENV ROS_DOMAIN_ID=95)
  ament_add_pytest_test(test_evaluation_tasks test/test_evaluation_tasks.py)
  ament_add_pytest_test(test_command_routing test/test_command_routing.py)
  ament_add_pytest_test(
    test_camera_distortion test/test_camera_distortion.py)
  ament_add_pytest_test(
    test_camera_projection test/test_camera_projection.py)
  ament_add_pytest_test(
    test_localization_replay_metrics test/test_localization_replay_metrics.py)
  ament_add_pytest_test(test_coverage_metrics test/test_coverage_metrics.py)
  ament_add_pytest_test(test_ekf_startup test/test_ekf_startup.py)
  ament_add_pytest_test(test_execution_metrics test/test_execution_metrics.py)
  ament_add_pytest_test(
    test_g2_inspection_metrics test/test_g2_inspection_metrics.py)
  ament_add_pytest_test(test_inspection_contract test/test_inspection_contract.py)
  ament_add_pytest_test(
    test_large_image_transport test/test_large_image_transport.py)
  ament_add_pytest_test(test_model_defaults test/test_model_defaults.py)
  ament_add_pytest_test(
    test_normal_load_statistics test/test_normal_load_statistics.py)
  # Offline design tools live at repository level, outside the runtime package.
  ament_add_pytest_test(test_caster_proxy_contract
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/test_caster_proxy_contract.py)
  ament_add_pytest_test(test_m2_load_criterion
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/test_m2_load_criterion.py)
  ament_add_pytest_test(test_suction_analysis
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/test_suction_analysis.py)
  ament_add_pytest_test(test_vacuum_design
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/test_vacuum_design.py)
  ament_add_pytest_test(test_vacuum_physics
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/test_vacuum_physics.py)
  ament_add_pytest_test(test_small_message_transport test/test_small_message_transport.py)
  ament_add_pytest_test(test_safe_stop test/test_safe_stop.py)
  ament_add_pytest_test(
    test_total_station_model test/test_total_station_model.py)
  ament_add_pytest_test(test_trajectory_io test/test_trajectory_io.py)
  ament_add_pytest_test(test_turn_slip_model test/test_turn_slip_model.py)
  ament_add_pytest_test(test_turn_profile test/test_turn_profile.py)
  ament_add_pytest_test(
    test_wall_slip_sampling test/test_wall_slip_sampling.py)
  ament_add_pytest_test(test_ode_runtime test/test_ode_runtime.py)
  ament_add_pytest_test(test_wall_surface test/test_wall_surface.py)
  ament_add_pytest_test(test_m2_full_wall test/test_m2_full_wall.py)
  ament_add_pytest_test(test_wall_texture test/test_wall_texture.py)
  ament_add_pytest_test(test_wall_texture_randomization test/test_wall_texture_randomization.py)
  ament_add_pytest_test(test_mesa_runtime test/test_mesa_runtime.py)
  ament_add_pytest_test(test_results_are_machine_readable
    test/test_results_are_machine_readable.py)
  ament_add_pytest_test(
    test_wall_world_matches_description
    test/test_wall_world_matches_description.py)
endif()

ament_package()
