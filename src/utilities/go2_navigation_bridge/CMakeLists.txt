## @file CMakeLists.txt
# @brief Define build, install and optional regression targets for go2_navigation_bridge.
cmake_minimum_required(VERSION 3.16)
project(go2_navigation_bridge)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
add_executable(imu_input_diagnostics src/imu_input_diagnostics.cpp)
target_compile_features(imu_input_diagnostics PRIVATE cxx_std_17)
ament_target_dependencies(imu_input_diagnostics rclcpp sensor_msgs)
install(TARGETS imu_input_diagnostics DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/status_capture.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/temperature_capture.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/input_timing.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/room_route.py scripts/graph_snapshot.py scripts/localization_ingest.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/go2_navigation_bridge.py scripts/nav_sensor_audit.py scripts/nav_manual_request.py scripts/nav_goal.py scripts/nav_status.py scripts/ros_shutdown.py
  scripts/nav_drift.py scripts/nav_drift_analyze.py scripts/nav_motion_analyze.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/nav_progress_evidence.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/nav_stationary_noise.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/mission_health.py scripts/navigation_gate.py scripts/navigation_recovery.py scripts/localization_pairing.py scripts/navigation_contract.py scripts/navigation_profile.py scripts/navigation_goal.py scripts/nav_capture_common.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/navigation_profile.py DESTINATION share/${PROJECT_NAME}/scripts)
install(FILES scripts/navigation_progress.py scripts/navigation_motion.py DESTINATION lib/${PROJECT_NAME})
# Source YAML is relative to its own directory. The installed default lives in
# a different tree: resolve that same configured source at configure time.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/config/real_navigation.yaml")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(
  COMMAND "${Python3_EXECUTABLE}" -c [=[
from pathlib import Path
import sys
import yaml
profile = Path(sys.argv[1])
data = yaml.safe_load(profile.read_text())
link = data.get("motion_limits_profile") if isinstance(data, dict) else None
if not isinstance(link, str) or not link.strip():
    raise ValueError("real_navigation.yaml requires motion_limits_profile")
source = (profile.parent / Path(link).expanduser()).resolve(strict=True)
if not source.is_file():
    raise ValueError("Motion limits profile must be a file")
data["motion_limits_profile"] = str(source)
Path(sys.argv[2]).write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True))
]=]
    "${CMAKE_CURRENT_SOURCE_DIR}/config/real_navigation.yaml"
    "${CMAKE_CURRENT_BINARY_DIR}/real_navigation.yaml"
  RESULT_VARIABLE _nav_profile_status
  ERROR_VARIABLE _nav_profile_error)
if(NOT _nav_profile_status EQUAL 0)
  message(FATAL_ERROR "Cannot prepare navigation profile: ${_nav_profile_error}")
endif()
install(DIRECTORY config DESTINATION share/${PROJECT_NAME} PATTERN "real_navigation.yaml" EXCLUDE)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/real_navigation.yaml" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  enable_testing()
  add_test(NAME imu_diagnostics_smoke_test COMMAND python3
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/ros_imu_diagnostics_smoke.py $<TARGET_FILE:imu_input_diagnostics>)
  set_tests_properties(imu_diagnostics_smoke_test PROPERTIES TIMEOUT 30
    ENVIRONMENT "ROS_DOMAIN_ID=229;RMW_IMPLEMENTATION=rmw_cyclonedds_cpp;ROS_LOG_DIR=/tmp/go2-imu-diag-smoke-logs;CYCLONEDDS_URI=<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"lo\"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address=\"127.0.0.1\"/></Peers></Discovery></Domain></CycloneDDS>")
  add_test(NAME navigation_readiness_message_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_readiness_message.py)
  add_test(NAME navigation_bounded_work_test COMMAND python3 -m pytest -q ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_graph_snapshot.py ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_localization_ingest.py)
  add_test(NAME drift_analysis_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_drift_analysis.py)
  add_test(NAME motion_analysis_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_motion_analysis.py)
  add_test(NAME capture_diagnostics_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_capture_diagnostics.py)
  add_test(NAME navigation_continuation_adapter_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_continuation_adapter.py)
  add_test(NAME navigation_goal_continuation_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_goal_continuation.py)
  add_test(NAME navigation_progress_evidence_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_progress_evidence.py)
  add_test(NAME navigation_route_progress_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_navigation_progress.py)
  add_test(NAME navigation_motion_evidence_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_navigation_motion.py)
  add_test(NAME navigation_profile_goal_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_profile_goal.py)
  add_test(NAME navigation_profile_install_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_profile_install.py)
  set_tests_properties(navigation_profile_install_test PROPERTIES TIMEOUT 90)
  add_test(NAME localization_pairing_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_localization_pairing.py)
  add_test(NAME localization_buffer_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_localization_buffer.py)
  add_test(NAME navigation_gate_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_navigation_gate.py)
  add_test(NAME navigation_recovery_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_navigation_recovery.py)
  add_test(NAME navigation_launch_contract_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_launch_contract.py)
  add_test(NAME navigation_ros_startup_test COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros_startup.py)
  set_tests_properties(navigation_ros_startup_test PROPERTIES TIMEOUT 30
    ENVIRONMENT "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp;ROS_LOG_DIR=/tmp/go2-nav-startup-logs;CYCLONEDDS_URI=<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"lo\"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address=\"127.0.0.1\"/></Peers></Discovery></Domain></CycloneDDS>")
endif()
ament_package()
