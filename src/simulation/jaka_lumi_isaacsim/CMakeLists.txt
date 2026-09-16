cmake_minimum_required(VERSION 3.5)
project(jaka_lumi_isaacsim)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)

install(DIRECTORY
  scripts
  launch
  config
  DESTINATION share/${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  scripts/run_isaacsim.py
  scripts/open_isaacsim_stage.py
  scripts/isaacsim_moveit.py
  scripts/pick_place_scene.py
  scripts/data_collector.py
  scripts/check_gr00t_dataset.py
  scripts/convert_gr00t_dataset.py
  scripts/auto_record_trajectory.py
  scripts/capture_and_record_trajectory.py
  scripts/gr00t_policy_client.py
  scripts/gr00t_zmq_policy_adapter.py
  scripts/trajectory_controller.py
  scripts/scripted_trajectory.py
  scripts/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
