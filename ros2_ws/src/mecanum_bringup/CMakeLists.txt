cmake_minimum_required(VERSION 3.8)
project(mecanum_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/mujoco_mcu_sim.py
  scripts/cmd_vel_stamper.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
