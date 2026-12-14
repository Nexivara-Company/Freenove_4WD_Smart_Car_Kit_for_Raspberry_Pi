cmake_minimum_required(VERSION 3.8)
project(mecanum_description)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Generate the MuJoCo model from the same dimensions file the URDF reads.
set(MJCF_OUT ${CMAKE_CURRENT_BINARY_DIR}/mecanum.xml)
add_custom_command(
  OUTPUT ${MJCF_OUT}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_mjcf.py
          ${CMAKE_CURRENT_SOURCE_DIR}/config/dimensions.yaml ${MJCF_OUT}
  DEPENDS scripts/generate_mjcf.py config/dimensions.yaml
  COMMENT "Generating MuJoCo model from dimensions.yaml"
)
add_custom_target(generate_mjcf ALL DEPENDS ${MJCF_OUT})

install(DIRECTORY config urdf launch DESTINATION share/${PROJECT_NAME})
install(FILES ${MJCF_OUT} DESTINATION share/${PROJECT_NAME}/mjcf)
install(PROGRAMS scripts/generate_mjcf.py DESTINATION lib/${PROJECT_NAME})

ament_package()
