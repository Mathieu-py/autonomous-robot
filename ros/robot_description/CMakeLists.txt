cmake_minimum_required(VERSION 3.16)
project(robot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
# The simulator's exact LiDAR and start pose, for sim.launch.py, kept with the
# other tools.
set(TOOLS ${CMAKE_CURRENT_SOURCE_DIR}/../../tools)
install(PROGRAMS ${TOOLS}/exact_scan.py ${TOOLS}/start_pose.py DESTINATION lib/${PROJECT_NAME})
install(FILES ${TOOLS}/add_box.py ${TOOLS}/odom_drive.py DESTINATION lib/${PROJECT_NAME})

ament_package()
