cmake_minimum_required(VERSION 3.16)
project(robot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/scan_restamp.py scripts/start_pose.py
        DESTINATION lib/${PROJECT_NAME})
# The simulator's LiDAR shares its map code with the tools.
set(TOOLS ${CMAKE_CURRENT_SOURCE_DIR}/../../tools)
install(PROGRAMS ${TOOLS}/simulated_lidar.py DESTINATION lib/${PROJECT_NAME})
install(FILES ${TOOLS}/add_box.py ${TOOLS}/map_files.py ${TOOLS}/odom_drive.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
