cmake_minimum_required(VERSION 3.10)
project(gps_sim)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

install(DIRECTORY launch urdf world config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/demo_drive.py
  scripts/sim_env.sh
  scripts/run_sim.sh
  DESTINATION lib/${PROJECT_NAME}
)

# 直接复用 gps 包里未改动的 PurePursuit / Sensor，跑 Gps_node.cpp 的 tst_path_1
set(GPS_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../gps/src")

add_executable(pp_path_driver
  src/pp_path_driver.cpp
  ${GPS_SRC}/Nav/PurePursuit.cpp
  ${GPS_SRC}/Sensor/Sensor.cpp
)
target_include_directories(pp_path_driver PRIVATE ${GPS_SRC})
ament_target_dependencies(pp_path_driver
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
)
install(TARGETS pp_path_driver
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
