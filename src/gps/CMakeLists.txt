cmake_minimum_required(VERSION 3.10)
project(gps)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)


# ---- gps_node：旧行为树节点，已移出编译链（2026-12-13 用户确认：完全放弃）----
# 为什么移出：
#   1) 它与 Gps_node.cpp（大写 G）是两条并行实现，同仓两个 main 必然互相漂移；
#   2) 它的源列表一直缺 src/Chassis/SerialChassis.cpp（src/gps_node.cpp 里却
#      #include "Chassis/SerialChassis.hpp"），于是整包构建在这里链接失败 →
#      colcon 的 install 阶段永不执行 → install/ 里的 gps_pp_test 一直是旧二进制，
#      跑测时静默使用旧代码。
# 现在本包唯一可执行目标是 gps_pp_test。
# src/gps_node.cpp 与 tree.xml 保留在磁盘上，**只作只读参考，不参与任何构建**。
# 需要复活时：补回 add_executable(gps_node …)/ament_target_dependencies/
# target_link_libraries/install(TARGETS)，并还原下面两个 find_package。

# find_package(behaviortree_cpp REQUIRED)   # 只有旧 gps_node 用，已停用
# find_package(ament_index_cpp REQUIRED)    # 只有旧 gps_node 用，已停用

#本地库文件
add_library(SerialPort STATIC
src/SerialPort/usart.cpp
)
target_include_directories(SerialPort PUBLIC
src
src/SerialPort
)

# ---- src/Test/ 已移出编译链 ------------------------------------------------
# TestChassis.cpp 里有一份与 SerialChassis.cpp 逐行重复的 encode()。
# 两份实现同时参与编译，等于给协议留了两个真值源：改一处另一处就漂。
# 现在协议的唯一实现是 src/Chassis/SerialChassis.cpp。
# 目录保留在磁盘上仅供查阅，如需重新编译请用 scripts/build-test.sh。


# ---- Gps_node.cpp：Pure Pursuit 最简测试（独立 main，不影响上面的 gps_node）----
# 用法：ros2 run gps gps_pp_test
# 只依赖 rclcpp / nav_msgs / sensor_msgs，不拉 behaviortree
add_executable(gps_pp_test
  src/Gps_node.cpp
  src/Nav/PurePursuit.cpp
  src/Sensor/Sensor.cpp
  src/Chassis/SerialChassis.cpp
)
target_include_directories(gps_pp_test PRIVATE
  src
  src/Chassis          # SerialChassis.hpp 里用的是 "ChassisMsg.hpp" 这种相对 include
)
ament_target_dependencies(gps_pp_test
  rclcpp
  nav_msgs
  sensor_msgs
)
target_link_libraries(gps_pp_test SerialPort)

# ---- xbox_node：Xbox 手柄直控底盘独立节点（默认 live:=false 只打印不发帧）----
# 用法：ros2 run gps xbox_node --ros-args -p live:=false
add_executable(xbox_node
  src/XboxController/xbox_node.cpp
  src/Chassis/SerialChassis.cpp
)
target_include_directories(xbox_node PRIVATE
  src
  src/Chassis
)
ament_target_dependencies(xbox_node
  rclcpp
  sensor_msgs
)
target_link_libraries(xbox_node SerialPort)

install(TARGETS
  gps_pp_test
  xbox_node
  DESTINATION lib/${PROJECT_NAME}
)

# tree.xml / new_tree.xml：旧行为树节点的数据文件，随旧目标一起停用（2026-12-13）。
# 两份 .xml 仍在 src/gps/ 下受版本控制，可供查阅；不再 install 到 share。
# 将来若恢复行为树节点，这里要同步补回 install(FILES … DESTINATION share/${PROJECT_NAME})。
# Install launch files
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
