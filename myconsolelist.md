




xdg-open docs/field-planner.html        # 本机
python3 -m http.server 8000 --directory docs   # 想用平板/手机看



python3 scripts/path-follow.py --calibrate --speed 0.26 --log /tmp/pf-$(date +%H%M).csv
python3 scripts/judge-run.py /tmp/pf-2235.csv --speed 0.26



# 0) 清上一轮
pkill -x gzclient; pkill -x gzserver

# 1) 起仿真（无 GUI，planar 底盘）
source src/gps_sim/scripts/sim_env.sh; ./src/gps_sim/scripts/run_sim.sh \
  gui:=false odom_topic:=/odom_map motion_model:=planar \
  spawn_x:=0.35 spawn_y:=0.35 spawn_yaw:=0.0

# 2) 跑纯跟踪节点
source src/gps_sim/scripts/sim_env.sh; for i in $(seq 1 120); do \
  ros2 topic list 2>/dev/null | grep -qx /clock && break; sleep 0.5; done; sleep 2; \
  ros2 run gps_sim pp_traj_test --ros-args -p use_sim_time:=true \
  -p odom_topic:=/odom_map -p path:=a45 \
  -p start_x:=0.35 -p start_y:=0.35 -p start_yaw:=0.0

# 3) 监控面板
source src/gps_sim/scripts/sim_env.sh; sleep 6; ./src/gps_sim/scripts/pp_test_gui.py





source /opt/ros/humble/setup.bash
source /home/w/ws_livox/install/setup.bash      # 必须先 livox 再 fastlio
source /home/w/fastlio/install/setup.bash

ros2 launch livox_ros_driver2 msg_MID360_launch.py                       # 终端 A
ros2 launch fast_lio mapping.launch.py \
  config_path:=$HOME/projects/projects/gps_ws/config config_file:=fastlio_mid360.yaml   # 终端 B

scripts/clearance.py --frames 60 --out /tmp/clearance.png                # 先看四周
scripts/calib-speed.py --dry-run
scripts/calib-speed.py --bursts 20,40,60 --secs 3 --live
scripts/calib-wz.py --live --bursts 0,50,-50,0 --secs 2
scripts/calib-wz.py --live --bursts 50,-50,100,-100,150 --secs 3


# lanfangfangzhen

./src/gps_sim/scripts/run_path.sh \
  "10.65,0.35 10.65,1.00 10.65,1.45 10.20,1.45 9.65,1.45 9.25,1.45 9.25,1.90"

