#!/usr/bin/env bash
# 智慧餐厅课程：ROS-TCP-Endpoint (Unity <-> ROS2 桥接)，默认端口 12100、域 45
# 部署位置：虚拟机 ~/start_ros_tcp_endpoint.sh
# 用法：chmod +x ~/start_ros_tcp_endpoint.sh && ~/start_ros_tcp_endpoint.sh
#      可覆盖：ROS_DOMAIN_ID=45 ROS_TCP_PORT=12100 ~/start_ros_tcp_endpoint.sh
set -e
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  source "$HOME/ros2_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-45}"
PORT="${ROS_TCP_PORT:-12100}"
echo "[ros-tcp-endpoint] ROS_DOMAIN_ID=$ROS_DOMAIN_ID  ROS_TCP_PORT=$PORT"
exec ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_TCP_PORT:=$PORT
