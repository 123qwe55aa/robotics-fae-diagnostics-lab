#!/usr/bin/env bash
set -eo pipefail
LAB="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
source "$LAB/install/setup.bash"

stop_all() {
  pkill -f "fae_sim_bot/(robot_sim|customer_ctrl|rogue_pub)" 2>/dev/null || true
  pkill -f "robot_sim|customer_ctrl|rogue_pub" 2>/dev/null || true
  ros2 daemon stop >/dev/null 2>&1 || true; sleep 0.5
}

case "${1:-help}" in
  healthy)
    stop_all
    echo "[healthy] Starting robot_sim_base + customer_nav_ctrl (all normal, Domain 0)"
    ros2 run fae_sim_bot robot_sim >/tmp/fae_sim.log 2>&1 &
    ros2 run fae_sim_bot customer_ctrl >/tmp/fae_ctrl.log 2>&1 &
    sleep 1
    echo "Running! Logs: /tmp/fae_sim.log, /tmp/fae_ctrl.log"
    ;;
  case1)
    stop_all
    echo "[case1] Ticket: Customer sees /scan in topic list, but customer_nav_ctrl gets NO data!"
    ros2 run fae_sim_bot robot_sim >/tmp/fae_sim.log 2>&1 &
    ros2 run fae_sim_bot customer_ctrl --ros-args -p scan_qos_reliable:=true >/tmp/fae_ctrl.log 2>&1 &
    sleep 1
    echo "Running! Diagnose with a second shell. Logs: /tmp/fae_ctrl.log"
    ;;
  case2)
    stop_all
    echo "[case2] Ticket: Robot stutters and refuses to move smoothly!"
    ros2 run fae_sim_bot robot_sim >/tmp/fae_sim.log 2>&1 &
    ros2 run fae_sim_bot customer_ctrl >/tmp/fae_ctrl.log 2>&1 &
    ros2 run fae_sim_bot rogue_pub >/tmp/fae_rogue.log 2>&1 &
    sleep 1
    echo "Running! Diagnose with ros2 topic info /cmd_vel -v"
    ;;
  case3)
    stop_all
    echo "[case3] Ticket: RViz/navigation fails to look up transform odom -> base_link!"
    ros2 run fae_sim_bot robot_sim --ros-args -p publish_tf:=false >/tmp/fae_sim.log 2>&1 &
    ros2 run fae_sim_bot customer_ctrl >/tmp/fae_ctrl.log 2>&1 &
    sleep 1
    echo "Running! Diagnose with tf2_echo / view_frames"
    ;;
  case4)
    stop_all
    echo "[case4] Ticket: Robot is running on site, but customer terminal sees NO nodes/topics!"
    ROS_DOMAIN_ID=42 ros2 run fae_sim_bot robot_sim >/tmp/fae_sim.log 2>&1 &
    ROS_DOMAIN_ID=42 ros2 run fae_sim_bot customer_ctrl >/tmp/fae_ctrl.log 2>&1 &
    sleep 1
    echo "Running! Try ros2 node list in your default shell first."
    ;;
  case5)
    stop_all
    echo "[case5] Ticket: Lidar feels laggy and controller stopped moving; record a bag to inspect!"
    ros2 run fae_sim_bot robot_sim --ros-args -p scan_hz:=1.5 -p inject_bad_scan:=true >/tmp/fae_sim.log 2>&1 &
    ros2 run fae_sim_bot customer_ctrl >/tmp/fae_ctrl.log 2>&1 &
    sleep 1
    echo "Running! Diagnose with ros2 topic hz /scan, echo, and ros2 bag record"
    ;;
  stop)
    stop_all
    echo "Stopped all fae_sim_bot nodes."
    ;;
  *)
    echo "Usage: $0 {healthy|case1|case2|case3|case4|case5|stop}"
    ;;
esac
