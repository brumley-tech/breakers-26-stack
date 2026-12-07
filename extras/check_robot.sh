#!/bin/bash
source ~/breakers_26_ws/install/setup.bash
echo "== Nodes =="
nodes=$(ros2 node list 2>/dev/null)
for n in /controller_manager /robot_state_publisher /twist_mux /twist_stamper /diff_cont /joint_broad /imu_broad; do
  if echo "$nodes" | grep -qx "$n"; then echo "OK       $n"; else echo "MISSING  $n"; fi
done
echo; echo "== Controllers =="
ros2 control list_controllers
echo; echo "== Hardware =="
ros2 control list_hardware_components
echo; echo "== Key topics =="
ros2 topic list | grep -E "joint_states|imu|odom|cmd_vel|^/tf"
