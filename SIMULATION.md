# Breakers 26 - Gamefield SLAM Simulation

ROS 2 Jazzy + Gazebo Sim. Mapping the gamefield with slam_toolbox, an IMU and an EKF.

## Install dependencies

    sudo apt update
    sudo apt install ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-nav2-map-server ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro

## Build (clone to ~/breakers_26_ws)

    git clone <REPO_URL> ~/breakers_26_ws
    cd ~/breakers_26_ws
    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install
    source install/setup.bash

## Run (3 terminals, in this order)

Terminal 1 - simulation (wait for Gazebo and RViz):

    source /opt/ros/jazzy/setup.bash
    source ~/breakers_26_ws/install/setup.bash
    ros2 launch assembly_description sim.launch.py world:=gamefield x:=-2.53 y:=0.52 z:=0.09 yaw:=1.5708

Terminal 2 - SLAM (wait for "Registering sensor"):

    source /opt/ros/jazzy/setup.bash
    source ~/breakers_26_ws/install/setup.bash
    ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/breakers_26_ws/src/assembly_description/config/mapper_params_online_async.yaml use_sim_time:=true

Terminal 3 - teleop:

    source /opt/ros/jazzy/setup.bash
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.3

## Driving tips

Drive slowly with short key taps, stop 2 seconds after each turn, avoid spinning in place.

## Save a map

    ros2 run nav2_map_server map_saver_cli -f ~/breakers_26_ws/maps/gamefield_sim

## Status

The flat arena maps cleanly. The raised zone has not been tested yet.