# Limit Breakers: Robotics Dojo 2026

Software for our 2026 competition robot (skid-steer base, Raspberry Pi, Arduino, lidar, camera, MPU6050 IMU).

The code is split across three branches of this repository. Each branch carries this same README.

| Branch | What it holds | Runs on |
|---|---|---|
| `pi` (default) | ROS 2 packages for the robot: hardware interface, camera, lidar, launch files | Raspberry Pi |
| `breakerpc` | Robot description, SLAM and Nav2 config, maps, waypoint and mission scripts | Laptop |
| `ros_bridge_with_imu` | Arduino firmware: motor PID, wheel encoders, MPU6050 IMU over serial | Arduino |

## Branch `pi`: Raspberry Pi side

Packages (copy them into the `src/` folder of a ROS 2 workspace):

- `diffdrive_arduino`, `diffdrive_arduino_msgs`: ros2_control hardware interface that talks to the Arduino
- `assembly_description`: robot URDF and meshes
- `robot_launcher`: launch files (`robot_stack.launch.py`)
- `image_throttle`, `servo_control`: camera throttling and servo node
- `camera_ros`, `rplidar_ros`, `sllidar_ros2`, `serial`: third-party drivers (see Credits)
- `extras/`: camera patch, backup configs and a robot check script

```bash
mkdir -p ~/breakers_26_ws/src
git clone -b pi https://github.com/brumley-tech/breakers-26-stack.git ~/breakers_26_ws/src
cd ~/breakers_26_ws
colcon build
source install/setup.bash
ros2 launch robot_launcher robot_stack.launch.py
```

Platform: Raspberry Pi running Ubuntu with ROS 2 Jazzy (TODO: confirm the Pi runs Jazzy too).

## Branch `breakerpc`: laptop side

- `src/assembly_description`, `src/breakers_description`: robot model, launch files, SLAM and Nav2 configuration
- `maps/`, `competition/`: gamefield maps, Nav2 parameters and picked waypoints
- `config/`: controller and EKF configuration
- `mission.py`, `pick_waypoints.py`, `visual_drive.py`, `gyro_check.py`: mission and testing tools

```bash
git clone -b breakerpc https://github.com/brumley-tech/breakers-26-stack.git ~/breakers_26_ws
cd ~/breakers_26_ws
colcon build
source install/setup.bash
```

ROS 2 Jazzy and Gazebo Sim. See `SIMULATION.md` for the full gamefield SLAM simulation guide. In short, run these in three terminals, in order (each after `source /opt/ros/jazzy/setup.bash` and `source ~/breakers_26_ws/install/setup.bash`):

```bash
# Terminal 1: simulation
ros2 launch assembly_description sim.launch.py world:=gamefield x:=-2.53 y:=0.52 z:=0.09 yaw:=1

# Terminal 2: SLAM (wait for "Registering sensor")
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/breakers_26_ws/src/assembly_description/config/mapper_params_online_async.yaml

# Terminal 3: teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.3
```

Nav2 and mission commands: TODO.

Simulation: we used the gamefield world from [roboticsdojo/gazebo_ignition_fortress](https://github.com/roboticsdojo/gazebo_ignition_fortress), which is not copied here.

## Branch `ros_bridge_with_imu`: Arduino firmware

- Receives motor commands over serial at 57600 baud and returns encoder counts
- Reads an MPU6050 IMU over I2C (address 0x68)
- Encoder pins: left on PC3/PC2, right on PC1/PC0
- Board: TODO (Arduino Uno or Nano). Motor driver: TODO.

Open `ROSArduinoBridge/ROSArduinoBridge.ino` in the Arduino IDE and upload. Keep all files in that folder together.

## Credits

- Arduino bridge: based on `ros_arduino_bridge` by Patrick Goebel, adapted by Josh Newans, and built on last year's team repository [Nathan-bot-design/breakers_ws](https://github.com/Nathan-bot-design/breakers_ws), with our own changes to the PID and motor driver code.
- `camera_ros` by Christian Rauch (https://github.com/christianrauch/camera_ros), commit `73bc59749f453cd2ddc5dc25f49a1dedf4415f13`, with a local change to `src/ParameterHandler.cpp` (patch in `extras/camera_ros_ParameterHandler.patch`).
- `rplidar_ros` and `sllidar_ros2` by Slamtec; `serial` by wjwwood.
- `assembly_description`: shared team code (TODO: add contributor credit once agreed).

## Team

Limit Breakers, Robotics Dojo 2026.
