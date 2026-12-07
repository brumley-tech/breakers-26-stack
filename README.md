# 🦾 LIMIT BREAKERS — Robotics Dojo Challenge 2026

**Limit Breakers** built an autonomous waste-sorting robot for the **Robotics Dojo 2026 competition**. The robot maps a plywood gamefield, localises itself, recognises the type of waste it has to deal with, and drives a full mission course on its own: loading stations, ramps, a gate and moving obstacles, then the offload stations.

It is a **ROS 2 Jazzy** system split across three machines that talk over DDS:

| Machine | Job |
|---|---|
| 🍓 **Raspberry Pi** (on the robot) | Motor control, odometry, lidar, camera, IMU fusion |
| 💻 **Laptop** (base station) | SLAM, Nav2, waste detection (YOLO), mission behaviour tree |
| 🔌 **Arduino Uno** (motor brain) | Wheel PID, encoders and MPU6050 IMU over serial |

---

## 🌿 Repository map — one repo, three branches

| Branch | What lives there | Runs on |
|---|---|---|
| [`pi`](https://github.com/brumley-tech/breakers-26-stack/tree/pi) (default) | ROS 2 packages for the robot: hardware interface, lidar, camera, launch files | Raspberry Pi |
| [`breakerpc`](https://github.com/brumley-tech/breakers-26-stack/tree/breakerpc) | Robot description, SLAM and Nav2 config, maps, waypoints, mission script | Laptop |
| [`ros_bridge_with_imu`](https://github.com/brumley-tech/breakers-26-stack/tree/ros_bridge_with_imu) | Arduino firmware: motor PID, encoders, MPU6050 | Arduino Uno |

Every branch carries this same README, so wherever you land you can see the whole system.

---

## 🔧 Hardware

| Part | Details |
|---|---|
| Compute | Raspberry Pi (Ubuntu) on the robot, HP EliteBook laptop (Ubuntu 24.04) as base station |
| Microcontroller | Arduino Uno R3 over USB serial at **57600 baud** |
| Drive | 4-wheel skid-steer, 96 mm wheels, 12 V metal-geared DC motors with encoders |
| Motor drivers | Two L298N modules, one per side, plus an L293D to offload the relays |
| Sensors | SLLIDAR A1 lidar • MPU6050 IMU (I2C 0x68) • wheel encoders on A0–A3 • Pi camera |
| Actuators | Camera servo • pump and vacuum relays |

---

## 🚀 Node launch summary

### On the Raspberry Pi — robot side

| # | What | Command |
|---|---|---|
| 1️⃣ | Robot core: ros2_control, diff drive, IMU, twist_mux | `ros2 launch assembly_description launch_robot.launch.py` |
| 2️⃣ | Lidar | `ros2 launch sllidar_ros2 sllidar_a1_launch.py frame_id:=laser_link` |
| 3️⃣ | EKF sensor fusion | `ros2 launch assembly_description ekf_launch.py` |
| 4️⃣ | Camera stream | `ros2 launch robot_launcher robot_stack.launch.py` |

### On the laptop — base station

| # | What | Command |
|---|---|---|
| 1️⃣ | Mapping (slam_toolbox) | `ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/breakers_26_ws/src/assembly_description/config/mapper_params_online_async.yaml use_sim_time:=false` |
| 2️⃣ | Keyboard teleop | `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diff_cont/cmd_vel -p stamped:=true` |
| 3️⃣ | Save a map | `ros2 run nav2_map_server map_saver_cli -f ~/breakers_26_ws/maps/my_map` |
| 4️⃣ | Localisation + navigation (Nav2) | `ros2 launch nav2_bringup bringup_launch.py map:=$HOME/breakers_26_ws/competition/map_12.yaml.yaml params_file:=$HOME/breakers_26_ws/competition/nav2_params.yaml use_sim_time:=false` |
| 5️⃣ | Waste detector (YOLO) | `python3 ~/detector_node.py` |
| 6️⃣ | Autonomous mission | `python3 mission.py` |

---

## 🧭 Sensor fusion

The robot's odometry comes from an **EKF** (`robot_localization`, 20 Hz, 2D mode) on the Pi:

- **Wheel odometry** `/diff_cont/odom` supplies forward speed only
- **IMU** `/imu_broad/imu` supplies yaw rate only
- Output: `/odometry/filtered`, which Nav2 and slam_toolbox both use

Skid-steer wheels slip when turning, so we trust the gyro for rotation and the encoders for distance.

---

## 🧪 Lessons learned on the real robot

- **Gyro drift fixed.** The MPU6050's Z-axis bias made the map spin. The `diffdrive_arduino` driver now averages 300 stationary samples at start-up and subtracts the bias. A stationary test went from drifting **-74° to about -0.1°** over 70 seconds.
- **Stop lag traced to firmware.** The PID loop interval was computed as `5000 / PID_RATE` instead of `1000 / PID_RATE`, so the robot reacted five times too slowly. Fixed, and a separate faster deceleration step was added.
- **In-place spins** stalled under PID, so the firmware has a spin override: when the wheels get opposite commands, it drives at a fixed PWM instead.
- **Device names.** The Arduino appears as `/dev/ttyACM0` and the lidar as `/dev/ttyUSB0`, but `ros2_control.xacro` expects `/dev/arduino`. Add a udev symlink or edit the `device` parameter.

---

## 🗺️ Navigation tuning

Nav2 runs on the laptop with parameters trimmed for a small robot and a small arena:

| Subsystem | Setting | Why |
|---|---|---|
| Controller | **MPPI**, differential-drive model, tuned speed and acceleration limits | Smooth motion, handles tight bays |
| Local costmap | 2 × 2 m rolling window, 0.08 m resolution, obstacle layer only | Light CPU load |
| Global costmap | Static map + inflation only | Fast planning on a known gamefield |
| "Thin" inflation | Small robot radius and inflation radius, high cost-scaling | Lets the robot fit through narrow bays |
| AMCL | 500–1000 particles, 40 beams | Stable pose without heavy load |

The working parameters are in `competition/nav2_params.yaml` on the `breakerpc` branch.

---

## 🤖 Autonomy — behaviour-tree mission

`mission.py` is a **py_trees** behaviour tree that drives the whole course without a single manual goal. It sends 21 waypoints (picked on the saved map with `pick_waypoints.py`) to Nav2's `navigate_to_pose` action.

| Stage | What happens |
|---|---|
| 1️⃣ Start | Robot is placed at the start zone |
| 2️⃣ Waste detection | Camera + YOLO classify the waste: **metal**, **organic** or **plastic** (`/detections/class`) |
| 3️⃣ Loading | Drive to the matching bay: 🔴 red = metallic, 🟢 green = organic, 🔵 blue = plastic |
| 4️⃣ Field | Cross the arena, avoid obstacles the judges place |
| 5️⃣ Ramps and gate | Climb both ramps, pass the gate when the judges open it |
| 6️⃣ Offload | Deliver to the matching offload station (1 → 9, 2 → 8, 3 → 7) |

---

## 🎮 Simulation

The robot also runs in **Gazebo Sim** on a model of the gamefield:

```bash
ros2 launch assembly_description sim.launch.py world:=gamefield x:=-2.53 y:=0.52 z:=0.09 yaw:=1
```

The full walkthrough (SLAM in simulation, teleop, saving maps) is in [`SIMULATION.md`](https://github.com/brumley-tech/breakers-26-stack/blob/breakerpc/SIMULATION.md) on the `breakerpc` branch. The arena world comes from [roboticsdojo/gazebo_ignition_fortress](https://github.com/roboticsdojo/gazebo_ignition_fortress), which is not copied here.

---

## 📁 What's in each branch

```
pi/                                  breakerpc/                      ros_bridge_with_imu/
├── assembly_description/            ├── src/                        └── ROSArduinoBridge/
├── diffdrive_arduino/               │   ├── assembly_description/       ├── ROSArduinoBridge.ino
├── diffdrive_arduino_msgs/          │   └── breakers_description/       ├── diff_controller.h
├── robot_launcher/                  ├── competition/  (map_12, Nav2,    ├── motor_driver.h / .ino
├── image_throttle/                  │                  waypoints)       ├── encoder_driver.h / .ino
├── servo_control/                   ├── maps/                           ├── imu_driver.h / .cpp
├── camera_ros/                      ├── config/                         └── commands.h
├── sllidar_ros2/ rplidar_ros/       ├── mission.py
├── serial/                          ├── pick_waypoints.py
└── extras/                          └── SIMULATION.md
```

---

## 🛠️ Setup

### Laptop (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions git \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-bringup ros-jazzy-robot-localization \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-twist-mux \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-ros-gz-sim ros-jazzy-py-trees-ros
git clone -b breakerpc https://github.com/brumley-tech/breakers-26-stack.git ~/breakers_26_ws
cd ~/breakers_26_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Raspberry Pi

```bash
mkdir -p ~/breakers_26_ws
git clone -b pi https://github.com/brumley-tech/breakers-26-stack.git ~/breakers_26_ws/src
cd ~/breakers_26_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### Arduino

Open `ROSArduinoBridge/ROSArduinoBridge.ino` from the `ros_bridge_with_imu` branch in the Arduino IDE, select the Uno and upload. Keep every file in that folder together.

### Network

Put this in `~/.bashrc` on both the Pi and the laptop, then reopen the terminal:

```bash
export ROS_DOMAIN_ID=42
```

---

## 🙏 Credits

| Who | For |
|---|---|
| **Patrick Goebel** | Original [`ros_arduino_bridge`](https://github.com/hbrobotics/ros_arduino_bridge) |
| **Josh Newans** | ROS Arduino bridge adaptation, `diffdrive_arduino` and `articubot_one` |
| **Limit Breakers 2025** | [breakers_ws](https://github.com/Nathan-bot-design/breakers_ws), the base our Arduino bridge and mission tree grew from |
| **Christian Rauch** | [`camera_ros`](https://github.com/christianrauch/camera_ros), commit `73bc59749f453cd2ddc5dc25f49a1dedf4415f13`, with our patch to `src/ParameterHandler.cpp` in `extras/camera_ros_ParameterHandler.patch` |
| **Slamtec** | `rplidar_ros` and `sllidar_ros2` lidar drivers |
| **wjwwood** | `serial` library |
| **Michelle Fiona** | Gazebo gamefield simulation project (linked, not copied) |
| **Ultralytics** | YOLO used for waste detection |
| **Robotics Dojo** | The competition and its organisers |

**Developers:** the Limit Breakers team, 2026.
