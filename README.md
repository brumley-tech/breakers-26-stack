# 🦾 LIMIT BREAKERS — Robotics Dojo Challenge 2026

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 24.04">
  <img src="https://img.shields.io/badge/Raspberry_Pi-4-A22846?logo=raspberrypi&logoColor=white" alt="Raspberry Pi 4">
  <img src="https://img.shields.io/badge/Arduino-Uno-00878F?logo=arduino&logoColor=white" alt="Arduino Uno">
  <img src="https://img.shields.io/badge/YOLO-11n-5B4BDB" alt="YOLO11n">
</p>

<p align="center">
  <a href="#-the-robot">📸 The robot</a> •
  <a href="#-hardware">🔧 Hardware</a> •
  <a href="#-launch-commands">🚀 Launch</a> •
  <a href="#-problems-we-ran-into">🧪 Problems we ran into</a>
</p>

We are the **Limit Breakers** from Jomo Kenyatta University of Agriculture and Technology (JKUAT). We built an autonomous waste-management robot for the **Robotics Dojo 2026 competition**.

It maps the plywood gamefield and works out where it is. It identifies the waste it has to handle and then drives the whole course by itself: loading stations, ramps, a gate and moving obstacles before finishing at the offloading stations.

Everything runs on **ROS 2 Jazzy**, split into three parts:

| Part | Job |
|---|---|
| 🍓 **Raspberry Pi** (on the robot) | Motor control, odometry, lidar, camera and sensor fusion |
| 💻 **Laptop** (base station) | SLAM, Nav2 navigation, waste detection (YOLO11n) and the mission behaviour tree |
| 🔌 **Arduino Uno** (motor controller) | Wheel PID, encoders and the MPU6050 IMU, talking to the Pi over USB serial |

The Pi and the laptop talk to each other over the network through ROS 2 and its **DDS** (Data Distribution Service) middleware.

---

## 📸 The robot

<p align="center">
  <img src="images/robot-3d.gif" width="600" alt="Our robot's CAD model rotating">
</p>

<table>
  <tr>
    <td align="center"><img src="images/robot-on-table.jpg" width="420"><br><sub>The finished robot</sub></td>
    <td align="center"><img src="images/robot-in-arena.jpg" width="260"><br><sub>On the competition gamefield</sub></td>
  </tr>
</table>

### 🧊 CAD model

<table>
  <tr>
    <td align="center"><img src="images/cad-assembly-1.jpg" width="420"><br><sub>CAD assembly, view 1</sub></td>
    <td align="center"><img src="images/cad-assembly-2.jpg" width="420"><br><sub>CAD assembly, view 2</sub></td>
  </tr>
</table>

The full CAD assembly is available as a STEP file: [ASSEMBLY_V7.stp](https://github.com/brumley-tech/breakers-26-stack/blob/breakerpc/cad/ASSEMBLY_V7.stp) (16 MB, on the `breakerpc` branch). It opens in Fusion, Inventor, FreeCAD and most other CAD tools.

**Interactive 3D view:** open [ASSEMBLY_V7.stl](https://github.com/brumley-tech/breakers-26-stack/blob/breakerpc/cad/ASSEMBLY_V7.stl) on GitHub to rotate and zoom the robot in your browser.

### 📋 Competition poster

<img src="images/poster.jpg" width="500">

---

## 🌿 Repository map

This repository has three branches:

| Branch | What lives there | Runs on |
|---|---|---|
| [`pi`](https://github.com/brumley-tech/breakers-26-stack/tree/pi) (default) | ROS 2 packages for the robot: hardware interface, lidar, camera and launch files | Raspberry Pi |
| [`breakerpc`](https://github.com/brumley-tech/breakers-26-stack/tree/breakerpc) | Robot description, SLAM and Nav2 configuration, maps, waypoints and the mission script | Laptop |
| [`ros_arduino_bridge_with_imu`](https://github.com/brumley-tech/breakers-26-stack/tree/ros_arduino_bridge_with_imu) | Arduino firmware: motor PID, encoders and MPU6050 driver | Arduino Uno |

---

## 🔧 Hardware

| Part | Details |
|---|---|
| Computers | Raspberry Pi 4 running Ubuntu 24.04 on the robot; HP EliteBook laptop running Ubuntu 24.04 as the base station |
| Microcontroller | Arduino Uno R3, connected by USB serial at **57600 baud** |
| Drive | Four-wheel skid-steer base, 96 mm wheels, 12 V metal-geared DC motors with encoders |
| Motor drivers | Two L298N modules (one per side) and an L293D |
| Sensors | SLLIDAR A1 lidar, MPU6050 IMU (I2C address 0x68), wheel encoders on A0–A3, camera |
| Power | Li-Po cells and a 10,000 mAh power bank |
| Size | 29 × 28 × 25 cm |
| Other | Servo, pump relay and vacuum relay |

---

## 🚀 Launch commands

### On the Raspberry Pi (robot side)

| # | What | Command |
|---|---|---|
| 1️⃣ | Robot core: ros2_control, diff drive, IMU and twist_mux | `ros2 launch assembly_description launch_robot.launch.py` |
| 2️⃣ | Lidar | `ros2 launch sllidar_ros2 sllidar_a1_launch.py frame_id:=laser_link` |
| 3️⃣ | EKF sensor fusion | `ros2 launch assembly_description ekf_launch.py` |
| 4️⃣ | Camera stream | `ros2 launch robot_launcher robot_stack.launch.py` |

### On the laptop (base station)

| # | What | Command |
|---|---|---|
| 1️⃣ | Mapping with slam_toolbox | `ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$HOME/breakers_26_ws/src/assembly_description/config/mapper_params_online_async.yaml use_sim_time:=false` |
| 2️⃣ | Keyboard teleop | `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diff_cont/cmd_vel -p stamped:=true` |
| 3️⃣ | Save a map | `ros2 run nav2_map_server map_saver_cli -f ~/breakers_26_ws/maps/my_map` |
| 4️⃣ | Localisation and navigation (Nav2) | `ros2 launch nav2_bringup bringup_launch.py map:=$HOME/breakers_26_ws/competition/map_12.yaml.yaml params_file:=$HOME/breakers_26_ws/competition/nav2_params.yaml use_sim_time:=false` |
| 5️⃣ | Waste detector (YOLO11n) | `python3 detector_node.py` (run it from the folder that holds the script) |
| 6️⃣ | Autonomous mission | `python3 mission.py` |

---

## 🧭 Sensor fusion

The robot's odometry comes from an **EKF** (`robot_localization`, 20 Hz, 2D mode) running on the Pi:

- **Wheel odometry** (`/diff_cont/odom`) supplies forward speed only.
- **IMU** (`/imu_broad/imu`) supplies yaw rate only.
- The output is `/odometry/filtered`, which Nav2 uses.

Our wheels slip when the robot turns so we trust the gyro for rotation and the encoders for distance.

---

## 🧪 Problems we ran into

- **Gyro drift.** The MPU6050's Z-axis bias made the estimated heading drift while the robot stood still. We added a bias offset and then a start-up calibration (300 stationary samples) in `diffdrive_arduino`. In a 70-second stationary test the drift fell from about -74° to about -0.1°.
- **PID timing bug.** The firmware computed the PID interval as `5000 / PID_RATE` instead of `1000 / PID_RATE`, so closed-loop control ran five times too slowly. We fixed it and added a separate, faster deceleration step.
- **In-place spins.** Spins stalled under normal PID control so we added a firmware override that drives at a fixed PWM when the two sides get opposite commands.
- **Device names.** The Arduino appears as `/dev/ttyACM0` and the lidar as `/dev/ttyUSB0`, but `ros2_control.xacro` expects `/dev/arduino`. Add a udev symlink or edit the `device` parameter.

---

## 🗺️ Navigation tuning

We run Nav2 on the laptop with settings trimmed for a small robot in a small arena:

| Subsystem | Setting | Why |
|---|---|---|
| Controller | **MPPI** with a differential-drive model and tuned speed and acceleration limits | Smooth motion and good handling in tight bays |
| Local costmap | 2 × 2 m rolling window, 0.08 m resolution, obstacle layer only | Light CPU load |
| Global costmap | Static map and inflation layer only | Fast planning on a known gamefield |
| Inflation | Small robot radius and inflation radius with high cost scaling | Lets the robot fit through narrow bays |
| AMCL | 500–1000 particles, 40 beams | Stable pose without heavy load |

The working parameters are in `competition/nav2_params.yaml` on the `breakerpc` branch.

---

## 🤖 Autonomy: behaviour-tree mission

`mission.py` runs the whole course so nobody has to click goals. It is a **py_trees** behaviour tree that sends Nav2 21 waypoints that we picked on the saved map with `pick_waypoints.py`.

| Stage | What happens |
|---|---|
| 1️⃣ Start | The robot is placed in the start zone. |
| 2️⃣ Waste detection | The camera and a YOLO11n model classify the waste as **metal**, **organic** or **plastic** (`/detections/class`). |
| 3️⃣ Loading | The robot drives to the matching loading station: 🔴 red = metallic, 🟢 green = organic, 🔵 blue = plastic. |
| 4️⃣ Field | The robot crosses the arena and avoids the obstacles the judges place. |
| 5️⃣ Ramps and gate | The robot climbs both ramps and passes the gate once the judges open it. |
| 6️⃣ Offloading | The robot drives to the matching offloading station (1 → 9, 2 → 8, 3 → 7). |

---

## 🎮 Simulation

The robot also runs in **Gazebo Sim** on a model of the gamefield:

```bash
ros2 launch assembly_description sim.launch.py world:=gamefield x:=-2.53 y:=0.52 z:=0.09 yaw:=1
```

The full walkthrough (SLAM in simulation, teleop and saving maps) is in [`SIMULATION.md`](https://github.com/brumley-tech/breakers-26-stack/blob/breakerpc/SIMULATION.md) on the `breakerpc` branch. The arena world comes from [roboticsdojo/gazebo_ignition_fortress](https://github.com/roboticsdojo/gazebo_ignition_fortress), which is not copied here.

---

## 📁 Branch contents

```
pi/                                  breakerpc/                      ros_arduino_bridge_with_imu/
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

### Laptop (Ubuntu 24.04 with ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions git \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-bringup ros-jazzy-robot-localization \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-twist-mux \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-ros-gz-sim ros-jazzy-py-trees-ros
pip install ultralytics   # only needed for the waste detector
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

Open `ROSArduinoBridge/ROSArduinoBridge.ino` from the `ros_arduino_bridge_with_imu` branch in the Arduino IDE, select the Uno and upload. Keep all the files in that folder together.

### Network

Add this line to `~/.bashrc` on both the Pi and the laptop, then open a new terminal. Both machines must use the same domain ID to see each other's topics.

```bash
export ROS_DOMAIN_ID=42
```

---

## 🙏 Credits

| Who | For |
|---|---|
| **Patrick Goebel** | The original [`ros_arduino_bridge`](https://github.com/hbrobotics/ros_arduino_bridge) |
| **Josh Newans** | The ROS Arduino bridge adaptation, `diffdrive_arduino` and `articubot_one` |
| **Limit Breakers 2025** | [breakers_ws](https://github.com/Nathan-bot-design/breakers_ws), the base our Arduino bridge and mission tree grew from |
| **Christian Rauch** | [`camera_ros`](https://github.com/christianrauch/camera_ros), commit `73bc59749f453cd2ddc5dc25f49a1dedf4415f13`, with our patch to `src/ParameterHandler.cpp` in `extras/camera_ros_ParameterHandler.patch` |
| **Slamtec** | The `rplidar_ros` and `sllidar_ros2` lidar drivers |
| **wjwwood** | The `serial` library |
| **Michelle Fiona** | The Gazebo gamefield simulation project (linked, not copied) |
| **Ultralytics** | The YOLO model framework used for waste detection |
| **Robotics Dojo** | The competition and its organisers |

**Developers:** the Limit Breakers team, 2026.
