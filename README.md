# Trajectory Follower - ROS2 Pure Pursuit Controller

A ROS2 package for differential drive robot path following using pure pursuit algorithm with micro-ROS on ESP32.

## System Overview

This package implements a complete trajectory following system:
- **ESP32 (micro-ROS)**: Motor control, encoder reading, and velocity regulation
- **ROS2 Host**: State estimation, path generation, and pure pursuit control
- **Supported Trajectories**: Line, circle, ellipse, polynomial, sinusoidal, Bézier, cubic spline

---

## Quick Start Guide

### 1. Configure and Upload Arduino Code

**Location**: `src/trajectory_follower/micro_ros_ino_code/trajectory_follower_cmd_vel_subs_joint_state_publis_full_code.ino`

#### Edit WiFi Configuration (Lines 219-224):

```cpp
set_microros_wifi_transports(
  "YOUR_WIFI_SSID",        // Change this to your WiFi SSID
  "YOUR_WIFI_PASSWORD",    // Change this to your WiFi password
  "192.168.1.100",         // Change this to your computer's IP address
  8888                     // Port (keep as 8888)
);
```

**To find your computer's IP address:**
```bash
hostname -I
# or
ip addr show
```

#### Upload to ESP32:
1. Open the `.ino` file in Arduino IDE
2. Select your ESP32 board (Tools → Board)
3. Select the correct COM port (Tools → Port)
4. Click Upload

**Hardware Requirements:**
- ESP32 board
- L298N H-Bridge motor driver
- Two DC motors with encoders (900 ticks/rev)
- Wheel radius: 0.022m, Wheel separation: 0.15m

---

### 2. Launch Micro-ROS Agent

The micro-ROS agent creates a bridge between the ESP32 and ROS2.

**Install (if not already installed):**
```bash
sudo apt install ros-$ROS_DISTRO-micro-ros-agent
```

**Launch the agent:**
```bash
ROS_DOMAIN_ID=25 ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6
```

**Expected output:**
```
[micro_ros_agent] micro-ROS agent UDP4 connection established
```

**Note:** The ESP32 must connect to WiFi and establish connection with the agent. Check the Arduino Serial Monitor for "micro-ROS agent connected!" message.

---

### 3. Launch Robot State Publisher and Odometry Node

This launches the robot's URDF publisher and odometry calculator.

```bash
ros2 launch trajectory_follower robot.launch.py
```

**What this does:**
- **robot_state_publisher**: Publishes robot URDF and static transforms
- **joint_states_to_odom**: Converts wheel encoder data to odometry
  - Subscribes: `/joint_states` (from ESP32)
  - Publishes: `/odom` (nav_msgs/Odometry)
  - Broadcasts: `odom` → `base_link` transform



### 4. Launch Pure Pursuit Controller

This starts the trajectory generator and pure pursuit path follower.

#### Basic Usage:

```bash
# Straight line trajectory (default):
ros2 launch trajectory_follower pure_pursuit.launch.py

# Circular path:
ros2 launch trajectory_follower pure_pursuit.launch.py trajectory_type:=circle

# Elliptical path:
ros2 launch trajectory_follower pure_pursuit.launch.py trajectory_type:=ellipse
```

#### Available Trajectory Types:

| Trajectory Type | Description | Parameter File Section |
|----------------|-------------|----------------------|
| `line` | Straight line | `line_length`, `line_angle` |
| `circle` | Circular path | `circle_radius`, `circle_center_x/y` |
| `ellipse` | Elliptical path | `ellipse_a`, `ellipse_b`, center offsets |
| `polynomial` | Polynomial curve | `poly_coefficients`, `poly_x_end` |
| `sinusoidal` | Sine wave | `sin_amplitude`, `sin_frequency`, `sin_x_end` |
| `bezier` | Bézier curve | `bezier_control_points_x/y` |
| `cubic_spline` | Cubic spline through waypoints | `spline_points_x/y` |

## System Architecture

```
┌─────────────────┐     WiFi UDP      ┌──────────────────┐
│  ESP32          │ ◄────────────────► │  micro-ROS Agent │
│  (Motor Control)│     Port 8888      │  (Bridge)        │
└─────────────────┘    Domain ID 25    └──────────────────┘
        │                                        │
        │ /joint_states                          │
        │                                        ▼
        │                              ┌─────────────────────┐
        │                              │ joint_states_to_odom│
        │                              │ (Odometry)          │
        │                              └─────────────────────┘
        │                                        │
        │                                        │ /odom
        │                                        ▼
        │                              ┌─────────────────────┐
        │                              │ pure_pursuit        │
        │                              │ (Path Follower)     │
        │                              └─────────────────────┘
        │                                        │
        │ /cmd_vel                               │ /trajectory
        └───────────────────────────────────────┘
                                                 ▲
                                                 │
                                      ┌──────────────────────┐
                                      │ trajectory_generator │
                                      │ (Path Planner)       │
                                      └──────────────────────┘
```

---

## Building the Package

```bash
cd /home/ram2/trajectory_follower
colcon build --packages-select trajectory_follower
source install/setup.bash
```

---

## Complete Launch Sequence

**Terminal 1** - Micro-ROS Agent:
```bash
export ROS_DOMAIN_ID=25
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6
```

**Terminal 2** - Robot State:
```bash
ros2 launch trajectory_follower robot.launch.py
```

**Terminal 3** - Path Following:
```bash
ros2 launch trajectory_follower pure_pursuit.launch.py trajectory_type:=circle
```

**Optional Terminal 4** - Visualization:
```bash
rviz2
```

---

