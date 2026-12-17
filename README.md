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

**Optional arguments:**
```bash
# For simulation (Gazebo):
ros2 launch trajectory_follower robot.launch.py use_sim_time:=true
```

---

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

**What this does:**
- **trajectory_generator**: Generates parametric paths
  - Publishes: `/trajectory` (nav_msgs/Path)
  - Publishes: `/trajectory_markers` (visualization)
- **pure_pursuit_controller**: Follows the path
  - Subscribes: `/trajectory`, `/odom`
  - Publishes: `/cmd_vel` (geometry_msgs/Twist)

---

## Configuration and Tuning

### Trajectory Parameters

**File**: `src/trajectory_follower/config/trajectory_params.yaml`

**Key parameters:**
```yaml
trajectory_type: "circle"      # Which path to generate
sampling_distance: 0.05        # Waypoint spacing (meters)
frame_id: "odom"               # Coordinate frame
publish_rate: 1.0              # Path republish rate (Hz)

# Circle example:
circle_radius: 0.80            # Circle size (meters)
circle_center_x: 0.80          # Forward offset (meters)
circle_center_y: -0.10         # Lateral offset (meters)
```

**To change trajectory shape:** Edit the relevant section in `trajectory_params.yaml` and relaunch.

---

### Pure Pursuit Controller Parameters

**File**: `src/trajectory_follower/config/pure_pursuit_params.yaml`

**Key tuning parameters:**

```yaml
# Control frequency
controller_frequency: 20.0           # Hz (higher = smoother but more CPU)

# Lookahead distance (most important parameter)
lookahead_distance: 0.5              # meters (increase for smoother, wider turns)
min_lookahead_distance: 0.3          # Lower bound
max_lookahead_distance: 1.0          # Upper bound

# Velocity settings
desired_linear_velocity: 0.3         # Target speed (m/s)
min_linear_velocity: 0.05            # Minimum speed
max_linear_velocity: 0.5             # Maximum speed
max_angular_velocity: 2.0            # Maximum rotation speed (rad/s)

# Speed regulation on curves
regulate_speed_on_curves: true       # Slow down on sharp turns
curvature_slow_down_factor: 0.5      # 0.1=gentle, 2.0=aggressive

# Goal detection
goal_tolerance: 0.2                  # Distance to consider goal reached (meters)
```

**Tuning Tips:**

| Want to... | Adjust this... | Direction |
|-----------|---------------|-----------|
| Follow path more precisely | `lookahead_distance` | Decrease |
| Make turns smoother | `lookahead_distance` | Increase |
| Go faster | `desired_linear_velocity` | Increase |
| Slow down on sharp turns | `curvature_slow_down_factor` | Increase |
| Make goal detection stricter | `goal_tolerance` | Decrease |

**Parameter Presets:**

```yaml
# SLOW & PRECISE:
desired_linear_velocity: 0.2
lookahead_distance: 0.4
curvature_slow_down_factor: 1.0

# FAST & SMOOTH:
desired_linear_velocity: 0.5
lookahead_distance: 0.8
curvature_slow_down_factor: 0.3

# TIGHT TURNS:
desired_linear_velocity: 0.25
lookahead_distance: 0.3
curvature_slow_down_factor: 1.5
```

---

## ROS Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/joint_states` | sensor_msgs/JointState | Wheel encoder data from ESP32 |
| `/odom` | nav_msgs/Odometry | Robot odometry from encoders |
| `/cmd_vel` | geometry_msgs/Twist | Velocity commands to robot |
| `/trajectory` | nav_msgs/Path | Generated trajectory path |
| `/trajectory_markers` | visualization_msgs/MarkerArray | Path visualization |

---

## Visualization in RViz

```bash
rviz2
```

**Add these displays:**
1. **RobotModel**: Shows URDF visualization
   - Fixed Frame: `odom`
2. **Path**: Shows trajectory
   - Topic: `/trajectory`
3. **Odometry**: Shows robot pose
   - Topic: `/odom`
4. **MarkerArray**: Shows trajectory visualization
   - Topic: `/trajectory_markers`
5. **TF**: Shows coordinate frame transforms

---

## Troubleshooting

### ESP32 won't connect to micro-ROS agent

**Check:**
1. WiFi SSID and password are correct in Arduino code
2. Computer IP address is correct (use `hostname -I`)
3. ESP32 and computer are on the same network
4. Micro-ROS agent is running: `ROS_DOMAIN_ID=25 ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6`
5. Check Arduino Serial Monitor for connection messages

### Robot doesn't follow path

**Check:**
1. Micro-ROS agent is running and ESP32 is connected
2. `robot.launch.py` is running (odometry)
3. `pure_pursuit.launch.py` is running (controller)
4. Verify topics with: `ros2 topic list` and `ros2 topic echo /cmd_vel`
5. Check that `/odom` is being published: `ros2 topic hz /odom`

### Path following is inaccurate

**Try:**
1. **Decrease** `lookahead_distance` in `pure_pursuit_params.yaml` (e.g., 0.3)
2. **Enable** `regulate_speed_on_curves: true`
3. **Decrease** `desired_linear_velocity` (e.g., 0.2 m/s)
4. **Increase** `curvature_slow_down_factor` (e.g., 1.0)

### Robot is too slow/jerky

**Try:**
1. **Increase** `controller_frequency` in `pure_pursuit_params.yaml` (e.g., 30.0)
2. **Increase** `desired_linear_velocity` (e.g., 0.5)
3. **Increase** `lookahead_distance` for smoother motion

### No trajectory visible

**Check:**
1. Trajectory generator is publishing: `ros2 topic hz /trajectory`
2. In RViz, add Path display with topic `/trajectory`
3. Set Fixed Frame to `odom` in RViz

---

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
ROS_DOMAIN_ID=25 ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6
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

## Project Structure

```
trajectory_follower/
├── config/
│   ├── pure_pursuit_params.yaml      # Controller tuning parameters
│   └── trajectory_params.yaml        # Trajectory generation parameters
├── launch/
│   ├── robot.launch.py               # Robot state publisher + odometry
│   └── pure_pursuit.launch.py        # Trajectory generator + controller
├── scripts/
│   ├── joint_states_to_odom.py       # Encoder to odometry converter
│   ├── pure_pursuit_controller.py    # Pure pursuit path follower
│   └── trajectory_generator.py       # Parametric path generator
├── micro_ros_ino_code/
│   └── trajectory_follower_cmd_vel_subs_joint_state_publis_full_code.ino
├── urdf/
│   └── trajectory_follower.urdf.xacro
└── meshes/
    └── *.STL (robot 3D models)
```

---

## License

[Add your license here]

## Authors

[Add authors here]
