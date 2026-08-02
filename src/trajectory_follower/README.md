# Trajectory Follower

Mathematical trajectory following using Nav2 Controller Server.

## Quick Start

```bash
# Terminal 1: Launch simulated robot
ros2 launch bumperbot_bringup simulated_robot.launch.py

# Terminal 2: Launch trajectory follower
ros2 launch trajectory_follower trajectory_follower.launch.py trajectory_type:=circle
```

## Trajectory Types

- `line` - Straight line (default)
- `circle` - Circular path
- `ellipse` - Elliptical path
- `polynomial` - Polynomial curve
- `sinusoidal` - Sine wave
- `bezier` - Bézier curve
- `cubic_spline` - Cubic spline

## How It Works

1. **trajectory_generator** - Generates mathematical paths, publishes to `/trajectory`
2. **follow_path_client** - Subscribes to `/trajectory`, sends to controller via action
3. **controller_server** - Nav2 RPP controller follows the path, publishes `/cmd_vel`
4. **cmd_vel_relay** - Converts Twist → TwistStamped for diff_drive_controller

## Key Concepts

### Path vs Plan
- `/trajectory` - Full generated mathematical path
- `/received_global_plan` - Active forward-looking portion (pruned by controller)

### Why Forward-Only Paths?
Closed shapes (circle/ellipse) must start at robot position and go forward. Controller prunes poses behind the robot or too far ahead.

### Topic Remapping
- Controller reads odometry from `/bumperbot_controller/odom`
- Publishes velocity as Twist to `/cmd_vel`
- Relay converts to TwistStamped for `/bumperbot_controller/cmd_vel`

## Common Issues

**Robot doesn't move:**
- Check `/trajectory` is publishing: `ros2 topic hz /trajectory`
- Check controller has odometry: `ros2 param get /controller_server odom_topic`
- Verify no duplicate nodes: `ros2 node list | grep trajectory`

**"Resulting plan has 0 poses":**
- Path is behind robot or transform failed
- Ensure trajectory starts at robot's current position

**Completes too early:**
- Closed loops had duplicate start/end points (fixed)
- Check goal tolerance in `controller_server.yaml`

## Configuration

Edit `config/trajectory_params.yaml` for trajectory shape parameters.
Edit `config/controller_server.yaml` for controller behavior.
