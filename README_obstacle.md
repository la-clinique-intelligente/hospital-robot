# 🤖 Obstacle Avoidance Module

Standalone ROS2 node that reads LIDAR data and publishes velocity commands
to avoid obstacles. Works with **any robot** that provides `/scan` and accepts `/cmd_vel`.

---

## How it works

| Situation | Behaviour |
|-----------|-----------|
| Front clear (> 0.5 m) | Move forward at **1.0 m/s** |
| Obstacle < 0.5 m ahead | Turn **toward the side with more free space** at 0.6 rad/s |

The front cone is ±30°. Left/right decision is made by comparing average
free distance in the ±30°–±90° arcs.

---

## Files

```
obstacle_avoidance_module/
├── obstacle_avoider.py   ← the node
└── README.md             ← this file
```

---

## Requirements

- ROS2 (Humble / Iron / Jazzy)
- Python 3.8+
- `sensor_msgs`, `geometry_msgs` (standard ROS2 packages – already installed)

---

## Run it

### Option A – direct Python (quickest)

```bash
# 1. Source your ROS2 workspace
source /opt/ros/humble/setup.bash
source ~/Desktop/ROS2_project_BACKUP/install/setup.bash   # if needed

# 2. Run the node
python3 obstacle_avoider.py
```

### Option B – copy into a ROS2 package

```bash
# Copy the script into an existing package's scripts/ folder
cp obstacle_avoider.py ~/ros2_ws/src/<your_pkg>/scripts/
chmod +x ~/ros2_ws/src/<your_pkg>/scripts/obstacle_avoider.py

# Add the install rule to CMakeLists.txt (or setup.py for ament_python):
#   install(PROGRAMS scripts/obstacle_avoider.py DESTINATION lib/<your_pkg>)

colcon build --packages-select <your_pkg>
source install/setup.bash
ros2 run <your_pkg> obstacle_avoider
```

### Quick smoke-test (no real robot needed)

```bash
# Terminal 1 – publish fake LIDAR data (obstacle 0.3 m ahead)
ros2 topic pub /scan sensor_msgs/msg/LaserScan \
  "{header: {frame_id: 'laser'}, angle_min: -3.14, angle_max: 3.14,
    angle_increment: 0.01, range_min: 0.1, range_max: 10.0,
    ranges: [0.3]}" --once

# Terminal 2 – watch cmd_vel output
ros2 topic echo /cmd_vel
```

---

## Tunable parameters (top of the script)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `FORWARD_SPEED` | `1.0` m/s | Linear speed when clear |
| `TURN_SPEED` | `0.6` rad/s | Rotation speed when avoiding |
| `STOP_DIST` | `0.5` m | Obstacle trigger distance |
| `FRONT_ANGLE` | `30` ° | Half-width of front detection cone |
| `SIDE_ANGLE` | `60` ° | Extra arc used for turn direction decision |

---

## Integration roadmap (OmniBot)

- [ ] Tune `STOP_DIST` and `TURN_SPEED` for OmniBot's mecanum kinematics  
- [ ] Add strafing (`linear.y`) to exploit omnidirectional movement  
- [ ] Merge into `omnibot_navigation` package  
- [ ] Replace hard-coded thresholds with ROS2 parameters (`declare_parameter`)
