# 🖐 Hand Tracking Module

Standalone ROS2 node that uses your **webcam + MediaPipe** to detect hand gestures
and publish robot commands in real time. Works with any ROS2 robot.

---

## Gesture → Command table

| Gesture | Fingers | Topic | Action |
|---------|---------|-------|--------|
| ✋ Open hand | 5 | `/cmd_vel` | Move **FORWARD** 0.5 m/s |
| ✊ Fist | 0 | `/cmd_vel` | **STOP** |
| ☝ One finger | 1 | `/cmd_vel` | Turn **LEFT** 0.5 rad/s |
| ✌ Two fingers | 2 | `/cmd_vel` | Turn **RIGHT** 0.5 rad/s |
| 🤙 Three fingers | 3 | `/cmd_vel` | Move **BACKWARD** 0.5 m/s |
| 🖐 Four fingers | 4 | `/arm_command` | Arm **OPEN** |
| 👍 Thumb only | – | `/arm_command` | Arm **CLOSE** |

---

## Files

```
hand_tracking_module/
├── hand_tracker.py   ← the node
└── README.md         ← this file
```

---

## Installation

### 1. ROS2 (Humble / Iron / Jazzy)

```bash
sudo apt update && sudo apt install -y ros-humble-desktop python3-pip
```

### 2. Python dependencies

```bash
pip install mediapipe opencv-python
```

> **Verify** your installation:
> ```bash
> python3 -c "import mediapipe, cv2; print('OK')"
> ```

---

## Run it

```bash
# Source ROS2
source /opt/ros/humble/setup.bash

# Basic run (camera 0, window shown)
python3 hand_tracker.py

# Use a different camera
python3 hand_tracker.py --camera 1

# Headless / SSH mode (no display window)
python3 hand_tracker.py --no-display
```

Press **Q** in the OpenCV window, or **Ctrl-C** in the terminal, to stop.

---

## Quick smoke-test (no robot needed)

```bash
# Terminal 1 – run the tracker
python3 hand_tracker.py

# Terminal 2 – watch the velocity commands
ros2 topic echo /cmd_vel

# Terminal 3 – watch arm commands
ros2 topic echo /arm_command
```

Show an open hand to the camera → you should see `linear.x: 0.5` on `/cmd_vel`.

---

## Troubleshooting

| Problem | Fix |
|---------|-----|
| `Camera not available` | Check `ls /dev/video*`; try `--camera 1` |
| Poor detection | Improve lighting; keep hand 30–60 cm from camera |
| `mediapipe` import error | `pip install --upgrade mediapipe` |
| No display on headless server | Use `--no-display`; set `DISPLAY=:0` for remote X11 |

---

## Integration roadmap (OmniBot)

- [ ] Tune speeds (`LINEAR_SPEED`, `ANGULAR_SPEED`) to OmniBot's mecanum limits  
- [ ] Add strafing gesture (e.g. hand tilt left/right → `linear.y`)  
- [ ] Subscribe to `/arm_command` in OmniBot's arm controller node  
- [ ] Add two-hand support (one hand = base, other hand = arm)  
- [ ] Replace hard-coded values with ROS2 parameters
