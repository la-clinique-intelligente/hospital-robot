#!/usr/bin/env python3
"""
hand_tracker.py
---------------
Standalone ROS2 node that detects hand gestures via webcam (MediaPipe + OpenCV)
and publishes robot velocity commands or arm commands.

Gesture → Command mapping
  ✋ Open hand (5 fingers)  → Move FORWARD   (/cmd_vel  linear.x = +0.5)
  ✊ Fist      (0 fingers)  → STOP           (/cmd_vel  all zeros)
  ☝ 1 finger               → Turn LEFT      (/cmd_vel  angular.z = +0.5)
  ✌ 2 fingers              → Turn RIGHT     (/cmd_vel  angular.z = -0.5)
  🤙 3 fingers              → Move BACKWARD  (/cmd_vel  linear.x = -0.5)
  🖐 4 fingers              → Arm OPEN       (/arm_command  data = "open")
  👍 Thumb only             → Arm CLOSE      (/arm_command  data = "close")

Topics published:
  /cmd_vel      geometry_msgs/Twist
  /arm_command  std_msgs/String

Requirements:
  pip install mediapipe opencv-python
  (ROS2 Humble/Iron/Jazzy + rclpy)

Usage:
  python3 hand_tracker.py
  python3 hand_tracker.py --camera 1     # use camera index 1
  python3 hand_tracker.py --no-display   # headless / SSH mode
"""

import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

try:
    import cv2
except ImportError:
    sys.exit('❌ OpenCV not found. Run:  pip install opencv-python')

try:
    import mediapipe as mp
except ImportError:
    sys.exit('❌ MediaPipe not found. Run:  pip install mediapipe')


# ── constants ──────────────────────────────────────────────────────────────────
LINEAR_SPEED  = 0.5   # m/s
ANGULAR_SPEED = 0.5   # rad/s

# MediaPipe landmark indices for finger tips and MCP joints
FINGER_TIPS  = [4, 8, 12, 16, 20]   # thumb, index, middle, ring, pinky
FINGER_MCPS  = [2, 5,  9, 13, 17]   # corresponding base knuckles
# ──────────────────────────────────────────────────────────────────────────────


def _count_fingers(hand_landmarks) -> int:
    """
    Count how many fingers are extended.
    Uses a simple tip-vs-MCP height comparison; works for both hands.
    """
    lm = hand_landmarks.landmark
    count = 0

    # Thumb: compare x-axis (tip to the right of IP joint for right hand)
    if lm[4].x < lm[3].x:   # right hand; flip condition for left hand detection
        count += 1

    # Other four fingers: tip y < MCP y  (lower y = higher on screen)
    for tip, mcp in zip(FINGER_TIPS[1:], FINGER_MCPS[1:]):
        if lm[tip].y < lm[mcp].y:
            count += 1

    return count


def _classify_gesture(hand_landmarks) -> str:
    """Map finger count to a gesture label."""
    n = _count_fingers(hand_landmarks)
    mapping = {
        0: 'STOP',
        1: 'TURN_LEFT',
        2: 'TURN_RIGHT',
        3: 'BACKWARD',
        4: 'ARM_OPEN',
        5: 'FORWARD',
    }
    # Thumb-only check (thumb up, all others folded) → ARM_CLOSE
    lm = hand_landmarks.landmark
    thumb_up   = lm[4].y < lm[3].y < lm[2].y   # thumb extended upward
    others_closed = all(
        lm[tip].y > lm[mcp].y
        for tip, mcp in zip(FINGER_TIPS[1:], FINGER_MCPS[1:])
    )
    if thumb_up and others_closed:
        return 'ARM_CLOSE'

    return mapping.get(n, 'STOP')


class HandTracker(Node):

    def __init__(self, camera_index: int = 0, display: bool = True):
        super().__init__('hand_tracker')

        self.cmd_pub = self.create_publisher(Twist,  '/cmd_vel',     10)
        self.arm_pub = self.create_publisher(String, '/arm_command', 10)

        self._display = display
        self._cap     = cv2.VideoCapture(camera_index)
        if not self._cap.isOpened():
            self.get_logger().error(f'Cannot open camera {camera_index}')
            raise RuntimeError('Camera not available')

        self._mp_hands  = mp.solutions.hands
        self._hands     = self._mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.6,
        )
        self._mp_draw   = mp.solutions.drawing_utils

        # Timer drives the capture loop at ~30 Hz
        self._timer = self.create_timer(1.0 / 30.0, self._process_frame)
        self.get_logger().info('HandTracker started  |  press Ctrl-C to stop')

    # ──────────────────────────────────────────────────────────────────────────
    def _process_frame(self):
        ret, frame = self._cap.read()
        if not ret:
            self.get_logger().warn('Frame capture failed – skipping')
            return

        # Mirror + convert for MediaPipe
        frame  = cv2.flip(frame, 1)
        rgb    = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = self._hands.process(rgb)

        gesture = 'STOP'

        if result.multi_hand_landmarks:
            for hand_lm in result.multi_hand_landmarks:
                if self._display:
                    self._mp_draw.draw_landmarks(
                        frame, hand_lm, self._mp_hands.HAND_CONNECTIONS)
                gesture = _classify_gesture(hand_lm)

        self._publish(gesture)

        if self._display:
            self._draw_hud(frame, gesture)
            cv2.imshow('HandTracker – OmniBot', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                raise KeyboardInterrupt

    # ──────────────────────────────────────────────────────────────────────────
    def _publish(self, gesture: str):
        twist = Twist()
        arm   = None

        if gesture == 'FORWARD':
            twist.linear.x = LINEAR_SPEED
        elif gesture == 'BACKWARD':
            twist.linear.x = -LINEAR_SPEED
        elif gesture == 'TURN_LEFT':
            twist.angular.z = ANGULAR_SPEED
        elif gesture == 'TURN_RIGHT':
            twist.angular.z = -ANGULAR_SPEED
        elif gesture == 'ARM_OPEN':
            arm = 'open'
        elif gesture == 'ARM_CLOSE':
            arm = 'close'
        # STOP → all zeros (default Twist)

        self.cmd_pub.publish(twist)
        if arm:
            msg      = String()
            msg.data = arm
            self.arm_pub.publish(msg)

        self.get_logger().debug(f'Gesture: {gesture}')

    # ──────────────────────────────────────────────────────────────────────────
    @staticmethod
    def _draw_hud(frame, gesture: str):
        colour_map = {
            'FORWARD':    (0, 255, 0),
            'BACKWARD':   (0, 165, 255),
            'TURN_LEFT':  (255, 255, 0),
            'TURN_RIGHT': (255, 200, 0),
            'STOP':       (0, 0, 255),
            'ARM_OPEN':   (255, 0, 255),
            'ARM_CLOSE':  (200, 0, 200),
        }
        colour = colour_map.get(gesture, (255, 255, 255))
        cv2.putText(frame, f'Gesture: {gesture}', (20, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, colour, 3)
        cv2.putText(frame, 'Press Q to quit', (20, frame.shape[0] - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 180, 180), 1)

    # ──────────────────────────────────────────────────────────────────────────
    def destroy_node(self):
        self._hands.close()
        self._cap.release()
        if self._display:
            cv2.destroyAllWindows()
        super().destroy_node()


# ──────────────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description='Hand Tracker ROS2 node')
    parser.add_argument('--camera',     type=int,  default=0,
                        help='Camera device index (default: 0)')
    parser.add_argument('--no-display', action='store_true',
                        help='Disable OpenCV window (headless/SSH mode)')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = HandTracker(camera_index=args.camera, display=not args.no_display)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = Twist()
        node.cmd_pub.publish(stop)
        node.get_logger().info('Stopped – robot halted.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
