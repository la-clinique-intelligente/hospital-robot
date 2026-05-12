#!/usr/bin/env python3
"""
obstacle_avoider.py
--------------------
Standalone ROS2 obstacle avoidance node for any differential or omnidirectional robot.

Behaviour:
  - Moves forward at 1.0 m/s when the path is clear.
  - Turns in place when an obstacle is detected closer than STOP_DIST (0.5 m).
  - Chooses the turn direction based on which side has more free space.

Topics:
  Subscribed : /scan  (sensor_msgs/LaserScan)
  Published  : /cmd_vel (geometry_msgs/Twist)

Usage:
  ros2 run <your_pkg> obstacle_avoider        # if installed as a node
  python3 obstacle_avoider.py                 # direct run (ensure ROS2 is sourced)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math


# ── tuneable parameters ────────────────────────────────────────────────────────
FORWARD_SPEED  = 1.0   # m/s  – linear.x when path is clear
TURN_SPEED     = 0.6   # rad/s – angular.z when avoiding
STOP_DIST      = 0.5   # m    – obstacle threshold (front cone)
FRONT_ANGLE    = 30    # deg  – half-width of "front cone" checked for obstacles
SIDE_ANGLE     = 60    # deg  – half-width of left/right region used for turn decision
# ──────────────────────────────────────────────────────────────────────────────


def _safe_min(ranges, start_idx, end_idx, max_range=10.0):
    """Return the minimum valid range in a slice, ignoring NaN/Inf."""
    window = ranges[start_idx:end_idx]
    valid  = [r for r in window if math.isfinite(r) and r > 0.01]
    return min(valid) if valid else max_range


class ObstacleAvoider(Node):

    def __init__(self):
        super().__init__('obstacle_avoider')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_callback, 10)

        self.get_logger().info(
            f'ObstacleAvoider ready  |  forward={FORWARD_SPEED} m/s  '
            f'stop_dist={STOP_DIST} m  front_cone=±{FRONT_ANGLE}°')

    # ──────────────────────────────────────────────────────────────────────────
    def _scan_callback(self, msg: LaserScan):
        total   = len(msg.ranges)
        if total == 0:
            return

        def deg_to_idx(deg):
            rad = math.radians(deg)
            idx = int((rad - msg.angle_min) / msg.angle_increment)
            return max(0, min(idx, total - 1))

        # Indices for front cone (centred at 0°)
        # LaserScan angle_min is usually -π; 0° is the forward direction.
        front_left  = deg_to_idx(-FRONT_ANGLE)
        front_right = deg_to_idx( FRONT_ANGLE)

        # Indices for left and right side regions
        left_near   = deg_to_idx( FRONT_ANGLE)
        left_far    = deg_to_idx( FRONT_ANGLE + SIDE_ANGLE)
        right_near  = deg_to_idx(-(FRONT_ANGLE + SIDE_ANGLE))
        right_far   = deg_to_idx(-FRONT_ANGLE)

        front_dist = _safe_min(msg.ranges, front_left,  front_right + 1)
        left_dist  = _safe_min(msg.ranges, left_near,   left_far  + 1)
        right_dist = _safe_min(msg.ranges, right_near,  right_far + 1)

        twist = Twist()

        if front_dist < STOP_DIST:
            # Obstacle ahead – turn toward the side with more space
            if left_dist >= right_dist:
                twist.angular.z =  TURN_SPEED   # turn left (CCW)
                direction = 'LEFT'
            else:
                twist.angular.z = -TURN_SPEED   # turn right (CW)
                direction = 'RIGHT'

            self.get_logger().info(
                f'⚠ Obstacle {front_dist:.2f} m  → turning {direction}  '
                f'(left={left_dist:.2f} m  right={right_dist:.2f} m)')
        else:
            # Path is clear – go straight
            twist.linear.x = FORWARD_SPEED
            self.get_logger().debug(f'✓ Clear  front={front_dist:.2f} m')

        self.cmd_pub.publish(twist)


# ──────────────────────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop the robot before exiting
        stop = Twist()
        node.cmd_pub.publish(stop)
        node.get_logger().info('Node stopped – robot halted.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
