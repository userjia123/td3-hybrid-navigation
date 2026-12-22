#!/usr/bin/env python3
"""Runtime observation encoder for the TD3 local navigation policy.

The preprocessing intentionally mirrors ``TD3/lidar_env.py``: 20 full-circle
LaserScan sectors followed by normalized local-goal distance, bearing, linear
velocity, and angular velocity.
"""

import math
import threading

import numpy as np
import rospy
import tf
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


DEFAULT_GOAL_REACHED_DIST = 0.3
DEFAULT_COLLISION_DIST = 0.25
DEFAULT_MAX_LASER_RANGE = 10.0
DEFAULT_MAX_LINEAR_SPEED = 0.4
DEFAULT_MAX_ANGULAR_SPEED = 0.6


class RealCar:
    """Collect ROS sensor data and encode the policy observation."""

    def __init__(self, environment_dim):
        self.environment_dim = int(environment_dim)
        self.goal_reached_dist = rospy.get_param(
            "~goal_reached_dist", DEFAULT_GOAL_REACHED_DIST
        )
        self.collision_dist = rospy.get_param(
            "~collision_dist", DEFAULT_COLLISION_DIST
        )
        self.max_laser_range = rospy.get_param(
            "~max_laser_range", DEFAULT_MAX_LASER_RANGE
        )
        self.max_linear_speed = rospy.get_param(
            "~max_linear_velocity", DEFAULT_MAX_LINEAR_SPEED
        )
        self.max_angular_speed = rospy.get_param(
            "~max_angular_velocity", DEFAULT_MAX_ANGULAR_SPEED
        )
        self.goal_frame = rospy.get_param("~goal_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        scan_topic = rospy.get_param("~scan_topic", "/scan")
        odom_topic = rospy.get_param("~odom_topic", "/odom")

        self._lock = threading.Lock()
        self._laser_data = np.full(
            self.environment_dim, self.max_laser_range, dtype=np.float32
        )
        self._last_odom = None
        self._has_scan = False
        self._tf_listener = tf.TransformListener()

        self._laser_sub = rospy.Subscriber(
            scan_topic, LaserScan, self._laser_callback, queue_size=1
        )
        self._odom_sub = rospy.Subscriber(
            odom_topic, Odometry, self._odom_callback, queue_size=1
        )

    def _laser_callback(self, msg):
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return

        valid_max = min(float(msg.range_max), self.max_laser_range)
        ranges = np.where(np.isfinite(ranges), ranges, valid_max)
        ranges = np.clip(ranges, float(msg.range_min), valid_max)

        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
        sector_indices = np.floor(
            (angles + math.pi) * self.environment_dim / (2.0 * math.pi)
        ).astype(np.int32)
        sector_indices = np.clip(sector_indices, 0, self.environment_dim - 1)

        sector_minima = np.full(
            self.environment_dim, self.max_laser_range, dtype=np.float32
        )
        np.minimum.at(sector_minima, sector_indices, ranges)

        with self._lock:
            self._laser_data = sector_minima
            self._has_scan = True

    def _odom_callback(self, msg):
        with self._lock:
            self._last_odom = msg

    def _goal_in_base_frame(self, goal_x, goal_y):
        goal = PointStamped()
        goal.header.frame_id = self.goal_frame
        goal.header.stamp = rospy.Time(0)
        goal.point.x = goal_x
        goal.point.y = goal_y

        # The standalone controller already sends the rejoin point in base coordinates.
        if self.goal_frame == self.base_frame:
            return goal

        self._tf_listener.waitForTransform(
            self.base_frame,
            self.goal_frame,
            rospy.Time(0),
            rospy.Duration(0.15),
        )
        return self._tf_listener.transformPoint(self.base_frame, goal)

    def get_states(self, request):
        with self._lock:
            if not self._has_scan or self._last_odom is None:
                raise RuntimeError("LaserScan or odometry data is not ready")
            laser_raw = self._laser_data.copy()
            odom = self._last_odom

        local_goal = self._goal_in_base_frame(request.goal_x, request.goal_y)
        distance = math.hypot(local_goal.point.x, local_goal.point.y)
        theta = math.atan2(local_goal.point.y, local_goal.point.x)

        laser_state = np.clip(
            laser_raw / self.max_laser_range, 0.0, 1.0
        )
        linear_velocity = odom.twist.twist.linear.x
        angular_velocity = odom.twist.twist.angular.z
        robot_state = np.asarray(
            [
                distance / 10.0,
                theta / math.pi,
                linear_velocity / self.max_linear_speed,
                angular_velocity / self.max_angular_speed,
            ],
            dtype=np.float32,
        )

        target_reached = distance < self.goal_reached_dist
        min_laser = float(np.min(laser_raw))
        collision = min_laser < self.collision_dist
        state = np.concatenate((laser_state, robot_state)).astype(np.float32)
        return state, target_reached, collision, min_laser

    # Compatibility with the original service wrapper.
    def GetStates(self, request):
        return self.get_states(request)
