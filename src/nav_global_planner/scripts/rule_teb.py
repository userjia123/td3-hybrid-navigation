#!/usr/bin/env python3
"""Pass through or stop TEB commands. Only use navigation topics for decisions."""
import json
import math
import threading

import numpy as np
import rospy
import tf
from actionlib_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from teb_guidance import Route, Supervisor
from teb_guidance.learned import GuideActor, LearnedSupervisor


def transform(listener, target, source, stamp):
    xyz, q = listener.lookupTransform(target, source, stamp)
    angle = tf.transformations.euler_from_quaternion(q)[2]
    c, s = math.cos(angle), math.sin(angle)
    return np.array(xyz[:2]), np.array([[c, -s], [s, c]]), angle


class RuleNode:
    def __init__(self):
        self.policy = None
        if rospy.get_param("~td3_guidance", False):
            self.policy = GuideActor(rospy.get_param("~guide_model"),
                                     rospy.get_param("~guide_noise", 0.),
                                     rospy.get_param("~guide_seed", 0))
            rospy.loginfo("Loaded TD3 guide %s", self.policy.digest)
        self.tf = tf.TransformListener()
        self.lock = threading.Lock()
        self.rule = self.scan = self.goal = None
        self.live = np.empty((0, 2))
        self.valid_until = self.cmd_until = 0.
        self.last_scan = None
        self.enabled = False
        self.state = None
        self.output = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.guide = rospy.Publisher("/move_base/TebLocalPlannerROS/via_points",
                                     Path, queue_size=1)
        self.info = rospy.Publisher("~decision", String, queue_size=10)
        rospy.Subscriber("/move_base/current_goal", PoseStamped, self.on_goal, queue_size=1)
        rospy.Subscriber("/move_base/status", GoalStatusArray, self.on_status, queue_size=1)
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self.on_plan, queue_size=2)
        rospy.Subscriber("/scan", LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber("~teb_cmd", Twist, self.on_command, queue_size=1)
        rospy.on_shutdown(self.stop)
        self.timer = rospy.Timer(rospy.Duration(.04), self.tick)

    def stop(self):
        self.output.publish(Twist())
        self.publish_points([])

    def reset(self):
        self.enabled = False
        self.rule = None
        self.valid_until = 0.
        self.stop()

    def on_goal(self, msg):
        with self.lock:
            self.reset()
            self.goal = msg.pose.position

    def on_status(self, msg):
        if msg.status_list and msg.status_list[-1].status in (2, 3, 4, 5, 8, 9):
            with self.lock:
                if self.rule is not None:
                    self.reset()

    def on_plan(self, msg):
        if msg.header.frame_id.lstrip("/") != "map" or len(msg.poses) < 2:
            return
        xy = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        with self.lock:
            if self.goal and np.linalg.norm(xy[-1]-[self.goal.x, self.goal.y]) > .30:
                return
            if self.rule is None:
                try:
                    route = Route(xy)
                    self.rule = (LearnedSupervisor(route, self.policy)
                                 if self.policy is not None else Supervisor(route))
                except ValueError:
                    return
            self.live = xy

    def on_scan(self, scan):
        self.scan = scan

    def on_command(self, cmd):
        now = rospy.get_time()
        with self.lock:
            self.cmd_until = now + .25
            if self.enabled and now <= self.valid_until:
                self.output.publish(cmd)
            else:
                self.output.publish(Twist())

    def publish_points(self, points):
        path = Path()
        # TEB reads XY values in the local costmap frame without applying TF.
        path.header.frame_id = "odom"
        path.header.stamp = rospy.Time.now()
        for x, y in points:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.w = 1.
            path.poses.append(p)
        self.guide.publish(path)

    def report(self, state, **info):
        if self.state != state:
            rospy.loginfo("Rule TEB: %s -> %s", self.state, state)
            self.state = state
        self.info.publish(String(data=json.dumps(dict(state=state, **info))))

    def tick(self, event):
        now = rospy.get_time()
        scan = self.scan
        with self.lock:
            if now > min(self.valid_until, self.cmd_until):
                self.output.publish(Twist())
            if scan is None or scan.header.stamp == self.last_scan:
                return
            stamp = scan.header.stamp
            self.last_scan = stamp
            rule = self.rule
            live = self.live
            if rule is None:
                self.report("IDLE")
                return
        try:
            if not (0 <= (rospy.Time.now()-stamp).to_sec() < .30):
                raise ValueError("stale scan")
            self.tf.waitForTransform("map", scan.header.frame_id, stamp, rospy.Duration(.08))
            origin, rot, _ = transform(self.tf, "map", scan.header.frame_id, stamp)
            base, _, yaw = transform(self.tf, "map", "base_footprint", stamp)
            offset, to_odom, _ = transform(self.tf, "odom", "map", stamp)
            rays = np.array(scan.ranges)
            mask = np.isfinite(rays) & (rays >= scan.range_min) & (rays <= scan.range_max)
            if mask.sum() < 8:
                raise ValueError("insufficient laser returns")
            angles = scan.angle_min + np.nonzero(mask)[0] * scan.angle_increment
            local = np.column_stack((np.cos(angles), np.sin(angles))) * rays[mask, None]
            points = local @ rot.T + origin
        except (tf.Exception, ValueError) as exc:
            with self.lock:
                self.enabled = False
                self.stop()
                self.report("HOLD", reason=str(exc))
            return

        try:
            rule.update(stamp.to_sec(), (*base, yaw), points, live)
        except (FloatingPointError, ValueError) as exc:
            with self.lock:
                self.enabled = False
                self.stop()
                self.report("HOLD", reason=str(exc))
            return
        via = [to_odom @ p + offset for p in rule.via_points()]
        with self.lock:
            if self.rule is not rule:
                return
            self.publish_points(via)
            self.valid_until = stamp.to_sec() + .35
            self.enabled = rule.state != "YIELD"
            if not self.enabled:
                self.output.publish(Twist())
            info = {}
            if self.policy is not None:
                info.update(guide_sha256=self.policy.digest, policy=rule.sample)
            self.report(rule.state, progress=rule.progress, error=rule.error,
                        heading=rule.angle, block=rule.block, lateral_speed=rule.speed,
                        side=rule.side, count=len(via), stamp=stamp.to_sec(), **info)


if __name__ == "__main__":
    rospy.init_node("rule_teb")
    node = RuleNode()
    rospy.spin()
