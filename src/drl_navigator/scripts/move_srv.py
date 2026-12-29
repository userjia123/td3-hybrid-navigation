#!/usr/bin/env python3
"""ROS service wrapper for the trained 2D-LiDAR TD3 actor."""

import hashlib
import os
import sys

import numpy as np
import rospy
import tf
import torch
import torch.nn as nn
import torch.nn.functional as F
from geometry_msgs.msg import Twist

from drl_navigator.srv import srvmsgs, srvmsgsResponse


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from car_srvenv import RealCar  # noqa: E402


class Actor(nn.Module):
    def __init__(self, state_dim, action_dim):
        super().__init__()
        # Keep checkpoint key names compatible with the original implementation.
        self.layer_1 = nn.Linear(state_dim, 800)
        self.layer_2 = nn.Linear(800, 600)
        self.layer_3 = nn.Linear(600, action_dim)

    def forward(self, state):
        state = F.relu(self.layer_1(state))
        state = F.relu(self.layer_2(state))
        return torch.tanh(self.layer_3(state))


class TD3Policy:
    def __init__(self, state_dim, action_dim, model_path):
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.actor = Actor(state_dim, action_dim).to(self.device)
        state_dict = torch.load(model_path, map_location=self.device)
        self.actor.load_state_dict(state_dict)
        self.actor.eval()

        with open(model_path, "rb") as model_file:
            digest = hashlib.sha256(model_file.read()).hexdigest()
        rospy.loginfo("Loaded TD3 actor %s (sha256=%s)", model_path, digest)

    def get_action(self, state):
        state_tensor = torch.as_tensor(
            np.asarray(state, dtype=np.float32), device=self.device
        ).unsqueeze(0)
        with torch.no_grad():
            action = self.actor(state_tensor).squeeze(0).cpu().numpy()
        return np.clip(action, -1.0, 1.0)


def handle_request(request):
    try:
        state, target_reached, collision, min_laser = car.get_states(request)
    except (
        RuntimeError,
        tf.Exception,
        tf.LookupException,
        tf.ConnectivityException,
        tf.ExtrapolationException,
    ) as exc:
        rospy.logwarn_throttle(1.0, "TD3 observation unavailable: %s", exc)
        return srvmsgsResponse(0.0, 0.0)

    if target_reached:
        return srvmsgsResponse(-1.0, -1.0)
    if collision:
        rospy.logwarn_throttle(
            0.5, "Collision risk detected, min_laser=%.3f", min_laser
        )
        return srvmsgsResponse(-2.0, -2.0)

    action = policy.get_action(state)
    linear_velocity = ((float(action[0]) + 1.0) * 0.5) * max_linear_velocity
    angular_velocity = float(action[1]) * max_angular_velocity
    # Only actual neural-network predictions appear on this diagnostic topic.
    if policy_cmd.get_num_connections():
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = linear_velocity, angular_velocity
        policy_cmd.publish(cmd)
    return srvmsgsResponse(linear_velocity, angular_velocity)


if __name__ == "__main__":
    rospy.init_node("drl_service")
    environment_dim = int(rospy.get_param("~environment_dim", 20))
    max_linear_velocity = float(rospy.get_param("~max_linear_velocity", 0.4))
    max_angular_velocity = float(rospy.get_param("~max_angular_velocity", 0.6))
    default_model = os.path.join(SCRIPT_DIR, "models", "TD3_lidar_actor.pth")
    model_path = os.path.abspath(rospy.get_param("~model_path", default_model))

    if not os.path.isfile(model_path):
        raise FileNotFoundError(
            "2D-LiDAR TD3 actor not found: {}. Retrain before enabling DRL mode."
            .format(model_path)
        )

    car = RealCar(environment_dim)
    policy = TD3Policy(environment_dim + 4, 2, model_path)
    policy_cmd = rospy.Publisher("~policy_cmd", Twist, queue_size=5)
    server = rospy.Service("DRLforSpeed", srvmsgs, handle_request)
    rospy.loginfo("DRLforSpeed service is ready")
    rospy.spin()
