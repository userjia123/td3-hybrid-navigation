#!/usr/bin/env python3
"""Run one isolated Gazebo crossing trial. Source scripts/setup_env.sh first."""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import time

import rospy
import tf
from actionlib_msgs.msg import GoalStatusArray
from gazebo_msgs.msg import ContactsState, ModelState, ModelStates
from gazebo_msgs.srv import SetModelState, SpawnModel
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as Plan
from rosgraph import Master
from rosgraph.masterapi import Error as MasterError
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

HERE = Path(__file__).resolve().parent
ACTOR = HERE.parent / "src/drl_navigator/scripts/models/TD3_lidar_actor.pth"
X, Y, GOAL = 2.45, 0.90, 3.60


def isolate():
    # Never send a goal, motion command or shutdown request to an existing master.
    os.environ.pop("ROS_HOSTNAME", None)
    os.environ["ROS_IP"] = os.environ["GAZEBO_IP"] = "127.0.0.1"
    with socket.socket() as ros, socket.socket() as gz:
        for sock, name in [(ros, "ROS_MASTER_URI"), (gz, "GAZEBO_MASTER_URI")]:
            sock.bind(("127.0.0.1", 0))
            os.environ[name] = "http://127.0.0.1:{}".format(sock.getsockname()[1])


def distance(x, y, path):
    """Distance in map coordinates to the first plan's polyline."""
    best = math.inf
    for (a, b), (c, d) in zip(path, path[1:]):
        u, v = c - a, d - b
        k = ((x-a)*u + (y-b)*v) / max(1e-12, u*u + v*v)
        k = min(1, max(0, k))
        best = min(best, math.hypot(x-a-k*u, y-b-k*v))
    return best


def trial(args, launch):
    hybrid = args.mode in ("drl", "guarded")
    obstacle_x = X + args.start_x + args.shift_x
    direction = -1 if args.mirror else 1

    def wait(predicate, label, timeout=50):
        end = time.monotonic() + timeout
        while launch.poll() is None and time.monotonic() < end:
            try:
                if predicate():
                    return
            except (OSError, MasterError):
                pass  # roslaunch is starting its master
            time.sleep(0.1)
        raise RuntimeError("Waiting for {} failed. See launch.log".format(label))

    wait(lambda: Master("/probe").getParam("/use_sim_time") is True, "simulation clock setting")
    rospy.init_node("crossing_trial", disable_signals=True)
    if rospy.rostime.is_wallclock():
        raise RuntimeError("Refusing to mix wall time with Gazebo time")
    listener = tf.TransformListener()
    latest = {}
    plans, events, contacts, actions, commands = [], [], [], [], []
    decisions, guides, proposals = [], [], []
    rows = []

    def model(msg):
        if "my_robot" in msg.name and "crossing" in msg.name:
            latest["models"] = (msg.pose[msg.name.index("my_robot")],
                                msg.pose[msg.name.index("crossing")])

    def contact(msg):
        latest["bumper"] = rospy.get_time()
        for s in msg.states:
            pair = (s.collision1_name, s.collision2_name)
            if not contacts and any(n.startswith("my_robot::") for n in pair):
                contacts.append((rospy.get_time(), *pair))

    def log(msg):
        m = re.search(r"Navigation state: (\d+) -> (\d+)", msg.msg)
        if m:
            events.append((msg.header.stamp.to_sec(), int(m[1]), int(m[2])))

    def path(msg):
        if len(msg.poses) >= 2:
            plans.append((rospy.get_time(), msg))

    def velocity(seq):
        return lambda msg: seq.append((rospy.get_time(), msg.linear.x, msg.angular.z))

    def status(msg):
        if msg.status_list:
            latest["result"] = msg.status_list[-1].status

    def decision(msg):
        decisions.append((rospy.get_time(), json.loads(msg.data)))

    def guide(msg):
        guides.append((rospy.get_time(), msg.header.frame_id,
                       [(p.pose.position.x, p.pose.position.y) for p in msg.poses]))

    plan = "/global_planner/planner/plan" if hybrid else "/move_base/GlobalPlanner/plan"
    grid = "/global_planner/costmap/costmap" if hybrid else "/move_base/global_costmap/costmap"
    topics = [
        (plan, Plan, path), (grid, OccupancyGrid, lambda m: latest.update(grid=m)),
        ("/scan", LaserScan, lambda m: latest.update(scan=m)),
        ("/gazebo/model_states", ModelStates, model),
        ("/crossing/contacts", ContactsState, contact),
        ("/rosout", Log, log), ("/cmd_vel", Twist, velocity(commands)),
        ("/drl_service/policy_cmd", Twist, velocity(actions)),
        ("/move_base/status", GoalStatusArray, status),
    ]
    subs = [rospy.Subscriber(n, cls, cb, queue_size=20) for n, cls, cb in topics]
    if args.mode in ("rule", "td3-teb"):
        subs += [rospy.Subscriber("/rule_teb/decision", String, decision, queue_size=20),
                 rospy.Subscriber("/move_base/TebLocalPlannerROS/via_points", Plan, guide, queue_size=10),
                 rospy.Subscriber("/rule_teb/teb_cmd", Twist, velocity(proposals), queue_size=20)]
    goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
    wait(lambda: "scan" in latest and rospy.get_time() > 0, "robot and laser")
    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=20)
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    move = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState, persistent=True)
    obj = ModelState(model_name="crossing", reference_frame="world")
    obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = obstacle_x, -direction*Y, 0.41
    obj.pose.orientation.w = 1.0
    result = spawn(obj.model_name, (HERE / "crossing.sdf").read_text(), "/", obj.pose, "world")
    if not result.success:
        raise RuntimeError(result.status_message)
    if hybrid:
        rospy.wait_for_service("/DRLforSpeed", timeout=30)
        wait(lambda: subs[7].get_num_connections(), "policy telemetry")
    if args.mode in ("rule", "td3-teb"):
        wait(lambda: decisions and subs[-1].get_num_connections(), "rule supervisor and TEB")
    wait(lambda: all(k in latest for k in ("grid", "models", "bumper"))
         and listener.canTransform("map", "base_footprint", rospy.Time())
         and goal_pub.get_num_connections() >= (2 if hybrid else 1), "localization and sensors")
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.header.stamp = rospy.Time.now()
    goal.pose.position.x, goal.pose.orientation.w = GOAL, 1
    goal_pub.publish(goal)
    wait(lambda: plans, "first global plan", 15)
    start, initial = plans[0]
    if initial.header.frame_id.lstrip("/") != "map":
        raise RuntimeError("Unexpected global plan frame")
    points = [(p.pose.position.x, p.pose.position.y) for p in initial.poses]
    print("First plan:", len(points), "poses", points[0], points[-1], flush=True)
    end = time.monotonic() + max(90, args.timeout * 5)
    outcome = "timeout"
    while time.monotonic() < end:
        t = rospy.get_time() - start
        if rows and t - rows[-1]["t"] < 0.04:
            time.sleep(0.002)
            continue
        limit = {"cross": Y, "stop": direction*args.stop_y, "clear": -Y}[args.scenario]
        obj.pose.position.y = direction * min(limit, -Y + args.speed*t)
        result = move(obj)
        if not result.success:
            raise RuntimeError(result.status_message)
        car, obstacle = latest["models"]
        pos, obs = car.position, obstacle.position
        q = car.orientation
        yaw = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        (mx, my, _), orientation = listener.lookupTransform("map", "base_footprint", rospy.Time())
        map_yaw = tf.transformations.euler_from_quaternion(orientation)[2]
        _, v, w = commands[-1] if commands else (0, 0, 0)
        ranges = [r for r in latest["scan"].ranges if math.isfinite(r) and r > 0]
        rows.append(dict(t=t, x=pos.x, y=pos.y, yaw=yaw, ox=obs.x, oy=obs.y,
                         mx=mx, my=my, map_yaw=map_yaw, path_error=distance(mx, my, points),
                         rule=decisions[-1][1]["state"] if decisions else "",
                         centers=math.hypot(obs.x-pos.x, obs.y-pos.y),
                         scan_min=min(ranges, default=None), v=v, w=w,
                         state=events[-1][2] if events else None, actor_calls=len(actions),
                         plans=len(plans), contact=int(bool(contacts))))
        if t - (rows[-2]["t"] if len(rows)>1 else 0) > 0.3:
            print("Sample delay at", t)
        if rospy.get_time() - latest["bumper"] > 0.5:
            raise RuntimeError("Lost contact sensor")
        if contacts:
            outcome = "contact"
            break
        if (hybrid and events and events[-1][2] == 4) or latest.get("result") == 3:
            outcome = "goal"
            break
        if latest.get("result") in (4, 5, 9):
            outcome = "aborted"
            break
        if t >= args.timeout:
            break
    else:
        raise RuntimeError("Gazebo stalled")

    def relative(seq):
        return [[round(s-start, 4), *rest] for s, *rest in seq if s >= start-0.01]

    matched = sum(any(abs(s-t) < 0.05 and abs(v-a)+abs(w-b) < 1e-5
                      for t, a, b in commands) for s, v, w in actions)
    after = next((r["t"] for r in rows if r["x"] >= obstacle_x+0.40
                  and r["path_error"] <= 0.10), None)
    # This benchmark runs along the x axis. Require a sustained return with
    # aligned heading, and measure the straight distance still left to track.
    since = confirmed = None
    longest = span = 0.0
    for row in rows:
        if (row["x"] >= obstacle_x + 0.40 and row["path_error"] <= 0.10
                and abs(row["map_yaw"]) <= math.radians(15)):
            since = since or row
            longest = max(longest, row["t"] - since["t"])
            span = max(span, row["mx"] - since["mx"])
            if not confirmed and row["t"] - since["t"] >= 0.5:
                confirmed = row
        else:
            since = None
    states = [d["state"] for _, d in decisions]
    states = [s for i, s in enumerate(states) if not i or s != states[i-1]]
    policy = [(a, d["policy"]) for a, d in decisions if d.get("policy")]
    digest = None
    if args.mode == "td3-teb":
        digest = hashlib.sha256(args.guide_model.read_bytes()).hexdigest()
        if {d["guide_sha256"] for _,d in decisions if "guide_sha256" in d} != {digest}:
            raise RuntimeError("TD3 supervisor did not confirm the requested guide weights")
    summary = dict(mode=args.mode, speed=args.speed, outcome=outcome, time=rows[-1]["t"],
                   stop_y=args.stop_y, guide_sha256=digest, guide_calls=len(policy),
                   guided_actions=sum(p["result"] == "guided" for _,p in policy),
                   rule_fallbacks=sum(p["result"] == "rule_fallback" for _,p in policy),
                   guide_noise=args.guide_noise, guide_seed=args.guide_seed,
                   start_x=args.start_x, goal_x=GOAL, obstacle_x=obstacle_x,
                   scenario=args.scenario, mirror=args.mirror, states=states,
                   stable_s=confirmed["t"] if confirmed else None,
                   remaining_m=GOAL-confirmed["mx"] if confirmed else None,
                   longest_stable_s=longest, longest_stable_m=span,
                   guides=sum(bool(p) for _, _, p in guides),
                   clock="gazebo", timeout=args.timeout,
                   min_center_m=min(r["centers"] for r in rows),
                   max_path_error_m=max(r["path_error"] for r in rows),
                   last_path_error_m=rows[-1]["path_error"], on_route_after_pass_s=after,
                   last_world_xy=[rows[-1]["x"], rows[-1]["y"]], plans=len(plans),
                   actor_sha256=hashlib.sha256(ACTOR.read_bytes()).hexdigest() if hybrid else None,
                   actor_calls=len(actions), matched_commands=matched,
                   transitions=relative(events), contacts=relative(contacts))
    if args.mode == "td3-teb":
        from teb_guidance.learned import decision_counts
        summary.update(decision_counts(policy))
    print(json.dumps(summary, indent=2), flush=True)
    with (args.out / "trace.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for name, data in [("summary", summary), ("plan", points), ("actions", relative(actions)),
                       ("commands", relative(commands)), ("decisions", relative(decisions)),
                       ("via_points", relative(guides)), ("teb_cmd", relative(proposals)),
                       ("guide_actions", relative(policy))]:
        (args.out / (name + ".json")).write_text(json.dumps(data, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["drl", "guarded", "teb", "clearance", "rule", "td3-teb"])
    parser.add_argument("--guide-model", type=Path, default=HERE.parent/"guide_runs/default/actor.npz")
    parser.add_argument("--guide-seed", type=int, default=0)
    parser.add_argument("--guide-noise", type=float, default=0.)
    parser.add_argument("--shift-x", type=float, default=0., help="Obstacle x offset in metres")
    parser.add_argument("--stop-y", type=float, default=0., help="World y at which the cylinder stops")
    parser.add_argument("out", type=Path, help="New directory for this trial")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--scenario", choices=["cross", "stop", "clear"], default="cross")
    parser.add_argument("--mirror", action="store_true", help="Approach from the other side")
    parser.add_argument("--long", action="store_true", help="Leave 3.6 m after the obstacle")
    parser.add_argument("--speed", type=float, default=0.14, help="Crossing speed (m/s)")
    parser.add_argument("--timeout", type=float, default=30, help="Simulation seconds")
    args = parser.parse_args()
    if not (abs(args.shift_x) <= .25 and abs(args.stop_y) <= .25
            and 0 <= args.guide_noise <= 1 and 0 <= args.guide_seed < 2**31):
        parser.error("Invalid obstacle offset, exploration noise or seed")
    if args.mode == "td3-teb":
        if not args.guide_model.is_file():
            parser.error("Missing guide model: " + str(args.guide_model))
        args.guide_model = args.guide_model.resolve()
    if not (0 <= args.speed <= 1 and 0 < args.timeout <= 600):
        parser.error("Expected speed in [0, 1] and timeout in (0, 600]")
    hybrid = args.mode in ("drl", "guarded")
    if args.long and hybrid:
        parser.error("The long course requires the move_base launch")
    args.start_x = -X if args.long else 0.0
    if hybrid and not ACTOR.is_file():
        parser.error("Missing " + str(ACTOR))
    args.out.mkdir(exist_ok=False, parents=True)
    isolate()
    suffix = "standalone" if hybrid else "movebase"
    cmd = ["roslaunch", "nav_global_planner", "drl_navigator_" + suffix + ".launch",
           "gui:=" + str(args.gui).lower(), "use_cartographer:=false"]
    if args.mode == "guarded":
        cmd.append("rejoin_guard:=true")
    if not hybrid:
        cmd.append("robot_x:=" + str(args.start_x))
    if args.mode == "rule":
        cmd.append("rule_guidance:=true")
    if args.mode == "td3-teb":
        cmd.extend(["td3_guidance:=true", "guide_model:=" + str(args.guide_model),
                    "guide_noise:=" + str(args.guide_noise), "guide_seed:=" + str(args.guide_seed)])
    if args.mode == "clearance":
        cmd.append("clearance_only:=true")
    with (args.out / "launch.log").open("w") as log:
        launch = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            trial(args, launch)
        finally:
            if launch.poll() is None:
                try:
                    subprocess.run(["rosnode", "kill", "/gazebo"], timeout=6, check=False)
                    time.sleep(0.7)
                except subprocess.TimeoutExpired:
                    pass
            rospy.signal_shutdown("Trial finished")
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
                    launch.wait(timeout=15)


if __name__ == "__main__":
    main()
