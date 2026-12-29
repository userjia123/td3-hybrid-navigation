"""Convert executed Gazebo trajectories to TD3 macro-action transitions."""
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"nav_global_planner/src"))
from teb_guidance.learned import decision_counts


def read_rollout(directory, expected_digest):
    path = Path(directory)
    summary = json.loads((path/"summary.json").read_text())
    actions = json.loads((path/"guide_actions.json").read_text())
    if (summary["mode"] != "td3-teb" or summary["clock"] != "gazebo"
            or summary["guide_sha256"] != expected_digest
            or len(actions) != summary["guide_calls"]):
        raise ValueError("Unverified guidance rollout")
    with (path/"trace.csv").open() as f:
        rows = list(csv.DictReader(f))
    t, x, y, yaw, ox, oy, error, v, w = [np.array([float(r[k]) for r in rows])
        for k in ("t","x","y","yaw","ox","oy","path_error","v","w")]
    if len(t)<2 or not np.all(np.diff(t)>0):
        raise ValueError("Invalid Gazebo time series")
    # Ground truth is used for rewards only. The actor sees scan-derived features.
    dx = np.abs((ox-x)*np.cos(yaw)+(oy-y)*np.sin(yaw)) - .18
    dy = np.abs(-(ox-x)*np.sin(yaw)+(oy-y)*np.cos(yaw)) - .20
    gap = np.hypot(np.maximum(dx, 0.), np.maximum(dy, 0.)) - .18
    dt = np.diff(t)
    after = x[:-1] > ox[:-1]+.40
    proximity = np.maximum(.10-gap[:-1], 0.)*10.
    # Integrated costs are independent of logger frequency. Only penalize
    # tracking error strongly once there has been room to pass the object.
    reward = (1.5*np.diff(x) - dt*(.16 + 3.*proximity +
              after*(.8*error[:-1] + .15*np.abs(yaw[:-1])))
              - .025*np.abs(np.diff(w)) - .04*np.abs(np.diff(v)))
    first = summary["stable_s"]
    held = 0.
    if first is not None:
        j = int(np.argmin(np.abs(t-first)))
        end = j
        while (end+1<len(rows) and error[end+1] <= .10 and x[end+1] >= ox[end+1]+.4
               and abs(float(rows[end+1]["map_yaw"])) <= math.radians(15)
               and t[end+1]-t[end] <= .20):
            end += 1
        held = float(rows[end]["mx"])-float(rows[j]["mx"])
    early = first is not None and summary["remaining_m"] >= 1. and held >= 1.
    collision = bool(summary["contacts"]) or summary["outcome"] == "contact"
    goal = int(not collision and summary["outcome"]=="goal")
    if collision:
        terminal = -30.
    elif not goal:
        terminal = -12.
    else:
        terminal = 4. + 3.*early + min(2.5, max(0., held))
    transitions = []
    times = np.asarray([at for at,_ in actions])
    if len(times) and (np.any(np.diff(times)<=0) or not np.isfinite(times).all()):
        raise ValueError("Invalid TD3 decision time")
    idx = np.minimum(np.searchsorted(t, times), len(t)-1)
    for i, (_, sample) in enumerate(actions):
        done = i+1 == len(actions)
        right = len(reward) if done else idx[i+1]
        value = float(reward[idx[i]:right].sum())
        # Penalize asking to move while the gate is closed. A correct wait
        # during a crossing receives no intervention penalty.
        value -= {"motion_guard":.45,"blocked":.6,"keep_previous":.15,
                  "rule_fallback":.5}.get(sample["result"], 0.)
        if sample["result"]=="wait" and sample["stable"]:
            value -= .15
        if done:
            value += terminal
        ns = actions[i+1][1]["obs"] if not done else np.zeros_like(sample["obs"])
        transitions.append((sample["obs"], sample["action"], value, done, ns))
    score = sum(r for _,_,r,_,_ in transitions) if transitions else terminal
    info = dict(outcome=summary["outcome"], goal=goal, contact=int(collision),
                early=int(early), held_m=held, remaining_m=summary["remaining_m"],
                duration_s=summary["time"], return_sum=score, samples=len(actions),
                guided=summary["guided_actions"], fallbacks=summary["rule_fallbacks"],
                via_messages=summary["guides"], min_gap_m=float(gap.min()),
                interventions=sum(s["result"] in ("motion_guard","blocked",
                                  "rule_fallback","keep_previous") for _,s in actions))
    info.update(decision_counts(actions))
    return transitions, info
