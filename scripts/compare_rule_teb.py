#!/usr/bin/env python3
"""Audit saved straight-aisle Gazebo trials offline. Pass their parent directory."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median
import sys
import numpy as np


def recompute_distance(samples, points):
    p = points[:-1]
    v = np.diff(points, axis=0)
    scale = np.maximum(1e-12, (v*v).sum(axis=1))
    answer = []
    for chunk in np.array_split(samples, max(1, len(samples)//100)):
        diff = chunk[:, None, :] - p
        u = np.clip((diff*v).sum(axis=2) / scale, 0, 1)
        answer.extend(np.linalg.norm(diff-u[:, :, None]*v, axis=2).min(axis=1))
    return np.asarray(answer)


def stable_segments(t, aligned):
    """First confirmed sample and last continuously aligned sample in each interval."""
    indices = np.flatnonzero(aligned)
    splits = np.flatnonzero((np.diff(indices) != 1) | (np.diff(t[indices]) > .20))+1
    segments = []
    for group in np.split(indices, splits):
        if len(group):
            confirmed = group[t[group] - t[group[0]] >= .50]
            if len(confirmed):
                segments.append((confirmed[0], group[-1]))
    return segments


def measure(path):
    def load(name):
        return json.loads((path/(name+".json")).read_text(encoding="utf8"))
    s = load("summary")
    points = np.array(load("plan"))
    log = (path/"launch.log").read_text(encoding="utf8", errors="replace")
    assert s["clock"] == "gazebo" and s["timeout"] == 45 and s["start_x"] == -2.45
    assert s["obstacle_x"] == 0. and s["goal_x"] == 3.6
    assert abs(points[0, 0] + 2.45) < .20 and abs(points[-1, 0]-3.60) < 1e-4
    assert np.max(np.abs(points[:, 1])) < .15, "Course must be a straight aisle"
    assert s["actor_calls"] == 0 and "teb_local_planner/TebLocalPlannerROS" in log
    mode, sc = s["mode"], s["scenario"]
    expected = "0.008" if mode == "teb" else "0.05"
    assert "TebLocalPlannerROS/min_obstacle_dist: " + expected in log
    assert ("TebLocalPlannerROS/via_points_ordered: True" in log) == (mode in ("rule","td3-teb"))
    with (path/"trace.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    def col(k):
        return np.array([float(r[k]) for r in rows])
    t, x, y, yaw = map(col, ("t", "x", "y", "yaw"))
    mx, my, heading = map(col, ("mx", "my", "map_yaw"))
    ox, oy = map(col, ("ox", "oy"))
    assert np.max(np.abs(ox)) < .01 and abs(x[0]+2.45)<.06
    assert np.all(np.diff(t) > 0) and abs(t[-1]-s["time"]) < .01
    limit = dict(stop=0., clear=-.90, cross=.90)[sc]
    commanded = np.minimum(limit, -.90 + t*s["speed"])*(-1 if s["mirror"] else 1)
    assert np.max(np.abs(oy-commanded)) < .10
    e = recompute_distance(np.column_stack((mx, my)), points)
    assert np.max(np.abs(e-col("path_error"))) < 1.e-6
    # Body-frame distance to the configured costmap rectangle (before padding).
    # This is a clearance proxy. Contact detection uses the Gazebo bumper.
    dx = np.abs((ox-x)*np.cos(yaw)+(oy-y)*np.sin(yaw)) - .18
    dy = np.abs(-(ox-x)*np.sin(yaw)+(oy-y)*np.cos(yaw)) - .20
    clearance = np.hypot(np.maximum(dx, 0.), np.maximum(dy, 0.)) - .18
    aligned = (x >= .40) & (e <= .10) & (np.abs(heading) <= math.radians(15))
    # Require continuous fresh samples, including 0.5 seconds before confirmation.
    segments = stable_segments(t, aligned)
    # The compact map is rasterized directly in Gazebo world coordinates.
    # This second independent measurement needs no AMCL pose or TF updates.
    world_e = recompute_distance(np.column_stack((x, y)), points)
    world_ok = (x >= .40) & (world_e <= .10) & (np.abs(yaw) <= math.radians(15))
    world = stable_segments(t, world_ok)
    world_remaining = s["goal_x"]-x[world[0][0]] if world else None
    world_held = x[world[0][1]]-x[world[0][0]] if world else 0.
    first = segments[0][0] if segments else None
    remaining = s["goal_x"]-mx[first] if segments else None
    if segments:
        assert abs(t[first]-s["stable_s"]) < .001
        assert abs(remaining-s["remaining_m"]) < .001
    else:
        assert s["stable_s"] is None
    held = max((mx[b]-mx[k] for k,b in segments), default=0.)
    first_held = mx[segments[0][1]]-mx[first] if segments else 0.
    decisions = load("decisions")
    transitions = [(a,d["state"]) for j,(a,d) in enumerate(decisions)
                   if not j or decisions[j-1][1]["state"] != d["state"]]
    wait_start = next((a for a,b in transitions if b=="YIELD"), None)
    wait_end = next((a for a,b in transitions if wait_start is not None and a>wait_start), None)
    bypass = next((a for a,b in transitions if b=="BYPASS"), None)
    guides = [(a,pts) for a,f,pts in load("via_points") if f=="odom" and pts]
    wait_cmds = []
    if wait_end:
        wait_cmds = [(v,w) for a,v,w in load("commands") if wait_start+.10 < a < wait_end-.10]
    if mode in ("rule","td3-teb"):
        assert decisions and len(load("teb_cmd")) and len(guides) == s["guides"]
        assert "Traceback (most recent call last)" not in log
        if wait_end:
            assert wait_cmds and max(abs(v)+abs(w) for v,w in wait_cmds)<1.e-6
        if bypass is not None:
            assert guides and any(a >= guides[-1][0] and not p for a,_,p in load("via_points"))
        if mode == "td3-teb":
            assert s["guide_noise"] == 0. and s["guide_sha256"]
            assert {d["guide_sha256"] for _,d in decisions if "guide_sha256" in d} == {s["guide_sha256"]}
            assert len(load("guide_actions")) == s["guide_calls"]
    action = "bypass" if bypass is not None else "yield" if wait_start is not None else "follow"
    if mode not in ("rule","td3-teb"):
        action = "teb"
    result = dict(trial=path.name, scenario=sc, mode=mode, speed=s["speed"], mirror=s["mirror"],
                  outcome=s["outcome"], contact=int(bool(s["contacts"])), duration_s=t[-1],
                  action=action, wait_s=wait_end-wait_start if wait_end else None,
                  bypass_s=bypass, nonempty_guides=len(guides),
                  stable_s=t[first] if segments else None, remaining_m=remaining,
                  first_held_m=first_held, max_held_m=held,
                  tracked_to_end=int(bool(segments and segments[0][1]==len(t)-1)),
                  early_1m=int(bool(segments and remaining>=1 and first_held>=1)),
                  world_remaining_m=world_remaining, world_first_held_m=world_held,
                  world_early_1m=int(bool(world and world_remaining>=1 and world_held>=1)),
                  world_tracked_to_end=int(bool(world and world[0][1]==len(t)-1)),
                  max_error_m=max(e), min_cylinder_gap_proxy_m=min(clearance),
                  infeasible=log.count("trajectory is not feasible"),
                  states=" > ".join(q for _,q in transitions))
    return {k:round(float(v),4) if isinstance(v,(float,np.floating)) else v
            for k,v in result.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    rows = [measure(p.parent) for p in sorted(args.directory.glob("*/summary.json"))]
    if not rows:
        parser.error("No runs found")
    if any(row["mode"]=="td3-teb" for row in rows):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src/nav_global_planner/src"))
        from teb_guidance.learned import decision_counts
        for row in rows:
            directory = args.directory/row["trial"]
            s = json.loads((directory/"summary.json").read_text())
            for field in ("guide_sha256","guide_calls","guided_actions","rule_fallbacks"):
                row[field] = s.get(field)
            actions = (json.loads((directory/"guide_actions.json").read_text())
                       if row["mode"]=="td3-teb" else [])
            row.update(decision_counts(actions))
        if len({r["guide_sha256"] for r in rows if r["mode"]=="td3-teb"}) != 1:
            parser.error("Mixed TD3 actors. Use a single export per comparison.")
    with (args.directory/"comparison.csv").open("w",newline="",encoding="utf8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for sc in ("cross","stop","clear"):
        for mode in ("teb","clearance","rule","td3-teb"):
            trials = [r for r in rows if r["mode"]==mode and r["scenario"]==sc]
            if not trials:
                continue
            print(sc,mode, len(trials), "runs")
            print("  goals",sum(r["outcome"]=="goal" for r in trials),
                  "contact",sum(r["contact"] for r in trials),
                  "early",sum(r["early_1m"] for r in trials),
                  "to end",sum(r["tracked_to_end"] for r in trials))
            for k in ("duration_s","remaining_m","world_remaining_m","first_held_m",
                      "max_error_m","min_cylinder_gap_proxy_m"):
                vals=[r[k] for r in trials if r[k] is not None]
                print(" ",k, round(median(vals),4) if vals else None, vals)
    print("Verified",len(rows),"trials")


if __name__ == "__main__":
    main()
